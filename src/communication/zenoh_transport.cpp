#include "communication/zenoh_transport.h"

#include <spdlog/spdlog.h>

#include <chrono>
#include <condition_variable>
#include <mutex>
#include <optional>
#include <string>
#include <utility>
#include <vector>
#include <zenoh/api.hxx>

namespace plane::communication {
namespace {

std::string endpoints_json5_array(const std::string& comma_separated) {
    std::string result = "[";
    bool first = true;
    std::size_t begin = 0;
    while (begin <= comma_separated.size()) {
        const std::size_t end = comma_separated.find(',', begin);
        std::string item = comma_separated.substr(begin, end - begin);
        const auto not_space = item.find_first_not_of(" \t");
        const auto last = item.find_last_not_of(" \t");
        item = not_space == std::string::npos ? std::string{} : item.substr(not_space, last - not_space + 1);
        if (!item.empty()) {
            if (!first) {
                result += ",";
            }
            result += "\"" + item + "\"";
            first = false;
        }
        if (end == std::string::npos) {
            break;
        }
        begin = end + 1;
    }
    result += "]";
    return result;
}

std::string canon_key_expr(const std::string& key_expr) {
    // Zenoh 1.x 的 key expression 不允许前导 '/'（规范形式要求首个 chunk 非空）。
    // M1 设计中的 topic 常量以 '/' 开头，这里在 Zenoh 边界统一去掉前导 '/'。
    const std::size_t first = key_expr.find_first_not_of('/');
    return first == std::string::npos ? std::string{} : key_expr.substr(first);
}

std::string join_ids(const std::vector<zenoh::Id>& ids) {
    std::string result;
    for (const auto& id : ids) {
        if (!result.empty()) {
            result += ",";
        }
        result += id.to_string();
    }
    return result;
}

std::string endpoints_or_default(const std::string& endpoints) {
    return endpoints.empty() ? std::string("(未配置, 默认/组播发现)") : endpoints;
}

}  // namespace

struct ZenohTransport::Impl {
    struct SessionBundle {
        zenoh::Session session;
        bool debug_log = false;
        std::string remote_endpoints;

        SessionBundle(zenoh::Session s, bool dbg, std::string remotes)
            : session(std::move(s)), debug_log(dbg), remote_endpoints(std::move(remotes)) {}
    };

    std::mutex lifecycle_mutex;
    std::mutex mutex;
    std::shared_ptr<SessionBundle> bundle;
    std::vector<zenoh::Subscriber<void>> subscribers;
    std::vector<zenoh::LivelinessToken> liveliness_tokens;
    std::vector<zenoh::Queryable<void>> queryables;
};

ZenohTransport::ZenohTransport() : impl_(std::make_unique<Impl>()) {}
ZenohTransport::~ZenohTransport() { close(); }

bool ZenohTransport::open(const ZenohEndpoints& endpoints, std::string& error) {
    std::lock_guard<std::mutex> lifecycle_lock(impl_->lifecycle_mutex);
    {
        std::vector<zenoh::Queryable<void>> queryables;
        std::vector<zenoh::LivelinessToken> liveliness_tokens;
        std::vector<zenoh::Subscriber<void>> subscribers;
        std::shared_ptr<Impl::SessionBundle> old_bundle;
        {
            std::lock_guard<std::mutex> lock(impl_->mutex);
            queryables.swap(impl_->queryables);
            liveliness_tokens.swap(impl_->liveliness_tokens);
            subscribers.swap(impl_->subscribers);
            old_bundle = std::move(impl_->bundle);
        }
        queryables.clear();
        liveliness_tokens.clear();
        subscribers.clear();
        old_bundle.reset();
    }
    try {
        zenoh::Config config = endpoints.config_file.empty() ? zenoh::Config::create_default()
                                                             : zenoh::Config::from_file(endpoints.config_file);
        if (!endpoints.connect.empty()) {
            config.insert_json5("connect/endpoints", endpoints_json5_array(endpoints.connect));
        }
        if (!endpoints.listen.empty()) {
            config.insert_json5("listen/endpoints", endpoints_json5_array(endpoints.listen));
        }
        zenoh::ZResult result = Z_OK;
        zenoh::Session session =
            zenoh::Session::open(std::move(config), zenoh::Session::SessionOptions::create_default(), &result);
        if (result != Z_OK) {
            error = "Zenoh Session 打开失败 (ZResult=" + std::to_string(result) + ")";
            return false;
        }

        const std::string zid = session.get_zid().to_string();
        std::string routers;
        std::string peers;
        try {
            routers = join_ids(session.get_routers_z_id());
            peers = join_ids(session.get_peers_z_id());
        } catch (const zenoh::ZException& e) {
            SPDLOG_WARN("Zenoh 已上线但获取对端信息失败: {}", e.what());
        }

        auto bundle = std::make_shared<Impl::SessionBundle>(std::move(session), endpoints.debug_log, endpoints.connect);
        {
            std::lock_guard<std::mutex> lock(impl_->mutex);
            impl_->bundle = std::move(bundle);
        }
        SPDLOG_INFO("Zenoh 已上线: connect/endpoints=[{}] listen/endpoints=[{}] zid={} routers=[{}] peers=[{}]",
                    endpoints_or_default(endpoints.connect), endpoints_or_default(endpoints.listen), zid, routers, peers);
        return true;
    } catch (const zenoh::ZException& e) {
        error = e.what();
        return false;
    }
}

void ZenohTransport::close() {
    if (!impl_) {
        return;
    }
    std::lock_guard<std::mutex> lifecycle_lock(impl_->lifecycle_mutex);
    std::vector<zenoh::Queryable<void>> queryables;
    std::vector<zenoh::LivelinessToken> liveliness_tokens;
    std::vector<zenoh::Subscriber<void>> subscribers;
    std::shared_ptr<Impl::SessionBundle> bundle;
    {
        std::lock_guard<std::mutex> lock(impl_->mutex);
        queryables.swap(impl_->queryables);
        liveliness_tokens.swap(impl_->liveliness_tokens);
        subscribers.swap(impl_->subscribers);
        bundle = std::move(impl_->bundle);
    }
    // 锁外按 queryables -> liveliness_tokens -> subscribers -> session 顺序析构，防止与回调互锁。
    queryables.clear();
    liveliness_tokens.clear();
    subscribers.clear();
    bundle.reset();
}

bool ZenohTransport::subscribe(const std::string& key_expr, SampleHandler handler, std::string& error) {
    std::shared_ptr<Impl::SessionBundle> bundle;
    {
        std::lock_guard<std::mutex> lock(impl_->mutex);
        bundle = impl_->bundle;
    }
    if (!bundle) {
        error = "Session 未打开";
        return false;
    }
    try {
        zenoh::ZResult result = Z_OK;
        zenoh::Subscriber<void> subscriber = bundle->session.declare_subscriber(
            zenoh::KeyExpr(canon_key_expr(key_expr)),
            [handler = std::move(handler), key_expr](zenoh::Sample& sample) noexcept {
                try {
                    handler(sample.get_payload().as_string());
                } catch (const std::exception& e) {
                    SPDLOG_ERROR("Zenoh 订阅回调捕获异常: key_expr={} 原因={}", key_expr, e.what());
                } catch (...) {
                    SPDLOG_ERROR("Zenoh 订阅回调捕获未知异常: key_expr={}", key_expr);
                }
            },
            []() {}, zenoh::Session::SubscriberOptions::create_default(), &result);
        if (result != Z_OK) {
            error = "订阅失败: " + key_expr + " (ZResult=" + std::to_string(result) + ")";
            return false;
        }
        std::lock_guard<std::mutex> lock(impl_->mutex);
        if (impl_->bundle != bundle) {
            error = "Session 已关闭";
            return false;
        }
        impl_->subscribers.push_back(std::move(subscriber));
        return true;
    } catch (const zenoh::ZException& e) {
        error = e.what();
        return false;
    }
}

bool ZenohTransport::subscribe_liveliness(const std::string& key_expr, LivelinessHandler handler, std::string& error) {
    std::shared_ptr<Impl::SessionBundle> bundle;
    {
        std::lock_guard<std::mutex> lock(impl_->mutex);
        bundle = impl_->bundle;
    }
    if (!bundle) {
        error = "Session 未打开";
        return false;
    }
    try {
        auto options = zenoh::Session::LivelinessSubscriberOptions::create_default();
        options.history = true;
        zenoh::ZResult result = Z_OK;
        auto subscriber = bundle->session.liveliness_declare_subscriber(
            zenoh::KeyExpr(canon_key_expr(key_expr)),
            [handler = std::move(handler), key_expr](zenoh::Sample& sample) noexcept {
                try {
                    handler(std::string(sample.get_keyexpr().as_string_view()), sample.get_kind() == Z_SAMPLE_KIND_PUT);
                } catch (const std::exception& e) {
                    SPDLOG_ERROR("Zenoh 存活性回调捕获异常: key_expr={} 原因={}", key_expr, e.what());
                } catch (...) {
                    SPDLOG_ERROR("Zenoh 存活性回调捕获未知异常: key_expr={}", key_expr);
                }
            },
            []() {}, std::move(options), &result);
        if (result != Z_OK) {
            error = "存活性订阅失败: " + key_expr + " (ZResult=" + std::to_string(result) + ")";
            return false;
        }
        std::lock_guard<std::mutex> lock(impl_->mutex);
        if (impl_->bundle != bundle) {
            error = "Session 已关闭";
            return false;
        }
        impl_->subscribers.push_back(std::move(subscriber));
        return true;
    } catch (const zenoh::ZException& e) {
        error = e.what();
        return false;
    }
}

bool ZenohTransport::declare_liveliness_token(const std::string& key_expr, std::string& error) {
    std::shared_ptr<Impl::SessionBundle> bundle;
    {
        std::lock_guard<std::mutex> lock(impl_->mutex);
        bundle = impl_->bundle;
    }
    if (!bundle) {
        error = "Session 未打开";
        return false;
    }
    try {
        zenoh::ZResult result = Z_OK;
        auto token = bundle->session.liveliness_declare_token(
            zenoh::KeyExpr(canon_key_expr(key_expr)), zenoh::Session::LivelinessDeclarationOptions::create_default(),
            &result);
        if (result != Z_OK) {
            error = "存活标记声明失败: " + key_expr + " (ZResult=" + std::to_string(result) + ")";
            return false;
        }
        std::lock_guard<std::mutex> lock(impl_->mutex);
        if (impl_->bundle != bundle) {
            error = "Session 已关闭";
            return false;
        }
        impl_->liveliness_tokens.push_back(std::move(token));
        return true;
    } catch (const zenoh::ZException& e) {
        error = e.what();
        return false;
    }
}

bool ZenohTransport::declare_queryable(const std::string& key_expr, QueryHandler handler, std::string& error) {
    std::shared_ptr<Impl::SessionBundle> bundle;
    {
        std::lock_guard<std::mutex> lock(impl_->mutex);
        bundle = impl_->bundle;
    }
    if (!bundle) {
        error = "Session 未打开";
        return false;
    }
    try {
        auto queryable = bundle->session.declare_queryable(
            zenoh::KeyExpr(canon_key_expr(key_expr)),
            [handler = std::move(handler), key_expr](zenoh::Query& query) noexcept {
                try {
                    std::string reply;
                    std::string query_error;
                    zenoh::ZResult result = Z_OK;
                    if (handler(std::string(query.get_keyexpr().as_string_view()), reply, query_error)) {
                        query.reply(query.get_keyexpr(), zenoh::Bytes(reply),
                                    zenoh::Query::ReplyOptions::create_default(), &result);
                    } else {
                        query.reply_err(zenoh::Bytes(query_error), zenoh::Query::ReplyErrOptions::create_default(),
                                        &result);
                    }
                    if (result != Z_OK) {
                        SPDLOG_WARN("查询回复发送失败: {}", result);
                    }
                } catch (const std::exception& e) {
                    SPDLOG_ERROR("Zenoh 查询回调捕获异常: key_expr={} 原因={}", key_expr, e.what());
                } catch (...) {
                    SPDLOG_ERROR("Zenoh 查询回调捕获未知异常: key_expr={}", key_expr);
                }
            },
            []() {});
        std::lock_guard<std::mutex> lock(impl_->mutex);
        if (impl_->bundle != bundle) {
            error = "Session 已关闭";
            return false;
        }
        impl_->queryables.push_back(std::move(queryable));
        return true;
    } catch (const zenoh::ZException& e) {
        error = e.what();
        return false;
    }
}

bool ZenohTransport::query(const std::string& key_expr, std::string& reply, std::string& error, int timeout_ms) {
    reply.clear();
    error.clear();
    std::shared_ptr<Impl::SessionBundle> bundle;
    {
        std::lock_guard<std::mutex> lock(impl_->mutex);
        bundle = impl_->bundle;
    }
    if (!bundle) {
        error = "Session 未打开";
        return false;
    }
    if (timeout_ms <= 0) {
        error = "查询超时必须大于零";
        return false;
    }
    // Zenoh 回调可能晚于同步等待结束；共享状态确保超时返回后不存在悬空引用。
    struct Result {
        std::mutex mutex;
        std::condition_variable changed;
        bool done = false;
        bool received = false;
        std::string payload;
        std::string error;
    };
    auto state = std::make_shared<Result>();
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(timeout_ms);
    try {
        auto options = zenoh::Session::GetOptions::create_default();
        options.timeout_ms = static_cast<std::uint64_t>(timeout_ms);
        const std::string key = canon_key_expr(key_expr);
        bundle->session.get(
            zenoh::KeyExpr(key), "",
            [state, key](zenoh::Reply& response) noexcept {
                try {
                    std::lock_guard<std::mutex> lock(state->mutex);
                    if (state->received) return;
                    if (!response.is_ok()) {
                        state->error = "查询返回错误: " + response.get_err().get_payload().as_string();
                    } else if (response.get_ok().get_keyexpr().as_string_view() != key) {
                        state->error = "查询响应 key 不匹配";
                    } else {
                        state->payload = response.get_ok().get_payload().as_string();
                    }
                    state->received = true;
                    state->changed.notify_all();
                } catch (const std::exception& e) {
                    SPDLOG_ERROR("Zenoh 查询响应回调捕获异常: key={} 原因={}", key, e.what());
                } catch (...) {
                    SPDLOG_ERROR("Zenoh 查询响应回调捕获未知异常: key={}", key);
                }
            },
            [state]() noexcept {
                try {
                    std::lock_guard<std::mutex> lock(state->mutex);
                    state->done = true;
                    state->changed.notify_all();
                } catch (...) {
                }
            },
            std::move(options));
        // get() 已提交请求并注册独立共享状态回调，及时释放 Session 引用以免拖延并发 close()。
        bundle.reset();
        std::unique_lock<std::mutex> lock(state->mutex);
        state->changed.wait_until(lock, deadline, [&]() { return state->received || state->done; });
        if (!state->received) {
            error = "查询无响应或超时: " + key;
            return false;
        }
        if (!state->error.empty()) {
            error = state->error;
            return false;
        }
        reply = state->payload;
        return true;
    } catch (const zenoh::ZException& e) {
        error = e.what();
        return false;
    }
}

bool ZenohTransport::put(const std::string& key_expr, const std::string& payload, std::string& error) {
    std::shared_ptr<Impl::SessionBundle> bundle;
    {
        std::lock_guard<std::mutex> lock(impl_->mutex);
        bundle = impl_->bundle;
    }
    if (!bundle) {
        error = "Session 未打开";
        return false;
    }
    if (bundle->debug_log) {
        SPDLOG_INFO("Zenoh 调试发送: key_expr={} remote_endpoints=[{}] payload={}", key_expr,
                    endpoints_or_default(bundle->remote_endpoints), payload);
    }
    try {
        zenoh::ZResult result = Z_OK;
        bundle->session.put(zenoh::KeyExpr(canon_key_expr(key_expr)), zenoh::Bytes(payload),
                            zenoh::Session::PutOptions::create_default(), &result);
        if (result != Z_OK) {
            error = "发送失败: " + key_expr + " (ZResult=" + std::to_string(result) + ")";
            return false;
        }
        return true;
    } catch (const zenoh::ZException& e) {
        error = e.what();
        return false;
    }
}

}  // namespace plane::communication
