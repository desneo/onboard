#include <spdlog/sinks/base_sink.h>
#include <spdlog/sinks/stdout_color_sinks.h>
#include <spdlog/spdlog.h>

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <memory>
#include <mutex>
#include <regex>
#include <stdexcept>
#include <string>
#include <vector>

#include "communication/communication_events.h"
#include "target/target_store.h"

namespace {

std::atomic<std::int64_t> test_now_ms{100000};

class CaptureSink final : public spdlog::sinks::base_sink<std::mutex> {
   public:
    std::vector<std::string> matching(const std::string& text) {
        std::lock_guard<std::mutex> lock(mutex_);
        return matching_locked(text);
    }

    bool wait_for_count(const std::string& text, std::size_t count) {
        std::unique_lock<std::mutex> lock(mutex_);
        return cv_.wait_for(lock, std::chrono::milliseconds(1000),
                            [&]() { return matching_locked(text).size() == count; });
    }

   protected:
    void sink_it_(const spdlog::details::log_msg& message) override {
        messages_.emplace_back(message.payload.data(), message.payload.size());
        cv_.notify_all();
    }
    void flush_() override {}

   private:
    std::vector<std::string> matching_locked(const std::string& text) const {
        std::vector<std::string> result;
        for (const auto& message : messages_) {
            if (message.find(text) != std::string::npos) result.push_back(message);
        }
        return result;
    }

    std::condition_variable cv_;
    std::vector<std::string> messages_;
};

void require(bool condition, const std::string& message) {
    if (!condition) throw std::runtime_error(message);
}

plane::common::GcsTarget target(const std::string& track_id, std::int64_t timestamp_ms) {
    plane::common::GcsTarget value;
    value.trackId = track_id;
    value.timestamp_ms = timestamp_ms;
    value.geoPos.latitude = 30.1234567;
    value.geoPos.longitude = 120.7654321;
    value.geoPos.height = 12.34F;
    value.geoPos.altitude = 56.78F;
    return value;
}

}  // namespace

namespace plane::core {
std::int64_t now_ms() { return test_now_ms.load(); }
}  // namespace plane::core

namespace plane::target {

// 直接触发生产监测路径，以可控单调时间验证边界，无需等待真实的 2 秒。
struct TargetStoreTestAccess {
    static void check(TargetStore& store) { store.report_required_target(); }
};

}  // namespace plane::target

namespace {

struct Fixture {
    explicit Fixture(int target_history_size = 20) : store(events, config), sink(std::make_shared<CaptureSink>()) {
        test_now_ms = 100000;
        config.midcourse_target_history_size = target_history_size;
        auto logger = std::make_shared<spdlog::logger>("目标日志测试", sink);
        logger->set_level(spdlog::level::trace);
        spdlog::set_default_logger(logger);
        require(store.start(), "目标管理启动失败");
    }

    void send(std::int64_t now, const std::string& track_id, std::int64_t timestamp_ms) {
        test_now_ms = now;
        events.publish(plane::communication::events::kGcsTargetReceived, target(track_id, timestamp_ms));
    }

    void check(std::int64_t now) {
        test_now_ms = now;
        plane::target::TargetStoreTestAccess::check(store);
    }

    std::vector<std::string> notices() { return sink->matching("等待所需目标更新:"); }

    plane::core::EventBus events;
    plane::core::AppConfig config;
    plane::target::TargetStore store;
    std::shared_ptr<CaptureSink> sink;
};

void test_frame_logging_and_history() {
    Fixture fixture;
    require(!fixture.store.gcs_target_last_received_ms("A"), "从未收到的目标不应有接收时间");
    fixture.send(100000, "A", 1000);
    for (int index = 1; index < 20; ++index) fixture.send(100000 + index * 1000, "A", 1000 + index);
    fixture.send(119999, "A", 1020);
    fixture.send(120000, "A", 1021);
    auto updates = fixture.sink->matching("GCS 目标更新:");
    require(updates.size() == 22, "每个有效雷达目标都应逐帧打印");
    require(updates.back().find("trackId=A timestamp_ms=1021 history_size=20 revision=22") !=
                    std::string::npos &&
                updates.back().find(
                    "geoPos={latitude=30.123457 longitude=120.765432 height=12.3 altitude=56.8}") !=
                    std::string::npos,
            "逐帧日志应包含航迹、时间戳、缓存深度、版本和完整地理位置");
    const auto history = fixture.store.gcs_target_history("A");
    require(fixture.store.gcs_target_last_received_ms("A") == 120000,
            "查询应返回最后有效帧的本机单调接收时间");
    require(history.size() == 20 && history.front().timestamp_ms == 1002 && history.back().timestamp_ms == 1021,
            "逐帧日志不得影响最近 20 帧历史");

    fixture.send(120100, "B", 2000);
    fixture.send(139999, "A", 1022);
    fixture.send(140000, "B", 2001);
    fixture.send(140000, "A", 1023);
    fixture.send(140100, "B", 2002);
    updates = fixture.sink->matching("GCS 目标更新:");
    require(updates.size() == 27 && updates.back().find("trackId=B timestamp_ms=2002") != std::string::npos,
            "多航迹有效目标也应逐帧打印");
    fixture.check(180000);
    require(fixture.notices().empty() && fixture.sink->matching("GCS 目标更新:").size() == 27,
            "无需求不提示，无新数据不产生目标日志");
}

void test_revision_updates() {
    Fixture fixture;
    require(fixture.store.gcs_target_revision() == 0, "新目标缓存版本应从 0 开始");

    fixture.send(100000, "A", 1000);
    const auto baseline = fixture.store.gcs_target_revision();
    require(baseline == 1, "首个有效目标应递增全局版本");
    fixture.send(100100, "A", 1001);
    fixture.send(100200, "B", 2000);

    const auto a_updates = fixture.store.gcs_target_updates_after("A", baseline);
    require(a_updates.history.size() == 1 && a_updates.history.front().timestamp_ms == 1001 &&
                a_updates.last_received_ms == 100100,
            "航迹更新快照应只返回基线后的数据及其接收时间");
    const auto b_updates = fixture.store.gcs_target_updates_after("B", baseline);
    require(b_updates.history.size() == 1 && b_updates.history.front().timestamp_ms == 2000 &&
                b_updates.last_received_ms == 100200,
            "全局版本过滤后各航迹数据应保持隔离");

    const auto accepted_revision = fixture.store.gcs_target_revision();
    fixture.send(100300, "A", 1001);
    fixture.send(100400, "A", 999);
    require(fixture.store.gcs_target_revision() == accepted_revision,
            "重复或乱序目标不得递增全局版本");
    const auto rejected_updates = fixture.store.gcs_target_updates_after("A", accepted_revision);
    require(rejected_updates.history.empty() && !rejected_updates.last_received_ms,
            "重复或乱序目标不得出现在增量快照中");

    for (std::int64_t index = 2; index <= 25; ++index) {
        fixture.send(101000 + index, "A", 1000 + index);
    }
    const auto retained = fixture.store.gcs_target_updates_after("A", 0);
    require(retained.history.size() == 20 && retained.history.front().timestamp_ms == 1006 &&
                retained.history.back().timestamp_ms == 1025 && retained.last_received_ms == 101025,
            "增量快照应与航迹历史一致，最多保留最近 20 帧");
    require(fixture.store.gcs_target_updates_after("B", 0).history.size() == 1,
            "其他航迹的 20 帧裁剪不得影响已保留的目标");
}

void test_configured_history_depth() {
    Fixture fixture(30);
    for (std::int64_t index = 0; index < 35; ++index) {
        fixture.send(100000 + index, "A", 1000 + index);
    }
    const auto history = fixture.store.gcs_target_history("A");
    require(history.size() == 30 && history.front().timestamp_ms == 1005 && history.back().timestamp_ms == 1034,
            "target_history_size=30 时应保留每航迹最近 30 帧");
    const auto updates = fixture.store.gcs_target_updates_after("A", 0);
    require(updates.history.size() == 30 && updates.history.front().timestamp_ms == 1005 &&
                updates.history.back().timestamp_ms == 1034,
            "增量快照应采用配置的目标历史缓存深度");

    for (std::int64_t index = 0; index < 31; ++index) {
        fixture.send(101000 + index, "B", 2000 + index);
    }
    const auto other_history = fixture.store.gcs_target_history("B");
    require(other_history.size() == 30 && other_history.front().timestamp_ms == 2001 &&
                fixture.store.gcs_target_history("A").size() == 30,
            "配置缓存深度应逐航迹独立生效");
}

void test_never_received_and_cancel() {
    Fixture fixture;
    fixture.store.set_required_gcs_target("wanted");
    fixture.check(101999);
    require(fixture.notices().empty(), "需求开始未满 2 秒不应提示");
    fixture.check(102000);
    auto notices = fixture.notices();
    require(notices.size() == 1 &&
                notices[0].find("trackId=wanted 上次接收时间=从未收到 timestamp_ms=<无>") != std::string::npos &&
                notices[0].find("未更新时长=2000毫秒") != std::string::npos,
            "首次未接收提示应准确标注时间与等待时长");
    fixture.check(103999);
    require(fixture.notices().size() == 1, "重复提示间隔不得少于 2 秒");
    fixture.check(104000);
    require(fixture.notices().size() == 2, "持续缺失应每 2 秒提示");
    fixture.send(104500, "other", 2000);
    fixture.check(106000);
    notices = fixture.notices();
    require(notices.size() == 3 && notices.back().find("未更新时长=6000毫秒") != std::string::npos,
            "其他航迹不得刷新指定航迹的等待时间");
    fixture.store.set_required_gcs_target(std::nullopt);
    fixture.store.lock_required_gcs_target("wanted");
    fixture.check(108000);
    require(fixture.notices().size() == 3, "取消后迟到的锁定不得重新启用提示");
}

void test_invalid_frames_and_recovery() {
    Fixture fixture;
    fixture.send(100000, "A", 1000);
    fixture.store.set_required_gcs_target("A");
    fixture.send(101000, "A", 1000);
    fixture.send(101100, "A", 999);
    fixture.send(101200, "A", 0);
    fixture.send(101500, "other", 2000);
    fixture.check(101999);
    require(fixture.notices().empty(), "首次接收满 2 秒前不应提示");
    fixture.check(102000);
    auto notices = fixture.notices();
    require(notices.size() == 1 && notices[0].find("timestamp_ms=1000 未更新时长=2000毫秒") != std::string::npos,
            "重复、乱序、非法帧不得刷新接收时间");
    require(fixture.store.gcs_target_history("A").size() == 1 &&
                fixture.sink->matching("忽略乱序或重复 GCS 目标:").size() == 2 &&
                fixture.sink->matching("忽略非法 GCS 目标:").size() == 1,
            "异常数据应继续拒绝并保留告警");
    fixture.send(102500, "A", 1001);
    fixture.check(104499);
    require(fixture.notices().size() == 1, "恢复后应从新的接收时间重新等待 2 秒");
    fixture.check(104500);
    notices = fixture.notices();
    require(notices.size() == 2 && notices.back().find("timestamp_ms=1001 未更新时长=2000毫秒") != std::string::npos,
            "再次中断应按新的报文及接收时间提示");
}

void test_old_cache_and_readable_time() {
    Fixture fixture;
    fixture.send(100000, "A", 1000);
    test_now_ms = 110000;
    fixture.store.set_required_gcs_target("A");
    fixture.check(111999);
    require(fixture.notices().empty(), "任务前陈旧缓存不应导致任务开始立即提示");
    fixture.check(112000);
    const auto notices = fixture.notices();
    require(notices.size() == 1 && notices[0].find("未更新时长=12000毫秒") != std::string::npos &&
                std::regex_search(notices[0], std::regex("上次接收时间=[0-9]{4}-[0-9]{2}-[0-9]{2} "
                                                        "[0-9]{2}:[0-9]{2}:[0-9]{2}\\.[0-9]{3}[+-][0-9]{4}")),
            "陈旧缓存应显示真实接收龄期和带时区的可读时间");
}

void test_automatic_and_locked_target() {
    Fixture fixture;
    fixture.store.set_required_gcs_target("");
    fixture.check(102000);
    require(fixture.notices().size() == 1 && fixture.notices()[0].find("trackId=<自动>") != std::string::npos,
            "自动模式无候选时应明确提示");
    fixture.send(102500, "A", 1000);
    fixture.check(104499);
    require(fixture.notices().size() == 1, "自动模式应观察唯一候选的有效接收时间");
    fixture.check(104500);
    require(fixture.notices().size() == 2 && fixture.notices().back().find("trackId=A") != std::string::npos,
            "自动模式唯一候选中断应提示该航迹");
    fixture.send(105000, "B", 2000);
    fixture.check(107000);
    require(fixture.notices().size() == 2, "自动模式多候选不得误报未收到");
    fixture.store.lock_required_gcs_target("A");
    fixture.check(107000);
    require(fixture.notices().size() == 3 && fixture.notices().back().find("trackId=A") != std::string::npos,
            "实际锁定不应重置等待计时");
    fixture.send(108500, "B", 2001);
    fixture.check(109000);
    require(fixture.notices().size() == 4 &&
                fixture.notices().back().find("timestamp_ms=1000 未更新时长=6500毫秒") != std::string::npos,
            "锁定后其他航迹不得刷新所需航迹接收时间");
    fixture.store.set_required_gcs_target(std::nullopt);
    test_now_ms = 111000;
    fixture.store.set_required_gcs_target("B");
    fixture.store.lock_required_gcs_target("A");
    fixture.check(113000);
    require(fixture.notices().size() == 5 && fixture.notices().back().find("trackId=B") != std::string::npos,
            "自动锁定接口不得覆盖显式指定航迹");
}

void test_worker_wakeup_and_restart() {
    Fixture fixture;
    fixture.store.set_required_gcs_target("A");
    test_now_ms = 102000;
    fixture.store.set_required_gcs_target("A");
    require(fixture.sink->wait_for_count("等待所需目标更新:", 1), "监测线程应独立唤醒，相同需求不重置计时");
    fixture.store.stop();
    fixture.send(104000, "A", 1000);
    fixture.check(106000);
    require(fixture.notices().size() == 1 && fixture.store.gcs_targets().empty(), "停止后不得接收数据或继续提示");
    fixture.store.stop();
    require(fixture.store.start(), "目标管理重启失败");
    fixture.send(106000, "A", 1000);
    require(fixture.store.gcs_target_history("A").size() == 1 &&
                fixture.sink->matching("GCS 目标更新:").size() == 1,
            "重启应清理统计且不得重复订阅");
}

void test_prepare_task_targets() {
    {
        Fixture fixture;
        // 模拟任务启动前已收到该航迹较新的广播帧，验证预置历史可重置旧窗口并正常衔接后续实时帧。
        fixture.send(99000, "T1", 10500);
        test_now_ms = 100000;
        std::vector<plane::common::GcsTarget> batch;
        for (int i = 0; i < 20; ++i) {
            batch.push_back(plane::common::GcsTarget{"T1", {30.0 + i * 0.0001, 120.0, 20.0F, 80.0F}, 1000 + i * 500});
        }
        batch.push_back(plane::common::GcsTarget{"T1", {30.0, 120.0, 20.0F, 80.0F}, 10500});  // 批次内重复时间戳
        batch.push_back(plane::common::GcsTarget{"OTHER", {30.0, 120.0, 20.0F, 80.0F}, 11000});  // 不匹配航迹

        const std::uint64_t start_rev = fixture.store.prepare_task_targets("T1", batch);
        const auto updates = fixture.store.gcs_target_updates_after("T1", start_rev);
        require(updates.history.size() == 20 && updates.history.front().timestamp_ms == 1000 &&
                    updates.history.back().timestamp_ms == 10500 && updates.last_received_ms == 100000,
                "prepare_task_targets 未按预期导入 20 帧有效历史");
        require(fixture.store.gcs_target_updates_after("OTHER", start_rev).history.empty(),
                "指定航迹时不得导入不匹配的预置航迹");
        require(fixture.sink->matching("忽略航迹不匹配的任务预置 GCS 目标:").size() == 1 &&
                    fixture.sink->matching("忽略乱序或重复 GCS 目标:").size() == 1,
                "预置历史中的不匹配航迹或重复时间戳未记录告警");

        // 第 21 帧实时数据应无缝递增衔接。
        fixture.send(100500, "T1", 11000);
        const auto after_live = fixture.store.gcs_target_updates_after("T1", start_rev);
        require(after_live.history.size() == 20 && after_live.history.front().timestamp_ms == 1500 &&
                    after_live.history.back().timestamp_ms == 11000 && after_live.last_received_ms == 100500,
                "预置历史后的实时目标更新未按滑动窗口衔接");
    }

    {
        Fixture fixture(10);
        test_now_ms = 200000;
        std::vector<plane::common::GcsTarget> batch;
        for (int i = 0; i < 20; ++i) {
            batch.push_back(plane::common::GcsTarget{"T2", {31.0, 121.0, 20.0F, 90.0F}, 1000 + i * 500});
        }
        const std::uint64_t start_rev = fixture.store.prepare_task_targets("T2", batch);
        const auto updates = fixture.store.gcs_target_updates_after("T2", start_rev);
        require(updates.history.size() == 10 && updates.history.front().timestamp_ms == 6000 &&
                    updates.history.back().timestamp_ms == 10500,
                "target_history_size 小于预置帧数时应保留最新 N 帧");
    }

    // T1: 无 targetHistory 改目标时，使用入队快照 queued_start_revision 保留排队清理期间到达的全部实时帧。
    {
        Fixture fixture;
        fixture.send(300000, "T3", 500);  // 任务前旧缓存
        const std::uint64_t queued_rev = fixture.store.gcs_target_revision();
        fixture.send(301000, "T3", 1000);
        fixture.send(301500, "T3", 1500);
        fixture.send(302000, "T3", 2000);
        const std::uint64_t start_rev = fixture.store.prepare_task_targets("T3", {}, queued_rev);
        require(start_rev == queued_rev, "空 targetHistory 使用 queued_start_revision 时应返回入队快照版本");
        const auto updates = fixture.store.gcs_target_updates_after("T3", start_rev);
        require(updates.history.size() == 3 && updates.history.front().timestamp_ms == 1000 &&
                    updates.history.back().timestamp_ms == 2000 && updates.last_received_ms == 302000,
                "排队清理期间到达的 3 帧实时目标未完整保留");
    }

    // T2: 带 targetHistory 改目标时，按时间戳严格升序合并排队期更新实时帧，绝不清空新帧或使 gcs_latest_ 倒流。
    {
        Fixture fixture;
        fixture.send(400000, "T4", 50);  // 任务前旧缓存，应被预置历史清除
        const std::uint64_t queued_rev = fixture.store.gcs_target_revision();
        fixture.send(401000, "T4", 300);  // 排队期实时帧 1
        fixture.send(401500, "T4", 400);  // 排队期实时帧 2
        test_now_ms = 402000;
        const std::vector<plane::common::GcsTarget> batch = {
            plane::common::GcsTarget{"T4", {31.1, 121.1, 20.0F, 90.0F}, 100},
            plane::common::GcsTarget{"T4", {31.2, 121.2, 20.0F, 90.0F}, 200},
        };
        const std::uint64_t start_rev = fixture.store.prepare_task_targets("T4", batch, queued_rev);
        const auto updates = fixture.store.gcs_target_updates_after("T4", start_rev);
        require(updates.history.size() == 4 && updates.history[0].timestamp_ms == 100 &&
                    updates.history[1].timestamp_ms == 200 && updates.history[2].timestamp_ms == 300 &&
                    updates.history[3].timestamp_ms == 400,
                "预置历史与排队期实时帧未按时间戳升序合并");
        plane::common::GcsTarget latest;
        require(fixture.store.gcs_target("T4", latest) && latest.timestamp_ms == 400,
                "合并后 gcs_latest_ 不得时间倒流");
        require(fixture.store.gcs_target_last_received_ms("T4") == 401500 && updates.last_received_ms == 401500,
                "合并后接收时间应保留最新实时帧真实接收时刻");
    }
}

}  // namespace

int main() {
    try {
        test_frame_logging_and_history();
        test_revision_updates();
        test_configured_history_depth();
        test_never_received_and_cancel();
        test_invalid_frames_and_recovery();
        test_old_cache_and_readable_time();
        test_automatic_and_locked_target();
        test_worker_wakeup_and_restart();
        test_prepare_task_targets();
    } catch (const std::exception& error) {
        spdlog::stderr_color_mt("目标日志测试失败")->error("{}", error.what());
        return 1;
    }
    return 0;
}
