#pragma once

#include <eventpp/eventdispatcher.h>

#include <algorithm>
#include <condition_variable>
#include <cstddef>
#include <functional>
#include <memory>
#include <mutex>
#include <string>
#include <string_view>
#include <thread>
#include <typeindex>
#include <unordered_map>
#include <utility>
#include <vector>

namespace plane::core {

/// 进程内同步事件总线，publish 在发布线程执行订阅回调。
/// 事件标识为字符串常量；载荷类型由 subscribe<T>/subscribe_scoped<T>/publish<T> 决定。
class EventBus {
   public:
    class ScopedSubscription {
       public:
        ScopedSubscription() = default;
        ScopedSubscription(const ScopedSubscription&) = delete;
        ScopedSubscription& operator=(const ScopedSubscription&) = delete;

        ScopedSubscription(ScopedSubscription&& other) noexcept : unsubscribe_(std::move(other.unsubscribe_)) {
            other.unsubscribe_ = nullptr;
        }

        ScopedSubscription& operator=(ScopedSubscription&& other) noexcept {
            if (this != &other) {
                reset();
                unsubscribe_ = std::move(other.unsubscribe_);
                other.unsubscribe_ = nullptr;
            }
            return *this;
        }

        ~ScopedSubscription() { reset(); }

        explicit operator bool() const noexcept { return static_cast<bool>(unsubscribe_); }

        /// 退订并等待其他线程中已进入该回调的执行完成；禁止在持有模块业务互斥锁时调用。
        void reset() {
            if (auto fn = std::exchange(unsubscribe_, nullptr)) {
                fn();
            }
        }

       private:
        friend class EventBus;
        explicit ScopedSubscription(std::function<void()> unsubscribe) : unsubscribe_(std::move(unsubscribe)) {}

        std::function<void()> unsubscribe_;
    };

    template <typename T>
    void subscribe(std::string_view event_id, std::function<void(const T&)> handler) {
        channel<T>()->dispatcher.appendListener(std::string(event_id), std::move(handler));
    }

    template <typename T>
    [[nodiscard]] ScopedSubscription subscribe_scoped(std::string_view event_id,
                                                      std::function<void(const T&)> handler) {
        auto ch = channel<T>();
        auto gate = std::make_shared<SubscriptionGate>();
        const std::string key(event_id);
        auto wrapped = [gate, fn = std::move(handler)](const T& event) {
            const auto tid = std::this_thread::get_id();
            {
                std::lock_guard<std::mutex> lock(gate->mutex);
                if (!gate->active) {
                    return;
                }
                gate->active_threads.push_back(tid);
            }
            struct ExitGuard {
                std::shared_ptr<SubscriptionGate> gate;
                std::thread::id tid;
                ~ExitGuard() {
                    bool should_notify = false;
                    {
                        std::lock_guard<std::mutex> lock(gate->mutex);
                        const auto it = std::find(gate->active_threads.begin(), gate->active_threads.end(), tid);
                        if (it != gate->active_threads.end()) {
                            gate->active_threads.erase(it);
                        }
                        should_notify = !gate->active;
                    }
                    if (should_notify) {
                        gate->cv.notify_all();
                    }
                }
            } guard{gate, tid};
            if (fn) {
                fn(event);
            }
        };
        const auto handle = ch->dispatcher.appendListener(key, std::move(wrapped));
        std::weak_ptr<Channel<T>> weak_channel = ch;
        return ScopedSubscription([weak_channel, gate, key, handle]() {
            const auto tid = std::this_thread::get_id();
            {
                std::lock_guard<std::mutex> lock(gate->mutex);
                gate->active = false;
            }
            if (auto locked = weak_channel.lock()) {
                locked->dispatcher.removeListener(key, handle);
            }
            std::unique_lock<std::mutex> lock(gate->mutex);
            gate->cv.wait(lock, [&gate, tid]() {
                return std::all_of(gate->active_threads.begin(), gate->active_threads.end(),
                                   [tid](std::thread::id id) { return id == tid; });
            });
        });
    }

    template <typename T>
    void publish(std::string_view event_id, const T& event) {
        channel<T>()->dispatcher.dispatch(std::string(event_id), event);
    }

   private:
    struct SubscriptionGate {
        std::mutex mutex;
        std::condition_variable cv;
        bool active = true;
        std::vector<std::thread::id> active_threads;
    };

    struct ChannelBase {
        virtual ~ChannelBase() = default;
    };

    template <typename T>
    struct Channel final : ChannelBase {
        eventpp::EventDispatcher<std::string, void(const T&)> dispatcher;
    };

    template <typename T>
    std::shared_ptr<Channel<T>> channel() {
        std::lock_guard<std::mutex> lock(mutex_);
        const std::type_index key(typeid(T));
        auto it = channels_.find(key);
        if (it == channels_.end()) {
            auto created = std::make_shared<Channel<T>>();
            channels_.emplace(key, created);
            return created;
        }
        return std::static_pointer_cast<Channel<T>>(it->second);
    }

    std::mutex mutex_;
    std::unordered_map<std::type_index, std::shared_ptr<ChannelBase>> channels_;
};

}  // namespace plane::core
