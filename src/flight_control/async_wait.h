#pragma once

#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <memory>
#include <mutex>
#include <optional>
#include <utility>

namespace plane::flight_control {

/// 可中断、可防重复回调、可感知回调对象被丢弃的异步结果等待器。
/// 每次等待使用独立的堆上共享状态，避免栈对象裸引用悬垂或回调丢失导致永久挂起。
class AsyncWaitHub {
   public:
    AsyncWaitHub() : core_(std::make_shared<HubCore>()) {}

    std::uint64_t current_epoch() const {
        std::lock_guard<std::mutex> lock(core_->mutex);
        return core_->cancel_epoch;
    }

    void notify_all() {
        {
            std::lock_guard<std::mutex> lock(core_->mutex);
            ++core_->cancel_epoch;
        }
        core_->cv.notify_all();
    }

    template <typename Result, typename Register, typename CancelPred>
    Result await(Register&& register_callback, Result canceled_result, Result timeout_result,
                 std::chrono::milliseconds timeout, CancelPred&& is_canceled) const {
        std::uint64_t start_epoch = 0;
        {
            std::lock_guard<std::mutex> lock(core_->mutex);
            start_epoch = core_->cancel_epoch;
        }
        if (is_canceled()) {
            return canceled_result;
        }

        auto state = std::make_shared<WaitState<Result>>(core_);
        auto abandon_guard = std::make_shared<AbandonGuard<Result>>(state);

        register_callback([state, abandon_guard](Result result) mutable {
            state->complete(std::move(result));
            abandon_guard.reset();
        });
        // 释放本侧对 abandon_guard 的引用，使回调对象成为其唯一持有者：
        // 若底层在未触发回调的情况下销毁了回调对象，AbandonGuard 析构会立即唤醒等待方。
        abandon_guard.reset();

        const auto deadline = std::chrono::steady_clock::now() + timeout;
        std::unique_lock<std::mutex> lock(core_->mutex);
        while (!state->completed && !state->abandoned && core_->cancel_epoch == start_epoch && !is_canceled()) {
            if (core_->cv.wait_until(lock, deadline) == std::cv_status::timeout) {
                break;
            }
        }
        if (state->completed && state->value.has_value()) {
            return std::move(*state->value);
        }
        if (state->abandoned || core_->cancel_epoch != start_epoch || is_canceled()) {
            return canceled_result;
        }
        return timeout_result;
    }

   private:
    struct HubCore {
        std::mutex mutex;
        std::condition_variable cv;
        std::uint64_t cancel_epoch = 0;
    };

    template <typename Result>
    struct WaitState {
        explicit WaitState(std::shared_ptr<HubCore> hub_in) : hub(std::move(hub_in)) {}

        void complete(Result result) {
            bool notify = false;
            {
                std::lock_guard<std::mutex> lock(hub->mutex);
                if (!completed) {
                    value.emplace(std::move(result));
                    completed = true;
                    notify = true;
                }
            }
            if (notify) {
                hub->cv.notify_all();
            }
        }

        void abandon() {
            bool notify = false;
            {
                std::lock_guard<std::mutex> lock(hub->mutex);
                if (!completed && !abandoned) {
                    abandoned = true;
                    notify = true;
                }
            }
            if (notify) {
                hub->cv.notify_all();
            }
        }

        std::shared_ptr<HubCore> hub;
        std::optional<Result> value;
        bool completed = false;
        bool abandoned = false;
    };

    template <typename Result>
    struct AbandonGuard {
        explicit AbandonGuard(std::shared_ptr<WaitState<Result>> state_in) : state(std::move(state_in)) {}
        ~AbandonGuard() {
            if (state) {
                state->abandon();
            }
        }
        std::shared_ptr<WaitState<Result>> state;
    };

    std::shared_ptr<HubCore> core_;
};

}  // namespace plane::flight_control
