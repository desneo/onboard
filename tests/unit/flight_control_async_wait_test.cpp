#include <atomic>
#include <chrono>
#include <functional>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

#include "flight_control/async_wait.h"

namespace {

using namespace std::chrono_literals;

enum class FakeResult { Ok, Canceled, Timeout };

void require(bool condition, const std::string& message) {
    if (!condition) {
        throw std::runtime_error(message);
    }
}

void test_normal_and_duplicate_callback() {
    plane::flight_control::AsyncWaitHub hub;
    std::function<void(FakeResult)> stored;
    const auto result = hub.await<FakeResult>(
        [&](std::function<void(FakeResult)> cb) {
            stored = cb;
            cb(FakeResult::Ok);
            // 二次重复回调必须幂等，不得崩溃或覆盖结果。
            cb(FakeResult::Timeout);
        },
        FakeResult::Canceled, FakeResult::Timeout, 2000ms, []() { return false; });
    require(result == FakeResult::Ok, "正常完成应返回首个回调结果");
    // await 返回后再次触发保留的回调副本，也不得访问悬垂状态。
    stored(FakeResult::Canceled);
}

void test_precanceled_skips_register_callback() {
    plane::flight_control::AsyncWaitHub hub;
    bool registered = false;
    const auto result = hub.await<FakeResult>(
        [&](std::function<void(FakeResult)>) { registered = true; }, FakeResult::Canceled, FakeResult::Timeout, 2000ms,
        []() { return true; });
    require(result == FakeResult::Canceled, "预先取消时应立即返回 canceled_result");
    require(!registered, "预先取消时不得调用 register_callback 发送底层指令");
}

void test_abandoned_callback_wakes_immediately() {
    plane::flight_control::AsyncWaitHub hub;
    std::thread dropper;
    const auto start = std::chrono::steady_clock::now();
    const auto result = hub.await<FakeResult>(
        [&](std::function<void(FakeResult)> cb) {
            dropper = std::thread([callback = std::move(cb)]() mutable {
                std::this_thread::sleep_for(15ms);
                // 模拟底层释放回调对象而不调用。
                callback = nullptr;
            });
        },
        FakeResult::Canceled, FakeResult::Timeout, 10000ms, []() { return false; });
    if (dropper.joinable()) {
        dropper.join();
    }
    const auto elapsed = std::chrono::steady_clock::now() - start;
    require(result == FakeResult::Canceled, "回调被丢弃时应返回 canceled_result");
    require(elapsed < 1000ms, "回调被丢弃时应立即唤醒，不得阻塞到超时");
}

void test_notify_all_interrupts_waiter() {
    plane::flight_control::AsyncWaitHub hub;
    std::atomic<bool> stop_requested{false};
    std::function<void(FakeResult)> leaked;

    std::thread stopper([&]() {
        std::this_thread::sleep_for(25ms);
        stop_requested.store(true, std::memory_order_release);
        hub.notify_all();
    });

    const auto start = std::chrono::steady_clock::now();
    const auto result = hub.await<FakeResult>(
        [&](std::function<void(FakeResult)> cb) { leaked = std::move(cb); }, FakeResult::Canceled, FakeResult::Timeout,
        15000ms, [&]() { return stop_requested.load(std::memory_order_acquire); });
    stopper.join();
    const auto elapsed = std::chrono::steady_clock::now() - start;
    require(result == FakeResult::Canceled, "notify_all 中断时应返回 canceled_result");
    require(elapsed < 1000ms, "notify_all 应立即中断等待");
    // 迟到的回调在等待返回后触发应完全安全。
    if (leaked) {
        leaked(FakeResult::Ok);
    }
}

void test_timeout_returns_timeout_result() {
    plane::flight_control::AsyncWaitHub hub;
    std::function<void(FakeResult)> held;
    const auto start = std::chrono::steady_clock::now();
    const auto result = hub.await<FakeResult>(
        [&](std::function<void(FakeResult)> cb) { held = std::move(cb); }, FakeResult::Canceled, FakeResult::Timeout,
        40ms, []() { return false; });
    const auto elapsed = std::chrono::steady_clock::now() - start;
    require(result == FakeResult::Timeout, "未完成且未取消应返回 timeout_result");
    require(elapsed >= 35ms && elapsed < 1000ms, "超时时长异常");
}

void test_concurrent_waiters_and_cancellation() {
    plane::flight_control::AsyncWaitHub hub;
    std::atomic<bool> canceled{false};
    std::atomic<bool> release_slow{false};
    std::atomic<int> slow_registered{0};
    std::atomic<int> ok_count{0};
    std::atomic<int> cancel_count{0};
    std::vector<std::thread> workers(8);
    std::vector<std::thread> waiters;

    for (int i = 0; i < 8; ++i) {
        waiters.emplace_back([&, i]() {
            const auto res = hub.await<FakeResult>(
                [&, i](std::function<void(FakeResult)> cb) {
                    if (i % 2 == 0) {
                        workers[static_cast<std::size_t>(i)] =
                            std::thread([callback = std::move(cb)]() mutable { callback(FakeResult::Ok); });
                    } else {
                        slow_registered.fetch_add(1, std::memory_order_release);
                        workers[static_cast<std::size_t>(i)] = std::thread([&, callback = std::move(cb)]() mutable {
                            while (!release_slow.load(std::memory_order_acquire)) {
                                std::this_thread::yield();
                            }
                            callback(FakeResult::Ok);
                        });
                    }
                },
                FakeResult::Canceled, FakeResult::Timeout, 5000ms,
                [&]() { return canceled.load(std::memory_order_acquire); });
            if (res == FakeResult::Ok) {
                ok_count.fetch_add(1, std::memory_order_relaxed);
            } else if (res == FakeResult::Canceled) {
                cancel_count.fetch_add(1, std::memory_order_relaxed);
            }
        });
    }
    while (ok_count.load(std::memory_order_relaxed) < 4 || slow_registered.load(std::memory_order_acquire) < 4) {
        std::this_thread::yield();
    }
    canceled.store(true, std::memory_order_release);
    hub.notify_all();
    for (auto& t : waiters) {
        t.join();
    }
    release_slow.store(true, std::memory_order_release);
    for (auto& w : workers) {
        if (w.joinable()) {
            w.join();
        }
    }
    require(ok_count.load() == 4 && cancel_count.load() == 4, "并发完成与取消计数必须精确匹配");
}

void test_takeover_interrupts_long_rpc_wait_immediately() {
    plane::flight_control::AsyncWaitHub hub;
    std::atomic<bool> takeover{false};
    std::function<void(FakeResult)> pending_cb;

    std::thread notifier([&]() {
        std::this_thread::sleep_for(20ms);
        takeover.store(true, std::memory_order_release);
        hub.notify_all();
    });

    const auto start = std::chrono::steady_clock::now();
    const auto result = hub.await<FakeResult>(
        [&](std::function<void(FakeResult)> cb) { pending_cb = std::move(cb); }, FakeResult::Canceled,
        FakeResult::Timeout, 15000ms, [&]() { return takeover.load(std::memory_order_acquire); });
    notifier.join();
    const auto elapsed = std::chrono::steady_clock::now() - start;
    require(result == FakeResult::Canceled, "接管中断长时 RPC 等待应返回 canceled_result");
    require(elapsed < 200ms, "接管唤醒应立即中断 15 秒等待");
    if (pending_cb) {
        pending_cb(FakeResult::Ok);
    }
}

}  // namespace

int main() {
    test_normal_and_duplicate_callback();
    test_precanceled_skips_register_callback();
    test_abandoned_callback_wakes_immediately();
    test_notify_all_interrupts_waiter();
    test_timeout_returns_timeout_result();
    test_concurrent_waiters_and_cancellation();
    test_takeover_interrupts_long_rpc_wait_immediately();
    return 0;
}
