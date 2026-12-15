#include <atomic>
#include <chrono>
#include <memory>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

#include "core/event_bus.h"
#include "core/module.h"
#include "core/runtime.h"

namespace {

void require(bool condition, const std::string& message) {
    if (!condition) {
        throw std::runtime_error(message);
    }
}

class RecordingModule final : public plane::core::IModule {
   public:
    RecordingModule(std::string module_name, std::vector<std::string>& log, bool init_ok = true, bool start_ok = true,
                    std::shared_ptr<std::atomic<bool>> dependency_alive = nullptr,
                    std::shared_ptr<std::atomic<bool>> self_alive = nullptr)
        : name_(std::move(module_name)),
          log_(log),
          init_ok_(init_ok),
          start_ok_(start_ok),
          dependency_alive_(std::move(dependency_alive)),
          self_alive_(std::move(self_alive)) {}

    ~RecordingModule() override {
        if (dependency_alive_ && !dependency_alive_->load(std::memory_order_acquire)) {
            log_.push_back("violation:" + name_);
        }
        if (self_alive_) {
            self_alive_->store(false, std::memory_order_release);
        }
        log_.push_back("destroy:" + name_);
    }

    std::string name() const override { return name_; }
    bool init() override {
        log_.push_back("init:" + name_);
        return init_ok_;
    }
    bool start() override {
        log_.push_back("start:" + name_);
        return start_ok_;
    }
    void stop() override { log_.push_back("stop:" + name_); }
    void release() override { log_.push_back("release:" + name_); }

   private:
    std::string name_;
    std::vector<std::string>& log_;
    bool init_ok_;
    bool start_ok_;
    std::shared_ptr<std::atomic<bool>> dependency_alive_;
    std::shared_ptr<std::atomic<bool>> self_alive_;
};

void test_runtime_reverse_teardown_and_destructor() {
    std::vector<std::string> log;
    auto a_alive = std::make_shared<std::atomic<bool>>(true);
    auto b_alive = std::make_shared<std::atomic<bool>>(true);
    {
        plane::core::Runtime runtime;
        runtime.add_module(std::make_unique<RecordingModule>("A", log, true, true, nullptr, a_alive));
        runtime.add_module(std::make_unique<RecordingModule>("B", log, true, true, a_alive, b_alive));
        runtime.add_module(std::make_unique<RecordingModule>("C", log, true, true, b_alive, nullptr));
        require(runtime.run(), "run 应成功");
        // 不显式调用 shutdown()，验证析构函数自动按逆序 stop -> release -> destroy。
    }
    const std::vector<std::string> expected{
        "init:A",    "init:B",    "init:C",    "start:A",   "start:B",   "start:C",
        "stop:C",    "stop:B",    "stop:A",    "release:C", "release:B", "release:A",
        "destroy:C", "destroy:B", "destroy:A",
    };
    require(log == expected, "Runtime 逆序停机、释放与析构顺序不符合预期");
}

void test_runtime_partial_init_rollback() {
    std::vector<std::string> log;
    {
        plane::core::Runtime runtime;
        runtime.add_module(std::make_unique<RecordingModule>("A", log, true, true));
        runtime.add_module(std::make_unique<RecordingModule>("B", log, false, true));
        runtime.add_module(std::make_unique<RecordingModule>("C", log, true, true));
        require(!runtime.run(), "B 初始化失败时 run 应返回 false");
        runtime.shutdown();
        runtime.shutdown();  // 验证幂等
    }
    const std::vector<std::string> expected{
        "init:A", "init:B", "release:A", "destroy:C", "destroy:B", "destroy:A",
    };
    require(log == expected, "init_all 半失败回滚顺序或幂等性不符合预期");
}

void test_runtime_partial_start_rollback() {
    std::vector<std::string> log;
    {
        plane::core::Runtime runtime;
        runtime.add_module(std::make_unique<RecordingModule>("A", log, true, true));
        runtime.add_module(std::make_unique<RecordingModule>("B", log, true, false));
        runtime.add_module(std::make_unique<RecordingModule>("C", log, true, true));
        require(!runtime.run(), "B 启动失败时 run 应返回 false");
    }
    const std::vector<std::string> expected{
        "init:A",    "init:B",    "init:C",    "start:A",   "start:B",
        "stop:A",    "release:C", "release:B", "release:A",
        "destroy:C", "destroy:B", "destroy:A",
    };
    require(log == expected, "start_all 半失败回滚顺序不符合预期");
}

void test_event_bus_self_unsubscribe_no_deadlock() {
    plane::core::EventBus bus;
    plane::core::EventBus::ScopedSubscription sub;
    int calls = 0;
    sub = bus.subscribe_scoped<int>("self.unsub", [&](int) {
        ++calls;
        sub.reset();
    });
    bus.publish("self.unsub", 1);
    bus.publish("self.unsub", 2);
    require(calls == 1, "同线程回调内自退订应成功且不得死锁或再次触发");
}

void test_event_bus_multithread_self_unsubscribe_waits_peer() {
    plane::core::EventBus bus;
    plane::core::EventBus::ScopedSubscription sub;
    std::atomic<bool> peer_entered{false};
    std::atomic<bool> peer_release{false};
    std::atomic<bool> peer_finished{false};
    std::atomic<bool> self_reset_returned{false};

    sub = bus.subscribe_scoped<int>("mt.self.unsub", [&](int role) {
        if (role == 1) {
            peer_entered.store(true, std::memory_order_release);
            while (!peer_release.load(std::memory_order_acquire)) {
                std::this_thread::yield();
            }
            peer_finished.store(true, std::memory_order_release);
            return;
        }
        // role == 2: 另一线程仍在同一回调中时发起自退订，必须等待对端退出后才返回。
        sub.reset();
        require(peer_finished.load(std::memory_order_acquire), "多线程自退订不得跳过等待其他活跃回调线程");
        self_reset_returned.store(true, std::memory_order_release);
    });

    std::thread peer([&]() { bus.publish("mt.self.unsub", 1); });
    while (!peer_entered.load(std::memory_order_acquire)) {
        std::this_thread::yield();
    }
    std::thread self_unsub([&]() { bus.publish("mt.self.unsub", 2); });
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
    require(!self_reset_returned.load(std::memory_order_acquire), "对端回调尚未退出时自退订提前返回（存在 UAF）");
    peer_release.store(true, std::memory_order_release);
    peer.join();
    self_unsub.join();
    require(self_reset_returned.load(std::memory_order_acquire), "多线程自退订未正常完成");
}

void test_event_bus_cross_thread_unsubscribe_drains_inflight() {
    plane::core::EventBus bus;
    std::atomic<bool> stop{false};
    std::atomic<std::uint64_t> published{0};

    std::vector<std::thread> publishers;
    for (int i = 0; i < 4; ++i) {
        publishers.emplace_back([&]() {
            int value = 0;
            while (!stop.load(std::memory_order_relaxed)) {
                bus.publish("stress.topic", ++value);
                published.fetch_add(1, std::memory_order_relaxed);
            }
        });
    }

    std::atomic<std::uint64_t> handled{0};
    for (int round = 0; round < 40; ++round) {
        auto payload = std::make_unique<std::atomic<int>>(round + 1);
        auto* raw = payload.get();
        auto sub = bus.subscribe_scoped<int>("stress.topic", [raw, &handled](int value) {
            // 故意拉长回调执行窗口，放大并发退订竞态，检验 reset() 排空在途回调的能力。
            if ((value & 31) == 0) {
                std::this_thread::yield();
            }
            const int v = raw->load(std::memory_order_acquire);
            if (v <= 0) {
                throw std::runtime_error("读取到已销毁对象状态");
            }
            handled.fetch_add(1, std::memory_order_relaxed);
        });
        std::this_thread::sleep_for(std::chrono::milliseconds(2));
        sub.reset();
        // reset() 返回后必须保证没有任何在途回调再访问 raw。
        raw->store(-1, std::memory_order_release);
        payload.reset();
    }

    stop.store(true, std::memory_order_relaxed);
    for (auto& thread : publishers) {
        thread.join();
    }
    require(published.load() > 0 && handled.load() > 0, "并发压力测试未触发有效事件投递");
}

void test_scoped_subscription_outlives_bus() {
    plane::core::EventBus::ScopedSubscription sub;
    {
        plane::core::EventBus bus;
        sub = bus.subscribe_scoped<int>("ephemeral", [](int) {});
    }
    // EventBus 析构后再 reset() 不得解引用悬垂通道。
    sub.reset();
}

}  // namespace

int main() {
    test_runtime_reverse_teardown_and_destructor();
    test_runtime_partial_init_rollback();
    test_runtime_partial_start_rollback();
    test_event_bus_self_unsubscribe_no_deadlock();
    test_event_bus_multithread_self_unsubscribe_waits_peer();
    test_event_bus_cross_thread_unsubscribe_drains_inflight();
    test_scoped_subscription_outlives_bus();
    return 0;
}
