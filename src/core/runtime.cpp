#include "core/runtime.h"

#include <spdlog/spdlog.h>

#include <cstddef>
#include <mutex>
#include <utility>

namespace plane::core {
namespace {

std::mutex g_fatal_mutex;
bool g_fatal_requested = false;
std::string g_fatal_reason;

}  // namespace

void request_fatal(const std::string& plugin, const std::string& reason) {
    {
        std::lock_guard<std::mutex> lock(g_fatal_mutex);
        g_fatal_requested = true;
        if (g_fatal_reason.empty()) {
            g_fatal_reason = reason;
        }
    }
    SPDLOG_ERROR("致命错误: plugin={} reason={}", plugin, reason);
}

bool fatal_requested() {
    std::lock_guard<std::mutex> lock(g_fatal_mutex);
    return g_fatal_requested;
}

std::string fatal_reason() {
    std::lock_guard<std::mutex> lock(g_fatal_mutex);
    return g_fatal_reason;
}

Runtime::~Runtime() { shutdown(); }

void Runtime::add_module(std::unique_ptr<IModule> module) { modules_.push_back(std::move(module)); }

bool Runtime::run() {
    for (std::size_t i = 0; i < modules_.size(); ++i) {
        if (!modules_[i]->init()) {
            SPDLOG_ERROR("模块初始化失败: {}", modules_[i]->name());
            shutdown();
            return false;
        }
        initialized_count_ = i + 1;
    }
    for (std::size_t i = 0; i < modules_.size(); ++i) {
        if (!modules_[i]->start()) {
            SPDLOG_ERROR("模块启动失败: {}", modules_[i]->name());
            shutdown();
            return false;
        }
        started_count_ = i + 1;
    }
    SPDLOG_INFO("系统就绪");
    return true;
}

void Runtime::shutdown() {
    for (std::size_t i = started_count_; i > 0; --i) {
        auto& module = modules_[i - 1];
        module->stop();
        SPDLOG_INFO("模块停止: {}", module->name());
    }
    started_count_ = 0;

    for (std::size_t i = initialized_count_; i > 0; --i) {
        modules_[i - 1]->release();
    }
    initialized_count_ = 0;

    // 按注册逆序销毁模块，保证依赖方先于被依赖方析构。
    while (!modules_.empty()) {
        modules_.pop_back();
    }
}

}  // namespace plane::core
