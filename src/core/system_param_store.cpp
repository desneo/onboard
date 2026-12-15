#include "core/system_param_store.h"

#include <spdlog/spdlog.h>

#include "communication/communication_events.h"
#include "core/system_param_events.h"

namespace plane::core {

SystemParamStore::SystemParamStore(EventBus& event_bus, const AppConfig& config)
    : event_bus_(event_bus), param_(config.system_param) {}

SystemParamStore::~SystemParamStore() { stop(); }

std::string SystemParamStore::name() const { return "系统参数"; }

bool SystemParamStore::init() {
    SPDLOG_INFO("模块初始化完成: {}", name());
    return true;
}

bool SystemParamStore::start() {
    if (!system_param_sub_) {
        system_param_sub_ = event_bus_.subscribe_scoped<plane::common::SystemParam>(
            plane::communication::events::kSystemParamReceived,
            [this](const plane::common::SystemParam& param) { on_system_param(param); });
    }
    SPDLOG_INFO("系统参数就绪: safeHeight_m={:.1f}", current().safeHeight_m);
    SPDLOG_INFO("模块启动完成: {}", name());
    return true;
}

void SystemParamStore::stop() { system_param_sub_.reset(); }

void SystemParamStore::release() {}

plane::common::SystemParam SystemParamStore::current() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return param_;
}

void SystemParamStore::on_system_param(const plane::common::SystemParam& param) {
    {
        std::lock_guard<std::mutex> lock(mutex_);
        param_ = param;
    }
    SPDLOG_INFO("系统参数更新: safeHeight_m={:.1f}", param.safeHeight_m);
    event_bus_.publish(events::kSystemParamChanged, param);
}

}  // namespace plane::core
