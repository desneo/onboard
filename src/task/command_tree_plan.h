#pragma once

#include <string>
#include <vector>

#include "core/config.h"
#include "flight_control/flight_control_api.h"
#include "model/message.h"

namespace plane::task {

/// 根据指令及接收指令时的飞行状态生成顺序节点列表。
std::vector<std::string> command_node_names(plane::common::CommandType type,
                                            const plane::flight_control::FlightStatus& flight_status);

/// AntiUav 任务按当前飞行状态与制导方案生成节点序列，首帧目标就绪后进入 Midcourse 或 E2e。
std::vector<std::string> anti_uav_node_names(
    const plane::flight_control::FlightStatus& flight_status,
    plane::core::AntiUavGuidanceMode guidance_mode = plane::core::AntiUavGuidanceMode::MidcoursePx4Terminal);

}  // namespace plane::task
