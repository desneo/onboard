#pragma once

#include <string>
#include <vector>

#include "flight_control/flight_control_api.h"
#include "message.h"

namespace plane::task {

/// 根据指令及接收指令时的飞行状态生成顺序节点列表。
std::vector<std::string> command_node_names(plane::model::CommandType type,
                                            const plane::flight_control::FlightStatus& flight_status);

/// AntiUav 任务按当前飞行状态与制导模式生成前置节点；
/// midcourse 模式为 WaitTarget -> Midcourse -> TerminalGuidance，e2e 模式为 WaitTarget -> E2e，e2e_check 模式为 E2e。
std::vector<std::string> anti_uav_node_names(const plane::flight_control::FlightStatus& flight_status,
                                             const std::string& guidance_mode = "midcourse");

}  // namespace plane::task
