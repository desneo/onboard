#include "task/command_tree_plan.h"

namespace plane::task {

std::vector<std::string> command_node_names(plane::common::CommandType type,
                                            const plane::flight_control::FlightStatus& flight_status) {
    switch (type) {
        case plane::common::CommandType::Takeoff:
            return {"Arm", "Takeoff"};
        case plane::common::CommandType::Arm:
            return {"Arm"};
        case plane::common::CommandType::Disarm:
            return {"Disarm"};
        case plane::common::CommandType::SelfCheck:
            return {"SelfCheck"};
        case plane::common::CommandType::Land:
            return {"Land"};
        case plane::common::CommandType::RTL:
            return {"RTL"};
        case plane::common::CommandType::Hover:
            return {"Hover"};
        case plane::common::CommandType::StopMotor:
            return {"StopMotor"};
        case plane::common::CommandType::Waypoint:
            return {"Mission"};
        case plane::common::CommandType::Route: {
            std::vector<std::string> nodes;
            if (!flight_status.in_air) {
                if (!flight_status.armed) {
                    nodes.emplace_back("Arm");
                }
                nodes.emplace_back("Takeoff");
            }
            nodes.emplace_back("AdjustHeight");
            nodes.emplace_back("Mission");
            return nodes;
        }
    }
    return {};
}

std::vector<std::string> anti_uav_node_names(const plane::flight_control::FlightStatus& flight_status,
                                             plane::core::AntiUavGuidanceMode guidance_mode) {
    std::vector<std::string> nodes;
    if (!flight_status.in_air) {
        if (!flight_status.armed) nodes.emplace_back("Arm");
        nodes.emplace_back("Takeoff");
    }
    nodes.emplace_back("WaitTarget");
    if (guidance_mode == plane::core::AntiUavGuidanceMode::E2e) {
        nodes.emplace_back("E2e");
    } else if (guidance_mode == plane::core::AntiUavGuidanceMode::MidcourseE2e) {
        nodes.emplace_back("Midcourse");
        nodes.emplace_back("E2e");
    } else if (guidance_mode == plane::core::AntiUavGuidanceMode::MidcourseOnboardTerminal) {
        nodes.emplace_back("Midcourse");
        nodes.emplace_back("OnboardTerminal");
    } else {
        nodes.emplace_back("Midcourse");
        nodes.emplace_back("TerminalGuidance");
    }
    return nodes;
}

}  // namespace plane::task
