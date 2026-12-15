#include "task/nodes/land_node.h"

namespace plane::task {

bool LandNode::dispatch(std::string& error) { return flight_control_->land(error); }

BT::NodeStatus LandNode::checkFinish() {
    const auto status = flight_control_->flight_status();
    if (const auto link_status = check_same_link(status, "降落")) {
        return *link_status;
    }
    return status.in_air ? BT::NodeStatus::RUNNING : BT::NodeStatus::SUCCESS;
}

}  // namespace plane::task
