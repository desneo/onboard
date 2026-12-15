#include "task/nodes/rtl_node.h"

namespace plane::task {

bool RtlNode::dispatch(std::string& error) { return flight_control_->return_to_launch(error); }

BT::NodeStatus RtlNode::checkFinish() {
    const auto status = flight_control_->flight_status();
    if (const auto link_status = check_same_link(status, "返航")) {
        return *link_status;
    }
    return status.in_air ? BT::NodeStatus::RUNNING : BT::NodeStatus::SUCCESS;
}

}  // namespace plane::task
