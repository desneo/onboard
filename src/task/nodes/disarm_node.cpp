#include "task/nodes/disarm_node.h"

namespace plane::task {

bool DisarmNode::dispatch(std::string& error) { return flight_control_->disarm(error); }

BT::NodeStatus DisarmNode::checkFinish() {
    const auto status = flight_control_->flight_status();
    if (const auto link_status = check_same_link(status, "上锁")) {
        return *link_status;
    }
    return status.armed ? BT::NodeStatus::RUNNING : BT::NodeStatus::SUCCESS;
}

}  // namespace plane::task
