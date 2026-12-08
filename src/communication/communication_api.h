#pragma once

#include <string>
#include <variant>

#include "model/message.h"

namespace plane::communication {

/// 出站载荷（Ack 仅供 Communication 内部使用）。
using OutgoingMessage = std::variant<plane::common::VehicleState, plane::common::TaskState, plane::common::Alert,
                                     plane::common::Ack, plane::common::AgentInfo, plane::common::PodState,
                                     plane::common::SelfCheckResult, plane::common::MidcourseState>;

/// Communication 对业务模块暴露的稳定能力接口。
class CommunicationApi {
   public:
    virtual ~CommunicationApi() = default;

    /// Alert 异步排队发送，返回值仅表示是否成功入队；其他消息返回本次发送结果。
    virtual bool sendToStation(const OutgoingMessage& message) = 0;
    virtual bool sendToPlane(const std::string& plane_id, const OutgoingMessage& message) = 0;
    virtual bool sendToAll(const OutgoingMessage& message) = 0;

    /// 原生查询指定节点的 AgentInfo，失败通过 error 返回原因。
    virtual bool queryAgent(const std::string& agent_id, plane::common::Message& reply, std::string& error,
                            int timeout_ms = 2000) = 0;
};

}  // namespace plane::communication
