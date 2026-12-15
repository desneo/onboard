#include "core/deps_check.h"

#include <asio/io_context.hpp>
#include <asio/version.hpp>
#include <behaviortree_cpp/behavior_tree.h>
#include <behaviortree_cpp/bt_factory.h>
#include <eventpp/eventdispatcher.h>
#include <fmt/format.h>
#include <spdlog/spdlog.h>

#include <GeographicLib/Geodesic.hpp>
#include <magic_enum/magic_enum.hpp>
#include <nlohmann/json.hpp>
#include <string>
#include <zenoh/api.hxx>

#include "algorithm/e2e_alg.h"
#include "algorithm/terminal_alg.h"

namespace plane::core {
namespace {

enum class CheckState { Ok, Failed };

}  // namespace

int run_deps_check() {
    const std::string state = std::string(magic_enum::enum_name(CheckState::Ok));
    const std::string json = nlohmann::json::parse(R"({"deps":"ok"})").dump();

    eventpp::EventDispatcher<int, void()> dispatcher;
    dispatcher.appendListener(1, []() {});
    dispatcher.dispatch(1);

    BT::BehaviorTreeFactory factory;
    static_cast<void>(factory);

    const GeographicLib::Geodesic& geodesic = GeographicLib::Geodesic::WGS84();
    double distance_m = 0.0;
    geodesic.Inverse(0.0, 0.0, 0.0, 0.001, distance_m);

    asio::io_context io_context;
    io_context.poll();

    zenoh::Config zenoh_config = zenoh::Config::create_default();
    static_cast<void>(zenoh_config);

    const char* e2e_ok_name = plane::algorithm::e2e_error_name(plane::algorithm::E2eError::Ok);
    plane::algorithm::TerminalAlgorithm terminal_algorithm;
    static_cast<void>(terminal_algorithm);

    SPDLOG_INFO(
        "依赖检查通过: magic_enum_status={} nlohmann_version={} fmt_version={} spdlog_version={} "
        "BehaviorTree_version={} asio_version={} geographic_distance_test_m={:.1f} e2e_alg_status={} "
        "terminal_alg_status=Ok",
        state, NLOHMANN_JSON_VERSION_MAJOR, FMT_VERSION, SPDLOG_VERSION, BT::LibraryVersionString(), ASIO_VERSION,
        distance_m, e2e_ok_name ? e2e_ok_name : "Unknown");
    return 0;
}

}  // namespace plane::core
