cmake_minimum_required(VERSION 3.16)
project(plane LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

set(PLANE_ENABLE_SANITIZER "OFF" CACHE STRING "可选 Sanitizer 开关: OFF|address|undefined|thread")
set_property(CACHE PLANE_ENABLE_SANITIZER PROPERTY STRINGS OFF address undefined thread)
if(NOT PLANE_ENABLE_SANITIZER STREQUAL "OFF")
  if(NOT PLANE_ENABLE_SANITIZER MATCHES "^(address|undefined|thread)$")
    message(FATAL_ERROR "不支持的 PLANE_ENABLE_SANITIZER=${PLANE_ENABLE_SANITIZER}，仅允许 OFF|address|undefined|thread")
  endif()
  add_compile_options(-fsanitize=${PLANE_ENABLE_SANITIZER} -fno-omit-frame-pointer)
  add_link_options(-fsanitize=${PLANE_ENABLE_SANITIZER})
endif()

set(PLANE_WARNING_FLAGS -Wall -Wextra -Wreorder)

add_compile_definitions(SPDLOG_ACTIVE_LEVEL=SPDLOG_LEVEL_TRACE)

execute_process(
  COMMAND git rev-parse --short HEAD
  WORKING_DIRECTORY "${CMAKE_SOURCE_DIR}"
  OUTPUT_VARIABLE PLANE_GIT_HASH
  OUTPUT_STRIP_TRAILING_WHITESPACE
  ERROR_QUIET
)

include(cmake/Dependencies.cmake)

add_library(plane_protocol STATIC
  src/communication/serialization.cpp
  src/communication/plane_query.cpp
  src/communication/zenoh_transport.cpp
)
target_include_directories(plane_protocol PUBLIC src)
target_compile_options(plane_protocol PRIVATE ${PLANE_WARNING_FLAGS})
target_link_libraries(plane_protocol
  PUBLIC plane::common_include
  PRIVATE plane::magic_enum plane::nlohmann_json spdlog::spdlog zenohc::lib zenohcxx::zenohc
)

add_library(plane_camera STATIC
  src/camera/camera_control_module.cpp
  src/camera/pod_driver.cpp
  src/camera/pod_frame_forwarder.cpp
  src/camera/pod_transport.cpp
)
target_include_directories(plane_camera PUBLIC src)
target_compile_options(plane_camera PRIVATE ${PLANE_WARNING_FLAGS})
target_link_libraries(plane_camera PUBLIC plane::common_include PRIVATE plane::asio spdlog::spdlog)

add_executable(plane
  src/main.cpp
  src/communication/communication_module.cpp
  src/core/build_info.cpp
  src/core/config.cpp
  src/core/deps_check.cpp
  src/core/log.cpp
  src/core/log_level_watcher.cpp
  src/core/runtime.cpp
  src/core/system_param_store.cpp
  src/core/time_utils.cpp
  src/plugin/plugin_management.cpp
  src/state/state_store.cpp
  src/state/state_monitor.cpp
  src/flight_control/attitude_conversion.cpp
  src/flight_control/flight_control_module.cpp
  src/geo/geo_tool.cpp
  src/task/task_scheduler.cpp
  src/task/command_tree_plan.cpp
  src/task/nodes/arm_node.cpp
  src/task/nodes/adjust_height_node.cpp
  src/task/nodes/disarm_node.cpp
  src/task/nodes/mission_node.cpp
  src/task/nodes/takeoff_node.cpp
  src/task/nodes/land_node.cpp
  src/task/nodes/rtl_node.cpp
  src/task/nodes/self_check_node.cpp
  src/task/nodes/hover_node.cpp
  src/task/nodes/stop_motor_node.cpp
  src/task/nodes/wait_target_node.cpp
  src/task/nodes/midcourse_controller.cpp
  src/task/nodes/midcourse_node.cpp
  src/task/nodes/terminal_guidance_node.cpp
  src/task/nodes/e2e_controller.cpp
  src/task/nodes/e2e_node.cpp
  src/task/task_execution_engine.cpp
  src/target/target_store.cpp
)
target_include_directories(plane PRIVATE src)
target_compile_options(plane PRIVATE ${PLANE_WARNING_FLAGS})
target_compile_definitions(plane PRIVATE
  PLANE_VERSION="0.1.0"
  PLANE_GIT_HASH="${PLANE_GIT_HASH}"
  PLANE_BUILD_TYPE="${CMAKE_BUILD_TYPE}"
)
target_link_libraries(plane PRIVATE
  plane_camera
  plane_protocol
  plane::midcourse_alg
  plane::e2e_alg
  plane::deps
)
# 可执行文件直接输出到独立运行目录。
set(PLANE_PACKAGE_DIR "${CMAKE_SOURCE_DIR}/output/plane")
set_target_properties(plane PROPERTIES
  RUNTIME_OUTPUT_DIRECTORY "${PLANE_PACKAGE_DIR}"
  BUILD_WITH_INSTALL_RPATH TRUE
  INSTALL_RPATH "\$ORIGIN/lib"
)

include(CTest)
add_subdirectory(tools/gcs_sim)

if(BUILD_TESTING)
  add_test(NAME start_scripts COMMAND bash "${CMAKE_SOURCE_DIR}/tests/unit/start_scripts_test.sh")

  add_executable(logging_flush_test tests/unit/logging_flush_test.cpp src/core/log.cpp)
  target_include_directories(logging_flush_test PRIVATE src)
  target_compile_options(logging_flush_test PRIVATE -Wall -Wextra)
  target_link_libraries(logging_flush_test PRIVATE plane::nlohmann_json spdlog::spdlog)
  add_test(NAME logging_flush COMMAND logging_flush_test)
  set_tests_properties(logging_flush PROPERTIES TIMEOUT 15)

  add_executable(logging_level_test
    tests/unit/logging_level_test.cpp
    src/core/config.cpp
    src/core/log.cpp
    src/core/log_level_watcher.cpp
  )
  target_include_directories(logging_level_test PRIVATE src)
  target_compile_options(logging_level_test PRIVATE -Wall -Wextra)
  target_link_libraries(logging_level_test PRIVATE plane::common_include spdlog::spdlog)
  add_test(NAME logging_level COMMAND logging_level_test)
  set_tests_properties(logging_level PROPERTIES TIMEOUT 20)

  add_executable(flight_control_diagnostics_test tests/unit/flight_control_diagnostics_test.cpp)
  target_include_directories(flight_control_diagnostics_test PRIVATE src)
  target_compile_options(flight_control_diagnostics_test PRIVATE -Wall -Wextra)
  target_link_libraries(flight_control_diagnostics_test PRIVATE plane::common_include)
  add_test(NAME flight_control_diagnostics COMMAND flight_control_diagnostics_test)

  add_executable(alert_queue_test tests/unit/alert_queue_test.cpp
    src/communication/communication_module.cpp src/core/time_utils.cpp src/state/state_store.cpp)
  target_include_directories(alert_queue_test PRIVATE src)
  target_compile_options(alert_queue_test PRIVATE -Wall -Wextra)
  target_link_libraries(alert_queue_test PRIVATE plane_protocol plane::deps)
  add_test(NAME alert_queue COMMAND alert_queue_test)
  set_tests_properties(alert_queue PROPERTIES TIMEOUT 20)

  add_executable(manual_takeover_test tests/unit/manual_takeover_test.cpp)
  target_include_directories(manual_takeover_test PRIVATE src)
  target_compile_options(manual_takeover_test PRIVATE -Wall -Wextra)
  target_link_libraries(manual_takeover_test PRIVATE MAVSDK::mavsdk)
  add_test(NAME manual_takeover COMMAND manual_takeover_test)

  add_executable(task_scheduler_takeover_test tests/unit/task_scheduler_takeover_test.cpp src/task/task_scheduler.cpp)
  target_include_directories(task_scheduler_takeover_test PRIVATE src)
  target_compile_options(task_scheduler_takeover_test PRIVATE -Wall -Wextra)
  target_link_libraries(task_scheduler_takeover_test PRIVATE
    plane::common_include plane::eventpp plane::magic_enum spdlog::spdlog)
  add_test(NAME task_scheduler_takeover COMMAND task_scheduler_takeover_test)

  add_executable(agent_info_test tests/unit/agent_info_test.cpp
    src/communication/communication_module.cpp
    src/core/config.cpp src/core/time_utils.cpp src/state/state_store.cpp)
  target_include_directories(agent_info_test PRIVATE src)
  target_compile_options(agent_info_test PRIVATE -Wall -Wextra)
  target_link_libraries(agent_info_test PRIVATE plane_protocol plane::deps)
  add_test(NAME agent_info COMMAND agent_info_test)
  set_tests_properties(agent_info PROPERTIES TIMEOUT 45)

  add_executable(zenoh_liveliness_test tests/unit/zenoh_liveliness_test.cpp)
  target_compile_options(zenoh_liveliness_test PRIVATE -Wall -Wextra)
  target_link_libraries(zenoh_liveliness_test PRIVATE plane_protocol)
  add_test(NAME zenoh_liveliness COMMAND zenoh_liveliness_test)
  set_tests_properties(zenoh_liveliness PROPERTIES TIMEOUT 45)

  add_executable(state_store_quiet_test
    tests/unit/state_store_quiet_test.cpp src/state/state_store.cpp src/core/time_utils.cpp)
  target_include_directories(state_store_quiet_test PRIVATE src)
  target_compile_options(state_store_quiet_test PRIVATE -Wall -Wextra)
  target_link_libraries(state_store_quiet_test PRIVATE plane::common_include plane::eventpp spdlog::spdlog)
  add_test(NAME state_store_quiet COMMAND state_store_quiet_test)

  add_executable(state_monitor_log_test tests/unit/state_monitor_log_test.cpp src/state/state_monitor.cpp)
  target_include_directories(state_monitor_log_test PRIVATE src)
  target_compile_options(state_monitor_log_test PRIVATE -Wall -Wextra)
  target_link_libraries(state_monitor_log_test PRIVATE plane::common_include plane::eventpp spdlog::spdlog)
  add_test(NAME state_monitor_log COMMAND state_monitor_log_test)

  add_executable(config_simulation_test tests/unit/config_simulation_test.cpp src/core/config.cpp)
  target_include_directories(config_simulation_test PRIVATE src)
  target_compile_options(config_simulation_test PRIVATE -Wall -Wextra)
  target_link_libraries(config_simulation_test PRIVATE plane::common_include spdlog::spdlog)
  add_test(NAME config_simulation COMMAND config_simulation_test)

  add_executable(camera_target_test
    tests/unit/camera_target_test.cpp
    src/core/time_utils.cpp
    src/target/target_store.cpp
  )
  target_include_directories(camera_target_test PRIVATE src)
  target_compile_options(camera_target_test PRIVATE -Wall -Wextra)
  target_link_libraries(camera_target_test PRIVATE plane_camera plane::eventpp spdlog::spdlog)
  add_test(NAME camera_target COMMAND camera_target_test)

  add_executable(target_store_log_test tests/unit/target_store_log_test.cpp src/target/target_store.cpp)
  target_include_directories(target_store_log_test PRIVATE src)
  target_compile_options(target_store_log_test PRIVATE -Wall -Wextra)
  target_link_libraries(target_store_log_test PRIVATE plane::common_include plane::eventpp spdlog::spdlog)
  add_test(NAME target_store_log COMMAND target_store_log_test)
  set_tests_properties(target_store_log PROPERTIES TIMEOUT 10)

  # 复用主程序登记的任务实现，确保测试覆盖实际的任务树和指令树接线。
  get_target_property(task_monitor_sources plane SOURCES)
  list(FILTER task_monitor_sources INCLUDE REGEX "^src/task/")
  add_executable(task_target_monitor_test tests/unit/task_target_monitor_test.cpp
    src/core/time_utils.cpp src/geo/geo_tool.cpp src/target/target_store.cpp ${task_monitor_sources})
  target_include_directories(task_target_monitor_test PRIVATE src)
  target_compile_options(task_target_monitor_test PRIVATE -Wall -Wextra)
  target_link_libraries(task_target_monitor_test PRIVATE
    plane::common_include plane::eventpp plane::magic_enum plane::behaviortree plane::midcourse_alg plane::e2e_alg
    GeographicLib::GeographicLib spdlog::spdlog)
  add_test(NAME task_target_monitor COMMAND task_target_monitor_test)
  set_tests_properties(task_target_monitor PROPERTIES TIMEOUT 45)

  add_executable(pod_driver_test tests/unit/pod_driver_test.cpp)
  target_compile_options(pod_driver_test PRIVATE -Wall -Wextra)
  target_link_libraries(pod_driver_test PRIVATE plane_camera)
  add_test(NAME pod_driver COMMAND pod_driver_test)

  add_executable(pod_frame_forwarder_test tests/unit/pod_frame_forwarder_test.cpp)
  target_compile_options(pod_frame_forwarder_test PRIVATE -Wall -Wextra)
  target_link_libraries(pod_frame_forwarder_test PRIVATE plane_camera)
  add_test(NAME pod_frame_forwarder COMMAND pod_frame_forwarder_test)

  add_executable(serialization_vehicle_state_test tests/unit/serialization_vehicle_state_test.cpp)
  target_compile_options(serialization_vehicle_state_test PRIVATE -Wall -Wextra)
  target_link_libraries(serialization_vehicle_state_test PRIVATE plane_protocol)
  add_test(NAME serialization_vehicle_state COMMAND serialization_vehicle_state_test)

  add_executable(attitude_conversion_test
    tests/unit/attitude_conversion_test.cpp
    src/flight_control/attitude_conversion.cpp
  )
  target_include_directories(attitude_conversion_test PRIVATE src)
  target_compile_options(attitude_conversion_test PRIVATE -Wall -Wextra)
  target_link_libraries(attitude_conversion_test PRIVATE plane::common_include)
  add_test(NAME attitude_conversion COMMAND attitude_conversion_test)

  add_executable(midcourse_controller_test
    tests/unit/midcourse_controller_test.cpp
    src/task/nodes/midcourse_controller.cpp
    src/target/target_store.cpp
  )
  target_include_directories(midcourse_controller_test PRIVATE src)
  target_compile_options(midcourse_controller_test PRIVATE -Wall -Wextra)
  target_link_libraries(midcourse_controller_test PRIVATE
    plane::common_include
    plane::eventpp
    plane::magic_enum
    plane::midcourse_alg
    spdlog::spdlog
  )
  add_test(NAME midcourse_controller COMMAND midcourse_controller_test)

  # 日志时序和失败路径由独立算法门面测试替身控制，真实算法集成由上面的目标验证。
  add_executable(midcourse_controller_log_test
    tests/unit/midcourse_controller_log_test.cpp
    src/task/nodes/midcourse_controller.cpp
    src/target/target_store.cpp
  )
  target_include_directories(midcourse_controller_log_test PRIVATE src)
  target_compile_options(midcourse_controller_log_test PRIVATE -Wall -Wextra)
  target_link_libraries(midcourse_controller_log_test PRIVATE
    plane::common_include plane::eventpp plane::magic_enum spdlog::spdlog
  )
  add_test(NAME midcourse_controller_log COMMAND midcourse_controller_log_test)

  add_executable(mission_node_timeout_test
    tests/unit/mission_node_timeout_test.cpp
    src/task/nodes/mission_node.cpp
  )
  target_include_directories(mission_node_timeout_test PRIVATE src)
  target_compile_options(mission_node_timeout_test PRIVATE -Wall -Wextra)
  target_link_libraries(mission_node_timeout_test PRIVATE
    plane::common_include
    plane::behaviortree
    spdlog::spdlog
  )
  add_test(NAME mission_node_timeout COMMAND mission_node_timeout_test)

  add_executable(self_check_node_test tests/unit/self_check_node_test.cpp src/task/nodes/self_check_node.cpp)
  target_include_directories(self_check_node_test PRIVATE src)
  target_compile_options(self_check_node_test PRIVATE -Wall -Wextra)
  target_link_libraries(self_check_node_test PRIVATE plane::common_include plane::behaviortree spdlog::spdlog)
  add_test(NAME self_check_node COMMAND self_check_node_test)

  add_executable(terminal_guidance_node_test
    tests/unit/terminal_guidance_node_test.cpp
    src/core/time_utils.cpp
    src/task/nodes/terminal_guidance_node.cpp
  )
  target_include_directories(terminal_guidance_node_test PRIVATE src)
  target_compile_options(terminal_guidance_node_test PRIVATE -Wall -Wextra)
  target_link_libraries(terminal_guidance_node_test PRIVATE
    plane::common_include plane::behaviortree plane::magic_enum spdlog::spdlog)
  add_test(NAME terminal_guidance_node COMMAND terminal_guidance_node_test)

  add_executable(terminal_guidance_protocol_test tests/unit/terminal_guidance_protocol_test.cpp)
  target_include_directories(terminal_guidance_protocol_test PRIVATE src)
  target_compile_options(terminal_guidance_protocol_test PRIVATE -Wall -Wextra)
  target_link_libraries(terminal_guidance_protocol_test PRIVATE plane::common_include MAVSDK::mavsdk fmt::fmt)
  add_test(NAME terminal_guidance_protocol COMMAND terminal_guidance_protocol_test)

  add_executable(route_preflight_test
    tests/unit/route_preflight_test.cpp
    src/task/command_tree_plan.cpp
    src/task/nodes/adjust_height_node.cpp
    src/task/nodes/takeoff_node.cpp
  )
  target_include_directories(route_preflight_test PRIVATE src)
  target_compile_options(route_preflight_test PRIVATE -Wall -Wextra)
  target_link_libraries(route_preflight_test PRIVATE
    plane::common_include
    plane::behaviortree
    spdlog::spdlog
  )
  add_test(NAME route_preflight COMMAND route_preflight_test)

  add_executable(runtime_event_bus_lifecycle_test
    tests/unit/runtime_event_bus_lifecycle_test.cpp
    src/core/runtime.cpp
  )
  target_include_directories(runtime_event_bus_lifecycle_test PRIVATE src)
  target_compile_options(runtime_event_bus_lifecycle_test PRIVATE ${PLANE_WARNING_FLAGS})
  target_link_libraries(runtime_event_bus_lifecycle_test PRIVATE plane::eventpp spdlog::spdlog)
  add_test(NAME runtime_event_bus_lifecycle COMMAND runtime_event_bus_lifecycle_test)
  set_tests_properties(runtime_event_bus_lifecycle PROPERTIES TIMEOUT 20)

  add_executable(flight_control_async_wait_test
    tests/unit/flight_control_async_wait_test.cpp
  )
  target_include_directories(flight_control_async_wait_test PRIVATE src)
  target_compile_options(flight_control_async_wait_test PRIVATE ${PLANE_WARNING_FLAGS})
  add_test(NAME flight_control_async_wait COMMAND flight_control_async_wait_test)
  set_tests_properties(flight_control_async_wait PROPERTIES TIMEOUT 15)

  add_executable(flight_action_nodes_test
    tests/unit/flight_action_nodes_test.cpp
    src/task/nodes/arm_node.cpp
    src/task/nodes/disarm_node.cpp
    src/task/nodes/land_node.cpp
    src/task/nodes/rtl_node.cpp
    src/task/nodes/takeoff_node.cpp
    src/task/nodes/mission_node.cpp
  )
  target_include_directories(flight_action_nodes_test PRIVATE src)
  target_compile_options(flight_action_nodes_test PRIVATE ${PLANE_WARNING_FLAGS})
  target_link_libraries(flight_action_nodes_test PRIVATE plane::common_include plane::behaviortree spdlog::spdlog)
  add_test(NAME flight_action_nodes COMMAND flight_action_nodes_test)
  set_tests_properties(flight_action_nodes PROPERTIES TIMEOUT 15)

  add_executable(e2e_controller_test
    tests/unit/e2e_controller_test.cpp
    src/core/time_utils.cpp
    src/geo/geo_tool.cpp
    src/target/target_store.cpp
    ${task_monitor_sources}
  )
  target_include_directories(e2e_controller_test PRIVATE src)
  target_compile_options(e2e_controller_test PRIVATE -Wall -Wextra)
  target_link_libraries(e2e_controller_test PRIVATE
    plane::common_include
    plane::eventpp
    plane::magic_enum
    plane::behaviortree
    plane::midcourse_alg
    plane::e2e_alg
    GeographicLib::GeographicLib
    spdlog::spdlog
  )
  add_test(NAME e2e_controller COMMAND e2e_controller_test "${PLANE_E2E_ALG_CONFIG_DIR}/e2e.json")
  set_tests_properties(e2e_controller PROPERTIES TIMEOUT 30 WORKING_DIRECTORY "${PLANE_PACKAGE_DIR}")
endif()

# 默认构建即组装 output/plane 独立运行目录：复制三方库、改写 rpath；不分发图像插件。
add_custom_target(package_plane ALL
  COMMAND bash "${CMAKE_SOURCE_DIR}/tools/bundle_plane.sh" "${CMAKE_BINARY_DIR}" "${CMAKE_SOURCE_DIR}"
    "${PLANE_MIDCOURSE_ALG_LIBRARY}" "${PLANE_BUNDLE_LIB_DIRS}" "${PLANE_MIDCOURSE_ALG_CONFIG}"
    "${PLANE_COMMON_SEEKERS_DIR}" "${PLANE_E2E_ALG_LIBRARY}" "${PLANE_E2E_ALG_CONFIG_DIR}"
    "${PLANE_E2E_ALG_MODELS_DIR}" "${PLANE_PACKAGE_DIR}"
  DEPENDS plane
  COMMENT "组装 output/plane 独立运行目录（三方库 + rpath）"
  VERBATIM
)
