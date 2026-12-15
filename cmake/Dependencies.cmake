include_guard(GLOBAL)

set(PLANE_3RDPARTY_DIR "${CMAKE_SOURCE_DIR}/../../../3rdparty/common"
    CACHE PATH "本地三方库根目录（相对 plane 工程根）")
set(PLANE_COMMON_INCLUDE_DIR "${CMAKE_SOURCE_DIR}/../common/common_include"
    CACHE PATH "与外部交互的公共头文件目录（相对 plane 工程根）")
set(PLANE_COMMON_SEEKERS_DIR "${CMAKE_SOURCE_DIR}/../common/config/seekers"
    CACHE PATH "公共导引头硬件参数目录（相对 plane 工程根）")
set(PLANE_MIDCOURSE_ALG_LIBRARY
    "${CMAKE_SOURCE_DIR}/../algorithm/midcourse_alg/build/libmidcourse_alg.so"
    CACHE FILEPATH "中制导算法 aarch64 动态库")
set(PLANE_MIDCOURSE_ALG_CONFIG
    "${CMAKE_SOURCE_DIR}/../algorithm/midcourse_alg/config/midcourse_algorithm.ini"
    CACHE FILEPATH "中制导算法共享 INI 配置文件")
set(PLANE_E2E_ALG_LIBRARY
    "${CMAKE_SOURCE_DIR}/../algorithm/e2e_alg/build/libe2e_alg.so"
    CACHE FILEPATH "端到端反无算法 aarch64 动态库")
set(PLANE_E2E_ALG_CONFIG_DIR
    "${CMAKE_SOURCE_DIR}/../algorithm/e2e_alg/config"
    CACHE PATH "端到端反无算法 JSON 配置目录")
set(PLANE_E2E_ALG_MODELS_DIR
    "${CMAKE_SOURCE_DIR}/../algorithm/e2e_alg/models"
    CACHE PATH "端到端反无算法权重模型目录")
set(PLANE_TERMINAL_ALG_LIBRARY
    "${CMAKE_SOURCE_DIR}/../algorithm/terminal_alg/build/libterminal_alg.so"
    CACHE FILEPATH "机载末制导算法 aarch64 动态库")
set(PLANE_TERMINAL_ALG_CONFIG_DIR
    "${CMAKE_SOURCE_DIR}/../algorithm/terminal_alg/config"
    CACHE PATH "机载末制导算法分档 INI 配置目录（含 terminal_strapdown.ini 与 terminal_two_axis_gimbal.ini）")
set(_plane_target_arch "${CMAKE_SYSTEM_PROCESSOR}")
if(NOT _plane_target_arch MATCHES "^(aarch64|arm64|ARM64)$")
  if(CMAKE_CXX_COMPILER_TARGET MATCHES "^(aarch64|arm64|ARM64)")
    set(_plane_target_arch "aarch64")
  else()
    foreach(_plane_compiler IN ITEMS "${CMAKE_CXX_COMPILER}" "${CMAKE_C_COMPILER}")
      if(_plane_compiler)
        get_filename_component(_plane_compiler_name "${_plane_compiler}" NAME)
        if(_plane_compiler_name MATCHES "(aarch64|arm64|ARM64)")
          set(_plane_target_arch "aarch64")
          break()
        endif()
      endif()
    endforeach()
  endif()
endif()
if(NOT _plane_target_arch MATCHES "^(aarch64|arm64|ARM64)$" AND CMAKE_CXX_COMPILER)
  execute_process(
    COMMAND "${CMAKE_CXX_COMPILER}" -dumpmachine
    OUTPUT_VARIABLE _plane_cxx_machine
    OUTPUT_STRIP_TRAILING_WHITESPACE
    ERROR_QUIET
  )
  if(_plane_cxx_machine MATCHES "^(aarch64|arm64|ARM64)")
    set(_plane_target_arch "aarch64")
  endif()
endif()

if(_plane_target_arch MATCHES "^(aarch64|arm64|ARM64)$")
  set(PLANE_PLATFORM_ARCH "arm64")
else()
  set(PLANE_PLATFORM_ARCH "x64")
endif()
set(PLANE_PLATFORM_DIR "${PLANE_PLATFORM_ARCH}/ubuntu22.04"
    CACHE STRING "三方库平台子目录（按 CPU 架构自动选择，可覆盖）")

foreach(_dir "${PLANE_3RDPARTY_DIR}" "${PLANE_COMMON_INCLUDE_DIR}" "${PLANE_COMMON_SEEKERS_DIR}")
  if(NOT EXISTS "${_dir}")
    message(FATAL_ERROR "依赖目录不存在: ${_dir}；请按 README.md 的依赖说明补充后重试")
  endif()
endforeach()

list(PREPEND CMAKE_PREFIX_PATH
  "${PLANE_3RDPARTY_DIR}/fmt/12.2.0/${PLANE_PLATFORM_DIR}"
  "${PLANE_3RDPARTY_DIR}/spdlog/v1.17.0/${PLANE_PLATFORM_DIR}"
  "${PLANE_3RDPARTY_DIR}/geographiclib/v2.7/${PLANE_PLATFORM_DIR}"
  "${PLANE_3RDPARTY_DIR}/mavsdk/v3.17.4/${PLANE_PLATFORM_DIR}"
  "${PLANE_3RDPARTY_DIR}/zenohc/1.10.0/${PLANE_PLATFORM_DIR}"
  "${PLANE_3RDPARTY_DIR}/zenohcpp/1.10.0/${PLANE_PLATFORM_DIR}"
)

find_package(Threads REQUIRED)
find_package(fmt REQUIRED CONFIG)
find_package(spdlog REQUIRED CONFIG)
find_package(GeographicLib REQUIRED CONFIG)
find_package(MAVSDK REQUIRED CONFIG)
find_package(zenohc REQUIRED CONFIG)
find_package(zenohcxx REQUIRED CONFIG)

# 无 CMake config 的库统一封装为 interface target，业务模块只依赖 plane::*。
add_library(plane_behaviortree INTERFACE)
target_include_directories(plane_behaviortree INTERFACE
  "${PLANE_3RDPARTY_DIR}/behaviortree/4.10.0/${PLANE_PLATFORM_DIR}/include")
target_link_libraries(plane_behaviortree INTERFACE
  "${PLANE_3RDPARTY_DIR}/behaviortree/4.10.0/${PLANE_PLATFORM_DIR}/lib/libbehaviortree_cpp.so")

set(PLANE_ASIO_INCLUDE_DIR "${PLANE_3RDPARTY_DIR}/asio/1.32.0/include")
if(NOT EXISTS "${PLANE_ASIO_INCLUDE_DIR}/asio.hpp")
  message(FATAL_ERROR "缺少 Standalone Asio 头文件: ${PLANE_ASIO_INCLUDE_DIR}/asio.hpp")
endif()

add_library(plane_asio INTERFACE)
target_include_directories(plane_asio SYSTEM INTERFACE "${PLANE_ASIO_INCLUDE_DIR}")
target_compile_definitions(plane_asio INTERFACE
  ASIO_STANDALONE
  ASIO_NO_DEPRECATED
)
target_link_libraries(plane_asio INTERFACE Threads::Threads)

add_library(plane_eventpp INTERFACE)
target_include_directories(plane_eventpp INTERFACE
  "${PLANE_3RDPARTY_DIR}/eventcpp/v0.1.3/include")

add_library(plane_magic_enum INTERFACE)
target_include_directories(plane_magic_enum INTERFACE
  "${PLANE_3RDPARTY_DIR}/magic_enum/v0.9.8/include")

add_library(plane_nlohmann_json INTERFACE)
target_include_directories(plane_nlohmann_json INTERFACE
  "${PLANE_3RDPARTY_DIR}/nlohmann_json/v3.12.0/include")

add_library(plane_common_include INTERFACE)
target_include_directories(plane_common_include INTERFACE "${PLANE_COMMON_INCLUDE_DIR}")
target_compile_features(plane_common_include INTERFACE cxx_std_17)

if(NOT EXISTS "${PLANE_MIDCOURSE_ALG_LIBRARY}")
  message(FATAL_ERROR "缺少中制导算法库: ${PLANE_MIDCOURSE_ALG_LIBRARY}")
endif()
if(NOT EXISTS "${PLANE_MIDCOURSE_ALG_CONFIG}")
  message(FATAL_ERROR "缺少中制导算法配置文件: ${PLANE_MIDCOURSE_ALG_CONFIG}")
endif()
add_library(plane_midcourse_alg SHARED IMPORTED GLOBAL)
set_target_properties(plane_midcourse_alg PROPERTIES
  IMPORTED_LOCATION "${PLANE_MIDCOURSE_ALG_LIBRARY}")
# 算法库的公共接口由 common_include 提供。机载侧不引用算法源码目录中的头文件，
# 防止两套公共模型在后续升级时发生偏差。
target_link_libraries(plane_midcourse_alg INTERFACE plane_common_include)

if(NOT EXISTS "${PLANE_E2E_ALG_LIBRARY}")
  message(FATAL_ERROR "缺少端到端算法库: ${PLANE_E2E_ALG_LIBRARY}")
endif()
if(NOT EXISTS "${PLANE_E2E_ALG_CONFIG_DIR}/e2e.json")
  message(FATAL_ERROR "缺少端到端算法配置文件: ${PLANE_E2E_ALG_CONFIG_DIR}/e2e.json")
endif()
if(NOT EXISTS "${PLANE_E2E_ALG_MODELS_DIR}")
  message(FATAL_ERROR "缺少端到端算法模型目录: ${PLANE_E2E_ALG_MODELS_DIR}")
endif()
add_library(plane_e2e_alg SHARED IMPORTED GLOBAL)
set_target_properties(plane_e2e_alg PROPERTIES
  IMPORTED_LOCATION "${PLANE_E2E_ALG_LIBRARY}")
# 端到端算法公共接口同样仅由 common_include 提供，禁止引用算法源码私有头。
target_link_libraries(plane_e2e_alg INTERFACE plane_common_include)

if(NOT EXISTS "${PLANE_TERMINAL_ALG_LIBRARY}")
  message(FATAL_ERROR "缺少机载末制导算法库: ${PLANE_TERMINAL_ALG_LIBRARY}")
endif()
if(NOT EXISTS "${PLANE_TERMINAL_ALG_CONFIG_DIR}/terminal_strapdown.ini")
  message(FATAL_ERROR "缺少机载末制导捷联配置文件: ${PLANE_TERMINAL_ALG_CONFIG_DIR}/terminal_strapdown.ini")
endif()
if(NOT EXISTS "${PLANE_TERMINAL_ALG_CONFIG_DIR}/terminal_two_axis_gimbal.ini")
  message(FATAL_ERROR "缺少机载末制导两轴平台配置文件: ${PLANE_TERMINAL_ALG_CONFIG_DIR}/terminal_two_axis_gimbal.ini")
endif()
add_library(plane_terminal_alg SHARED IMPORTED GLOBAL)
set_target_properties(plane_terminal_alg PROPERTIES
  IMPORTED_LOCATION "${PLANE_TERMINAL_ALG_LIBRARY}")
# 机载末制导算法公共接口仅由 common_include 提供，禁止引用算法源码私有头。
target_link_libraries(plane_terminal_alg INTERFACE plane_common_include)

add_library(plane_deps INTERFACE)
target_link_libraries(plane_deps INTERFACE
  fmt::fmt
  spdlog::spdlog
  GeographicLib::GeographicLib
  MAVSDK::mavsdk
  zenohc::lib
  zenohcxx::zenohc
  plane_asio
  plane_behaviortree
  plane_eventpp
  plane_magic_enum
  plane_nlohmann_json
)

add_library(plane::deps ALIAS plane_deps)
add_library(plane::asio ALIAS plane_asio)
add_library(plane::common_include ALIAS plane_common_include)
add_library(plane::behaviortree ALIAS plane_behaviortree)
add_library(plane::eventpp ALIAS plane_eventpp)
add_library(plane::magic_enum ALIAS plane_magic_enum)
add_library(plane::nlohmann_json ALIAS plane_nlohmann_json)
add_library(plane::midcourse_alg ALIAS plane_midcourse_alg)
add_library(plane::e2e_alg ALIAS plane_e2e_alg)
add_library(plane::terminal_alg ALIAS plane_terminal_alg)

foreach(_target fmt::fmt spdlog::spdlog GeographicLib::GeographicLib MAVSDK::mavsdk
                zenohc::lib zenohcxx::zenohc)
  if(NOT TARGET ${_target})
    message(FATAL_ERROR "缺少 CMake target: ${_target}")
  endif()
endforeach()

set(_plane_is_arm64_target FALSE)
if(PLANE_PLATFORM_DIR MATCHES "^arm64/" OR _plane_target_arch MATCHES "^(aarch64|arm64|ARM64)$")
  set(_plane_is_arm64_target TRUE)
endif()

if(_plane_is_arm64_target AND
   NOT CMAKE_HOST_SYSTEM_PROCESSOR MATCHES "^(aarch64|arm64|ARM64)$" AND
   CMAKE_CXX_COMPILER)
  execute_process(
    COMMAND "${CMAKE_CXX_COMPILER}" -print-file-name=libzmq.so.5
    OUTPUT_VARIABLE _plane_zmq_lib
    OUTPUT_STRIP_TRAILING_WHITESPACE
    ERROR_QUIET
  )
  # 交叉编译环境未安装 arm64 系统库 libzmq5（运行期由目标板提供），
  # 允许共享库间接依赖在目标板解析，同时保持本工程目标文件严格检查未定义符号。
  if(_plane_zmq_lib STREQUAL "libzmq.so.5" OR NOT EXISTS "${_plane_zmq_lib}")
    target_link_options(plane_behaviortree INTERFACE -Wl,--allow-shlib-undefined)
  endif()
endif()

get_filename_component(_plane_midcourse_alg_dir "${PLANE_MIDCOURSE_ALG_LIBRARY}" DIRECTORY)
get_filename_component(_plane_e2e_alg_dir "${PLANE_E2E_ALG_LIBRARY}" DIRECTORY)
get_filename_component(_plane_terminal_alg_dir "${PLANE_TERMINAL_ALG_LIBRARY}" DIRECTORY)
set(_plane_bundle_lib_dir_list
  "${PLANE_3RDPARTY_DIR}/fmt/12.2.0/${PLANE_PLATFORM_DIR}/lib"
  "${PLANE_3RDPARTY_DIR}/spdlog/v1.17.0/${PLANE_PLATFORM_DIR}/lib"
  "${PLANE_3RDPARTY_DIR}/geographiclib/v2.7/${PLANE_PLATFORM_DIR}/lib"
  "${PLANE_3RDPARTY_DIR}/mavsdk/v3.17.4/${PLANE_PLATFORM_DIR}/lib"
  "${PLANE_3RDPARTY_DIR}/zenohc/1.10.0/${PLANE_PLATFORM_DIR}/lib"
  "${PLANE_3RDPARTY_DIR}/behaviortree/4.10.0/${PLANE_PLATFORM_DIR}/lib"
  "${_plane_midcourse_alg_dir}"
  "${_plane_e2e_alg_dir}"
  "${_plane_terminal_alg_dir}"
)
list(JOIN _plane_bundle_lib_dir_list ":" PLANE_BUNDLE_LIB_DIRS)
