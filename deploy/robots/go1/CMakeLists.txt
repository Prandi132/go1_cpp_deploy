cmake_minimum_required(VERSION 3.18)
project(go1_controller LANGUAGES CXX)

if(NOT CMAKE_SYSTEM_NAME STREQUAL "Linux" OR NOT CMAKE_SYSTEM_PROCESSOR MATCHES "^(aarch64|arm64)$")
    message(FATAL_ERROR "The Go1 package targets Linux ARM64. Run ./build.sh from the workspace root.")
endif()

find_package(Threads REQUIRED)
get_filename_component(vendor "${CMAKE_CURRENT_SOURCE_DIR}/../../thirdparty" ABSOLUTE)
set(sdk "${vendor}/unitree_legged_sdk")
set(ort "${vendor}/onnxruntime-linux-aarch64-1.24.2")
set(deps "${vendor}/arm64/usr")
set(dep_lib "${deps}/lib/aarch64-linux-gnu")

add_executable(go1_ctrl
    main.cpp
    src/Go1Transport.cpp
    src/InferenceLog.cpp
    src/PolicyExport.cpp
    src/State_Fix.cpp
    src/State_RLBase.cpp)
target_include_directories(go1_ctrl PRIVATE include ../../include)
target_compile_features(go1_ctrl PRIVATE cxx_std_17)
target_compile_options(go1_ctrl PRIVATE -Wall -Wextra -Wpedantic)
target_compile_definitions(go1_ctrl PRIVATE GO1_DEFAULT_CONFIG="config/config.yaml")
target_include_directories(go1_ctrl SYSTEM PRIVATE
    "${sdk}/include" "${ort}/include" "${deps}/include" "${vendor}/eigen3")
target_link_libraries(go1_ctrl PRIVATE
    "${sdk}/lib/cpp/arm64/libunitree_legged_sdk.a"
    "${dep_lib}/libboost_program_options.a"
    "${dep_lib}/libyaml-cpp.a"
    "${ort}/lib/libonnxruntime.so"
    Threads::Threads)
set_target_properties(go1_ctrl PROPERTIES
    BUILD_WITH_INSTALL_RPATH ON
    INSTALL_RPATH "$ORIGIN/../lib")
