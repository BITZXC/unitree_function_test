cmake_minimum_required(VERSION 3.16)
project(unitree_function_test LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

set(UNITREE_SDK_ROOT "" CACHE PATH "Path to the Unitree SDK2 tree")
if(EXISTS "${UNITREE_SDK_ROOT}/include/unitree/idl/hg/LowState_.hpp")
    set(UNITREE_SDK_DIR "${UNITREE_SDK_ROOT}")
elseif(EXISTS "${UNITREE_SDK_ROOT}/source/include/unitree/idl/hg/LowState_.hpp")
    set(UNITREE_SDK_DIR "${UNITREE_SDK_ROOT}/source")
else()
    message(FATAL_ERROR "G1 SDK2 header not found under UNITREE_SDK_ROOT=${UNITREE_SDK_ROOT}. Use -C config/laptop.cmake or -C config/pc2.cmake.")
endif()

if(CMAKE_SYSTEM_PROCESSOR MATCHES "^(aarch64|arm64)$")
    set(SDK_ARCH aarch64)
elseif(CMAKE_SYSTEM_PROCESSOR MATCHES "^(x86_64|amd64|AMD64)$")
    set(SDK_ARCH x86_64)
else()
    message(FATAL_ERROR "Unsupported SDK architecture: ${CMAKE_SYSTEM_PROCESSOR}")
endif()

set(SDK_LIB_DIR "${UNITREE_SDK_DIR}/lib/${SDK_ARCH}")
set(DDS_LIB_DIR "${UNITREE_SDK_DIR}/thirdparty/lib/${SDK_ARCH}")
foreach(lib "${SDK_LIB_DIR}/libunitree_sdk2.a" "${DDS_LIB_DIR}/libddsc.so" "${DDS_LIB_DIR}/libddscxx.so")
    if(NOT EXISTS "${lib}")
        message(FATAL_ERROR "Required SDK library not found: ${lib}")
    endif()
endforeach()
find_package(Threads REQUIRED)

add_executable(remote_control src/remote_control.cpp)
file(MAKE_DIRECTORY "${CMAKE_BINARY_DIR}/bin")
configure_file(remote_control.conf "${CMAKE_BINARY_DIR}/bin/remote_control.conf" COPYONLY)
target_include_directories(remote_control PRIVATE
    "${UNITREE_SDK_DIR}/include"
    "${UNITREE_SDK_DIR}/thirdparty/include"
    "${UNITREE_SDK_DIR}/thirdparty/include/ddscxx")
target_link_libraries(remote_control PRIVATE
    "${SDK_LIB_DIR}/libunitree_sdk2.a"
    "${DDS_LIB_DIR}/libddscxx.so"
    "${DDS_LIB_DIR}/libddsc.so"
    Threads::Threads)
set_target_properties(remote_control PROPERTIES
    RUNTIME_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}/bin"
    BUILD_RPATH "${DDS_LIB_DIR}")

add_executable(remote_control_test src/remote_control_test.cpp)
target_include_directories(remote_control_test PRIVATE
    "${UNITREE_SDK_DIR}/include"
    "${UNITREE_SDK_DIR}/thirdparty/include"
    "${UNITREE_SDK_DIR}/thirdparty/include/ddscxx")
target_link_libraries(remote_control_test PRIVATE
    "${SDK_LIB_DIR}/libunitree_sdk2.a"
    "${DDS_LIB_DIR}/libddscxx.so"
    "${DDS_LIB_DIR}/libddsc.so"
    Threads::Threads)
set_target_properties(remote_control_test PROPERTIES
    RUNTIME_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}/bin"
    BUILD_RPATH "${DDS_LIB_DIR}")

add_executable(remote_control_audio src/remote_control_audio.cpp)
target_include_directories(remote_control_audio PRIVATE
    "${UNITREE_SDK_DIR}/include"
    "${UNITREE_SDK_DIR}/thirdparty/include"
    "${UNITREE_SDK_DIR}/thirdparty/include/ddscxx")
target_link_libraries(remote_control_audio PRIVATE
    "${SDK_LIB_DIR}/libunitree_sdk2.a"
    "${DDS_LIB_DIR}/libddscxx.so"
    "${DDS_LIB_DIR}/libddsc.so"
    Threads::Threads)
set_target_properties(remote_control_audio PROPERTIES
    RUNTIME_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}/bin"
    BUILD_RPATH "${DDS_LIB_DIR}")

enable_testing()
add_test(NAME remote_decoder COMMAND remote_control --self-test)
add_test(NAME remote_control_test_buttons COMMAND remote_control_test --self-test)
add_test(NAME remote_control_audio_wave COMMAND remote_control_audio --self-test)
