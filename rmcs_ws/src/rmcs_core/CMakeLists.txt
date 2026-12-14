cmake_minimum_required(VERSION 3.24)
project(rmcs_core)

set(CMAKE_EXPORT_COMPILE_COMMANDS ON)
set(CMAKE_C_FLAGS "${CMAKE_C_FLAGS} -std=c11")
set(CMAKE_CXX_STANDARD 23)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -Wno-packed-bitfield-compat")

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
    add_compile_options(-O2 -Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake_auto REQUIRED)
ament_auto_find_build_dependencies()
find_package(nlohmann_json REQUIRED)

set(BUILD_STATIC_LIBRMCS ON CACHE BOOL "Build static librmcs SDK" FORCE)
set(RMCS_LIBRMCS_SOURCE_DIR "" CACHE PATH "Local librmcs SDK source directory (overrides the release)")
option(RMCS_ENABLE_ULTRA_ETHERCAT "Enable the Ultra EtherCAT transport in librmcs" ON)
if(RMCS_ENABLE_ULTRA_ETHERCAT)
    set(LIBRMCS_ENABLE_ETHERCAT ON)
endif()

# Prefer the verified vehicle SDK when present on the matching target.
set(vehicle_sdk "${CMAKE_CURRENT_SOURCE_DIR}/../../../librmcs-sdk/07342559")
if(RMCS_ENABLE_ULTRA_ETHERCAT AND NOT RMCS_LIBRMCS_SOURCE_DIR
   AND CMAKE_SYSTEM_NAME STREQUAL "Linux" AND CMAKE_SYSTEM_PROCESSOR MATCHES "^(x86_64|amd64)$"
   AND IS_DIRECTORY "${vehicle_sdk}")
    file(STRINGS "${CMAKE_CURRENT_SOURCE_DIR}/cmake/07342559.sha256" sdk_hashes)
    foreach(entry IN LISTS sdk_hashes)
        string(SUBSTRING "${entry}" 0 64 expected)
        string(SUBSTRING "${entry}" 66 -1 relative_path)
        file(SHA256 "${vehicle_sdk}/${relative_path}" actual)
        if(NOT actual STREQUAL expected)
            message(FATAL_ERROR "Vehicle SDK checksum mismatch: ${relative_path}")
        endif()
    endforeach()
    message(STATUS "Using verified EtherCAT SDK from vehicle build 07342559")
    add_library(librmcs-sdk INTERFACE)
    target_include_directories(librmcs-sdk INTERFACE "${vehicle_sdk}/include")
    target_link_libraries(librmcs-sdk INTERFACE
        "${vehicle_sdk}/lib/liblibrmcs-sdk.a" "${vehicle_sdk}/lib/liblibrmcs_soem.a" usb-1.0)
elseif(RMCS_LIBRMCS_SOURCE_DIR)
    cmake_path(ABSOLUTE_PATH RMCS_LIBRMCS_SOURCE_DIR NORMALIZE)
    set(librmcs_cmake_source_dir "${RMCS_LIBRMCS_SOURCE_DIR}")
    if(NOT EXISTS "${librmcs_cmake_source_dir}/CMakeLists.txt")
        string(APPEND librmcs_cmake_source_dir "/host")
    endif()
    if(NOT EXISTS "${librmcs_cmake_source_dir}/CMakeLists.txt")
        message(FATAL_ERROR "Local librmcs SDK not found at '${RMCS_LIBRMCS_SOURCE_DIR}'.")
    endif()
    message(STATUS "Using local librmcs SDK from ${RMCS_LIBRMCS_SOURCE_DIR}")
    add_subdirectory("${librmcs_cmake_source_dir}" "${CMAKE_CURRENT_BINARY_DIR}/librmcs-sdk")
else()
    include(FetchContent)
    FetchContent_Declare(
        librmcs
        URL https://github.com/Alliance-Algorithm/librmcs/releases/download/v3.4.0b0/librmcs-sdk-src-3.4.0-beta.0-debug.zip
        URL_HASH SHA256=533364b7944806ae1aa3c7f54c52c78d610fb1226b7a1214938ed5f08b8c01e1
        DOWNLOAD_EXTRACT_TIMESTAMP TRUE
    )
    FetchContent_MakeAvailable(librmcs)
endif()

file(GLOB_RECURSE PROJECT_SOURCE CONFIGURE_DEPENDS
    ${PROJECT_SOURCE_DIR}/src/*.cpp
    ${PROJECT_SOURCE_DIR}/src/*.c
)

ament_auto_add_library(
    ${PROJECT_NAME} SHARED
    ${PROJECT_SOURCE}
)

include_directories(${PROJECT_SOURCE_DIR}/include)
include_directories(${PROJECT_SOURCE_DIR}/src)
target_link_libraries(${PROJECT_NAME} librmcs-sdk nlohmann_json::nlohmann_json)

set(R4_LINE_B_CODEGEN "${CMAKE_CURRENT_SOURCE_DIR}/line_b/generated")
if(NOT EXISTS "${R4_LINE_B_CODEGEN}/line_b_generated.hpp")
    message(FATAL_ERROR "Missing R4 MPC solver. Restore line_b/generated from this revision.")
endif()
file(GLOB LINE_B_SOLVER_SOURCE CONFIGURE_DEPENDS
     "${R4_LINE_B_CODEGEN}/src/*.c" "${R4_LINE_B_CODEGEN}/*workspace.c")
target_sources(${PROJECT_NAME} PRIVATE line_b/component.cpp line_b/native.cpp ${LINE_B_SOLVER_SOURCE})
target_include_directories(${PROJECT_NAME} PRIVATE "${R4_LINE_B_CODEGEN}"
    "${R4_LINE_B_CODEGEN}/inc/public" "${R4_LINE_B_CODEGEN}/inc/private")

pluginlib_export_plugin_description_file(rmcs_executor plugins.xml)

ament_auto_package(INSTALL_TO_SHARE data)
