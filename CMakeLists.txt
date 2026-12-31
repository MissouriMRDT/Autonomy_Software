####################################################################################################################
##                                               Autonomy Software                                                ##
##                                              24.05.00 - Build 001                                              ##
##                                             Mars Rover Design Team                                             ##
##                                      Copyright 2024 - All Rights Reserved                                      ##
####################################################################################################################

## Set CMake Minimum Version
cmake_minimum_required(VERSION 3.24.3)

## C++ and CUDA Version
set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CUDA_STANDARD 20)
set(CMAKE_CUDA_STANDARD_REQUIRED ON)
set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -std=c++20")

## Project Name and Version
project(Autonomy_Software VERSION 26.00.00 LANGUAGES C CXX CUDA)

## Minimum Host Compiler
# The dev container images ship GCC 12. The threading refactor built on top of this toolchain needs GCC 12+ for
# std::atomic<std::shared_ptr<T>>, which libstdc++ only provides from 12 onwards.
if (CMAKE_CXX_COMPILER_ID STREQUAL "GNU" AND CMAKE_CXX_COMPILER_VERSION VERSION_LESS 12.0)
    message(WARNING
        "GCC ${CMAKE_CXX_COMPILER_VERSION} is too old - this project requires GCC 12 or newer. "
        "Install it with 'apt-get install -y gcc-12 g++-12', then "
        "either rebuild the dev container or configure with -DCMAKE_C_COMPILER=gcc-12 "
        "-DCMAKE_CXX_COMPILER=g++-12 -DCMAKE_CUDA_HOST_COMPILER=g++-12.")
endif()

## CMake Policies
set(CMAKE_SUPPRESS_DEVELOPER_WARNINGS 1 CACHE INTERNAL "Suppress developer warnings")

####################################################################################################################
##                                          Performance Enhancements                                              ##
####################################################################################################################

## Use LLD linker if available to save RAM and time during the linking phase
if(NOT MSVC)
    add_link_options("-fuse-ld=lld")
endif()

## Enable Unity Builds to drastically reduce memory usage during compilation
set(CMAKE_UNITY_BUILD ON)
set(CMAKE_UNITY_BUILD_BATCH_SIZE 8) # Adjust batch size based on project size. Lower is less RAM usage but longer compile times.

####################################################################################################################
##                                                    Options                                                     ##
####################################################################################################################

## Enable or Disable Simulation Mode
option(BUILD_SIM_MODE "Enable Simulation Mode" OFF)

## Enable or Disable Code Coverage Mode
option(BUILD_CODE_COVERAGE "Enable Code Coverage Mode" OFF)

## Enable or Disable Coverage Watch Mode
option(BUILD_COVERAGE_WATCH "Enable Code Coverage Watch Mode" OFF)

## Enable or Disable Verbose Makefile
option(BUILD_VERBOSE_MODE "Enable Verbose Makefile" OFF)

## Enable or Disable Tests Mode
option(BUILD_TESTS_MODE "Enable Tests Mode" OFF)

## Allow LiDAR/GeoPlanner unit tests (can require special data/env)
option(ENABLE_LIDAR_GEO_UTESTS "Enable unit tests in LidarHandler.cc and GeoPlanner.cc" OFF)

## Enable or Disable Examples Mode
option(BUILD_EXAMPLES_MODE "Enable Examples Mode" OFF)

## Enable or Disable ZED SDK Shared Linking Mode
option(LINK_SHARED_ZED "Link with the ZED SDK shared executable" ON)

## Enable or Disable RoveComm Cross-Compile Mode
option(RC_CROSS_COMPILE "Cross-Compile RoveComm for Windows and Linux" OFF)

## Enable or Disable Printing All CMake Variables
option(LIST_ALL_VARS "Print all CMake Variables" OFF)

option(ENABLE_CUDA "Enable CUDA support" ON)

####################################################################################################################
##                                         Configuration Based on Options                                         ##
####################################################################################################################

message("-- Autonomy System Options:")

## Simulation Mode
if (BUILD_SIM_MODE)
    message("--   [x]: Sim Mode: Enabled")
    add_compile_definitions(__AUTONOMY_SIM_MODE__=1)
    set(EXE_NAME "${PROJECT_NAME}_Sim")
else()
    message("--   [ ]: Sim Mode: Disabled")
    add_compile_definitions(__AUTONOMY_SIM_MODE__=0)
    set(EXE_NAME "${PROJECT_NAME}")
endif()

## Code Coverage Mode
if (BUILD_CODE_COVERAGE)
    message("--   [x]: Code Coverage: Enabled")
    set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -O0 -g -fprofile-arcs -ftest-coverage --coverage")
    set(CMAKE_C_FLAGS "${CMAKE_C_FLAGS} -O0 -g -fprofile-arcs -ftest-coverage --coverage")
    set(CMAKE_EXE_LINKER_FLAGS "${CMAKE_EXE_LINKER_FLAGS} --coverage")
    set(CMAKE_SHARED_LINKER_FLAGS "${CMAKE_SHARED_LINKER_FLAGS} --coverage")
else()
    message("--   [ ]: Code Coverage: Disabled")
endif()

## Verbose Makefile
if (BUILD_VERBOSE_MODE)
    message("--   [x]: Verbose Makefile: Enabled")
    set(CMAKE_VERBOSE_MAKEFILE TRUE CACHE BOOL "Verbose output" FORCE)
else()
    message("--   [ ]: Verbose Makefile: Disabled")
endif()

## Build Unit and Integration Tests
if (BUILD_TESTS_MODE)
    message("--   [x]: Build Unit and Integration Tests: Enabled")
    include(CTest)
    enable_testing()
else()
    message("--   [ ]: Build Unit and Integration Tests: Disabled")
endif()

## Build Examples
if (BUILD_EXAMPLES_MODE)
    message("--   [x]: Build Examples: Enabled")
else()
    message("--   [ ]: Build Examples: Disabled")
endif()

## ZED SDK Shared Linking
if (LINK_SHARED_ZED)
    message("--   [x]: ZED SDK Shared Linking: Enabled")
    set(ZED_LIBS ${ZED_LIBRARIES} CUDA::toolkit)
else()
    message("--   [ ]: ZED SDK Shared Linking: Disabled")
    if (MSVC)
        message(FATAL_ERROR "ZED SDK static libraries not available on Windows")
    endif()
endif()

## RoveComm Cross-Compile
if (RC_CROSS_COMPILE)
    message("--   [x]: RoveComm Cross-Compile: Enabled")
else()
    message("--   [ ]: RoveComm Cross-Compile: Disabled")
    set(BUILD_WIN OFF CACHE BOOL "Disable Windows Cross-Compile Mode for Autonomy Software" FORCE)
endif()

## Print All CMake Variables
if (LIST_ALL_VARS)
    message("--   [x]: Print All CMake Variables: Enabled")
    
else()
    message("--   [ ]: Print All CMake Variables: Disabled")
endif()

#Enable CUDA support
if(ENABLE_CUDA)
    message("--   [x]: CUDA Support: Enabled")
    enable_language(CUDA)
    add_compile_definitions(__AUTONOMY_CUDA_MODE__=1)
else()
    message("--   []: CUDA Support: Disabled")
    add_compile_definitions(__AUTONOMY_CUDA_MODE__=0)
endif()

####################################################################################################################
##                                           Dependencies and Libraries                                           ##
####################################################################################################################

# Configure BSThreadPool
add_compile_definitions(BS_THREAD_POOL_ENABLE_PAUSE=1)
add_compile_definitions(BS_THREAD_POOL_ENABLE_PRIORITY=1)
add_compile_definitions(BS_THREAD_POOL_ENABLE_WAIT_DEADLOCK_CHECK=1)

## Find RoveComm
include_directories(external/rovecomm/src)
add_subdirectory(external/rovecomm)
add_compile_definitions(__ROVECOMM_LIBRARY_MODE__=1)

## Find Python3
find_package(Python3 COMPONENTS Interpreter Development NumPy REQUIRED)

## Determine if shared or static libraries will be used.
if (NOT LINK_SHARED_ZED AND MSVC)
    message(FATAL_ERROR "LINK_SHARED_ZED OFF : ZED SDK static libraries not available on Windows")
endif()

## Find Threads
find_package(Threads REQUIRED)
message("Found Threads")

## Find OpenMP
find_package(OpenMP REQUIRED)
message("Found OpenMP")

## Find Quill
find_package(quill REQUIRED)
message("Found quill")

## Find LibDataChannel
find_package(LibDataChannel REQUIRED)
message("Found LibDataChannel")

## Find nlohmann JSON.
find_package(nlohmann_json 3.2.0 REQUIRED)
message("found nlohmnann_json")

## Find DuckDB.
find_library(DUCKDB_LIBRARY NAMES duckdb REQUIRED)
find_path(DUCKDB_INCLUDE_DIR NAMES duckdb.hpp REQUIRED)
include_directories(SYSTEM ${DUCKDB_INCLUDE_DIR})
message("found DuckDB")

## Find OpenSSL
find_package(OpenSSL REQUIRED)
message("found openSSL")

## Find FFMPEG.
find_package(PkgConfig REQUIRED)
#I have no idea why pkg_check_modules is used here. To the best of my knowledge we don't directly use FFMPEG - Grant Bergstrom, 12-30-2026
#These could be packages for a camera or something IDK
pkg_check_modules(FFMPEG REQUIRED IMPORTED_TARGET libavcodec libavformat libavutil libswscale libswresample libavdevice libavfilter libpostproc SvtAv1Enc)
include_directories(${FFMPEG_INCLUDE_DIRS})
message("found FFMPEG")

## Find Google Test
find_package(GTest CONFIG REQUIRED)
include(GoogleTest)
add_library(GTest::GTest INTERFACE IMPORTED)
target_link_libraries(GTest::GTest INTERFACE gtest_main)
message("Found google test")

## Find Eigen3.
find_package(Eigen3 3.3 REQUIRED NO_MODULE)
message("Found Eigen3 3.3")

## Find OpenCV.
find_package(OpenCV REQUIRED)
message("found OpenCV")

# Find GeographicLib
list(APPEND CMAKE_MODULE_PATH "/usr/share/cmake/geographiclib")#the geographiclib package is not installed on the default search path and is not found by 
#find_package, adding this is supposed to be a workaround for that
find_package(GeographicLib REQUIRED)

if(ENABLE_CUDA)
    ## Find CUDA. Must match ZEDSDK version. Add as system package to supress library warnings.
    message("Enabling ZED / CUDA support")
    find_package(CUDAToolkit ${ZED_CUDA_VERSION} REQUIRED)
    include_directories(SYSTEM ${CUDAToolkit_INCLUDE_DIRS})

    ## Find ZEDSDK. Add as system package to supress library warnings.
    find_package(ZED 4 REQUIRED)
    include_directories(SYSTEM ${ZED_INCLUDE_DIRS})

    ## Define libraries for ZED. Optionally static or dynamic.
    if (LINK_SHARED_ZED)
        set(ZED_LIBS ${ZED_LIBRARIES} CUDA::toolkit)
    else()
        set(ZED_LIBS ${ZED_LIBRARIES_STATIC_RELEASE} CUDA::toolkit)
    endif()

else ()
    message("ZED / CUDA support not enabled")
    set(ZED_LIBS "")#ZED libraries are set to empty to avoid modifying things later or something
endif()

## Find PyTorch.
if (ENABLE_CUDA)
    set(CAFFE2_USE_CUDNN "1")
    set(TORCH_CUDA_ARCH_LIST "8.0 8.6 8.9 9.0")
endif()
#vibecoded thing to find the path Pytorch C++ stuff after it was installed with the pip package manager
find_package(Python3 REQUIRED COMPONENTS Interpreter)

execute_process(
    COMMAND ${Python3_EXECUTABLE} -c
            "import torch; print(torch.utils.cmake_prefix_path)"
    OUTPUT_VARIABLE TORCH_CMAKE_PREFIX_PATH
    OUTPUT_STRIP_TRAILING_WHITESPACE
    RESULT_VARIABLE TORCH_PYTHON_RESULT
)

if(TORCH_PYTHON_RESULT EQUAL 0)
    list(APPEND CMAKE_PREFIX_PATH "${TORCH_CMAKE_PREFIX_PATH}")
    find_package(Torch REQUIRED)

    set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} ${TORCH_CXX_FLAGS}")

    message(STATUS "PyTorch found: ${TORCH_CMAKE_PREFIX_PATH}")
else()
    message(FATAL_ERROR "PyTorch Python package not found")
endif()

## Add special flag if compiling on aarch64.
if (CMAKE_SYSTEM_PROCESSOR MATCHES aarch64)
    add_definitions(-DJETSON_STYLE)
endif()

## Check if all variables should be listed.
if (LIST_ALL_VARS)
    get_cmake_property(_variableNames VARIABLES)
    list (SORT _variableNames)
    foreach (_variableName ${_variableNames})
        message(STATUS "${_variableName}=${${_variableName}}")
    endforeach()
endif()

####################################################################################################################
##                                                Build Executable                                                ##
####################################################################################################################

## Search Project Directories for CPP Files
file(GLOB_RECURSE SRC           CONFIGURE_DEPENDS  "src/*.cpp")
file(GLOB_RECURSE External_SRC  CONFIGURE_DEPENDS  "external/src/*.cpp")

if (BUILD_EXAMPLES_MODE)
    file(GLOB_RECURSE Examples_SRC  CONFIGURE_DEPENDS  "examples/*/*.cpp")
    add_executable(${EXE_NAME} ${External_SRC} ${SRC} ${Examples_SRC} ${Tools_SRC})
else()
    add_executable(${EXE_NAME} ${External_SRC} ${SRC} ${Tools_SRC})
endif()

## Compile Options
if (MSVC)
    target_compile_options(${EXE_NAME} PRIVATE /W4 /WX)
else()
    target_compile_options(${EXE_NAME} PRIVATE -Wall -Wextra -Wpedantic)
endif()

## Link Libraries
set(AUTONOMY_LIBRARIES  Threads::Threads
                        OpenMP::OpenMP_CXX
                        ${DUCKDB_LIBRARY}
                        Eigen3::Eigen
                        RoveComm_CPP
                        Python3::Python
                        quill::quill
                        ${OPENSSL_LIBRARIES}
                        PkgConfig::FFMPEG
                        LibDataChannel::LibDataChannel
                        nlohmann_json::nlohmann_json
                        ${OpenCV_LIBS}
                        ${GeographicLib_LIBRARIES}
                        ${ZED_LIBS}
                        ${TORCH_LIBRARIES}
                        gcov
)
target_link_libraries(${EXE_NAME} PRIVATE ${AUTONOMY_LIBRARIES})

# Add a precompiled header for the heaviest libraries to vastly reduce RAM usage
target_precompile_headers(${EXE_NAME} PRIVATE
    <vector>
    <string>
    <memory>
    <Eigen/Dense>
    #<pcl/point_cloud.h>
    #<pcl/point_types.h>
    <torch/torch.h>
    <opencv2/opencv.hpp>
)

####################################################################################################################
##                                             Installation and Tests                                             ##
####################################################################################################################

## Tests Mode
if (BUILD_TESTS_MODE)
    ## Find Unit and Integration Tests
    file(GLOB_RECURSE UTests_SRC            CONFIGURE_DEPENDS  "tests/Unit/src/*.cc")
    file(GLOB_RECURSE ITests_SRC            CONFIGURE_DEPENDS  "tests/Integration/src/*.cc")
    file(GLOB         Runner_SRC            CONFIGURE_DEPENDS  "tests/main.cc")

    ## Find Source Files Required for Tests
    # file(GLOB_RECURSE TEST_SRC       CONFIGURE_DEPENDS  "src/*.cpp")
    # Remove main.cpp from test compilation to avoid duplicate main function
    # list(REMOVE_ITEM TEST_SRC "${CMAKE_CURRENT_SOURCE_DIR}/src/main.cpp")

    list(LENGTH UTests_SRC UnitTests_LEN)
    list(LENGTH ITests_SRC IntegrationTests_LEN)

    string(TIMESTAMP CURRENT_TIMESTAMP "%Y%m%d-%H%M%S")
    message("--   Current Timestamp: ${CURRENT_TIMESTAMP}")

    if (UnitTests_LEN GREATER 0)
        if (NOT ENABLE_LIDAR_GEO_UTESTS)
            message("--   [ ]: LiDAR/GeoPlanner Unit Tests: Disabled (LiDARHandler.cc, GeoPlanner.cc)")
            list(FILTER UTests_SRC EXCLUDE REGEX ".*/(LiDARHandler|GeoPlanner)\\.cc$")
        else()
            message("--   [x]: LiDAR/GeoPlanner Unit Tests: Enabled")
        endif()

        add_executable(${EXE_NAME}_UnitTests ${Runner_SRC} ${UTests_SRC} ${TEST_SRC})
        target_link_libraries(${EXE_NAME}_UnitTests GTest::gtest GTest::gtest_main ${AUTONOMY_LIBRARIES})
        
        # Apply precompiled headers to Unit Tests
        target_precompile_headers(${EXE_NAME}_UnitTests PRIVATE
            <vector>
            <string>
            <memory>
            <Eigen/Dense>
            <pcl/point_cloud.h>
            <pcl/point_types.h>
            <torch/torch.h>
            <opencv2/opencv.hpp>
        )

        foreach(test_file ${UTests_SRC})
            get_filename_component(test_name ${test_file} NAME_WE)
            add_test(NAME UTest_${test_name} COMMAND ${EXE_NAME}_UnitTests --gtest_filter=${test_name}Test*.* --timestamp=${CURRENT_TIMESTAMP})
            set_tests_properties(UTest_${test_name} PROPERTIES LABELS "UTest")
        endforeach()
    else()
        message("No Unit Tests!")
    endif()

    if (IntegrationTests_LEN GREATER 0)
        add_executable(${EXE_NAME}_IntegrationTests ${Runner_SRC} ${ITests_SRC} ${TEST_SRC})
        target_link_libraries(${EXE_NAME}_IntegrationTests GTest::gtest GTest::gtest_main ${AUTONOMY_LIBRARIES})

        # Apply precompiled headers to Integration Tests
        target_precompile_headers(${EXE_NAME}_IntegrationTests PRIVATE
            <vector>
            <string>
            <memory>
            <Eigen/Dense>
            <pcl/point_cloud.h>
            <pcl/point_types.h>
            <torch/torch.h>
            <opencv2/opencv.hpp>
        )

        foreach(test_file ${ITests_SRC})
            get_filename_component(test_name ${test_file} NAME_WE)
            add_test(NAME ITest_${test_name} COMMAND ${EXE_NAME}_IntegrationTests --gtest_filter=${test_name}Test*.* --timestamp=${CURRENT_TIMESTAMP})
            set_tests_properties(ITest_${test_name} PROPERTIES LABELS "iTest")
        endforeach()
    else()
        message("No Integration Tests!")
    endif()

    # Add these near your other options
    set(COVERAGE_EXCLUDES "external/;examples/;tests/;tools/;src/states/;src/handlers/;src/interfaces;src/vision" CACHE STRING "Directories to exclude from coverage")

    # Then modify the run_coverage target to use these variables
    if (BUILD_CODE_COVERAGE AND BUILD_COVERAGE_WATCH)
        # Create separate exclude arguments for gcovr
        set(GCOVR_EXCLUDE_ARGS "")
        foreach(EXCLUDE_DIR ${COVERAGE_EXCLUDES})
            list(APPEND GCOVR_EXCLUDE_ARGS --exclude)
            list(APPEND GCOVR_EXCLUDE_ARGS ".*/${EXCLUDE_DIR}.*")
        endforeach()
        
        # Build lcov exclude arguments properly
        set(LCOV_EXCLUDE_ARGS "--remove")
        list(APPEND LCOV_EXCLUDE_ARGS "coverage_raw.info")
        list(APPEND LCOV_EXCLUDE_ARGS "/usr/include/*")
        foreach(EXCLUDE_DIR ${COVERAGE_EXCLUDES})
            list(APPEND LCOV_EXCLUDE_ARGS "*/${EXCLUDE_DIR}/*")
        endforeach()

        add_custom_target(run_coverage ALL
            COMMAND ${CMAKE_CTEST_COMMAND} --output-on-failure
            COMMAND gcovr --root ${CMAKE_SOURCE_DIR} --xml-pretty --output Coverage.xml ${GCOVR_EXCLUDE_ARGS}
            COMMAND lcov -c -d . -o coverage_raw.info
            COMMAND lcov ${LCOV_EXCLUDE_ARGS} -o coverage.info
            WORKING_DIRECTORY ${CMAKE_BINARY_DIR}
            COMMENT "Running tests and generating coverage reports..."
            VERBATIM
        )

        # Ensure dependencies for the run_coverage target. Tests must be built first.
        if (UnitTests_LEN GREATER 0 AND IntegrationTests_LEN GREATER 0)
            add_dependencies(run_coverage ${EXE_NAME}_UnitTests ${EXE_NAME}_IntegrationTests)
        elseif (UnitTests_LEN GREATER 0)
            add_dependencies(run_coverage ${EXE_NAME}_UnitTests)
        elseif (IntegrationTests_LEN GREATER 0)
            add_dependencies(run_coverage ${EXE_NAME}_IntegrationTests)
        else()
            message("No Tests to Run! run_coverage target will not be created.")
            set_target_properties(run_coverage PROPERTIES EXCLUDE_FROM_ALL TRUE)
        endif()
    endif()
endif()

####################################################################################################################
##                                           Final Build Configuration                                            ##
####################################################################################################################

message("-- Final Autonomy Software Configuration Summary")
message("--   Executable Name: ${EXE_NAME}")
message("--   Simulation Mode: ${BUILD_SIM_MODE}")
message("--   Host Compiler: ${CMAKE_CXX_COMPILER_ID} ${CMAKE_CXX_COMPILER_VERSION}")
message("--   CUDA Device Architectures: ${TORCH_CUDA_ARCH_LIST}")
message("--   Tests Mode: ${BUILD_TESTS_MODE}")
message("--   Examples Mode: ${BUILD_EXAMPLES_MODE}")
message("--   Code Coverage Mode: ${BUILD_CODE_COVERAGE}")
message("--   Verbose Makefile: ${BUILD_VERBOSE_MODE}")
message("--   ZED SDK Shared Linking Mode: ${LINK_SHARED_ZED}")