cmake_minimum_required(VERSION 3.16)
project(phm_benchmark LANGUAGES CXX)

# Offline reliability benchmark (no ROS). Build from the repository root with
# the superbuild in standalone/, or alone:
#   cmake -S benchmark -B build/benchmark && cmake --build build/benchmark
# It needs phm_core, phm_tools (taken from src/ when not already defined) and
# Eigen 3.

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
  set(CMAKE_CXX_STANDARD_REQUIRED ON)
endif()
if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE Release)
endif()
set(PHM_STANDALONE ON)
if(NOT TARGET phm_core::phm_core)
  add_subdirectory(${CMAKE_CURRENT_SOURCE_DIR}/../src/phm_core ${CMAKE_BINARY_DIR}/phm_core)
endif()
if(NOT TARGET phm_tools::phm_tools)
  add_subdirectory(${CMAKE_CURRENT_SOURCE_DIR}/../src/phm_tools ${CMAKE_BINARY_DIR}/phm_tools)
endif()
find_package(Eigen3 3.3 REQUIRED NO_MODULE)

find_package(Threads REQUIRED)

add_library(phm_bench STATIC src/bench.cpp src/fault_data.cpp src/fault_eval.cpp)
target_include_directories(phm_bench PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/include)
target_link_libraries(phm_bench PUBLIC phm_core::phm_core phm_tools::phm_tools Eigen3::Eigen
  Threads::Threads)
target_compile_options(phm_bench PRIVATE -Wall -Wextra -Wpedantic -ffp-contract=off)

add_executable(phm_benchmark src/run_benchmark.cpp)
target_link_libraries(phm_benchmark phm_bench)
target_compile_options(phm_benchmark PRIVATE -Wall -Wextra -Wpedantic)
add_executable(phm_fault_eval src/run_fault_eval.cpp)
target_link_libraries(phm_fault_eval phm_bench)
target_compile_options(phm_fault_eval PRIVATE -Wall -Wextra -Wpedantic)

# Exploratory, not part of the frozen evaluation (exploratory/calibration_transfer).
set(explore_dir ${CMAKE_CURRENT_SOURCE_DIR}/exploratory/calibration_transfer)
add_library(phm_explore STATIC
  ${explore_dir}/calibration_transfer.cpp ${explore_dir}/compare.cpp ${explore_dir}/diagnose.cpp
  ${explore_dir}/january.cpp)
target_include_directories(phm_explore PUBLIC ${explore_dir})
target_link_libraries(phm_explore PUBLIC phm_bench)
target_compile_options(phm_explore PRIVATE -Wall -Wextra -Wpedantic -ffp-contract=off)
add_executable(phm_calibration_transfer ${explore_dir}/main.cpp)
target_link_libraries(phm_calibration_transfer phm_explore)
set(size_dir ${CMAKE_CURRENT_SOURCE_DIR}/exploratory/calibration_sample_size)
add_library(phm_sample_size_lib STATIC
  ${size_dir}/bank.cpp ${size_dir}/calculated.cpp ${size_dir}/commands.cpp ${size_dir}/designs.cpp ${size_dir}/recorded.cpp
  ${size_dir}/synthetic.cpp)
target_include_directories(phm_sample_size_lib PUBLIC ${size_dir})
target_link_libraries(phm_sample_size_lib PUBLIC phm_explore)
target_compile_options(phm_sample_size_lib PRIVATE -Wall -Wextra -Wpedantic)
add_executable(phm_sample_size ${size_dir}/main.cpp)
target_link_libraries(phm_sample_size phm_sample_size_lib phm_stage1_lib)
set(redesign_dir ${CMAKE_CURRENT_SOURCE_DIR}/exploratory/acceptance_redesign)
add_library(phm_redesign_lib STATIC
  ${redesign_dir}/worlds.cpp ${redesign_dir}/designs.cpp ${redesign_dir}/study.cpp
  ${redesign_dir}/second_round.cpp ${redesign_dir}/operational.cpp)
target_include_directories(phm_redesign_lib PUBLIC ${redesign_dir})
target_link_libraries(phm_redesign_lib PUBLIC phm_sample_size_lib)
target_compile_options(phm_redesign_lib PRIVATE -Wall -Wextra -Wpedantic)
add_executable(phm_redesign ${redesign_dir}/main.cpp)
target_link_libraries(phm_redesign phm_redesign_lib)

# Tooling for docs/STAGE1_RUNBOOK.md.
add_library(phm_stage1_lib STATIC stage1/stage1.cpp)
target_include_directories(phm_stage1_lib PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/stage1)
target_link_libraries(phm_stage1_lib PUBLIC phm_bench)
target_compile_options(phm_stage1_lib PRIVATE -Wall -Wextra -Wpedantic)
add_executable(phm_stage1 stage1/main.cpp)
target_link_libraries(phm_stage1 phm_stage1_lib)
install(TARGETS phm_benchmark phm_fault_eval phm_stage1 DESTINATION bin)

include(CTest)
if(BUILD_TESTING)
  find_package(GTest REQUIRED)
  foreach(t test_metrics test_generator test_detectors test_fault_eval)
    add_executable(bench_${t} test/${t}.cpp)
    target_link_libraries(bench_${t} phm_bench GTest::gtest GTest::gtest_main)
    add_test(NAME phm_benchmark.${t} COMMAND bench_${t})
  endforeach()
  add_executable(bench_test_calibration_transfer ${explore_dir}/test_calibration_transfer.cpp)
  target_link_libraries(bench_test_calibration_transfer phm_explore GTest::gtest GTest::gtest_main)
  add_test(NAME phm_benchmark.test_calibration_transfer COMMAND bench_test_calibration_transfer)
  add_executable(bench_test_redesign ${redesign_dir}/test_redesign.cpp)
  target_link_libraries(bench_test_redesign phm_redesign_lib GTest::gtest GTest::gtest_main)
  add_test(NAME phm_benchmark.test_redesign COMMAND bench_test_redesign)
  add_executable(bench_test_sample_size ${size_dir}/test_sample_size.cpp)
  target_link_libraries(bench_test_sample_size phm_sample_size_lib phm_stage1_lib GTest::gtest
    GTest::gtest_main)
  add_test(NAME phm_benchmark.test_sample_size COMMAND bench_test_sample_size)
  add_executable(bench_test_stage1 stage1/test_stage1.cpp)
  target_link_libraries(bench_test_stage1 phm_stage1_lib GTest::gtest GTest::gtest_main)
  add_test(NAME phm_benchmark.test_stage1 COMMAND bench_test_stage1)
  add_test(NAME phm_benchmark.rehearse_stage1
    COMMAND ${CMAKE_CURRENT_SOURCE_DIR}/../scripts/rehearse_stage1.sh $<TARGET_FILE:phm_stage1>)
endif()
