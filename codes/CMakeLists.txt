cmake_minimum_required(VERSION 3.16)
project(ibmr LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE RelWithDebInfo CACHE STRING "Build type" FORCE)
endif()

option(IBMR_BUILD_TESTS "Build unit tests" ON)
option(IBMR_WITH_OPENCV "Enable OpenCV for ORB matching in demo_hw1" ON)

include(CTest)
enable_testing()

find_package(Threads REQUIRED)

# Injected into demo/tools so default paths work regardless of current working
# directory.
set(IBMR_CODES_DIR "${CMAKE_CURRENT_SOURCE_DIR}")
configure_file(
  cmake/ibmr_paths.h.in
  "${CMAKE_CURRENT_BINARY_DIR}/generated/ibmr_paths.h"
  @ONLY)

add_subdirectory(third_party)

add_subdirectory(modules/math)
add_subdirectory(modules/io)
add_subdirectory(modules/geometry)
add_subdirectory(modules/sfm)
add_subdirectory(modules/mvs)

add_executable(demo_hw1 apps/demo_hw1.cpp)
target_include_directories(
  demo_hw1
  PRIVATE "${CMAKE_CURRENT_SOURCE_DIR}"
          "${CMAKE_CURRENT_BINARY_DIR}/generated")
target_link_libraries(
  demo_hw1
  PRIVATE ibmr_math
          ibmr_io
          ibmr_geometry
          nlohmann_json::nlohmann_json)

add_executable(demo_hw2 apps/demo_hw2.cpp)
target_include_directories(
  demo_hw2 PRIVATE "${CMAKE_CURRENT_SOURCE_DIR}"
                  "${CMAKE_CURRENT_BINARY_DIR}/generated")
target_link_libraries(
  demo_hw2 PRIVATE ibmr_sfm nlohmann_json::nlohmann_json ibmr_stb)

add_executable(demo_hw3 apps/demo_hw3.cpp)
target_include_directories(
  demo_hw3 PRIVATE "${CMAKE_CURRENT_SOURCE_DIR}"
                    "${CMAKE_CURRENT_BINARY_DIR}/generated")
target_link_libraries(demo_hw3 PRIVATE ibmr_sfm nlohmann_json::nlohmann_json)

add_executable(run_hw3_real apps/run_hw3_real.cpp)
target_include_directories(
  run_hw3_real PRIVATE "${CMAKE_CURRENT_SOURCE_DIR}"
                       "${CMAKE_CURRENT_BINARY_DIR}/generated")
target_link_libraries(run_hw3_real PRIVATE ibmr_io ibmr_sfm
                                        nlohmann_json::nlohmann_json)

add_executable(run_hw4_real apps/run_hw4_real.cpp)
target_include_directories(
  run_hw4_real PRIVATE "${CMAKE_CURRENT_SOURCE_DIR}"
                       "${CMAKE_CURRENT_BINARY_DIR}/generated")
target_link_libraries(run_hw4_real PRIVATE ibmr_io ibmr_mvs
                                         nlohmann_json::nlohmann_json)

if(IBMR_WITH_OPENCV)
  find_package(OpenCV QUIET COMPONENTS core imgproc imgcodecs features2d)
  if(OpenCV_FOUND)
    target_compile_definitions(demo_hw1 PRIVATE IBMR_HAS_OPENCV=1)
    target_include_directories(demo_hw1 PRIVATE ${OpenCV_INCLUDE_DIRS})
    target_link_libraries(demo_hw1 PRIVATE ${OpenCV_LIBS})
    message(STATUS "OpenCV found: ORB matching enabled in demo_hw1")
  else()
    message(
      STATUS
        "OpenCV not found: demo_hw1 'match' mode disabled. Install OpenCV or set IBMR_WITH_OPENCV=OFF."
    )
  endif()
endif()

if(IBMR_BUILD_TESTS)
  if(NOT EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/third_party/googletest/CMakeLists.txt")
    message(
      FATAL_ERROR
        "Missing googletest submodule at codes/third_party/googletest. "
        "See codes/third_party/README.md (or set IBMR_BUILD_TESTS=OFF).")
  endif()
  set(gtest_force_shared_crt ON CACHE BOOL "" FORCE)
  set(BUILD_GMOCK OFF CACHE BOOL "" FORCE)
  set(INSTALL_GTEST OFF CACHE BOOL "" FORCE)
  add_subdirectory(third_party/googletest EXCLUDE_FROM_ALL)
  add_subdirectory(tests)
endif()
