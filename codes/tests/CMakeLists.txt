add_executable(ibmr_tests test_math.cpp test_geometry_fundamental.cpp
                          test_geometry_hw2.cpp test_sfm_incremental.cpp
                          test_mvs_hw4.cpp)

# Link the static archives explicitly and add a normal (non-SYSTEM) -I for
# googletest headers. Using the imported targets pulls SYSTEM INTERFACE
# includes; on Apple Clang, system paths such as /usr/local/include are
# searched before those -isystem entries for <gtest/...>, so an older
# Homebrew gtest can be picked while still linking this project's libgtest.a.
target_include_directories(
  ibmr_tests PRIVATE "${CMAKE_SOURCE_DIR}/third_party/googletest/googletest/include")
target_link_libraries(
  ibmr_tests PRIVATE "${CMAKE_BINARY_DIR}/lib/libgtest_main.a"
                     "${CMAKE_BINARY_DIR}/lib/libgtest.a" Threads::Threads
                     ibmr_io ibmr_math ibmr_sfm ibmr_mvs Eigen3::Eigen)
add_dependencies(ibmr_tests gtest gtest_main)
target_compile_features(ibmr_tests PRIVATE cxx_std_17)

include(GoogleTest)
gtest_discover_tests(ibmr_tests)
