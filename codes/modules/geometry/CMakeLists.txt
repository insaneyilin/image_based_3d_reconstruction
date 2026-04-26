add_library(
  ibmr_geometry STATIC
  src/fundamental.cpp src/ransac_fundamental.cpp src/pose_from_fundamental.cpp
  src/triangulation.cpp src/pnp.cpp)
target_include_directories(
  ibmr_geometry PUBLIC "${CMAKE_CURRENT_SOURCE_DIR}/include")
target_link_libraries(ibmr_geometry PUBLIC ibmr_math Eigen3::Eigen)
target_compile_features(ibmr_geometry PUBLIC cxx_std_17)
