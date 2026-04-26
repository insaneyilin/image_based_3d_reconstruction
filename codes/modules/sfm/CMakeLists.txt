add_library(
  ibmr_sfm STATIC
  src/bundle_adjustment.cpp
  src/build_tracks.cpp
  src/export_reconstruction.cpp
  src/incremental_sfm.cpp)
target_include_directories(ibmr_sfm PUBLIC "${CMAKE_CURRENT_SOURCE_DIR}/include")
target_link_libraries(ibmr_sfm PUBLIC ibmr_geometry Eigen3::Eigen
                      PRIVATE nlohmann_json::nlohmann_json)
target_compile_features(ibmr_sfm PUBLIC cxx_std_17)
