add_library(ibmr_mvs STATIC src/depth_estimation.cpp src/fusion.cpp)
target_include_directories(ibmr_mvs PUBLIC "${CMAKE_CURRENT_SOURCE_DIR}/include")
target_link_libraries(ibmr_mvs PUBLIC ibmr_io Eigen3::Eigen)
target_compile_features(ibmr_mvs PUBLIC cxx_std_17)
