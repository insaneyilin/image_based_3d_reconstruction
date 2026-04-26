add_library(ibmr_math INTERFACE)
target_include_directories(
  ibmr_math INTERFACE "${CMAKE_CURRENT_SOURCE_DIR}/include")
target_link_libraries(ibmr_math INTERFACE Eigen3::Eigen)
