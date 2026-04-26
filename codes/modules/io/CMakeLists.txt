add_library(ibmr_io STATIC src/image.cpp src/correspondences.cpp
                           src/feature_matching.cpp)
target_include_directories(ibmr_io PUBLIC "${CMAKE_CURRENT_SOURCE_DIR}/include")
target_link_libraries(ibmr_io PUBLIC Eigen3::Eigen PRIVATE ibmr_stb)
target_compile_features(ibmr_io PUBLIC cxx_std_17)

if(IBMR_WITH_OPENCV)
  find_package(OpenCV QUIET COMPONENTS core imgproc imgcodecs features2d)
  if(OpenCV_FOUND)
    target_compile_definitions(ibmr_io PUBLIC IBMR_IO_HAS_OPENCV=1)
    target_include_directories(ibmr_io PRIVATE ${OpenCV_INCLUDE_DIRS})
    target_link_libraries(ibmr_io PRIVATE ${OpenCV_LIBS})
  endif()
endif()
