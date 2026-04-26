# Third-party code is provided via git submodules under this directory.
# See README.md here for `git submodule add` / `git submodule update` commands.

set(_IBMR_TP "${CMAKE_CURRENT_LIST_DIR}")

if(NOT EXISTS "${_IBMR_TP}/eigen/Eigen/Core")
  message(
    FATAL_ERROR
      "Missing Eigen submodule at codes/third_party/eigen (expected Eigen/Core). "
      "From the repository root, run the commands in codes/third_party/README.md"
  )
endif()
if(NOT TARGET Eigen3::Eigen)
  add_library(Eigen3::Eigen INTERFACE IMPORTED GLOBAL)
  target_include_directories(Eigen3::Eigen SYSTEM INTERFACE "${_IBMR_TP}/eigen")
endif()

if(NOT EXISTS "${_IBMR_TP}/stb/stb_image.h")
  message(
    FATAL_ERROR
      "Missing stb submodule at codes/third_party/stb (expected stb_image.h). "
      "See codes/third_party/README.md")
endif()
if(NOT TARGET ibmr_stb)
  add_library(ibmr_stb INTERFACE)
  target_include_directories(ibmr_stb INTERFACE "${_IBMR_TP}/stb")
endif()

if(NOT EXISTS "${_IBMR_TP}/json/CMakeLists.txt")
  message(
    FATAL_ERROR
      "Missing nlohmann_json submodule at codes/third_party/json. "
      "See codes/third_party/README.md")
endif()

set(JSON_BuildTests OFF CACHE BOOL "" FORCE)
set(JSON_Install OFF CACHE BOOL "" FORCE)
add_subdirectory("${_IBMR_TP}/json" "${CMAKE_CURRENT_BINARY_DIR}/third_party_json"
                   EXCLUDE_FROM_ALL)
