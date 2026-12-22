# fast_livo_core: plain CMake (no ament / catkin) so the same package builds with colcon on
# ROS 2 or standalone.
cmake_minimum_required(VERSION 3.16)
# C is enabled because PCL io -> VTK 9.1 -> MPI::MPI_C needs it (Ubuntu 24.04).
project(fast_livo_core VERSION 0.1.0 LANGUAGES C CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

option(FAST_LIVO_UPSTREAM_FLAGS
  "Use upstream FAST-LIVO2 optimization flags (-O3 and friends) instead of -O2" OFF)

find_package(Eigen3 REQUIRED NO_MODULE)
find_package(PCL REQUIRED COMPONENTS common filters io)
find_package(OpenCV REQUIRED COMPONENTS core imgproc imgcodecs calib3d)
find_package(OpenMP REQUIRED)

# Extract EIGEN_HAS_CXX17_OVERALIGN=* from PCL_DEFINITIONS uniformly so fast_livo_core
# and its tests always share identical Eigen ABI on both Jazzy (PCL 1.14) and Noetic (PCL 1.10).
set(FAST_LIVO_EIGEN_DEFS "")
foreach(_def IN LISTS PCL_DEFINITIONS)
  if(_def MATCHES "^-D?(EIGEN_HAS_CXX17_OVERALIGN=.*)$")
    list(APPEND FAST_LIVO_EIGEN_DEFS "${CMAKE_MATCH_1}")
  endif()
endforeach()

# Compute unified Release flags once (strictly non-exported; symmetric x86_64 & aarch64).
# NOTE: On x86_64 we pin -march=nehalem (ISA-equivalent to x86-64-v2, chosen for GCC 9.4 Noetic
# compatibility without compiler-flag branching). NEVER change this to -march=native or add -mavx*,
# because AVX raises EIGEN_DEFAULT_ALIGN_BYTES to 32 and causes heap-corruption segfaults with
# distro libpcl and default-flag adapters.
if(FAST_LIVO_UPSTREAM_FLAGS)
  if(CMAKE_SYSTEM_PROCESSOR MATCHES "^(x86_64|AMD64|i[3-6]86)$")
    set(FAST_LIVO_CORE_RELEASE_FLAGS -O3 -march=nehalem -mtune=native -funroll-loops)
  elseif(CMAKE_SYSTEM_PROCESSOR MATCHES "^(aarch64|ARM64)$")
    set(FAST_LIVO_CORE_RELEASE_FLAGS -O3 -mcpu=native -mtune=native)
  else()
    set(FAST_LIVO_CORE_RELEASE_FLAGS -O3)
  endif()
else()
  set(FAST_LIVO_CORE_RELEASE_FLAGS -O2)
endif()

add_library(fast_livo_core
  src/camera_factory.cpp
  src/camera_model.cpp
  src/estimator.cpp
  src/frame.cpp
  src/imu_processing.cpp
  src/map_exporter.cpp
  src/preprocess.cpp
  src/vio.cpp
  src/visual_point.cpp
  src/voxel_map.cpp
)
add_library(fast_livo_core::fast_livo_core ALIAS fast_livo_core)
set_target_properties(fast_livo_core PROPERTIES POSITION_INDEPENDENT_CODE ON)

target_compile_options(fast_livo_core PRIVATE
  $<$<CONFIG:Release>:${FAST_LIVO_CORE_RELEASE_FLAGS}>
)

target_include_directories(fast_livo_core
  PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>
    ${PCL_INCLUDE_DIRS}
  PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/src
    ${CMAKE_CURRENT_SOURCE_DIR}/src/internal
    ${CMAKE_CURRENT_SOURCE_DIR}/third_party/sophus
)
# Private Sophus 1.22.10 defines (C1 compatibility: never leak macros to consumers)
# plus uniform Eigen ABI define extracted from PCL_DEFINITIONS (if present).
target_compile_definitions(fast_livo_core PRIVATE
  SOPHUS_USE_BASIC_LOGGING
  SOPHUS_DISABLE_ENSURES
  ${FAST_LIVO_EIGEN_DEFS}
)
target_link_libraries(fast_livo_core PUBLIC
  Eigen3::Eigen
  ${PCL_LIBRARIES}
  ${OpenCV_LIBS}
  OpenMP::OpenMP_CXX
)

include(CTest)
if(BUILD_TESTING)
  find_package(GTest REQUIRED)
  if(TARGET GTest::gtest_main)
    set(_fast_livo_gtest_main GTest::gtest_main)
  else()
    set(_fast_livo_gtest_main GTest::GTest GTest::Main)
  endif()

  add_executable(test_core_skeleton test/test_core_skeleton.cpp)
  target_compile_options(test_core_skeleton PRIVATE
    $<$<CONFIG:Release>:${FAST_LIVO_CORE_RELEASE_FLAGS}>
  )
  target_link_libraries(test_core_skeleton PRIVATE
    fast_livo_core
    ${_fast_livo_gtest_main}
  )
  add_test(NAME test_core_skeleton COMMAND test_core_skeleton)

  add_executable(test_camera test/test_camera.cpp test/test_camera_model.cpp)
  target_compile_options(test_camera PRIVATE
    $<$<CONFIG:Release>:${FAST_LIVO_CORE_RELEASE_FLAGS}>
  )
  target_include_directories(test_camera PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/src
  )
  target_compile_definitions(test_camera PRIVATE
    FAST_LIVO_TEST_DATA_DIR="${CMAKE_CURRENT_SOURCE_DIR}/test/data"
  )
  target_link_libraries(test_camera PRIVATE
    fast_livo_core
    ${_fast_livo_gtest_main}
  )
  add_test(NAME test_camera COMMAND test_camera)

  add_executable(test_se3 test/test_se3.cpp)
  target_compile_options(test_se3 PRIVATE
    $<$<CONFIG:Release>:${FAST_LIVO_CORE_RELEASE_FLAGS}>
  )
  target_include_directories(test_se3 PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/src
    ${CMAKE_CURRENT_SOURCE_DIR}/third_party/sophus
  )
  target_compile_definitions(test_se3 PRIVATE
    FAST_LIVO_TEST_DATA_DIR="${CMAKE_CURRENT_SOURCE_DIR}/test/data"
  )
  target_link_libraries(test_se3 PRIVATE
    Eigen3::Eigen
    ${_fast_livo_gtest_main}
  )
  add_test(NAME test_se3 COMMAND test_se3)

  # Separate helper TU compiled WITHOUT FAST_LIVO_CORE_RELEASE_FLAGS (no -march=native)
  # to simulate an external adapter/driver built with default distro flags.
  add_library(test_eigen_abi_adapter STATIC test/test_eigen_abi_adapter.cpp)
  target_include_directories(test_eigen_abi_adapter PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/include
    ${CMAKE_CURRENT_SOURCE_DIR}/test
    ${PCL_INCLUDE_DIRS}
    ${OpenCV_INCLUDE_DIRS}
  )
  target_link_libraries(test_eigen_abi_adapter PRIVATE
    Eigen3::Eigen
    ${PCL_LIBRARIES}
    ${OpenCV_LIBS}
  )

  add_executable(test_eigen_abi test/test_eigen_abi.cpp)
  target_compile_options(test_eigen_abi PRIVATE
    $<$<CONFIG:Release>:${FAST_LIVO_CORE_RELEASE_FLAGS}>
  )
  target_include_directories(test_eigen_abi PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/test
  )
  target_link_libraries(test_eigen_abi PRIVATE
    fast_livo_core
    test_eigen_abi_adapter
    ${_fast_livo_gtest_main}
  )
  add_test(NAME test_eigen_abi COMMAND test_eigen_abi)

  add_executable(test_core_hygiene test/test_core_hygiene.cpp)
  target_compile_options(test_core_hygiene PRIVATE
    $<$<CONFIG:Release>:${FAST_LIVO_CORE_RELEASE_FLAGS}>
  )
  target_include_directories(test_core_hygiene PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/src
    ${CMAKE_CURRENT_SOURCE_DIR}/src/internal
    ${CMAKE_CURRENT_SOURCE_DIR}/third_party/sophus
  )
  target_compile_definitions(test_core_hygiene PRIVATE
    SOPHUS_USE_BASIC_LOGGING
    SOPHUS_DISABLE_ENSURES
    ${FAST_LIVO_EIGEN_DEFS}
  )
  target_link_libraries(test_core_hygiene PRIVATE
    fast_livo_core
    ${_fast_livo_gtest_main}
  )
  add_test(NAME test_core_hygiene COMMAND test_core_hygiene)
endif()

include(GNUInstallDirs)
include(CMakePackageConfigHelpers)
install(DIRECTORY include/ DESTINATION ${CMAKE_INSTALL_INCLUDEDIR})
install(TARGETS fast_livo_core EXPORT fast_livo_coreTargets
  ARCHIVE DESTINATION ${CMAKE_INSTALL_LIBDIR}
  LIBRARY DESTINATION ${CMAKE_INSTALL_LIBDIR}
)
install(EXPORT fast_livo_coreTargets
  NAMESPACE fast_livo_core::
  DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/fast_livo_core
)
configure_package_config_file(
  ${CMAKE_CURRENT_SOURCE_DIR}/cmake/fast_livo_coreConfig.cmake.in
  ${CMAKE_CURRENT_BINARY_DIR}/fast_livo_coreConfig.cmake
  INSTALL_DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/fast_livo_core
)
write_basic_package_version_file(
  ${CMAKE_CURRENT_BINARY_DIR}/fast_livo_coreConfigVersion.cmake
  COMPATIBILITY SameMajorVersion
)
install(FILES
  ${CMAKE_CURRENT_BINARY_DIR}/fast_livo_coreConfig.cmake
  ${CMAKE_CURRENT_BINARY_DIR}/fast_livo_coreConfigVersion.cmake
  DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/fast_livo_core
)
