cmake_minimum_required(VERSION 3.16)
project(chord_localisation)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

find_package(ament_cmake REQUIRED)
find_package(Eigen3 REQUIRED)

find_package(PkgConfig REQUIRED)
pkg_check_modules(FFTW3 REQUIRED IMPORTED_TARGET fftw3)

add_library(chord_localisation_core SHARED
  src/chord_localisation/geometry.cpp
  src/chord_localisation/harmonics.cpp
  src/chord_localisation/joint_estimator.cpp
  src/chord_localisation/occupancy_grid.cpp
  src/chord_localisation/odometry.cpp)

target_compile_features(chord_localisation_core PUBLIC cxx_std_20)

target_include_directories(chord_localisation_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)

target_link_libraries(chord_localisation_core
  PUBLIC Eigen3::Eigen
  PRIVATE PkgConfig::FFTW3)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)

  set(ament_cmake_uncrustify_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)

  ament_lint_auto_find_test_dependencies()

  find_package(ament_cmake_gtest REQUIRED)

  ament_add_gtest(test_chord_localisation_geometry
    test/test_geometry.cpp)

  ament_add_gtest(test_chord_localisation_harmonics
    test/test_harmonics.cpp)

  ament_add_gtest(test_chord_localisation_joint_estimator
    test/test_joint_estimator.cpp)

  ament_add_gtest(test_chord_localisation_occupancy_grid
    test/test_occupancy_grid.cpp)

  ament_add_gtest(test_chord_localisation_odometry
    test/test_odometry.cpp)

  ament_add_gtest(test_chord_localisation_reference_agreement
    test/test_reference_agreement.cpp)
  target_compile_definitions(test_chord_localisation_reference_agreement PRIVATE
    CHORD_LOCALISATION_TEST_DATA="${CMAKE_CURRENT_SOURCE_DIR}/test/data")

  foreach(test_target test_chord_localisation_geometry
                      test_chord_localisation_harmonics
                      test_chord_localisation_joint_estimator
                      test_chord_localisation_occupancy_grid
                      test_chord_localisation_odometry
                      test_chord_localisation_reference_agreement)
    if(TARGET ${test_target})
      target_link_libraries(${test_target} chord_localisation_core)
    endif()
  endforeach()
endif()

install(TARGETS
  chord_localisation_core
  EXPORT export_chord_localisation
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  INCLUDES DESTINATION include)

install(DIRECTORY include/
  DESTINATION include)

ament_export_targets(export_chord_localisation HAS_LIBRARY_TARGET)

ament_export_dependencies(
  Eigen3)

ament_package()
