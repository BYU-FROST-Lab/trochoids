cmake_minimum_required(VERSION 3.16)
project(trochoids VERSION 2.0.0 LANGUAGES CXX)

option(TROCHOIDS_BUILD_TESTS "Build the tests, which need GoogleTest" OFF)
option(TROCHOIDS_BUILD_PYTHON "Build the Python module, which pip install . does" OFF)
option(TROCHOIDS_BUILD_BENCHMARKS "Build the program behind the paper's numbers" OFF)

## Compile as C++17
set(CMAKE_CXX_STANDARD 17)

# set the default build type
if (NOT CMAKE_BUILD_TYPE AND CMAKE_SOURCE_DIR STREQUAL CMAKE_CURRENT_SOURCE_DIR)
    # By default, use Release mode
    set(CMAKE_BUILD_TYPE "Release" CACHE STRING "Type of build" FORCE)
endif()

# In a ROS 1 workspace, a build folder from v1 would quietly keep the old library in use
if (DEFINED CACHE{CATKIN_DEVEL_PREFIX} AND CMAKE_SOURCE_DIR STREQUAL CMAKE_CURRENT_SOURCE_DIR)
    message(FATAL_ERROR "This build folder is from trochoids v1. Delete the build and devel folders of the "
                        "workspace first, for example with: catkin clean")
endif()

include(GNUInstallDirs)
include(CMakePackageConfigHelpers)

###########
## Build ##
###########

add_library(${PROJECT_NAME}
  src/trochoids.cpp
  src/trochoid_utils.cpp
  src/DubinsStateSpace.cpp
)
add_library(trochoids::trochoids ALIAS ${PROJECT_NAME})

target_include_directories(${PROJECT_NAME} PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:${CMAKE_INSTALL_INCLUDEDIR}>
)
set_target_properties(${PROJECT_NAME} PROPERTIES
  POSITION_INDEPENDENT_CODE ON  # so that it can go into a shared library
  UNITY_BUILD OFF  # two of the files define the same constant
)
# GCC on ARM prints a note about an old change in its calling convention, which doesn't matter here
target_compile_options(${PROJECT_NAME} PRIVATE $<$<CXX_COMPILER_ID:GNU>:-Wno-psabi>)

#############
## Install ##
#############

## Mark libraries for installation
install(TARGETS ${PROJECT_NAME} EXPORT trochoidsTargets
ARCHIVE DESTINATION ${CMAKE_INSTALL_LIBDIR}
LIBRARY DESTINATION ${CMAKE_INSTALL_LIBDIR}
RUNTIME DESTINATION ${CMAKE_INSTALL_BINDIR}
)

## Mark cpp header files for installation
 install(DIRECTORY include/${PROJECT_NAME}/
   DESTINATION ${CMAKE_INSTALL_INCLUDEDIR}/${PROJECT_NAME}
   FILES_MATCHING PATTERN "*.h"
 )

## What find_package(trochoids) reads. ROS 1 only looks for it in share/trochoids/cmake.
write_basic_package_version_file(trochoidsConfig-version.cmake COMPATIBILITY SameMajorVersion)
install(FILES
  cmake/trochoidsConfig.cmake
  ${CMAKE_CURRENT_BINARY_DIR}/trochoidsConfig-version.cmake
  DESTINATION ${CMAKE_INSTALL_DATADIR}/${PROJECT_NAME}/cmake
)
install(EXPORT trochoidsTargets
  NAMESPACE trochoids::
  DESTINATION ${CMAKE_INSTALL_DATADIR}/${PROJECT_NAME}/cmake
)
install(FILES package.xml LICENSE NOTICE-OMPL DESTINATION ${CMAKE_INSTALL_DATADIR}/${PROJECT_NAME})

############
## Python ##
############

if(TROCHOIDS_BUILD_PYTHON)
  set(PYBIND11_FINDPYTHON ON)
  find_package(pybind11 CONFIG REQUIRED)
  pybind11_add_module(_trochoids python/bindings.cpp)
  target_link_libraries(_trochoids PRIVATE ${PROJECT_NAME})
  install(TARGETS _trochoids COMPONENT python DESTINATION trochoids)
endif(TROCHOIDS_BUILD_PYTHON)

#############
## Testing ##
############# 

## Add gtest based cpp test target and link libraries
if(TROCHOIDS_BUILD_TESTS)
  enable_testing()
  find_package(GTest REQUIRED)

  function(add_trochoids_gtest target_name test_source)
    add_executable(${target_name}
                   test/test_main.cpp
                   ${test_source})
    target_link_libraries(${target_name} ${PROJECT_NAME} GTest::GTest)
    add_test(NAME ${target_name} COMMAND ${target_name})
  endfunction()

  add_trochoids_gtest(${PROJECT_NAME}-test test/unit_test_trochoids.cpp)
  add_trochoids_gtest(${PROJECT_NAME}-classification-test test/unit_test_trochoid_classification.cpp)
  add_trochoids_gtest(${PROJECT_NAME}-known-times-test test/unit_test_known_times.cpp)
  add_trochoids_gtest(${PROJECT_NAME}-3d-test test/unit_test_trochoids_3d.cpp)
  add_trochoids_gtest(${PROJECT_NAME}-random-test test/unit_test_randomized.cpp)
endif(TROCHOIDS_BUILD_TESTS)

################
## Benchmarks ##
################

if(TROCHOIDS_BUILD_BENCHMARKS)
  add_executable(paper_benchmarks benchmarks/paper_benchmarks.cpp)
  target_include_directories(paper_benchmarks PRIVATE test)  # for benchmark_corpus.h
  target_link_libraries(paper_benchmarks ${PROJECT_NAME})
endif(TROCHOIDS_BUILD_BENCHMARKS)
