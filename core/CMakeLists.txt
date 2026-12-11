cmake_minimum_required(VERSION 3.22)
project(s_core LANGUAGES CXX)

# Header-only ydin. Käyttö toisesta CMake-projektista:
#   add_subdirectory(<polku>/core s_core) ; target_link_libraries(oma PRIVATE s::core)
# Makefile-projektista: -I<polku>/core/include -I/usr/include/eigen3 -std=c++20

find_package(Eigen3 3.4 QUIET NO_MODULE)
if(NOT TARGET Eigen3::Eigen)
  include(FetchContent)
  FetchContent_Declare(eigen GIT_REPOSITORY https://gitlab.com/libeigen/eigen.git GIT_TAG 3.4.0 GIT_SHALLOW TRUE)
  set(EIGEN_BUILD_DOC OFF CACHE BOOL "" FORCE)
  set(BUILD_TESTING OFF CACHE BOOL "" FORCE)
  FetchContent_MakeAvailable(eigen)
endif()

add_library(s_core INTERFACE)
add_library(s::core ALIAS s_core)
target_include_directories(s_core INTERFACE ${CMAKE_CURRENT_SOURCE_DIR}/include)
target_link_libraries(s_core INTERFACE Eigen3::Eigen)
target_compile_features(s_core INTERFACE cxx_std_20)

if(PROJECT_IS_TOP_LEVEL)
  include(FetchContent)
  FetchContent_Declare(Catch2 GIT_REPOSITORY https://github.com/catchorg/Catch2.git GIT_TAG v3.7.1 GIT_SHALLOW TRUE)
  FetchContent_MakeAvailable(Catch2)
  add_executable(core_tests tests/test_dynamics.cpp)
  target_link_libraries(core_tests PRIVATE s::core Catch2::Catch2WithMain)
  target_compile_options(core_tests PRIVATE -Wall -Wextra)
endif()
