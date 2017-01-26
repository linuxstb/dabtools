cmake_minimum_required(VERSION 3.0)

project(dabtools C)

set(CMAKE_C_COMPILER "gcc")

set(CMAKE_C_FLAGS "\
  ${CMAKE_C_FLAGS}\
  -std=gnu99\
  -O3\
  -W\
  -Wall\
  -DENABLE_SPIRAL_VITERBI\
  -msse2\
  -msse3\
")

find_package(PkgConfig)

pkg_check_modules(librtlsdr "librtlsdr >= 0.5.3")
pkg_check_modules(fftw3 "fftw3 >= 3.3.5")

include_directories(
  ${librtlsdr_INCLUDE_DIRS}
  ${fftw3_INCLUDE_DIRS}
)

link_directories(
  ${librtlsdr_LIBRARY_DIRS}
  ${fftw3_LIBRARY_DIRS}
)

include(GNUInstallDirs)

subdirs(src)

configure_file(
  "${CMAKE_CURRENT_SOURCE_DIR}/cmake_uninstall.cmake.in"
  "${CMAKE_CURRENT_BINARY_DIR}/cmake_uninstall.cmake"
  IMMEDIATE @ONLY
)

add_custom_target(uninstall "${CMAKE_COMMAND}" -P "${CMAKE_CURRENT_BINARY_DIR}/cmake_uninstall.cmake")
