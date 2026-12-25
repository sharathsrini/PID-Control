cmake_minimum_required(VERSION 3.16)
project(steady LANGUAGES CXX)

if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

add_library(steady INTERFACE)
target_include_directories(steady INTERFACE steady/include)
target_compile_features(steady INTERFACE cxx_std_17)

foreach(app replay experiments)
  add_executable(${app} apps/${app}.cpp)
  target_link_libraries(${app} PRIVATE steady)
  target_compile_options(${app} PRIVATE -Wall -Wextra -Wpedantic -Wshadow -Werror -ffp-contract=off)
endforeach()
