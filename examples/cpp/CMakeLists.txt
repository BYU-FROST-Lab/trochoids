cmake_minimum_required(VERSION 3.16)
project(trochoids_example CXX)

find_package(trochoids REQUIRED)

add_executable(example main.cpp)
target_link_libraries(example trochoids::trochoids)
