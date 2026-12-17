# A project using the installed package, as the README describes (its main.cpp is the README's example):
#   cmake -S test/consumer -B consumer-build -DCMAKE_PREFIX_PATH=<the install prefix>
cmake_minimum_required(VERSION 3.24)
project(site_testbed_consumer LANGUAGES CXX)
set(CMAKE_CXX_STANDARD 17)
find_package(mujoco_site_testbed REQUIRED)
add_executable(consumer main.cpp)
target_link_libraries(consumer PRIVATE site_testbed::site_testbed)
