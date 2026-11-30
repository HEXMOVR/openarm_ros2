cmake_minimum_required(VERSION 3.22)
project(openarm_can_cpp_smoke LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(OpenArmCAN CONFIG REQUIRED)

add_executable(openarm_can_cpp_smoke main.cpp)
target_link_libraries(openarm_can_cpp_smoke PRIVATE OpenArmCAN::openarm_can)
