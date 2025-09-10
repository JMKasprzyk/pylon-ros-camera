cmake_minimum_required(VERSION 3.14)
project(reve_cpp CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

add_library(reve STATIC src/reve.cpp)
target_include_directories(reve PUBLIC ${CMAKE_CURRENT_SOURCE_DIR} /include)
