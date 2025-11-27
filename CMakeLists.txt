cmake_minimum_required(VERSION 3.19.3)
project(neighbor_search_demo)

# BioDynaMo currently uses the C++17 standard
set(CMAKE_CXX_STANDARD 17)

# Use BioDynaMo in this project
find_package(BioDynaMo REQUIRED)
include(${BDM_USE_FILE})

# Define the executable
bdm_add_executable(${CMAKE_PROJECT_NAME}
                   HEADERS neighbor_search_demo.h
                   SOURCES neighbor_search_demo.cc
                   LIBRARIES ${BDM_REQUIRED_LIBRARIES})