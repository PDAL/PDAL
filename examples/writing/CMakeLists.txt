cmake_minimum_required(VERSION 3.22.1)
project(WritingTutorial)

find_package(PDAL 2.0.0 REQUIRED CONFIG)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

add_executable(tutorial tutorial.cpp)

# PDAL::PDAL carries PDAL's include directories and its C++17
# requirement, so nothing else is needed to build against it.
target_link_libraries(tutorial PRIVATE PDAL::PDAL)
