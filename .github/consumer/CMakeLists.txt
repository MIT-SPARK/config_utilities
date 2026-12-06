cmake_minimum_required(VERSION 3.22.1)
project(config_utilities_consumer LANGUAGES CXX)

# The installed target must supply its C++17 requirement to consumers.
set(CMAKE_CXX_STANDARD 14)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

find_package(config_utilities CONFIG REQUIRED)

add_executable(config_utilities_consumer main.cpp)
target_link_libraries(config_utilities_consumer PRIVATE config_utilities::config_utilities)

enable_testing()
add_test(NAME installed_consumer COMMAND config_utilities_consumer)
