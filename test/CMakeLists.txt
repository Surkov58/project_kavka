# Test project: runs the Unity unit tests of the project components
cmake_minimum_required(VERSION 3.22)

# Use the components of the main project
set(EXTRA_COMPONENT_DIRS "../components")

# Components whose "test" folder is built into this app
set(TEST_COMPONENTS "drone_tracker" CACHE STRING "Components to test")

include($ENV{IDF_PATH}/tools/cmake/project.cmake)
# Build only what the tests need (no Wi-Fi, no Bluetooth)
idf_build_set_property(MINIMAL_BUILD ON)
project(project_kavka_test)