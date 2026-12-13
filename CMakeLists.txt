cmake_minimum_required(VERSION 3.16)
project(InertialFusionCore LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

find_package(Eigen3 REQUIRED NO_MODULE)

enable_testing()

add_executable(test_env_rotation tests/test_env_rotation.cpp)
target_include_directories(test_env_rotation PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/include)
target_link_libraries(test_env_rotation PRIVATE Eigen3::Eigen)

add_test(NAME env_rotation_z90 COMMAND test_env_rotation)
