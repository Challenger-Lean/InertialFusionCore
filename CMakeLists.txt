cmake_minimum_required(VERSION 3.16)

project(InertialFusionCore
    VERSION 0.1.0
    LANGUAGES CXX
)

# ========================================
# C++ Standard
# ========================================

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

# ========================================
# Dependencies
# ========================================

find_package(Eigen3 REQUIRED NO_MODULE)

# ========================================
# Core Library
# ========================================

add_library(inertial_fusion_core STATIC
    src/math/Rotation.cpp
    include/inertial_fusion/math/Rotation.h
    src/math/Quaternion.cpp
    include/inertial_fusion/math/Quaternion.h
    src/math/SO3.cpp
    include/inertial_fusion/math/SO3.h
    include/inertial_fusion/io/RawImuRecord.h
    include/inertial_fusion/types/ImuSample.h
    src/io/ImuAdapter.cpp
    include/inertial_fusion/io/ImuAdapter.h
    src/io/ImuReader.cpp
    include/inertial_fusion/io/ImuReader.h
    include/inertial_fusion/types/GnssMeasurement.h
    include/inertial_fusion/io/GnssReader.h
    src/io/GnssReader.cpp
    src/io/ReferenceReader.cpp
    include/inertial_fusion/io/ReferenceReader.h
    include/inertial_fusion/types/ReferenceState.h
    src/imu/ImuModel.cpp
    include/inertial_fusion/imu/ImuModel.h
    include/inertial_fusion/types/ImuBias.h
    src/imu/StaticDetector.cpp
    include/inertial_fusion/imu/StaticDetector.h
    include/inertial_fusion/imu/GyroBiasEstimator.h
    src/imu/GyroBiasEstimator.cpp
    src/imu/InitialAttitude.cpp
    include/inertial_fusion/imu/InitialAttitude.h
    )

target_include_directories(inertial_fusion_core
    PUBLIC
        ${CMAKE_CURRENT_SOURCE_DIR}/include
)

target_link_libraries(inertial_fusion_core
    PUBLIC
        Eigen3::Eigen
)

target_compile_options(inertial_fusion_core
    PRIVATE
        -Wall
        -Wextra
        -Wpedantic
)

# ========================================
# Testing
# ========================================

include(CTest)

if(BUILD_TESTING)

    # ====================================
    # Test Framework
    # ====================================

    add_library(test_framework STATIC
        tests/framework/TestRunner.cpp
        tests/framework/TestRunner.h
    )

    target_include_directories(test_framework
        PUBLIC
            ${CMAKE_CURRENT_SOURCE_DIR}/tests
    )

    target_link_libraries(test_framework
        PUBLIC
            Eigen3::Eigen
    )

    target_compile_options(test_framework
        PRIVATE
            -Wall
            -Wextra
            -Wpedantic
    )

    # ====================================
    # Environment Rotation Test
    # ====================================

    add_executable(test_env_rotation
        tests/test_env_rotation.cpp
    )

    target_link_libraries(test_env_rotation
        PRIVATE
            inertial_fusion_core
    )

    add_test(
        NAME test_env_rotation
        COMMAND test_env_rotation
    )
    # Test Framework Self-Test
    add_executable(test_framework_self
        tests/test_framework.cpp
    )

    target_link_libraries(test_framework_self
        PRIVATE
            test_framework
    )

    add_test(
        NAME test_framework_self
        COMMAND test_framework_self
    )
    # ====================================
    # Rotation Test
    # ====================================

    add_executable(test_rotation
        tests/test_rotation.cpp
    )

    target_link_libraries(test_rotation
        PRIVATE
            inertial_fusion_core
            test_framework
    )

    add_test(
        NAME test_rotation
        COMMAND test_rotation
    )

    # ====================================
    # Quaternion Test
    # ====================================

    add_executable(test_quaternion
        tests/test_quaternion.cpp
    )

    target_link_libraries(test_quaternion
        PRIVATE
            inertial_fusion_core
            test_framework
    )

    add_test(
        NAME test_quaternion
        COMMAND test_quaternion
    )

    # ====================================
    # SO3 Test
    # ====================================

    add_executable(test_so3
        tests/test_so3.cpp
    )

    target_link_libraries(test_so3
        PRIVATE
            inertial_fusion_core
            test_framework
    )

    add_test(
        NAME test_so3
        COMMAND test_so3
    )

    # ====================================
    # Imu Adapter Test
    # ====================================

    add_executable(test_imu_adapter
        tests/test_imu_adapter.cpp
    )

    target_link_libraries(test_imu_adapter
        PRIVATE
            inertial_fusion_core
            test_framework
    )

    add_test(
        NAME test_imu_adapter
        COMMAND test_imu_adapter
    )

    # ====================================
    # Imu Reader Test
    # ====================================

    add_executable(test_imu_reader
        tests/test_imu_reader.cpp
    )

    target_link_libraries(test_imu_reader
        PRIVATE
            inertial_fusion_core
            test_framework
    )

    add_test(
        NAME test_imu_reader
        COMMAND test_imu_reader
    )

    # ====================================
    # Gnss Reader Test
    # ====================================

    add_executable(test_gnss_reader
        tests/test_gnss_reader.cpp
    )

    target_link_libraries(test_gnss_reader
        PRIVATE
            inertial_fusion_core
            test_framework
    )

    add_test(
        NAME test_gnss_reader
        COMMAND test_gnss_reader
    )

    # ====================================
    # Reference Reader Test
    # ====================================

    add_executable(test_reference_reader
        tests/test_reference_reader.cpp
    )

    target_link_libraries(test_reference_reader
        PRIVATE
            inertial_fusion_core
            test_framework
    )

    add_test(
        NAME test_reference_reader
        COMMAND test_reference_reader
    )
    # ====================================
    # Imu Model Test
    # ====================================

    add_executable(test_imu_model
        tests/test_imu_model.cpp
    )

    target_link_libraries(test_imu_model
        PRIVATE
            inertial_fusion_core
            test_framework
    )

    add_test(
        NAME test_imu_model
        COMMAND test_imu_model
    )

    # ====================================
    # Static Detector Test
    # ====================================

    add_executable(test_static_detector
        tests/test_static_detector.cpp
    )

    target_link_libraries(test_static_detector
        PRIVATE
            inertial_fusion_core
            test_framework
    )

    add_test(
        NAME test_static_detector
        COMMAND test_static_detector
    )

    # ====================================
    # Gyro Bias Estimator Test
    # ====================================

    add_executable(test_gyro_bias_estimator
        tests/test_gyro_bias_estimator.cpp
    )

    target_link_libraries(test_gyro_bias_estimator
        PRIVATE
            inertial_fusion_core
            test_framework
    )

    add_test(
        NAME test_gyro_bias_estimator
        COMMAND test_gyro_bias_estimator
    )

    # ====================================
    # Gyro Bias Replay Test
    # ====================================

    add_executable(test_gyro_bias_replay
        tests/test_gyro_bias_replay.cpp
    )

    target_link_libraries(test_gyro_bias_replay
        PRIVATE
            inertial_fusion_core
            test_framework
    )

    add_test(
        NAME test_gyro_bias_replay
        COMMAND test_gyro_bias_replay
    )

    add_executable(test_initial_attitude
        tests/test_initial_attitude.cpp
    )

    target_link_libraries(test_initial_attitude
        PRIVATE
            inertial_fusion_core
            test_framework
        )

    add_test(
        NAME test_initial_attitude
        COMMAND test_initial_attitude
    )
endif()
