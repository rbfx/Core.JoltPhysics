# Copyright (c) 2026 the rbfx project.
# This work is licensed under the terms of the MIT license.
# For a copy, see <https://opensource.org/licenses/MIT> or the accompanying LICENSE file.

cmake_minimum_required(VERSION 3.21)

project(RbfxJolt LANGUAGES CXX)

# C++17 is required for this project.
set (CMAKE_CXX_STANDARD 17)

# Setup output directories and data links only for a standalone build.
# A parent project owns these settings when it uses this project as a subdirectory.
if (PROJECT_IS_TOP_LEVEL)
    set (CMAKE_ARCHIVE_OUTPUT_DIRECTORY ${CMAKE_BINARY_DIR}/lib)
    set (CMAKE_LIBRARY_OUTPUT_DIRECTORY ${CMAKE_BINARY_DIR}/bin)
    set (CMAKE_RUNTIME_OUTPUT_DIRECTORY ${CMAKE_BINARY_DIR}/bin)
endif ()

# A parent project can build the engine in-tree. Then the target already exists.
# A second find_package call would add the engine a second time.
if (NOT TARGET Urho3D)
    find_package(Urho3D REQUIRED)
endif ()

# The plugin replaces the builtin physics. The two cannot exist together.
if (EXISTS "${Urho3D_PACKAGE_ROOT}/include/Urho3D/Physics/PhysicsWorld.h")
    message(FATAL_ERROR "The engine at ${Urho3D_PACKAGE_ROOT} has builtin physics. "
        "Build the engine with URHO3D_PHYSICS=OFF.")
endif ()

if (PROJECT_IS_TOP_LEVEL)
    create_symlink(${Urho3D_PACKAGE_ROOT}/bin/CoreData ${CMAKE_BINARY_DIR}/../CoreData)
    create_symlink(${Urho3D_PACKAGE_ROOT}/bin/Data ${CMAKE_BINARY_DIR}/../Data)
    create_symlink(${Urho3D_PACKAGE_ROOT}/bin/EditorData ${CMAKE_BINARY_DIR}/../EditorData)
endif ()

# Jolt tests.
option (RBFXJOLT_TESTING "Build Jolt tests" ${PROJECT_IS_TOP_LEVEL})

# Jolt samples.
option (RBFXJOLT_SAMPLES "Build Jolt samples" ${PROJECT_IS_TOP_LEVEL})

# Jolt settings. Jolt is a static library inside the plugin.
foreach (setting
        JPH_BUILD_SHARED_LIBS=OFF
        CMAKE_POSITION_INDEPENDENT_CODE=ON
        DOUBLE_PRECISION=OFF
        CPP_RTTI_ENABLED=ON
        CPP_EXCEPTIONS_ENABLED=ON
        OVERRIDE_CXX_FLAGS=OFF
        INTERPROCEDURAL_OPTIMIZATION=OFF
        ENABLE_ALL_WARNINGS=OFF
        FLOATING_POINT_EXCEPTIONS_ENABLED=OFF
        ENABLE_INSTALL=OFF
        ENABLE_OBJECT_STREAM=OFF
        DEBUG_RENDERER_IN_DEBUG_AND_RELEASE=ON
        DEBUG_RENDERER_IN_DISTRIBUTION=ON
        PROFILER_IN_DEBUG_AND_RELEASE=OFF
        PROFILER_IN_DISTRIBUTION=OFF
        USE_AVX=OFF
        USE_AVX2=OFF
        USE_AVX512=OFF
        USE_LZCNT=OFF
        USE_TZCNT=OFF
        USE_F16C=OFF
        USE_FMADD=OFF
        JPH_USE_DX12=OFF
        JPH_USE_VK=OFF
        JPH_USE_MTL=OFF
        JPH_USE_CPU_COMPUTE=OFF)
    string (REPLACE "=" ";" setting ${setting})
    list (GET setting 0 name)
    list (GET setting 1 value)
    set (${name} ${value} CACHE BOOL "Jolt setting of rbfx-jolt")
endforeach ()
add_subdirectory (Source/ThirdParty/JoltPhysics/Build EXCLUDE_FROM_ALL)

# Jolt plugin.
add_subdirectory (Source/Urho3D/Physics)

if (RBFXJOLT_TESTING AND NOT EMSCRIPTEN AND NOT MOBILE AND NOT UWP AND NOT IOS)
    enable_testing ()
    add_subdirectory (Source/Tests)
endif ()

if (RBFXJOLT_SAMPLES)
    add_subdirectory (Source/Samples/JoltDemo)
    add_subdirectory (Source/Samples/JoltSamples)
endif ()
