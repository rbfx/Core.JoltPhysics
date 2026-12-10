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
