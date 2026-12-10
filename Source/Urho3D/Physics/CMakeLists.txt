# Copyright (c) 2026 the rbfx project.
# This work is licensed under the terms of the MIT license.
# For a copy, see <https://opensource.org/licenses/MIT> or the accompanying LICENSE file.

# The other source files in this directory still use Bullet. They are not compiled yet.
set (SOURCE_FILES
    _Plugin.cpp
    _Plugin.h
    PhysicsDefs.h
    PhysicsEvents.h
    PhysicsUtils.h
)

add_plugin (Plugin.Jolt "${SOURCE_FILES}")

target_include_directories (Plugin.Jolt PUBLIC $<BUILD_INTERFACE:${RbfxJolt_SOURCE_DIR}/Source>)
target_compile_features (Plugin.Jolt PUBLIC cxx_std_17)
target_link_libraries (Plugin.Jolt PUBLIC Urho3D Jolt)
