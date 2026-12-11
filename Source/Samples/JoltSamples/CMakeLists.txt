# Copyright (c) 2026 the rbfx project.
# This work is licensed under the terms of the MIT license.
# For a copy, see <https://opensource.org/licenses/MIT> or the accompanying LICENSE file.

file (GLOB_RECURSE SOURCE_FILES CONFIGURE_DEPENDS *.cpp *.h)
add_executable (JoltSamples ${SOURCE_FILES})
target_link_libraries (JoltSamples PRIVATE Plugin.Core.JoltPhysics)
target_include_directories (JoltSamples PRIVATE .)
target_compile_features (JoltSamples PRIVATE cxx_std_17)
# The resources of the samples are in the engine SDK.
target_compile_definitions (JoltSamples PRIVATE RBFXJOLT_RESOURCE_DIR="${Urho3D_PACKAGE_ROOT}/bin")
