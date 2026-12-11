# Copyright (c) 2026 the rbfx project.
# This work is licensed under the terms of the MIT license.
# For a copy, see <https://opensource.org/licenses/MIT> or the accompanying LICENSE file.

add_executable (Tests.Jolt
    TestCommon.h
    TestMain.cpp
    TestJolt.cpp
    TestWorld.cpp
    TestShapes.cpp
    TestConstraint.cpp
    TestCharacter.cpp
    TestVehicle.cpp
    TestEvents.cpp
    TestContactHooks.cpp
    TestEngineHooks.cpp
    Replica/CommonUtils.cpp
    Replica/NetworkUtils.cpp
    Replica/SceneUtils.cpp
    Replica/PredictedKinematicController.cpp
    Replica/PhysicsTickSynchronizer.cpp
)
target_link_libraries (Tests.Jolt PRIVATE Plugin.Core.JoltPhysics catch2)
target_compile_features (Tests.Jolt PRIVATE cxx_std_17)

add_test (NAME Tests.Jolt COMMAND Tests.Jolt)
