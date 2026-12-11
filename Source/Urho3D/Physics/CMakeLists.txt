# Copyright (c) 2026 the rbfx project.
# This work is licensed under the terms of the MIT license.
# For a copy, see <https://opensource.org/licenses/MIT> or the accompanying LICENSE file.

set (SOURCE_FILES
    _Plugin.cpp
    _Plugin.h
    CollisionGeometryDataCache.cpp
    CollisionGeometryDataCache.h
    CollisionShape.cpp
    CollisionShape.h
    Constraint.cpp
    Constraint.h
    KinematicCharacterController.cpp
    KinematicCharacterController.h
    PhysicsDefs.h
    PhysicsEvents.h
    PhysicsUtils.h
    PhysicsWorld.cpp
    PhysicsWorld.h
    PredictedKinematicController.cpp
    PredictedKinematicController.h
    RaycastVehicle.cpp
    RaycastVehicle.h
    RaycastVehicleWheel.cpp
    RaycastVehicleWheel.h
    RigidBody.cpp
    RigidBody.h
    TriggerAnimator.cpp
    TriggerAnimator.h
)

add_plugin (Plugin.Core.JoltPhysics "${SOURCE_FILES}")

target_include_directories (Plugin.Core.JoltPhysics PUBLIC $<BUILD_INTERFACE:${RbfxJolt_SOURCE_DIR}/Source>)
target_compile_features (Plugin.Core.JoltPhysics PUBLIC cxx_std_17)
target_link_libraries (Plugin.Core.JoltPhysics PUBLIC Urho3D Jolt)
