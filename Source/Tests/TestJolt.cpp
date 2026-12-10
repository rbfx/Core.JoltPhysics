// Copyright (c) 2026 the rbfx project.
// This work is licensed under the terms of the MIT license.
// For a copy, see <https://opensource.org/licenses/MIT> or the accompanying LICENSE file.

#include "Urho3D/Physics/PhysicsUtils.h"

#include <Jolt/Core/Factory.h>
#include <Jolt/Core/JobSystemSingleThreaded.h>
#include <Jolt/Core/TempAllocator.h>
#include <Jolt/Physics/Body/BodyCreationSettings.h>
#include <Jolt/Physics/Collision/BroadPhase/BroadPhaseLayerInterfaceTable.h>
#include <Jolt/Physics/Collision/BroadPhase/ObjectVsBroadPhaseLayerFilterTable.h>
#include <Jolt/Physics/Collision/ObjectLayerPairFilterTable.h>
#include <Jolt/Physics/Collision/Shape/SphereShape.h>
#include <Jolt/Physics/PhysicsSystem.h>
#include <Jolt/RegisterTypes.h>

#include <catch2/catch_amalgamated.hpp>

using namespace Urho3D;

TEST_CASE("Math types convert between rbfx and Jolt", "[jolt]")
{
    const JPH::Quat rotation = ToJoltQuat(Quaternion(0.5f, 0.1f, 0.2f, 0.3f));
    CHECK(rotation.GetW() == 0.5f);
    CHECK(rotation.GetX() == 0.1f);
    CHECK(ToQuaternion(rotation) == Quaternion(0.5f, 0.1f, 0.2f, 0.3f));
    CHECK(ToVector3(ToJoltVec3(Vector3(1.0f, 2.0f, 3.0f))) == Vector3(1.0f, 2.0f, 3.0f));
}

TEST_CASE("A sphere falls in a Jolt physics system", "[jolt]")
{
    JPH::RegisterDefaultAllocator();
    JPH::Factory factory;
    JPH::Factory::sInstance = &factory;
    JPH::RegisterTypes();

    {
        JPH::BroadPhaseLayerInterfaceTable layers(1, 1);
        layers.MapObjectToBroadPhaseLayer(0, JPH::BroadPhaseLayer(0));
        JPH::ObjectLayerPairFilterTable pairFilter(1);
        pairFilter.EnableCollision(0, 0);
        JPH::ObjectVsBroadPhaseLayerFilterTable broadPhaseFilter(layers, 1, pairFilter, 1);

        JPH::PhysicsSystem system;
        system.Init(16, 0, 16, 16, layers, broadPhaseFilter, pairFilter);

        JPH::BodyInterface& bodies = system.GetBodyInterface();
        const JPH::BodyCreationSettings settings(new JPH::SphereShape(0.5f), JPH::RVec3(0.0f, 10.0f, 0.0f),
            JPH::Quat::sIdentity(), JPH::EMotionType::Dynamic, 0);
        const JPH::BodyID sphere = bodies.CreateAndAddBody(settings, JPH::EActivation::Activate);
        REQUIRE_FALSE(sphere.IsInvalid());

        JPH::TempAllocatorImpl allocator(1024 * 1024);
        JPH::JobSystemSingleThreaded jobs(JPH::cMaxPhysicsJobs);
        CHECK(system.Update(1.0f / 60.0f, 1, &allocator, &jobs) == JPH::EPhysicsUpdateError::None);
        CHECK(bodies.GetPosition(sphere).GetY() < 10.0f);

        bodies.RemoveBody(sphere);
        bodies.DestroyBody(sphere);
    }

    JPH::UnregisterTypes();
    JPH::Factory::sInstance = nullptr;
}
