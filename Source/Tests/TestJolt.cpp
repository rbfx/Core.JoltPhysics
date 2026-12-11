// Copyright (c) 2026 the rbfx project.
// This work is licensed under the terms of the MIT license.
// For a copy, see <https://opensource.org/licenses/MIT> or the accompanying LICENSE file.

#include "Urho3D/Physics/PhysicsUtils.h"
#include "Urho3D/Physics/PhysicsWorld.h"
#include "Urho3D/Physics/RigidBody.h"

#include "TestCommon.h"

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

TEST_CASE("A body falls in a plugin physics world", "[jolt]")
{
    // The test uses only plugin objects, so the executable needs no Jolt symbols.
    auto context = Tests::MakePhysicsTestContext();
    auto scene = MakeShared<Scene>(context);
    auto* world = scene->CreateComponent<PhysicsWorld>();
    RigidBody* box = Tests::CreateBox(scene, Vector3(0.0f, 10.0f, 0.0f), Vector3::ONE, 1.0f);

    Tests::StepPhysics(world, 30);
    CHECK(box->GetNode()->GetWorldPosition().y_ < 10.0f);
}
