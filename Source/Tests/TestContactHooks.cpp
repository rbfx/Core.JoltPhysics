// Copyright (c) 2026 the rbfx project.
// This work is licensed under the terms of the MIT license.
// For a copy, see <https://opensource.org/licenses/MIT> or the accompanying LICENSE file.

#include "TestCommon.h"

#include "Urho3D/Physics/Constraint.h"
#include "Urho3D/Physics/KinematicCharacterController.h"

#include <Jolt/Jolt.h>

#include <Jolt/Physics/Body/Body.h>
#include <Jolt/Physics/Character/CharacterVirtual.h>
#include <Jolt/Physics/Collision/ContactListener.h>
#include <Jolt/Physics/Constraints/Constraint.h>

#include <catch2/catch_amalgamated.hpp>

#include <atomic>

using namespace Urho3D;

namespace
{

class Receiver : public Object
{
    URHO3D_OBJECT(Receiver, Object);

public:
    using Object::Object;
};

RigidBody* CreateBox(Scene* scene, const Vector3& position, const Vector3& size, float mass)
{
    Node* node = scene->CreateChild("Box");
    node->SetWorldPosition(position);
    auto* body = node->CreateComponent<RigidBody>();
    body->SetMass(mass);
    node->CreateComponent<CollisionShape>()->SetBox(size);
    return body;
}

struct ContactScene
{
    ContactScene()
        : floor_(CreateBox(scene_, {0.0f, -0.5f, 0.0f}, {20.0f, 1.0f, 20.0f}, 0.0f))
        , box_(CreateBox(scene_, {0.0f, 0.6f, 0.0f}, Vector3::ONE, 1.0f))
    {
    }

    SharedPtr<Context> context_{Tests::MakePhysicsTestContext()};
    SharedPtr<Scene> scene_{MakeShared<Scene>(context_)};
    PhysicsWorld* world_{scene_->CreateComponent<PhysicsWorld>()};
    RigidBody* floor_;
    RigidBody* box_;
};

}

TEST_CASE("Contact settings surface velocity moves a resting box")
{
    ContactScene test;
    auto receiver = MakeShared<Receiver>(test.context_);
    test.world_->OnContactSettings.Subscribe(receiver.Get(),
        [](const JPH::Body& body1, const JPH::Body&, const JPH::ContactManifold&, JPH::ContactSettings& settings)
    {
        // The relative velocity is the surface velocity of body 2 minus that of body 1
        settings.mRelativeLinearSurfaceVelocity = JPH::Vec3(body1.IsStatic() ? -2.0f : 2.0f, 0.0f, 0.0f);
    });

    Tests::StepPhysics(test.world_, 60);

    CHECK(test.box_->GetLinearVelocity().x_ > 1.5f);
}

TEST_CASE("Contact validate rejects a body pair")
{
    ContactScene test;
    auto receiver = MakeShared<Receiver>(test.context_);
    test.world_->OnContactValidate.Subscribe(
        receiver.Get(), [](const JPH::Body&, const JPH::Body&, bool& accept) { accept = false; });

    Tests::StepPhysics(test.world_, 60);

    CHECK(test.box_->GetNode()->GetWorldPosition().y_ < -1.0f);
}

TEST_CASE("Contact signals skip expired and unsubscribed receivers")
{
    ContactScene test;
    std::atomic<unsigned> numExpired{};
    std::atomic<unsigned> numRemoved{};
    std::atomic<unsigned> numKept{};
    auto expired = MakeShared<Receiver>(test.context_);
    auto removed = MakeShared<Receiver>(test.context_);
    auto kept = MakeShared<Receiver>(test.context_);
    const auto count = [](std::atomic<unsigned>& counter)
    {
        return [&counter](const JPH::Body&, const JPH::Body&, bool&) { ++counter; };
    };
    test.world_->OnContactValidate.Subscribe(expired.Get(), count(numExpired));
    test.world_->OnContactValidate.Subscribe(removed.Get(), count(numRemoved));
    test.world_->OnContactValidate.Subscribe(kept.Get(), count(numKept));
    expired.Reset();
    test.world_->OnContactValidate.Unsubscribe(removed);

    Tests::StepPhysics(test.world_, 30);

    CHECK(numExpired == 0);
    CHECK(numRemoved == 0);
    CHECK(numKept > 0);
}

TEST_CASE("Contact validate does not see disabled constraint pairs")
{
    ContactScene test;
    auto* constraint = test.box_->GetNode()->CreateComponent<Constraint>();
    constraint->SetOtherBody(test.floor_);
    constraint->SetDisableCollision(true);
    // Remove the joint force, so only the collision decides the position
    constraint->GetConstraint()->SetEnabled(false);

    std::atomic<unsigned> numCalls{};
    auto receiver = MakeShared<Receiver>(test.context_);
    test.world_->OnContactValidate.Subscribe(receiver.Get(), [&](const JPH::Body&, const JPH::Body&, bool& accept)
    {
        ++numCalls;
        accept = true;
    });

    Tests::StepPhysics(test.world_, 60);

    CHECK(numCalls == 0);
    CHECK(test.box_->GetNode()->GetWorldPosition().y_ < -1.0f);
}

TEST_CASE("Character accessor returns the Jolt character while the controller is in the world")
{
    ContactScene test;
    auto* character = test.scene_->CreateChild("Character")->CreateComponent<KinematicCharacterController>();
    CHECK(character->GetCharacter() != nullptr);
    character->SetEnabled(false);
    CHECK(character->GetCharacter() == nullptr);
}
