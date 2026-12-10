// Copyright (c) 2026 the rbfx project.
// This work is licensed under the terms of the MIT license.
// For a copy, see <https://opensource.org/licenses/MIT> or the accompanying LICENSE file.

#include "TestCommon.h"

#include "Urho3D/Physics/CollisionShape.h"
#include "Urho3D/Physics/KinematicCharacterController.h"
#include "Urho3D/Physics/PhysicsEvents.h"
#include "Urho3D/Physics/RigidBody.h"

#include <catch2/catch_amalgamated.hpp>

using namespace Urho3D;

namespace
{

struct CharacterScene
{
    CharacterScene()
    {
        AddBox(Vector3(0.0f, -0.5f, 0.0f), Vector3(40.0f, 1.0f, 40.0f));
        node_ = scene_->CreateChild("Character");
        character_ = node_->CreateComponent<KinematicCharacterController>();
        world_ = scene_->GetComponent<PhysicsWorld>();
        StepPhysics(30);
    }

    RigidBody* AddBox(const Vector3& position, const Vector3& size)
    {
        Node* node = scene_->CreateChild("Box");
        node->SetPosition(position);
        auto body = node->CreateComponent<RigidBody>();
        node->CreateComponent<CollisionShape>()->SetBox(size);
        return body;
    }

    void StepPhysics(unsigned numFrames) { Tests::StepPhysics(scene_->GetComponent<PhysicsWorld>(), numFrames); }

    void Walk(unsigned numFrames)
    {
        for (unsigned i = 0; i < numFrames; ++i)
        {
            character_->SetWalkIncrement(Vector3(0.05f, 0.0f, 0.0f));
            StepPhysics(1);
        }
    }

    SharedPtr<Context> context_{Tests::MakePhysicsTestContext()};
    SharedPtr<Scene> scene_{MakeShared<Scene>(context_)};
    Node* node_{};
    KinematicCharacterController* character_{};
    PhysicsWorld* world_{};
};

} // namespace

TEST_CASE("A character stands, walks, jumps and lands", "[character]")
{
    CharacterScene s;
    CHECK(s.character_->OnGround());
    CHECK(s.node_->GetWorldPosition().y_ == Catch::Approx(0.0f).margin(0.1f));

    s.Walk(60);
    CHECK(s.node_->GetWorldPosition().x_ == Catch::Approx(3.0f).margin(0.3f));
    CHECK(s.character_->OnGround());

    s.character_->SetWalkIncrement(Vector3::ZERO);
    s.character_->Jump();
    CHECK_FALSE(s.character_->CanJump());
    s.StepPhysics(20);
    CHECK(s.node_->GetWorldPosition().y_ > 1.0f);
    s.StepPhysics(120);
    CHECK(s.character_->OnGround());
    CHECK(s.node_->GetWorldPosition().y_ == Catch::Approx(0.0f).margin(0.1f));

    // Teleport by the node
    s.node_->SetWorldPosition(Vector3(-5.0f, 3.0f, 0.0f));
    s.StepPhysics(120);
    CHECK(s.node_->GetWorldPosition().x_ == Catch::Approx(-5.0f).margin(0.1f));
    CHECK(s.node_->GetWorldPosition().y_ == Catch::Approx(0.0f).margin(0.1f));
}

TEST_CASE("A character climbs a low step only", "[character]")
{
    const float height = GENERATE(0.3f, 0.9f);
    CharacterScene s;
    s.AddBox(Vector3(4.0f, height * 0.5f, 0.0f), Vector3(4.0f, height, 4.0f));
    s.Walk(80);
    if (height < s.character_->GetStepHeight())
        CHECK(s.node_->GetWorldPosition().y_ == Catch::Approx(height).margin(0.1f));
    else
    {
        CHECK(s.node_->GetWorldPosition().y_ < 0.2f);
        CHECK(s.node_->GetWorldPosition().x_ < 2.0f);
    }
}

TEST_CASE("The layer mask of a character ignores a body", "[character]")
{
    CharacterScene s;
    RigidBody* wall = s.AddBox(Vector3(2.0f, 1.0f, 0.0f), Vector3(0.5f, 2.0f, 4.0f));
    wall->SetCollisionLayer(2);
    s.Walk(80);
    CHECK(s.node_->GetWorldPosition().x_ < 1.7f);

    s.character_->SetCollisionMask(0xffff & ~2u);
    s.Walk(80);
    CHECK(s.node_->GetWorldPosition().x_ > 3.0f);
}

TEST_CASE("A character reports triggers", "[character]")
{
    CharacterScene s;
    s.AddBox(Vector3(2.0f, 1.0f, 0.0f), Vector3(1.0f, 2.0f, 4.0f))->SetTrigger(true);

    unsigned numStarts = 0;
    unsigned numEnds = 0;
    s.character_->SubscribeToEvent(s.node_, E_NODECOLLISIONSTART, [&] { ++numStarts; });
    s.character_->SubscribeToEvent(s.node_, E_NODECOLLISIONEND, [&] { ++numEnds; });
    s.Walk(100);
    CHECK(numStarts == 1);
    CHECK(numEnds == 1);
}

TEST_CASE("A trigger handler can remove the character node", "[character]")
{
    CharacterScene s;
    s.AddBox(Vector3(2.0f, 1.0f, 0.0f), Vector3(1.0f, 2.0f, 4.0f))->SetTrigger(true);
    s.AddBox(Vector3(2.0f, 1.0f, 0.0f), Vector3(1.0f, 2.0f, 4.0f))->SetTrigger(true);

    unsigned numStarts = 0;
    const WeakPtr<KinematicCharacterController> character(s.character_);
    s.scene_->SubscribeToEvent(s.node_, E_NODECOLLISIONSTART, [&]
    {
        ++numStarts;
        s.node_->Remove();
    });
    for (unsigned i = 0; i < 100 && !character.Expired(); ++i)
        s.Walk(1);
    s.StepPhysics(5);
    CHECK(numStarts == 1);
    CHECK(character.Expired());
}

TEST_CASE("A settings change in each step does not stop the movement", "[character]")
{
    CharacterScene s;
    unsigned numSteps = 0;
    s.scene_->SubscribeToEvent(s.world_, E_PHYSICSPRESTEP, [&]
    {
        s.character_->SetGravity(Vector3(0.0f, ++numSteps % 2 ? -14.0f : -14.001f, 0.0f));
        s.character_->SetTrigger(numSteps % 2 == 0);
    });
    s.Walk(60);
    CHECK(s.node_->GetWorldPosition().x_ == Catch::Approx(3.0f).margin(0.3f));
}

TEST_CASE("A diagonal jump moves the character along the jump axis", "[character]")
{
    CharacterScene s;
    s.character_->Jump(Vector3(6.0f, 6.0f, 0.0f));
    s.StepPhysics(20);
    CHECK(s.node_->GetWorldPosition().x_ > 1.0f);
    CHECK(s.node_->GetWorldPosition().y_ > 1.0f);
}

TEST_CASE("The removal of a character, a world or a scene is safe", "[character]")
{
    CharacterScene s;
    SECTION("component")
    {
        s.node_->RemoveComponent<KinematicCharacterController>();
        s.StepPhysics(5);
    }
    SECTION("disable")
    {
        s.character_->SetEnabled(false);
        s.StepPhysics(5);
        s.character_->SetEnabled(true);
        s.StepPhysics(5);
        CHECK(s.character_->OnGround());
    }
    SECTION("world")
    {
        s.scene_->RemoveComponent<PhysicsWorld>();
        s.character_->SetHeight(2.0f);
        s.character_->SetTrigger(false);
        s.node_->RemoveComponent<KinematicCharacterController>();
    }
    SECTION("scene")
    {
        s.scene_ = nullptr;
    }
}

TEST_CASE("A dynamic body does not push a trigger character", "[character]")
{
    CharacterScene s;
    RigidBody* box = s.AddBox(Vector3(1.5f, 0.5f, 0.0f), Vector3::ONE);
    box->SetMass(10.0f);
    box->SetLinearVelocity(Vector3(-4.0f, 0.0f, 0.0f));
    s.StepPhysics(60);
    CHECK(box->GetNode()->GetWorldPosition().x_ < 0.7f);
    CHECK(s.node_->GetWorldPosition().x_ == Catch::Approx(0.0f).margin(0.05f));
}

TEST_CASE("A kinematic lift carries a trigger character", "[character]")
{
    CharacterScene s;
    RigidBody* lift = s.AddBox(Vector3(0.0f, -0.4f, 0.0f), Vector3(4.0f, 1.0f, 4.0f));
    lift->SetKinematic(true);
    lift->SetMass(1.0f);
    for (unsigned i = 0; i < 120; ++i)
    {
        lift->GetNode()->Translate(Vector3(0.0f, 0.02f, 0.0f));
        s.StepPhysics(1);
    }
    CHECK(s.node_->GetWorldPosition().y_ == Catch::Approx(2.5f).margin(0.1f));
}
