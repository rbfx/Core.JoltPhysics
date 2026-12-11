// Copyright (c) 2026 the rbfx project.
// This work is licensed under the terms of the MIT license.
// For a copy, see <https://opensource.org/licenses/MIT> or the accompanying LICENSE file.

#include "TestCommon.h"

#include "Urho3D/Physics/CollisionShape.h"
#include "Urho3D/Physics/PhysicsEvents.h"
#include "Urho3D/Physics/RigidBody.h"
#include "Urho3D/Physics/TriggerAnimator.h"

#include <Urho3D/IO/MemoryBuffer.h>

#include <catch2/catch_amalgamated.hpp>

using namespace Urho3D;
using Tests::CreateBox;

namespace
{

/// Records the physics collision events as text.
class EventLog : public Object
{
    URHO3D_OBJECT(EventLog, Object);

public:
    EventLog(Context* context, PhysicsWorld* world)
        : Object(context)
    {
        SubscribeToEvent(world, E_PHYSICSCOLLISIONSTART, [this](VariantMap& data) { Add("start", data); });
        SubscribeToEvent(world, E_PHYSICSCOLLISION, [this](VariantMap& data) { Add("stay", data); });
        SubscribeToEvent(world, E_PHYSICSCOLLISIONEND, [this](VariantMap& data) { Add("end", data); });
    }

    unsigned Count(const ea::string& type) const
    {
        unsigned count = 0;
        for (const ea::string& line : lines_)
            count += line.starts_with(type + " ") ? 1 : 0;
        return count;
    }

    ea::vector<ea::string> lines_;
    bool trigger_{};

private:
    void Add(const char* type, VariantMap& data)
    {
        using namespace PhysicsCollision;
        trigger_ = data[P_TRIGGER].GetBool();
        ea::string line = ea::string(type) + " " + static_cast<Node*>(data[P_NODEA].GetPtr())->GetName() + " "
            + static_cast<Node*>(data[P_NODEB].GetPtr())->GetName();
        if (ea::string(type) != "end")
        {
            MemoryBuffer contacts(data[P_CONTACTS].GetBuffer());
            while (!contacts.IsEof())
            {
                line += " " + contacts.ReadVector3().ToString() + " " + contacts.ReadVector3().ToString();
                line += " " + ea::to_string(contacts.ReadFloat()) + " " + ea::to_string(contacts.ReadFloat());
            }
        }
        lines_.push_back(line);
    }
};

ea::vector<ea::string> RunFallingBoxes()
{
    auto context = Tests::MakePhysicsTestContext();
    auto scene = MakeShared<Scene>(context);
    auto* world = scene->CreateComponent<PhysicsWorld>();
    EventLog log(context, world);

    CreateBox(scene, "Ground", Vector3::ZERO, Vector3(20.0f, 1.0f, 20.0f), 0.0f);
    ea::vector<RigidBody*> boxes;
    for (int i = 0; i < 8; ++i)
        boxes.push_back(CreateBox(scene, "Box" + ea::to_string(i), Vector3(1.5f * i - 6.0f, 1.5f, 0.0f), Vector3::ONE, 1.0f));

    Tests::StepPhysics(world, 40);
    for (RigidBody* box : boxes)
        box->SetPosition(box->GetPosition() + Vector3(0.0f, 5.0f, 0.0f));
    Tests::StepPhysics(world, 2);
    return log.lines_;
}

/// Counts the enter and exit calls.
class CountingAnimator : public TriggerAnimator
{
    URHO3D_OBJECT(CountingAnimator, TriggerAnimator);

public:
    using TriggerAnimator::TriggerAnimator;
    void OnEnter() override { ++enters_; }
    void OnExit() override { ++exits_; }
    unsigned enters_{};
    unsigned exits_{};
};

} // namespace

TEST_CASE("Collision events arrive in the same order on each run", "[events]")
{
    const ea::vector<ea::string> first = RunFallingBoxes();

    unsigned numStarts = 0;
    unsigned numStays = 0;
    unsigned numEnds = 0;
    for (const ea::string& line : first)
    {
        numStarts += line.starts_with("start ") ? 1 : 0;
        numStays += line.starts_with("stay ") ? 1 : 0;
        numEnds += line.starts_with("end ") ? 1 : 0;
    }
    CHECK(numStarts >= 8);
    CHECK(numStays > numStarts);
    CHECK(numEnds >= 8);

    for (int i = 1; i < 10; ++i)
        CHECK(RunFallingBoxes() == first);
}

TEST_CASE("A node receives collision events with the normal towards it", "[events]")
{
    auto context = Tests::MakePhysicsTestContext();
    auto scene = MakeShared<Scene>(context);
    auto* world = scene->CreateComponent<PhysicsWorld>();

    RigidBody* ground = CreateBox(scene, "Ground", Vector3::ZERO, Vector3(10.0f, 1.0f, 10.0f), 0.0f);
    RigidBody* box = CreateBox(scene, "Box", Vector3(0.0f, 1.05f, 0.0f), Vector3::ONE, 1.0f);

    EventLog receiver(context, world);
    Vector3 boxNormal;
    Vector3 groundNormal;
    const auto readNormal = [](VariantMap& data)
    {
        MemoryBuffer contacts(data[NodeCollision::P_CONTACTS].GetBuffer());
        contacts.ReadVector3();
        return contacts.ReadVector3();
    };
    receiver.SubscribeToEvent(box->GetNode(), E_NODECOLLISION, [&](VariantMap& data) { boxNormal = readNormal(data); });
    receiver.SubscribeToEvent(
        ground->GetNode(), E_NODECOLLISION, [&](VariantMap& data) { groundNormal = readNormal(data); });

    Tests::StepPhysics(world, 20);
    CHECK(boxNormal.Equals(Vector3::UP, 0.01f));
    CHECK(groundNormal.Equals(Vector3::DOWN, 0.01f));

    ea::vector<RigidBody*> colliding;
    box->GetCollidingBodies(colliding);
    CHECK(colliding == ea::vector<RigidBody*>{ground});
}

TEST_CASE("A trigger sends events with the trigger flag", "[events]")
{
    const bool kinematic = GENERATE(false, true);

    auto context = Tests::MakePhysicsTestContext();
    auto scene = MakeShared<Scene>(context);
    auto* world = scene->CreateComponent<PhysicsWorld>();
    EventLog log(context, world);

    CreateBox(scene, "Trigger", Vector3::ZERO, Vector3::ONE, 0.0f)->SetTrigger(true);
    RigidBody* box = CreateBox(scene, "Box", Vector3::ZERO, Vector3::ONE, 1.0f);
    box->SetKinematic(kinematic);
    box->SetUseGravity(false);

    Tests::StepPhysics(world, 2);
    CHECK(log.Count("start") == 1);
    CHECK(log.trigger_);
}

TEST_CASE("A handler that removes a body does not crash", "[events]")
{
    auto context = Tests::MakePhysicsTestContext();
    auto scene = MakeShared<Scene>(context);
    auto* world = scene->CreateComponent<PhysicsWorld>();
    EventLog log(context, world);

    CreateBox(scene, "Ground", Vector3::ZERO, Vector3(10.0f, 1.0f, 10.0f), 0.0f);
    Node* boxNode = CreateBox(scene, "Box", Vector3(0.0f, 1.0f, 0.0f), Vector3::ONE, 1.0f)->GetNode();
    CreateBox(scene, "Other", Vector3(2.0f, 1.0f, 0.0f), Vector3::ONE, 1.0f);

    EventLog remover(context, world);
    remover.SubscribeToEvent(boxNode, E_NODECOLLISION, [boxNode](VariantMap&) { boxNode->Remove(); });

    Tests::StepPhysics(world, 20);
    CHECK(scene->GetChild("Box") == nullptr);
    CHECK(log.Count("start") == 2);
}

TEST_CASE("A pair that falls asleep sends no end event", "[events]")
{
    const CollisionEventMode mode = GENERATE(COLLISION_ACTIVE, COLLISION_ALWAYS);

    auto context = Tests::MakePhysicsTestContext();
    auto scene = MakeShared<Scene>(context);
    auto* world = scene->CreateComponent<PhysicsWorld>();
    EventLog log(context, world);

    RigidBody* ground = CreateBox(scene, "Ground", Vector3::ZERO, Vector3(10.0f, 1.0f, 10.0f), 0.0f);
    RigidBody* box = CreateBox(scene, "Box", Vector3(0.0f, 1.0f, 0.0f), Vector3::ONE, 1.0f);
    box->SetCollisionEventMode(mode);

    Tests::StepPhysics(world, 300);
    REQUIRE_FALSE(box->IsActive());
    const unsigned numStays = log.Count("stay");
    Tests::StepPhysics(world, 10);
    CHECK(log.Count("start") == 1);
    CHECK(log.Count("end") == 0);
    CHECK(log.Count("stay") == numStays + (mode == COLLISION_ALWAYS ? 10 : 0));

    if (mode == COLLISION_ALWAYS)
    {
        ground->SetEnabled(false);
        Tests::StepPhysics(world, 1);
        CHECK(log.Count("end") == 1);
    }
}

TEST_CASE("A sleeping pair ends once when the floor changes", "[events]")
{
    const int change = GENERATE(0, 1, 2);

    auto context = Tests::MakePhysicsTestContext();
    auto scene = MakeShared<Scene>(context);
    auto* world = scene->CreateComponent<PhysicsWorld>();
    EventLog log(context, world);

    RigidBody* ground = CreateBox(scene, "Ground", Vector3::ZERO, Vector3(10.0f, 1.0f, 10.0f), 0.0f);
    RigidBody* box = CreateBox(scene, "Box", Vector3(0.0f, 1.0f, 0.0f), Vector3::ONE, 1.0f);
    box->SetCollisionEventMode(COLLISION_ALWAYS);

    Tests::StepPhysics(world, 300);
    REQUIRE_FALSE(box->IsActive());

    if (change == 0)
        ground->GetNode()->SetPosition(Vector3(100.0f, 0.0f, 0.0f));
    else if (change == 1)
        ground->SetCollisionMask(0);
    else
        ground->GetNode()->GetComponent<CollisionShape>()->SetEnabled(false);
    Tests::StepPhysics(world, 10);

    CHECK_FALSE(box->IsActive());
    CHECK(log.Count("end") == 1);
}

TEST_CASE("A body with all axes locked touches a static body", "[events]")
{
    auto context = Tests::MakePhysicsTestContext();
    auto scene = MakeShared<Scene>(context);
    auto* world = scene->CreateComponent<PhysicsWorld>();
    EventLog log(context, world);

    CreateBox(scene, "Ground", Vector3::ZERO, Vector3::ONE, 0.0f);
    RigidBody* box = CreateBox(scene, "Box", Vector3(0.0f, 0.9f, 0.0f), Vector3::ONE, 1.0f);
    box->SetLinearFactor(Vector3::ZERO);
    box->SetAngularFactor(Vector3::ZERO);

    Tests::StepPhysics(world, 2);
    CHECK(log.Count("start") == 1);
}

TEST_CASE("A falling box reports its contact impulse", "[events]")
{
    auto context = Tests::MakePhysicsTestContext();
    auto scene = MakeShared<Scene>(context);
    auto* world = scene->CreateComponent<PhysicsWorld>();
    world->SetGravity(Vector3::ZERO);

    CreateBox(scene, "Ground", Vector3::ZERO, Vector3(10.0f, 1.0f, 10.0f), 0.0f);
    RigidBody* box = CreateBox(scene, "Box", Vector3(0.0f, 1.05f, 0.0f), Vector3::ONE, 1.0f);
    box->SetLinearVelocity(Vector3(0.0f, -5.0f, 0.0f));

    EventLog receiver(context, world);
    ea::vector<float> impulses;
    receiver.SubscribeToEvent(world, E_PHYSICSCOLLISIONSTART, [&impulses](VariantMap& data)
    {
        MemoryBuffer contacts(data[PhysicsCollision::P_CONTACTS].GetBuffer());
        float total = 0.0f;
        while (!contacts.IsEof())
        {
            contacts.ReadVector3();
            contacts.ReadVector3();
            contacts.ReadFloat();
            total += contacts.ReadFloat();
        }
        impulses.push_back(total);
    });

    Tests::StepPhysics(world, 5);
    REQUIRE(!impulses.empty());
    CHECK(impulses[0] == Catch::Approx(5.0f).margin(0.5f));
}

/// Roll a ball on a floor with the same rolling friction and return its final speed.
static float RollBall(float rollingFriction)
{
    auto context = Tests::MakePhysicsTestContext();
    auto scene = MakeShared<Scene>(context);
    auto* world = scene->CreateComponent<PhysicsWorld>();

    RigidBody* floor = CreateBox(scene, "Floor", Vector3::ZERO, Vector3(200.0f, 1.0f, 10.0f), 0.0f);
    RigidBody* ball = CreateBox(scene, "Ball", Vector3(0.0f, 1.0f, 0.0f), Vector3::ONE, 1.0f);
    ball->GetNode()->GetComponent<CollisionShape>()->SetSphere(1.0f);
    for (RigidBody* body : {floor, ball})
        body->SetRollingFriction(rollingFriction);
    ball->SetLinearVelocity(Vector3(3.0f, 0.0f, 0.0f));

    Tests::StepPhysics(world, 600);
    return ball->GetLinearVelocity().Length();
}

TEST_CASE("Rolling friction keeps the spin about the contact normal", "[events]")
{
    auto context = Tests::MakePhysicsTestContext();
    auto scene = MakeShared<Scene>(context);
    auto* world = scene->CreateComponent<PhysicsWorld>();

    RigidBody* floor = CreateBox(scene, "Floor", Vector3::ZERO, Vector3(10.0f, 1.0f, 10.0f), 0.0f);
    RigidBody* ball = CreateBox(scene, "Ball", Vector3(0.0f, 1.0f, 0.0f), Vector3::ONE, 1.0f);
    ball->GetNode()->GetComponent<CollisionShape>()->SetSphere(1.0f);
    floor->SetRollingFriction(0.2f);
    ball->SetRollingFriction(0.2f);
    ball->SetAngularVelocity(Vector3(0.0f, 5.0f, 0.0f));

    Tests::StepPhysics(world, 120);
    CHECK(ball->GetAngularVelocity().y_ == Catch::Approx(5.0f).margin(0.1f));
}

TEST_CASE("Rolling friction stops a rolling ball", "[events]")
{
    CHECK(RollBall(0.2f) < 0.05f);
    CHECK(RollBall(0.0f) > 1.0f);
}

TEST_CASE("A resting kinematic body continues to send trigger contacts", "[events]")
{
    auto context = Tests::MakePhysicsTestContext();
    auto scene = MakeShared<Scene>(context);
    auto* world = scene->CreateComponent<PhysicsWorld>();
    EventLog log(context, world);

    CreateBox(scene, "Trigger", Vector3::ZERO, Vector3::ONE, 0.0f)->SetTrigger(true);
    CreateBox(scene, "Box", Vector3::ZERO, Vector3::ONE, 1.0f)->SetKinematic(true);

    Tests::StepPhysics(world, 300);
    const unsigned numContacts = log.Count("stay");
    Tests::StepPhysics(world, 10);
    CHECK(log.Count("stay") >= numContacts + 9);
    CHECK(log.Count("end") == 0);
}

TEST_CASE("A trigger animator exits when the node inside is removed", "[events]")
{
    auto context = Tests::MakePhysicsTestContext();
    auto scene = MakeShared<Scene>(context);
    auto* world = scene->CreateComponent<PhysicsWorld>();

    Node* triggerNode = CreateBox(scene, "Trigger", Vector3::ZERO, Vector3::ONE, 0.0f)->GetNode();
    triggerNode->GetComponent<RigidBody>()->SetTrigger(true);
    context->RegisterFactory<CountingAnimator>();
    auto* animator = triggerNode->CreateComponent<CountingAnimator>();
    CreateBox(scene, "Box", Vector3::ZERO, Vector3::ONE, 1.0f)->SetUseGravity(false);

    Tests::StepPhysics(world, 2);
    REQUIRE(animator->enters_ == 1);

    // A removed node sends no usable end event, as the character controller does.
    scene->GetChild("Box")->Remove();
    VariantMap data;
    data[NodeCollisionEnd::P_OTHERNODE] = static_cast<void*>(nullptr);
    triggerNode->SendEvent(E_NODECOLLISIONEND, data);
    CHECK(animator->exits_ == 1);
}
