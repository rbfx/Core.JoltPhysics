// Copyright (c) 2026 the rbfx project.
// This work is licensed under the terms of the MIT license.
// For a copy, see <https://opensource.org/licenses/MIT> or the accompanying LICENSE file.

#include "TestCommon.h"

#include "Urho3D/Physics/CollisionShape.h"
#include "Urho3D/Physics/KinematicCharacterController.h"
#include "Urho3D/Physics/PhysicsEvents.h"
#include "Urho3D/Physics/RigidBody.h"

#include <Urho3D/IO/IOEvents.h>
#include <Urho3D/IO/Log.h>
#include <Urho3D/IO/MemoryBuffer.h>
#include <Urho3D/IO/VectorBuffer.h>
#include <Urho3D/Math/Ray.h>
#include <Urho3D/Scene/LogicComponent.h>

#include <Jolt/Jolt.h>
#include <Jolt/Physics/Body/Body.h>
#include <Jolt/Physics/Collision/Shape/BoxShape.h>

#include <catch2/catch_amalgamated.hpp>

using namespace Urho3D;
using Tests::CreateBox;

namespace
{

class StepCounter : public LogicComponent
{
    URHO3D_OBJECT(StepCounter, LogicComponent);

public:
    using LogicComponent::LogicComponent;
    void FixedUpdate(float timeStep) override { ++numFixedUpdates_; }
    void FixedPostUpdate(float timeStep) override { ++numFixedPostUpdates_; }

    unsigned numFixedUpdates_{};
    unsigned numFixedPostUpdates_{};
};

class Listener : public Object
{
    URHO3D_OBJECT(Listener, Object);

public:
    using Object::Object;
};

} // namespace

TEST_CASE("A box falls on a static box and comes to rest", "[world]")
{
    auto context = Tests::MakePhysicsTestContext();
    auto scene = MakeShared<Scene>(context);
    auto* world = scene->CreateComponent<PhysicsWorld>();

    CreateBox(scene, Vector3::ZERO, Vector3(10.0f, 1.0f, 10.0f), 0.0f);
    RigidBody* box = CreateBox(scene, Vector3(0.0f, 3.0f, 0.0f), Vector3::ONE, 1.0f);

    Tests::StepPhysics(world, 30);
    CHECK(box->GetNode()->GetWorldPosition().y_ < 3.0f);

    Tests::StepPhysics(world, 300);
    const Vector3 position = box->GetNode()->GetWorldPosition();
    CHECK(position.y_ == Catch::Approx(1.0f).margin(0.05f));
    CHECK(position.x_ == Catch::Approx(0.0f).margin(0.05f));
    CHECK(box->GetLinearVelocity().Length() < 0.05f);
    CHECK_FALSE(box->IsActive());
}

TEST_CASE("A raycast hits the box that matches the collision mask", "[world]")
{
    auto context = Tests::MakePhysicsTestContext();
    auto scene = MakeShared<Scene>(context);
    auto* world = scene->CreateComponent<PhysicsWorld>();

    RigidBody* ground = CreateBox(scene, Vector3::ZERO, Vector3(10.0f, 1.0f, 10.0f), 0.0f);
    ground->SetCollisionLayer(2);

    const Ray ray(Vector3(1.0f, 10.0f, 0.0f), Vector3::DOWN);
    PhysicsRaycastResult result;
    world->RaycastSingle(result, ray, 20.0f);
    REQUIRE(result.body_ == ground);
    CHECK(result.position_.Equals(Vector3(1.0f, 0.5f, 0.0f), 0.01f));
    CHECK(result.normal_.Equals(Vector3::UP, 0.01f));
    CHECK(result.distance_ == Catch::Approx(9.5f).margin(0.01f));

    world->RaycastSingle(result, ray, 20.0f, 1);
    CHECK(result.body_ == nullptr);

    ea::vector<PhysicsRaycastResult> results;
    world->Raycast(results, ray, 20.0f, 2);
    REQUIRE(results.size() == 1);
    CHECK(results[0].body_ == ground);

    world->SphereCast(result, ray, 0.5f, 20.0f);
    CHECK(result.body_ == ground);
    CHECK(result.distance_ == Catch::Approx(9.0f).margin(0.05f));

    ea::vector<RigidBody*> bodies;
    world->GetRigidBodies(bodies, Sphere(Vector3(0.0f, 1.0f, 0.0f), 0.6f));
    CHECK(bodies.size() == 1);
    world->GetRigidBodies(bodies, BoundingBox(Vector3(-1.0f, 2.0f, -1.0f), Vector3(1.0f, 3.0f, 1.0f)));
    CHECK(bodies.empty());
}

TEST_CASE("Parent and child bodies keep correct node transforms", "[world]")
{
    auto context = Tests::MakePhysicsTestContext();
    auto scene = MakeShared<Scene>(context);
    auto* world = scene->CreateComponent<PhysicsWorld>();
    world->SetInterpolation(false);

    RigidBody* parent = CreateBox(scene, Vector3(0.0f, 5.0f, 0.0f), Vector3::ONE, 1.0f);
    RigidBody* child = CreateBox(parent->GetNode(), Vector3(3.0f, 8.0f, 0.0f), Vector3::ONE, 1.0f);
    child->SetLinearVelocity(Vector3(1.0f, 0.0f, 0.0f));

    Tests::StepPhysics(world, 30);

    CHECK(parent->GetNode()->GetWorldPosition().Equals(parent->GetPosition(), 0.001f));
    CHECK(child->GetNode()->GetWorldPosition().Equals(child->GetPosition(), 0.001f));
    CHECK(child->GetNode()->GetWorldRotation().Equals(child->GetRotation(), 0.001f));
    CHECK(parent->GetPosition().y_ < 5.0f);
    CHECK(child->GetPosition().x_ > 3.2f);
}

TEST_CASE("A physics scene saves to XML and loads with equal attributes", "[world]")
{
    auto context = Tests::MakePhysicsTestContext();
    auto scene = MakeShared<Scene>(context);
    auto* world = scene->CreateComponent<PhysicsWorld>();
    world->SetGravity(Vector3(0.0f, -5.0f, 0.0f));
    world->SetFps(50);

    RigidBody* body = CreateBox(scene, Vector3(1.0f, 2.0f, 3.0f), Vector3::ONE, 2.0f);
    body->SetFriction(0.25f);
    body->SetRestitution(0.5f);
    body->SetLinearFactor(Vector3(1.0f, 0.0f, 1.0f));
    body->SetAngularDamping(0.3f);
    body->SetRollingFriction(0.1f);
    body->SetCollisionLayerAndMask(2, 5);
    body->SetGravityOverride(Vector3(0.0f, -1.0f, 0.0f));
    body->SetCcdRadius(0.2f);
    body->SetTrigger(true);
    auto* shape = body->GetNode()->GetComponent<CollisionShape>();
    shape->SetCapsule(0.5f, 2.0f, Vector3(0.0f, 1.0f, 0.0f));

    VectorBuffer buffer;
    REQUIRE(scene->SaveXML(buffer));

    auto loadedScene = MakeShared<Scene>(context);
    MemoryBuffer source(buffer);
    REQUIRE(loadedScene->LoadXML(source));

    auto compare = [](Serializable* expected, Serializable* actual)
    {
        REQUIRE(actual);
        const auto* attributes = expected->GetAttributes();
        REQUIRE(attributes);
        for (unsigned i = 0; i < attributes->size(); ++i)
        {
            INFO(expected->GetTypeName().c_str() << " attribute " << attributes->at(i).name_.c_str());
            CHECK(expected->GetAttribute(i) == actual->GetAttribute(i));
        }
    };

    compare(world, loadedScene->GetComponent<PhysicsWorld>());
    Node* loadedNode = loadedScene->GetChild("Box");
    REQUIRE(loadedNode);
    compare(body, loadedNode->GetComponent<RigidBody>());
    compare(shape, loadedNode->GetComponent<CollisionShape>());
}

TEST_CASE("Body velocity stays after a re-add and after a scene load", "[world]")
{
    auto context = Tests::MakePhysicsTestContext();
    auto scene = MakeShared<Scene>(context);
    auto* world = scene->CreateComponent<PhysicsWorld>();
    world->SetGravity(Vector3::ZERO);

    RigidBody* body = CreateBox(scene, Vector3(0.0f, 5.0f, 0.0f), Vector3::ONE, 1.0f);
    body->SetLinearVelocity(Vector3(2.0f, 0.0f, 0.0f));
    body->SetAngularVelocity(Vector3(0.0f, 1.0f, 0.0f));
    body->SetCollisionLayer(2);
    CHECK(body->GetLinearVelocity().Equals(Vector3(2.0f, 0.0f, 0.0f), 0.001f));
    CHECK(body->GetAngularVelocity().Equals(Vector3(0.0f, 1.0f, 0.0f), 0.001f));

    body->SetEnabled(false);
    body->SetEnabled(true);
    CHECK(body->GetLinearVelocity().Equals(Vector3(2.0f, 0.0f, 0.0f), 0.001f));

    VectorBuffer buffer;
    REQUIRE(scene->SaveXML(buffer));
    auto loadedScene = MakeShared<Scene>(context);
    MemoryBuffer source(buffer);
    REQUIRE(loadedScene->LoadXML(source));

    auto* loadedBody = loadedScene->GetChild("Box")->GetComponent<RigidBody>();
    REQUIRE(loadedBody);
    CHECK(loadedBody->GetLinearVelocity().Equals(Vector3(2.0f, 0.0f, 0.0f), 0.001f));
    CHECK(loadedBody->GetAngularVelocity().Equals(Vector3(0.0f, 1.0f, 0.0f), 0.001f));

    Tests::StepPhysics(loadedScene->GetComponent<PhysicsWorld>(), 60);
    CHECK(loadedBody->GetNode()->GetWorldPosition().x_ == Catch::Approx(2.0f).margin(0.05f));
}

TEST_CASE("A body with all axes locked does not move", "[world]")
{
    auto context = Tests::MakePhysicsTestContext();
    auto scene = MakeShared<Scene>(context);
    auto* world = scene->CreateComponent<PhysicsWorld>();

    RigidBody* body = CreateBox(scene, Vector3(0.0f, 5.0f, 0.0f), Vector3::ONE, 1.0f);
    body->SetLinearFactor(Vector3::ZERO);
    body->SetAngularFactor(Vector3::ZERO);
    body->ApplyImpulse(Vector3(10.0f, 0.0f, 0.0f));

    Tests::StepPhysics(world, 60);
    CHECK(body->GetNode()->GetWorldPosition().Equals(Vector3(0.0f, 5.0f, 0.0f), 0.001f));

    body->SetLinearFactor(Vector3::ONE);
    Tests::StepPhysics(world, 30);
    CHECK(body->GetNode()->GetWorldPosition().y_ < 5.0f);
}

TEST_CASE("A moving body with a locked rotation keeps its velocity after a scene load", "[world]")
{
    auto context = Tests::MakePhysicsTestContext();
    auto scene = MakeShared<Scene>(context);
    scene->CreateComponent<PhysicsWorld>()->SetGravity(Vector3::ZERO);

    RigidBody* body = CreateBox(scene, Vector3(0.0f, 5.0f, 0.0f), Vector3::ONE, 1.0f);
    body->SetAngularFactor(Vector3::ZERO);
    body->SetLinearVelocity(Vector3(0.0f, 0.0f, 3.0f));

    VectorBuffer buffer;
    REQUIRE(scene->SaveXML(buffer));
    auto loadedScene = MakeShared<Scene>(context);
    MemoryBuffer source(buffer);
    REQUIRE(loadedScene->LoadXML(source));

    auto* loadedBody = loadedScene->GetChild("Box")->GetComponent<RigidBody>();
    REQUIRE(loadedBody);
    CHECK(loadedBody->GetAngularFactor() == Vector3::ZERO);
    CHECK(loadedBody->GetLinearVelocity().Equals(Vector3(0.0f, 0.0f, 3.0f), 0.001f));
}

TEST_CASE("A kinematic body returns the velocity of its motion", "[world]")
{
    auto context = Tests::MakePhysicsTestContext();
    auto scene = MakeShared<Scene>(context);
    auto* world = scene->CreateComponent<PhysicsWorld>();

    RigidBody* body = CreateBox(scene, Vector3::ZERO, Vector3::ONE, 1.0f);
    body->SetKinematic(true);
    world->SetInterpolation(false);
    // After the first step the world moves the kinematic body to its node before each step
    world->Update(1.0f / 60.0f);

    body->GetNode()->SetWorldPosition(Vector3(1.0f, 0.0f, 0.0f));
    world->Update(1.0f / 60.0f);
    CHECK(body->GetLinearVelocity().x_ == Catch::Approx(60.0f).margin(0.5f));
    CHECK(body->GetPosition().Equals(Vector3(1.0f, 0.0f, 0.0f), 0.001f));
}

TEST_CASE("A LogicComponent receives one FixedUpdate and one FixedPostUpdate for each physics step", "[fixedupdate]")
{
    auto context = Tests::MakePhysicsTestContext();
    context->AddFactoryReflection<StepCounter>();
    auto scene = MakeShared<Scene>(context);
    auto* world = scene->CreateComponent<PhysicsWorld>();
    world->SetFps(60);
    auto* counter = scene->CreateChild("Counter")->CreateComponent<StepCounter>();

    // Each frame has two physics steps
    Tests::StepPhysics(world, 10, 1.0f / 30.0f);

    CHECK(counter->numFixedUpdates_ == 20);
    CHECK(counter->numFixedPostUpdates_ == 20);
}

TEST_CASE("A ray hits the back face of a mesh with the normal towards the ray", "[world]")
{
    auto context = Tests::MakePhysicsTestContext();
    auto scene = MakeShared<Scene>(context);
    auto* world = scene->CreateComponent<PhysicsWorld>();
    RigidBody* floor = Tests::CreateMeshBody(scene,
        {{-5.0f, 0.0f, -5.0f}, {5.0f, 0.0f, -5.0f}, {-5.0f, 0.0f, 5.0f}, {5.0f, 0.0f, 5.0f}}, {0, 2, 3, 0, 3, 1});

    PhysicsRaycastResult result;
    world->RaycastSingle(result, Ray(Vector3(1.0f, 5.0f, 0.0f), Vector3::DOWN), 20.0f);
    REQUIRE(result.body_ == floor);
    CHECK(result.normal_.Equals(Vector3::UP, 0.01f));

    world->RaycastSingle(result, Ray(Vector3(1.0f, -5.0f, 0.0f), Vector3::UP), 20.0f);
    REQUIRE(result.body_ == floor);
    CHECK(result.normal_.Equals(Vector3::DOWN, 0.01f));
}

TEST_CASE("A ray hits a character with a null body", "[world]")
{
    auto context = Tests::MakePhysicsTestContext();
    auto scene = MakeShared<Scene>(context);
    auto* world = scene->CreateComponent<PhysicsWorld>();
    scene->CreateChild("Character")->CreateComponent<KinematicCharacterController>();

    PhysicsRaycastResult result;
    world->RaycastSingle(result, Ray(Vector3(0.0f, 1.0f, -5.0f), Vector3::FORWARD), 20.0f);
    CHECK(result.distance_ < 5.0f);
    CHECK(result.body_ == nullptr);
}

TEST_CASE("A box inside a closed mesh stays in it", "[world]")
{
    auto context = Tests::MakePhysicsTestContext();
    auto scene = MakeShared<Scene>(context);
    auto* world = scene->CreateComponent<PhysicsWorld>();

    // The faces point out, so the box touches only back faces
    ea::vector<Vector3> vertices;
    for (unsigned i = 0; i < 8; ++i)
        vertices.push_back(Vector3(i & 1 ? 3.0f : -3.0f, i & 2 ? 3.0f : -3.0f, i & 4 ? 3.0f : -3.0f));
    Tests::CreateMeshBody(scene, vertices,
        {0, 2, 3, 0, 3, 1, 4, 5, 7, 4, 7, 6, 0, 1, 5, 0, 5, 4, 2, 6, 7, 2, 7, 3, 0, 4, 6, 0, 6, 2, 1, 3, 7, 1, 7, 5});
    RigidBody* box = CreateBox(scene, Vector3::ZERO, Vector3::ONE, 1.0f);

    Tests::StepPhysics(world, 180);
    CHECK(box->GetPosition().y_ == Catch::Approx(-2.5f).margin(0.05f));
}

TEST_CASE("A rotating convex cast hits a post that the start rotation misses", "[world]")
{
    auto context = Tests::MakePhysicsTestContext();
    auto scene = MakeShared<Scene>(context);
    auto* world = scene->CreateComponent<PhysicsWorld>();
    RigidBody* post = CreateBox(scene, Vector3(1.2f, 1.2f, 0.0f), Vector3(0.3f, 0.3f, 0.3f), 0.0f);

    JPH::BoxShape bar(JPH::Vec3(2.0f, 0.1f, 0.1f));
    bar.SetEmbedded();
    const Vector3 start(0.0f, 0.0f, -5.0f);
    const Vector3 end(0.0f, 0.0f, 5.0f);

    PhysicsRaycastResult result;
    world->ConvexCast(result, &bar, start, Quaternion::IDENTITY, end, Quaternion::IDENTITY);
    CHECK(result.body_ == nullptr);

    world->ConvexCast(result, &bar, start, Quaternion::IDENTITY, end, Quaternion(90.0f, Vector3::FORWARD));
    CHECK(result.body_ == post);
    CHECK(result.hitFraction_ == Catch::Approx(0.48f).margin(0.05f));
    CHECK(result.distance_ == Catch::Approx(result.hitFraction_ * 10.0f));
}

TEST_CASE("A ray hits a moved body after UpdateCollisions with no step", "[world]")
{
    auto context = Tests::MakePhysicsTestContext();
    auto scene = MakeShared<Scene>(context);
    auto* world = scene->CreateComponent<PhysicsWorld>();
    RigidBody* box = CreateBox(scene, Vector3::ZERO, Vector3::ONE, 0.0f);

    box->GetNode()->SetWorldPosition(Vector3(20.0f, 0.0f, 0.0f));
    world->UpdateCollisions();

    PhysicsRaycastResult result;
    world->RaycastSingle(result, Ray(Vector3(20.0f, 5.0f, 0.0f), Vector3::DOWN), 10.0f);
    CHECK(result.body_ == box);
}

TEST_CASE("Damping gives the Bullet result for each step length", "[world]")
{
    const float timeStep = GENERATE(1.0f / 60.0f, 1.0f / 10.0f);
    const float damping = GENERATE(0.0f, 0.5f, 1.0f, 2.0f);

    auto context = Tests::MakePhysicsTestContext();
    auto scene = MakeShared<Scene>(context);
    auto* world = scene->CreateComponent<PhysicsWorld>();

    RigidBody* box = CreateBox(scene, Vector3::ZERO, Vector3::ONE, 1.0f);
    box->SetUseGravity(false);
    box->SetLinearDamping(damping);
    box->SetAngularDamping(damping);
    box->SetLinearVelocity(Vector3(10.0f, 0.0f, 0.0f));
    box->SetAngularVelocity(Vector3(0.0f, 4.0f, 0.0f));

    // One second of simulation
    const unsigned numSteps = RoundToInt(1.0f / timeStep);
    for (unsigned i = 0; i < numSteps; ++i)
        world->CustomUpdate(1, timeStep, 0.0f, ea::nullopt);

    const float factor = 1.0f - Min(damping, 1.0f);
    CHECK(box->GetLinearVelocity().x_ == Catch::Approx(10.0f * factor).margin(0.001f));
    CHECK(box->GetAngularVelocity().y_ == Catch::Approx(4.0f * factor).margin(0.001f));
    CHECK(box->GetLinearDamping() == damping);
    CHECK(box->GetAngularDamping() == damping);
}

TEST_CASE("Damping applies before gravity as in Bullet", "[world]")
{
    auto context = Tests::MakePhysicsTestContext();
    auto scene = MakeShared<Scene>(context);
    auto* world = scene->CreateComponent<PhysicsWorld>();

    RigidBody* box = CreateBox(scene, Vector3::ZERO, Vector3::ONE, 1.0f);
    box->SetLinearDamping(0.5f);
    box->SetLinearVelocity(Vector3(0.0f, 10.0f, 0.0f));
    world->CustomUpdate(1, 0.1f, 0.0f, ea::nullopt);

    const float expected = 10.0f * Pow(0.5f, 0.1f) + world->GetGravity().y_ * 0.1f;
    CHECK(box->GetLinearVelocity().y_ == Catch::Approx(expected).margin(0.001f));
}

TEST_CASE("A kinematic body does not sleep", "[world]")
{
    const float mass = GENERATE(0.0f, 1.0f);

    auto context = Tests::MakePhysicsTestContext();
    auto scene = MakeShared<Scene>(context);
    auto* world = scene->CreateComponent<PhysicsWorld>();

    RigidBody* box = CreateBox(scene, Vector3::ZERO, Vector3::ONE, mass);
    box->SetKinematic(true);
    CHECK(box->IsActive());

    Tests::StepPhysics(world, 300);
    CHECK(box->IsActive());

    box->SetEnabled(false);
    box->SetEnabled(true);
    CHECK(box->IsActive());

    // A body that is not kinematic can sleep again
    box->SetKinematic(false);
    box->SetUseGravity(false);
    Tests::StepPhysics(world, 300);
    CHECK_FALSE(box->IsActive());
}

TEST_CASE("The adaptive time step shows the current body pose with interpolation", "[world]")
{
    auto context = Tests::MakePhysicsTestContext();
    auto scene = MakeShared<Scene>(context);
    auto* world = scene->CreateComponent<PhysicsWorld>();
    world->SetMaxSubSteps(-1);
    world->SetInterpolation(true);

    RigidBody* box = CreateBox(scene, Vector3(0.0f, 10.0f, 0.0f), Vector3::ONE, 1.0f);
    Tests::StepPhysics(world, 3);
    CHECK(box->GetNode()->GetWorldPosition().y_ < 10.0f);
    CHECK(box->GetNode()->GetWorldPosition().y_ == Catch::Approx(box->GetBody()->GetPosition().GetY()).margin(1e-5f));
}

TEST_CASE("SetMaxSubSteps limits the number of steps in a frame", "[world]")
{
    auto context = Tests::MakePhysicsTestContext();
    auto scene = MakeShared<Scene>(context);
    auto* world = scene->CreateComponent<PhysicsWorld>();
    world->SetFps(60);
    world->SetMaxSubSteps(2);

    unsigned numSteps = 0;
    auto counter = MakeShared<Listener>(context);
    counter->SubscribeToEvent(world, E_PHYSICSPRESTEP, [&](VariantMap&) { ++numSteps; });
    world->Update(1.0f);
    CHECK(numSteps == 2);
}

TEST_CASE("A body over the capacity gives a log error and no crash", "[world]")
{
    const unsigned oldMaxBodies = PhysicsWorld::config.maxBodies_;
    PhysicsWorld::config.maxBodies_ = 4;

    unsigned numErrors = 0;
    {
        auto context = Tests::MakePhysicsTestContext();
        auto scene = MakeShared<Scene>(context);
        auto* world = scene->CreateComponent<PhysicsWorld>();
        auto listener = MakeShared<Listener>(context);
        listener->SubscribeToEvent(E_LOGMESSAGE, [&](VariantMap& data)
        {
            numErrors += data[LogMessage::P_LEVEL].GetInt() == LOG_ERROR ? 1 : 0;
        });

        for (unsigned i = 0; i < 4; ++i)
            CreateBox(scene, Vector3(i * 3.0f, 0.0f, 0.0f), Vector3::ONE, 1.0f);
        CHECK(numErrors == 0);
        CreateBox(scene, Vector3(20.0f, 0.0f, 0.0f), Vector3::ONE, 1.0f);
        CHECK(numErrors > 0);
        Tests::StepPhysics(world, 5);
    }

    PhysicsWorld::config.maxBodies_ = oldMaxBodies;
}
