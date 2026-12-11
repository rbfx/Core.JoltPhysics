// Copyright (c) 2026 the rbfx project.
// This work is licensed under the terms of the MIT license.
// For a copy, see <https://opensource.org/licenses/MIT> or the accompanying LICENSE file.

#include "TestCommon.h"

#include "Urho3D/Physics/CollisionShape.h"
#include "Urho3D/Physics/RaycastVehicle.h"

#include <Urho3D/IO/MemoryBuffer.h>
#include <Urho3D/IO/VectorBuffer.h>
#include <Urho3D/Resource/XMLFile.h>

#include <catch2/catch_amalgamated.hpp>

using namespace Urho3D;

namespace
{

struct Car
{
    SharedPtr<Context> context_{Tests::MakePhysicsTestContext()};
    SharedPtr<Scene> scene_{MakeShared<Scene>(context_)};
    RaycastVehicle* vehicle_{};
    RigidBody* body_{};

    Car()
    {
        scene_->CreateComponent<PhysicsWorld>();
        Node* ground = scene_->CreateChild("Ground");
        ground->SetPosition(Vector3(0.0f, -0.5f, 0.0f));
        ground->CreateComponent<RigidBody>();
        ground->CreateComponent<CollisionShape>()->SetBox(Vector3(400.0f, 1.0f, 400.0f));

        Node* car = scene_->CreateChild("Car");
        car->SetPosition(Vector3(0.0f, 1.2f, 0.0f));
        body_ = car->CreateComponent<RigidBody>();
        body_->SetMass(800.0f);
        car->CreateComponent<CollisionShape>()->SetBox(Vector3(1.5f, 0.5f, 3.0f));
        vehicle_ = car->CreateComponent<RaycastVehicle>();
        vehicle_->Init();

        for (const float z : {1.2f, -1.2f})
        {
            for (const float x : {-0.8f, 0.8f})
            {
                auto* wheel = car->CreateChild("Wheel")->CreateComponent<RaycastVehicleWheel>();
                wheel->SetConnectionPoint(Vector3(x, -0.2f, z));
                // The default axle points to +X, which makes -Z the drive direction
                wheel->SetAxle(Vector3::LEFT);
                wheel->SetRadius(0.4f);
                wheel->SetSuspensionRestLength(0.4f);
                wheel->SetSuspensionStiffness(20.0f);
                wheel->SetDampingCompression(2.3f);
                wheel->SetDampingRelaxation(4.4f);
                wheel->SetSteeringFactor(z > 0.0f ? 1.0f : 0.0f);
            }
        }
    }

    Vector3 GetPosition() const { return body_->GetNode()->GetWorldPosition(); }

    /// Scene updates step the physics and move the wheel nodes.
    void Step(unsigned numFrames)
    {
        for (unsigned i = 0; i < numFrames; ++i)
            scene_->Update(1.0f / 60.0f);
    }

    void Drive(float steering, float engine, float brake, unsigned numFrames)
    {
        vehicle_->UpdateInput(steering, engine, brake);
        Step(numFrames);
    }
};

} // namespace

TEST_CASE("A vehicle rests on its suspension", "[vehicle]")
{
    Car car;
    car.Drive(0.0f, 0.0f, 0.0f, 300);

    // Connection point 0.2 + radius 0.4 + compressed suspension of approximately 0.28
    CHECK(car.GetPosition().y_ == Catch::Approx(0.88f).margin(0.05f));
    CHECK(car.body_->GetLinearVelocity().Length() < 0.05f);
    REQUIRE(car.vehicle_->GetNumWheels() == 4);
    for (int i = 0; i < 4; ++i)
    {
        CHECK(car.vehicle_->GetWheel(i)->IsInContact());
        CHECK(car.vehicle_->GetWheel(i)->GetNode()->GetWorldPosition().y_ == Catch::Approx(0.4f).margin(0.05f));
    }
}

TEST_CASE("A vehicle drives, brakes and steers", "[vehicle]")
{
    Car car;
    car.Drive(0.0f, 0.0f, 0.0f, 120);

    car.Drive(0.0f, 0.5f, 0.0f, 60);
    CHECK(car.GetPosition().z_ > 1.0f);
    CHECK(car.GetPosition().x_ == Catch::Approx(0.0f).margin(0.1f));
    CHECK(car.body_->GetLinearVelocity().z_ > 2.0f);

    car.Drive(0.0f, 0.0f, 1.0f, 120);
    CHECK(car.body_->GetLinearVelocity().Length() < 0.2f);

    const Vector3 stopped = car.GetPosition();
    car.Drive(0.3f, 0.3f, 0.0f, 90);
    CHECK(car.GetPosition().x_ > stopped.x_ + 0.5f);
    CHECK(car.body_->GetNode()->GetWorldDirection().x_ > 0.2f);
}

TEST_CASE("A sleeping vehicle wakes up and drives", "[vehicle]")
{
    Car car;
    for (unsigned i = 0; i < 600 && car.body_->IsActive(); ++i)
        car.Step(1);
    REQUIRE_FALSE(car.body_->IsActive());

    const float start = car.GetPosition().z_;
    car.Drive(0.0f, 0.5f, 0.0f, 60);
    CHECK(car.GetPosition().z_ > start + 1.0f);
}

TEST_CASE("A vehicle with locked translation stays finite", "[vehicle]")
{
    Car car;
    car.body_->SetLinearFactor(Vector3::ZERO);
    car.Drive(0.3f, 0.5f, 0.0f, 60);

    CHECK_FALSE(car.GetPosition().IsNaN());
    CHECK_FALSE(car.body_->GetAngularVelocity().IsNaN());
    CHECK(car.GetPosition().y_ == Catch::Approx(1.2f));
}

TEST_CASE("A vehicle keeps its wheels and attributes through XML", "[vehicle]")
{
    Car car;
    car.vehicle_->SetEngineForce(1234.0f);
    car.vehicle_->SetBrakingForce(12.0f);
    car.vehicle_->SetMaxSideSlipSpeed(3.0f);
    car.vehicle_->SetInAirRPM(100.0f);

    VectorBuffer buffer;
    REQUIRE(car.scene_->SaveXML(buffer));
    auto scene = MakeShared<Scene>(car.context_);
    MemoryBuffer source(buffer.GetBuffer());
    REQUIRE(scene->LoadXML(source));

    auto* vehicle = scene->GetChild("Car")->GetComponent<RaycastVehicle>();
    REQUIRE(vehicle);
    CHECK(vehicle->GetEngineForce() == 1234.0f);
    CHECK(vehicle->GetBrakingForce() == 12.0f);
    CHECK(vehicle->GetMaxSideSlipSpeed() == 3.0f);
    CHECK(vehicle->GetInAirRPM() == 100.0f);
    REQUIRE(vehicle->GetNumWheels() == 4);
    CHECK(vehicle->GetWheel(0)->GetConnectionPoint().Equals(Vector3(-0.8f, -0.2f, 1.2f)));
    CHECK(vehicle->GetWheel(0)->GetSuspensionStiffness() == 20.0f);
    CHECK(vehicle->GetWheel(0)->GetSteeringFactor() == 1.0f);

    // The loaded vehicle must simulate without a call to Init
    Tests::StepPhysics(scene->GetComponent<PhysicsWorld>(), 120);
    CHECK(vehicle->GetWheel(0)->IsInContact());
}

TEST_CASE("A vehicle stands on a mesh with reversed winding", "[vehicle]")
{
    Car car;
    car.scene_->GetChild("Ground")->Remove();
    // The faces point down, so the wheel rays hit back faces
    Tests::CreateMeshBody(car.scene_,
        {{-5.0f, 0.0f, -5.0f}, {5.0f, 0.0f, -5.0f}, {-5.0f, 0.0f, 5.0f}, {5.0f, 0.0f, 5.0f}}, {0, 3, 2, 0, 1, 3});

    car.Step(180);
    // The chassis stays above its half height, so the suspension holds it
    CHECK(car.GetPosition().y_ > 0.7f);
}

TEST_CASE("A vehicle with a zero wheel radius stays finite", "[vehicle]")
{
    Car car;
    for (int i = 0; i < car.vehicle_->GetNumWheels(); ++i)
        car.vehicle_->GetWheel(i)->SetRadius(0.0f);
    car.Drive(0.0f, 0.5f, 0.0f, 60);

    for (int i = 0; i < car.vehicle_->GetNumWheels(); ++i)
    {
        const RaycastVehicleWheel* wheel = car.vehicle_->GetWheel(i);
        CHECK_FALSE(wheel->GetNode()->GetWorldPosition().IsNaN());
        CHECK_FALSE(wheel->GetNode()->GetWorldRotation().IsNaN());
    }
}
