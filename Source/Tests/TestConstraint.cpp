// Copyright (c) 2026 the rbfx project.
// This work is licensed under the terms of the MIT license.
// For a copy, see <https://opensource.org/licenses/MIT> or the accompanying LICENSE file.

#include "TestCommon.h"

#include "Urho3D/Physics/CollisionShape.h"
#include "Urho3D/Physics/Constraint.h"
#include "Urho3D/Physics/RigidBody.h"

#include <Urho3D/IO/VectorBuffer.h>

#include <Jolt/Jolt.h>
#include <Jolt/Physics/Constraints/Constraint.h>

#include <catch2/catch_amalgamated.hpp>

using namespace Urho3D;
using Tests::CreateBox;

namespace
{

/// Static anchor at the origin and a dynamic box, with gravity off and the pivot at the given world position.
struct Joint
{
    Joint(ConstraintType type, const Vector3& ownPosition, const Vector3& pivot)
        : context_(Tests::MakePhysicsTestContext())
        , scene_(MakeShared<Scene>(context_))
        , world_(scene_->CreateComponent<PhysicsWorld>())
    {
        world_->SetGravity(Vector3::ZERO);
        world_->SetInterpolation(false);
        other_ = CreateBox(scene_, "Other", Vector3::ZERO, Vector3::ONE, 0.0f);
        own_ = CreateBox(scene_, "Own", ownPosition, Vector3::ONE, 1.0f);
        constraint_ = own_->GetNode()->CreateComponent<Constraint>();
        constraint_->SetConstraintType(type);
        constraint_->SetOtherBody(other_);
        constraint_->SetPosition(pivot - ownPosition);
        constraint_->SetOtherPosition(pivot);
    }

    /// Push the own body for 150 steps and call the check after each step.
    template <class T> void Push(const Vector3& linear, const Vector3& angular, T check)
    {
        for (unsigned i = 0; i < 150; ++i)
        {
            own_->SetLinearVelocity(linear);
            own_->SetAngularVelocity(angular);
            Tests::StepPhysics(world_, 1);
            check();
        }
    }

    Quaternion Rotation() const { return own_->GetNode()->GetWorldRotation(); }
    Vector3 Position() const { return own_->GetNode()->GetWorldPosition(); }

    SharedPtr<Context> context_;
    SharedPtr<Scene> scene_;
    PhysicsWorld* world_{};
    RigidBody* own_{};
    RigidBody* other_{};
    Constraint* constraint_{};
};

} // namespace

TEST_CASE("A point constraint keeps the pivot", "[constraint]")
{
    Joint joint(CONSTRAINT_POINT, Vector3(2.0f, 0.0f, 0.0f), Vector3(1.0f, 0.0f, 0.0f));
    joint.world_->SetGravity(Vector3(0.0f, -9.81f, 0.0f));
    REQUIRE(joint.constraint_->GetConstraint());

    for (unsigned i = 0; i < 300; ++i)
    {
        Tests::StepPhysics(joint.world_, 1);
        const Vector3 pivot = joint.Position() + joint.Rotation() * Vector3(-1.0f, 0.0f, 0.0f);
        REQUIRE((pivot - Vector3(1.0f, 0.0f, 0.0f)).Length() < 0.1f);
        REQUIRE((joint.constraint_->GetWorldPosition() - pivot).Length() < 0.01f);
    }
    CHECK(joint.Position().y_ < -0.1f);
}

TEST_CASE("A hinge constraint keeps asymmetric limits", "[constraint]")
{
    Joint joint(CONSTRAINT_HINGE, Vector3(2.0f, 0.0f, 0.0f), Vector3(1.0f, 0.0f, 0.0f));
    joint.constraint_->SetLowLimit(Vector2(10.0f, 0.0f));
    joint.constraint_->SetHighLimit(Vector2(45.0f, 0.0f));

    joint.Push(Vector3::ZERO, Vector3(0.0f, 0.0f, 3.0f), [&] { REQUIRE(joint.Rotation().RollAngle() < 49.0f); });
    CHECK(joint.Rotation().RollAngle() == Catch::Approx(45.0f).margin(3.0f));
    joint.Push(Vector3::ZERO, Vector3(0.0f, 0.0f, -3.0f), [&] { REQUIRE(joint.Rotation().RollAngle() > 6.0f); });
    CHECK(joint.Rotation().RollAngle() == Catch::Approx(10.0f).margin(3.0f));
}

TEST_CASE("A slider constraint keeps asymmetric limits", "[constraint]")
{
    Joint joint(CONSTRAINT_SLIDER, Vector3(3.0f, 0.0f, 0.0f), Vector3(3.0f, 0.0f, 0.0f));
    joint.constraint_->SetLowLimit(Vector2(-1.0f, -10.0f));
    joint.constraint_->SetHighLimit(Vector2(2.0f, 30.0f));

    const auto check = [&]
    {
        REQUIRE(joint.Position().x_ > 1.9f);
        REQUIRE(joint.Position().x_ < 5.1f);
        REQUIRE(Abs(joint.Position().y_) < 0.1f);
        REQUIRE(joint.Rotation().PitchAngle() > -34.0f);
        REQUIRE(joint.Rotation().PitchAngle() < 14.0f);
    };
    joint.Push(Vector3(3.0f, 1.0f, 0.0f), Vector3(3.0f, 0.0f, 0.0f), check);
    CHECK(joint.Position().x_ == Catch::Approx(5.0f).margin(0.1f));
    CHECK(joint.Rotation().PitchAngle() == Catch::Approx(10.0f).margin(3.0f));
    joint.Push(Vector3(-3.0f, 0.0f, 0.0f), Vector3(-3.0f, 0.0f, 0.0f), check);
    CHECK(joint.Position().x_ == Catch::Approx(2.0f).margin(0.1f));
    CHECK(joint.Rotation().PitchAngle() == Catch::Approx(-30.0f).margin(3.0f));
}

TEST_CASE("A cone twist constraint keeps the twist and swing limits", "[constraint]")
{
    Joint joint(CONSTRAINT_CONETWIST, Vector3(2.0f, 0.0f, 0.0f), Vector3(1.0f, 0.0f, 0.0f));
    joint.constraint_->SetHighLimit(Vector2(30.0f, 20.0f));

    joint.Push(Vector3::ZERO, Vector3(3.0f, 0.0f, 0.0f), [&] { REQUIRE(Abs(joint.Rotation().PitchAngle()) < 34.0f); });
    CHECK(joint.Rotation().PitchAngle() == Catch::Approx(30.0f).margin(3.0f));

    const auto swing = [&] { return (joint.Rotation() * Vector3::RIGHT).Angle(Vector3::RIGHT); };
    joint.Push(Vector3::ZERO, Vector3(0.0f, 0.0f, 3.0f), [&] { REQUIRE(swing() < 24.0f); });
    CHECK(swing() == Catch::Approx(20.0f).margin(3.0f));
}

TEST_CASE("Disable collision stops the contacts of the constrained bodies", "[constraint]")
{
    auto context = Tests::MakePhysicsTestContext();
    auto scene = MakeShared<Scene>(context);
    auto* world = scene->CreateComponent<PhysicsWorld>();
    RigidBody* ground = CreateBox(scene, "Ground", Vector3::ZERO, Vector3::ONE, 0.0f);
    RigidBody* box = CreateBox(scene, "Box", Vector3(0.0f, 2.0f, 0.0f), Vector3::ONE, 1.0f);

    auto* constraint = box->GetNode()->CreateComponent<Constraint>();
    constraint->SetConstraintType(CONSTRAINT_SLIDER);
    constraint->SetOtherBody(ground);
    constraint->SetAxis(Vector3::UP);
    constraint->SetOtherAxis(Vector3::UP);
    constraint->SetOtherPosition(Vector3(0.0f, 2.0f, 0.0f));
    constraint->SetLowLimit(Vector2(-5.0f, 0.0f));
    constraint->SetHighLimit(Vector2(5.0f, 0.0f));

    Tests::StepPhysics(world, 120);
    CHECK(box->GetNode()->GetWorldPosition().y_ == Catch::Approx(1.0f).margin(0.1f));

    // The box rests on the ground and sleeps: the change must wake it
    constraint->SetDisableCollision(true);
    Tests::StepPhysics(world, 120);
    CHECK(box->GetNode()->GetWorldPosition().y_ < -2.5f);
}

TEST_CASE("Removal of constrained objects is safe", "[constraint]")
{
    Joint joint(CONSTRAINT_HINGE, Vector3(2.0f, 0.0f, 0.0f), Vector3(1.0f, 0.0f, 0.0f));
    joint.constraint_->SetDisableCollision(true);
    SharedPtr<Constraint> constraint(joint.constraint_);

    // A body that leaves the world has no Jolt constraint, a body that returns gets it again
    joint.own_->SetMass(2.0f);
    CHECK(constraint->GetConstraint());
    joint.other_->SetEnabled(false);
    CHECK_FALSE(constraint->GetConstraint());
    Tests::StepPhysics(joint.world_, 10);
    joint.other_->SetEnabled(true);
    CHECK(constraint->GetConstraint());
    constraint->SetEnabled(false);
    constraint->SetEnabled(true);

    SECTION("own body")
    {
        joint.own_->Remove();
        CHECK_FALSE(constraint->GetConstraint());
    }
    SECTION("other body")
    {
        joint.other_->GetNode()->Remove();
        CHECK_FALSE(constraint->GetConstraint());
        joint.own_->SetMass(3.0f);
    }
    SECTION("constraint")
    {
        constraint->Remove();
        CHECK_FALSE(constraint->GetConstraint());
    }
    SECTION("world")
    {
        joint.world_->Remove();
        CHECK_FALSE(constraint->GetConstraint());
        return;
    }
    SECTION("scene")
    {
        joint.scene_.Reset();
        CHECK_FALSE(constraint->GetConstraint());
        return;
    }
    Tests::StepPhysics(joint.world_, 10);
}

TEST_CASE("A constraint is loaded from XML", "[constraint]")
{
    Joint joint(CONSTRAINT_HINGE, Vector3(2.0f, 0.0f, 0.0f), Vector3(1.0f, 0.0f, 0.0f));
    joint.constraint_->SetHighLimit(Vector2(45.0f, 0.0f));
    VectorBuffer buffer;
    REQUIRE(joint.scene_->SaveXML(buffer));
    buffer.Seek(0);

    auto scene = MakeShared<Scene>(joint.context_);
    REQUIRE(scene->LoadXML(buffer));
    auto* constraint = scene->GetChild("Own")->GetComponent<Constraint>();
    REQUIRE(constraint);
    CHECK(constraint->GetOtherBody() == scene->GetChild("Other")->GetComponent<RigidBody>());
    CHECK(constraint->GetConstraint());

    constraint->GetOwnBody()->SetAngularVelocity(Vector3(0.0f, 0.0f, 3.0f));
    Tests::StepPhysics(scene->GetComponent<PhysicsWorld>(), 150);
    CHECK(scene->GetChild("Own")->GetWorldRotation().RollAngle() == Catch::Approx(45.0f).margin(3.0f));
    CHECK(constraint->GetWorldPosition().Equals(Vector3(1.0f, 0.0f, 0.0f), 0.05f));
}

TEST_CASE("A hinge limit with CFM is soft", "[constraint]")
{
    const float cfm = GENERATE(0.0f, 0.2f);
    Joint joint(CONSTRAINT_HINGE, Vector3(2.0f, 0.0f, 0.0f), Vector3(1.0f, 0.0f, 0.0f));
    joint.constraint_->SetLowLimit(Vector2(-10.0f, 0.0f));
    joint.constraint_->SetHighLimit(Vector2(10.0f, 0.0f));
    joint.constraint_->SetCFM(cfm);
    const auto angle = [&] { return Abs(joint.own_->GetNode()->GetWorldRotation().RollAngle()); };

    joint.world_->SetGravity(Vector3(0.0f, -9.81f, 0.0f));
    joint.own_->Activate();
    Tests::StepPhysics(joint.world_, 240);
    if (cfm > 0.0f)
        CHECK(angle() > 14.0f);
    else
        CHECK(angle() == Catch::Approx(10.0f).margin(1.0f));

    joint.world_->SetGravity(Vector3::ZERO);
    joint.own_->SetUseGravity(false);
    joint.own_->Activate();
    Tests::StepPhysics(joint.world_, 240);
    CHECK(angle() < 11.0f);
}

TEST_CASE("A body with a zero rest threshold never sleeps", "[constraint]")
{
    auto context = Tests::MakePhysicsTestContext();
    auto scene = MakeShared<Scene>(context);
    auto* world = scene->CreateComponent<PhysicsWorld>();
    CreateBox(scene, "Floor", Vector3::ZERO, Vector3::ONE, 0.0f);
    RigidBody* linear = CreateBox(scene, "Linear", Vector3(0.0f, 1.0f, 0.0f), Vector3::ONE, 1.0f);
    linear->SetLinearRestThreshold(0.0f);
    RigidBody* angular = CreateBox(scene, "Angular", Vector3(0.0f, 2.0f, 0.0f), Vector3::ONE, 1.0f);
    angular->SetAngularRestThreshold(0.0f);
    // Creates the body again
    angular->SetEnabled(false);
    angular->SetEnabled(true);
    CreateBox(scene, "FloorOfDefault", Vector3(5.0f, 0.0f, 0.0f), Vector3::ONE, 0.0f);
    RigidBody* normal = CreateBox(scene, "Default", Vector3(5.0f, 1.0f, 0.0f), Vector3::ONE, 1.0f);

    Tests::StepPhysics(world, 300);
    CHECK(linear->IsActive());
    CHECK(angular->IsActive());
    CHECK_FALSE(normal->IsActive());
}

TEST_CASE("A velocity motor turns a hinge", "[constraint]")
{
    Joint joint(CONSTRAINT_HINGE, Vector3(2.0f, 0.0f, 0.0f), Vector3(1.0f, 0.0f, 0.0f));
    // Low > high means no limit
    joint.constraint_->SetLowLimit(Vector2(1.0f, 0.0f));
    joint.constraint_->SetHighLimit(Vector2(-1.0f, 0.0f));
    joint.constraint_->SetMotorTargetVelocity(30.0f);
    joint.constraint_->SetMotorMode(CONSTRAINT_MOTOR_VELOCITY);

    Tests::StepPhysics(joint.world_, 60);
    CHECK(joint.Rotation().RollAngle() == Catch::Approx(30.0f).margin(3.0f));

    // Rebuild the constraint
    // The reference keeps the address of the old constraint in use
    JPH::Ref<JPH::Constraint> previous = joint.constraint_->GetConstraint();
    joint.own_->SetMass(2.0f);
    REQUIRE(joint.constraint_->GetConstraint() != previous);
    Tests::StepPhysics(joint.world_, 60);
    CHECK(joint.Rotation().RollAngle() == Catch::Approx(60.0f).margin(5.0f));

    // A live change keeps the Jolt constraint
    previous = joint.constraint_->GetConstraint();
    joint.constraint_->SetMotorMode(CONSTRAINT_MOTOR_OFF);
    joint.constraint_->SetMotorTargetVelocity(-30.0f);
    CHECK(joint.constraint_->GetConstraint() == previous);
}

TEST_CASE("A position motor reaches the target angle", "[constraint]")
{
    Joint joint(CONSTRAINT_HINGE, Vector3(2.0f, 0.0f, 0.0f), Vector3(1.0f, 0.0f, 0.0f));
    joint.constraint_->SetLowLimit(Vector2(10.0f, 0.0f));
    joint.constraint_->SetHighLimit(Vector2(100.0f, 0.0f));
    joint.constraint_->SetMotorTargetPosition(80.0f);
    joint.constraint_->SetMotorMode(CONSTRAINT_MOTOR_POSITION);

    Tests::StepPhysics(joint.world_, 300);
    CHECK(joint.Rotation().RollAngle() == Catch::Approx(80.0f).margin(1.0f));
    REQUIRE_FALSE(joint.own_->IsActive());

    // A new target wakes the body
    joint.constraint_->SetMotorTargetPosition(30.0f);
    Tests::StepPhysics(joint.world_, 300);
    CHECK(joint.Rotation().RollAngle() == Catch::Approx(30.0f).margin(1.0f));
}

TEST_CASE("A position motor reaches the target length", "[constraint]")
{
    Joint joint(CONSTRAINT_SLIDER, Vector3(3.0f, 0.0f, 0.0f), Vector3(3.0f, 0.0f, 0.0f));
    joint.constraint_->SetLowLimit(Vector2(1.0f, 0.0f));
    joint.constraint_->SetHighLimit(Vector2(-1.0f, 0.0f));
    joint.constraint_->SetMotorTargetPosition(2.0f);
    joint.constraint_->SetMotorMode(CONSTRAINT_MOTOR_POSITION);

    Tests::StepPhysics(joint.world_, 300);
    CHECK(joint.Position().x_ == Catch::Approx(5.0f).margin(0.05f));

    joint.constraint_->SetMotorMode(CONSTRAINT_MOTOR_VELOCITY);
    joint.constraint_->SetMotorTargetVelocity(-1.0f);
    Tests::StepPhysics(joint.world_, 60);
    CHECK(joint.Position().x_ == Catch::Approx(4.0f).margin(0.1f));
}

TEST_CASE("A motor with zero maximum force does not move", "[constraint]")
{
    const ConstraintType type = GENERATE(CONSTRAINT_HINGE, CONSTRAINT_SLIDER);
    Joint joint(type, Vector3(2.0f, 0.0f, 0.0f), Vector3(1.0f, 0.0f, 0.0f));
    joint.constraint_->SetLowLimit(Vector2(1.0f, 0.0f));
    joint.constraint_->SetHighLimit(Vector2(-1.0f, 0.0f));
    joint.constraint_->SetMotorMaxForce(0.0f);
    joint.constraint_->SetMotorTargetVelocity(30.0f);
    joint.constraint_->SetMotorMode(CONSTRAINT_MOTOR_VELOCITY);

    Tests::StepPhysics(joint.world_, 60);
    CHECK(joint.Position().Equals(Vector3(2.0f, 0.0f, 0.0f), 0.01f));
    CHECK(Abs(joint.Rotation().RollAngle()) < 0.1f);
}

TEST_CASE("Motor values are saved with the scene", "[constraint]")
{
    Joint joint(CONSTRAINT_HINGE, Vector3(2.0f, 0.0f, 0.0f), Vector3(1.0f, 0.0f, 0.0f));
    joint.constraint_->SetHighLimit(Vector2(90.0f, 0.0f));
    joint.constraint_->SetMotorMode(CONSTRAINT_MOTOR_POSITION);
    joint.constraint_->SetMotorTargetVelocity(5.0f);
    joint.constraint_->SetMotorTargetPosition(40.0f);
    joint.constraint_->SetMotorMaxForce(500.0f);
    joint.constraint_->SetMotorSpringFrequency(3.0f);
    joint.constraint_->SetMotorSpringDamping(0.8f);
    VectorBuffer buffer;
    REQUIRE(joint.scene_->SaveXML(buffer));
    buffer.Seek(0);

    auto scene = MakeShared<Scene>(joint.context_);
    REQUIRE(scene->LoadXML(buffer));
    auto* constraint = scene->GetChild("Own")->GetComponent<Constraint>();
    REQUIRE(constraint);
    CHECK(constraint->GetMotorMode() == CONSTRAINT_MOTOR_POSITION);
    CHECK(constraint->GetMotorTargetVelocity() == 5.0f);
    CHECK(constraint->GetMotorTargetPosition() == 40.0f);
    CHECK(constraint->GetMotorMaxForce() == 500.0f);
    CHECK(constraint->GetMotorSpringFrequency() == 3.0f);
    CHECK(constraint->GetMotorSpringDamping() == 0.8f);

    Tests::StepPhysics(scene->GetComponent<PhysicsWorld>(), 300);
    CHECK(scene->GetChild("Own")->GetWorldRotation().RollAngle() == Catch::Approx(40.0f).margin(1.0f));
}

TEST_CASE("A motor leaves a hard limit when the velocity reverses", "[constraint]")
{
    const ConstraintType type = GENERATE(CONSTRAINT_HINGE, CONSTRAINT_SLIDER);
    const bool hinge = type == CONSTRAINT_HINGE;
    Joint joint(type, Vector3(2.0f, 0.0f, 0.0f), Vector3(1.0f, 0.0f, 0.0f));
    const float limit = hinge ? 45.0f : 1.0f;
    const float speed = hinge ? 45.0f : 1.0f;
    joint.constraint_->SetLowLimit(Vector2(-limit, 0.0f));
    joint.constraint_->SetHighLimit(Vector2(limit, 0.0f));
    joint.constraint_->SetMotorTargetVelocity(speed);
    joint.constraint_->SetMotorMode(CONSTRAINT_MOTOR_VELOCITY);
    const auto value = [&] { return hinge ? joint.Rotation().RollAngle() : joint.Position().x_ - 2.0f; };

    Tests::StepPhysics(joint.world_, 600);
    // Unlimited hinge torque bends the solver: the hinge stays about 9 degrees past the limit
    CHECK(value() == Catch::Approx(limit).margin(hinge ? 10.0f : 0.05f));

    // One second back from the limit
    joint.constraint_->SetMotorTargetVelocity(-speed);
    Tests::StepPhysics(joint.world_, 60);
    CHECK(value() < limit - 0.6f * speed);
}

TEST_CASE("A constraint type can change before the component has a node", "[constraint]")
{
    auto context = Tests::MakePhysicsTestContext();
    auto constraint = MakeShared<Constraint>(context);
    constraint->SetConstraintType(CONSTRAINT_HINGE);
    CHECK(constraint->GetConstraintType() == CONSTRAINT_HINGE);
}
