// Copyright (c) 2026 the rbfx project.
// This work is licensed under the terms of the MIT license.
// For a copy, see <https://opensource.org/licenses/MIT> or the accompanying LICENSE file.

#pragma once

#include "Sample.h"

#include <Urho3D/Physics/Constraint.h>

namespace Urho3D
{

class RigidBody;
class Text3D;

}

/// Constraints example.
/// This sample demonstrates:
///     - Point, hinge, slider and cone twist constraints
///     - Hard and soft (CFM > 0) limits
///     - A velocity motor (powered door) and a position motor (lift)
///     - The disable collision flag of a constraint
///     - A rest threshold of zero, which keeps a body awake
///     - Debug geometry of constraints
class Constraints : public Sample
{
    URHO3D_OBJECT(Constraints, Sample);

public:
    /// Construct.
    explicit Constraints(Context* context);

    /// Setup after engine initialization and before running the main loop.
    void Start() override;

private:
    /// Construct the scene content.
    void CreateScene();
    /// Construct an instruction text to the UI.
    void CreateInstructions();
    /// Create a model without physics.
    Node* CreateModel(const Vector3& position, const Vector3& size, const char* material);
    /// Create a box with a body. Mass zero makes a static body.
    RigidBody* CreateBox(const Vector3& position, const Vector3& size, float mass, const char* material = "StoneSmall");
    /// Connect the body to another body, or to the world if the other body is null.
    Constraint* Join(RigidBody* body, ConstraintType type, RigidBody* other, const Vector3& pivot,
        const Vector3& axis = Vector3::FORWARD);
    /// Create a text label in the scene.
    Text3D* CreateLabel(const Vector3& position, const ea::string& text);
    /// Give the bodies an impulse. The direction alternates, because a body can rest at a limit.
    void Kick();
    /// Change the targets of the motors with time.
    void UpdateMotors(float timeStep);
    /// Move the camera and read the keys.
    void Update(float timeStep) override;
    /// Draw the constraint debug geometry.
    void HandlePostRenderUpdate(StringHash eventType, VariantMap& eventData);

    RigidBody* chainEnd_{};
    RigidBody* door_{};
    RigidBody* sliders_[2]{};
    RigidBody* pendulum_{};
    RigidBody* overlap_[2]{};
    RigidBody* resting_[2]{};
    Text3D* restLabels_[2]{};
    Constraint* poweredDoor_{};
    Constraint* lift_{};
    float motorTime_{};
    ea::vector<Constraint*> constraints_;
    float direction_{1.0f};
    bool drawDebug_{true};
};
