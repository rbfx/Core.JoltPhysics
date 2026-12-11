// Copyright (c) 2026 the rbfx project.
// This work is licensed under the terms of the MIT license.
// For a copy, see <https://opensource.org/licenses/MIT> or the accompanying LICENSE file.

#pragma once

#include "Sample.h"

#include <Urho3D/Graphics/Material.h>

namespace Urho3D
{

class RigidBody;

}

/// Contact hooks example.
/// This sample demonstrates:
///     - A conveyor belt: PhysicsWorld::OnContactSettings sets a surface velocity
///     - A one-way platform: PhysicsWorld::OnContactValidate rejects contacts from below
class ContactHooks : public Sample
{
    URHO3D_OBJECT(ContactHooks, Sample);

public:
    /// Construct.
    explicit ContactHooks(Context* context);

    /// Setup after engine initialization and before running the main loop.
    void Start() override;

private:
    /// Construct the scene content.
    void CreateScene();
    /// Create a box. A zero mass gives a static box.
    Node* CreateBox(const Vector3& position, const Vector3& size, Material* material, float mass);
    /// Create a text label above a station.
    void CreateLabel(const Vector3& position, const ea::string& text);
    /// Subscribe to the contact signals and to the physics events.
    void SubscribeToEvents();
    /// Move the camera.
    void Update(float timeStep) override;

    /// Conveyor belt and one-way platform.
    RigidBody* belt_{};
    RigidBody* platform_{};
    /// Box that rides on the belt and box that jumps through the platform.
    Node* cargo_{};
    Node* jumper_{};
    /// Number of physics steps.
    unsigned numSteps_{};
};
