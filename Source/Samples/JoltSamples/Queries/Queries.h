// Copyright (c) 2026 the rbfx project.
// This work is licensed under the terms of the MIT license.
// For a copy, see <https://opensource.org/licenses/MIT> or the accompanying LICENSE file.

#pragma once

#include "Sample.h"

#include <Urho3D/Graphics/Material.h>

namespace Urho3D
{

class CollisionShape;
class DebugRenderer;
class PhysicsWorld;
class RigidBody;
class Text;

}

/// Physics queries and events example.
/// This sample demonstrates:
///     - Sphere cast, convex cast, sphere query and box query
///     - Collision layers, collision masks and collision event modes
///     - Physics events, node collision events and contact impulses
///     - A kinematic body, a trigger volume, a TriggerAnimator and a character in a trigger
class Queries : public Sample
{
    URHO3D_OBJECT(Queries, Sample);

public:
    /// Construct.
    explicit Queries(Context* context);

    /// Setup after engine initialization and before running the main loop.
    void Start() override;

private:
    /// Construct the scene content.
    void CreateScene();
    /// Create the door that a TriggerAnimator opens, and the character that walks into its trigger.
    void CreateDoor(const Vector3& position);
    /// Create a box. A zero mass gives a static box.
    Node* CreateBox(const Vector3& position, const Vector3& size, Material* material, float mass);
    /// Create a box shaped trigger volume.
    Node* CreateTrigger(const Vector3& position, const Vector3& size);
    /// Create a text label above a station.
    void CreateLabel(const Vector3& position, const ea::string& text);
    /// Subscribe to the physics and node events.
    void SubscribeToEvents();
    /// Move the camera, run the queries and update the text.
    void Update(float timeStep) override;
    /// Cast a sphere and a convex shape from the rotating origin.
    void RunCasts(PhysicsWorld* world, DebugRenderer* debug);
    /// Tint the bodies that the overlap queries return.
    void RunOverlaps(PhysicsWorld* world, DebugRenderer* debug);

    /// Materials by color.
    SharedPtr<Material> grey_, red_, blue_, yellow_, green_;
    /// Convex shape for the convex cast. It has no rigid body.
    CollisionShape* castShape_{};
    /// Kinematic pusher.
    Node* pusher_{};
    /// Character that walks into the door trigger.
    Node* walker_{};
    /// Bodies that the overlap queries can return.
    ea::vector<RigidBody*> targets_;
    /// On-screen text.
    Text* text_{};
    /// Simulated time.
    float time_{};
    /// Number of physics steps.
    unsigned numSteps_{};
    /// Number of started collisions.
    unsigned numStarts_{};
    /// Sum of the contact impulses of the last started collision that has an impulse.
    float lastImpulse_{};
    /// Node collision events of the body with events off and of the body with events always on.
    unsigned numOff_{}, numAlways_{};
};
