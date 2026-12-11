// Copyright (c) 2026 the rbfx project.
// This work is licensed under the terms of the MIT license.
// For a copy, see <https://opensource.org/licenses/MIT> or the accompanying LICENSE file.

#pragma once

#include "Sample.h"

namespace Urho3D
{

class CollisionShape;
class Material;
class Node;
class RigidBody;

}

/// Shapes example.
/// This sample demonstrates:
///     - All collision shape types, with a static plane floor and a custom shape
///     - A static triangle mesh with back face collision and a shape with a LOD level
///     - Restitution, friction, rolling friction, damping and axis factors
class Shapes : public Sample
{
    URHO3D_OBJECT(Shapes, Sample);

public:
    explicit Shapes(Context* context);

    void Start() override;

private:
    void CreateScene();
    void CreateShapeRow();
    void CreateStaticStations();
    void CreateMaterialStations();
    void CreateInstructions();
    void Update(float timeStep) override;
    void HandlePostRenderUpdate(StringHash eventType, VariantMap& eventData);

    /// Create a node with a model.
    Node* CreateVisual(const ea::string& model, const ea::string& material, const Vector3& position,
        const Vector3& scale = Vector3::ONE, const Quaternion& rotation = Quaternion::IDENTITY);
    /// Add a rigid body and a collision shape. Zero mass makes the body static.
    CollisionShape* AddPhysics(Node* node, float mass);
    /// Create a box with a box shape. Zero mass makes the box static.
    RigidBody* CreateBox(const Vector3& position, const Vector3& size, float mass,
        const Quaternion& rotation = Quaternion::IDENTITY);
    /// Create a sphere of diameter 1 with mass 1.
    RigidBody* CreateSphere(const Vector3& position);
    void CreateLabel(const ea::string& text, const Vector3& position);

    /// Flag for drawing debug geometry.
    bool drawDebug_{true};
};
