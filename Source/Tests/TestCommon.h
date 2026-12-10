// Copyright (c) 2026 the rbfx project.
// This work is licensed under the terms of the MIT license.
// For a copy, see <https://opensource.org/licenses/MIT> or the accompanying LICENSE file.

#pragma once

#include "Urho3D/Physics/CollisionShape.h"
#include "Urho3D/Physics/PhysicsWorld.h"
#include "Urho3D/Physics/RigidBody.h"

#include <Urho3D/Core/Context.h>
#include <Urho3D/Core/Timer.h>
#include <Urho3D/Core/WorkQueue.h>
#include <Urho3D/Graphics/Geometry.h>
#include <Urho3D/Graphics/Graphics.h>
#include <Urho3D/Graphics/IndexBuffer.h>
#include <Urho3D/Graphics/Model.h>
#include <Urho3D/Graphics/VertexBuffer.h>
#include <Urho3D/IO/Log.h>
#include <Urho3D/Resource/ResourceCache.h>
#include <Urho3D/Scene/Scene.h>

namespace Tests
{

/// Create a context with the scene and physics objects registered.
inline Urho3D::SharedPtr<Urho3D::Context> MakePhysicsTestContext()
{
    using namespace Urho3D;
    auto context = MakeShared<Context>();
    context->RegisterSubsystem<Log>();
    context->RegisterSubsystem<Time>();
    context->RegisterSubsystem<WorkQueue>();
    context->RegisterSubsystem<ResourceCache>();
    RegisterSceneLibrary(context);
    RegisterPhysicsLibrary(context);
    return context;
}

/// Step the physics world with a fixed frame time.
inline void StepPhysics(Urho3D::PhysicsWorld* world, unsigned numFrames, float timeStep = 1.0f / 60.0f)
{
    for (unsigned i = 0; i < numFrames; ++i)
        world->Update(timeStep);
}

/// Create a static body with a triangle mesh of the given vertices and indices.
inline Urho3D::RigidBody* CreateMeshBody(Urho3D::Scene* scene, const ea::vector<Urho3D::Vector3>& vertices, const ea::vector<unsigned short>& indices)
{
    using namespace Urho3D;
    Context* context = scene->GetContext();
    auto vertexBuffer = MakeShared<VertexBuffer>(context);
    vertexBuffer->SetShadowed(true);
    vertexBuffer->SetSize(vertices.size(), MASK_POSITION);
    vertexBuffer->Update(vertices.data());
    auto indexBuffer = MakeShared<IndexBuffer>(context);
    indexBuffer->SetShadowed(true);
    indexBuffer->SetSize(indices.size(), false);
    indexBuffer->Update(indices.data());

    auto geometry = MakeShared<Geometry>(context);
    geometry->SetVertexBuffer(0, vertexBuffer);
    geometry->SetIndexBuffer(indexBuffer);
    geometry->SetDrawRange(TRIANGLE_LIST, 0, indices.size(), 0, vertices.size());

    auto model = MakeShared<Model>(context);
    model->SetNumGeometries(1);
    model->SetGeometry(0, 0, geometry);

    Node* node = scene->CreateChild("Mesh");
    auto* body = node->CreateComponent<RigidBody>();
    node->CreateComponent<CollisionShape>()->SetTriangleMesh(model);
    return body;
}

} // namespace Tests
