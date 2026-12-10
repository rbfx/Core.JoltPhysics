// Copyright (c) 2026 the rbfx project.
// This work is licensed under the terms of the MIT license.
// For a copy, see <https://opensource.org/licenses/MIT> or the accompanying LICENSE file.

#pragma once

#include "Urho3D/Physics/PhysicsWorld.h"

#include <Urho3D/Core/Context.h>
#include <Urho3D/Core/Timer.h>
#include <Urho3D/Core/WorkQueue.h>
#include <Urho3D/Graphics/Graphics.h>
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

} // namespace Tests
