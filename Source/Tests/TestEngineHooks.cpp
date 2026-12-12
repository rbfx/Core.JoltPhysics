// Copyright (c) 2026 the rbfx project.
// This work is licensed under the terms of the MIT license.
// For a copy, see <https://opensource.org/licenses/MIT> or the accompanying LICENSE file.

#include "TestCommon.h"

#include <Urho3D/Scene/ScenePhysicsEvents.h>
#ifdef URHO3D_NAVIGATION
    #include <Urho3D/Navigation/Navigable.h>
    #include <Urho3D/Navigation/NavigationMesh.h>
#endif

#include <catch2/catch_amalgamated.hpp>

using namespace Urho3D;

namespace
{

/// Create a static box body with the top face at y = 0.
void CreateFloor(Scene* scene)
{
    Node* node = scene->CreateChild("Floor");
    node->SetWorldPosition({0.0f, -0.5f, 0.0f});
    node->CreateComponent<RigidBody>();
    node->CreateComponent<CollisionShape>()->SetBox({20.0f, 1.0f, 20.0f});
}

} // namespace

#ifdef URHO3D_PARTICLE_GRAPH
TEST_CASE("Particle bounces on a floor", "[hooks]")
{
    auto context = Tests::MakePhysicsTestContext();
    auto scene = MakeShared<Scene>(context);
    scene->CreateComponent<PhysicsWorld>();
    CreateFloor(scene);
    Node* emitter = scene->CreateChild("Emitter");

    using namespace ParticleBounce;
    Vector3 positions[] = {Vector3(0.0f, 1.0f, 0.0f)};
    Vector3 velocities[] = {Vector3(0.0f, -20.0f, 0.0f)};
    unsigned indices[] = {0};
    ParticleBounceBatch batch{SparseSpan<Vector3>(positions, indices), SparseSpan<Vector3>(velocities, indices), 1};

    VariantMap& eventData = scene->GetEventDataMap();
    eventData[P_NODE] = emitter;
    eventData[P_BATCH] = static_cast<void*>(&batch);
    eventData[P_TIMESTEP] = 0.1f;
    eventData[P_BOUNCEFACTOR] = 1.0f;
    eventData[P_DAMPEN] = 0.0f;
    eventData[P_HANDLED] = false;
    scene->SendEvent(E_PARTICLEBOUNCE, eventData);

    REQUIRE(eventData[P_HANDLED].GetBool());
    CHECK(positions[0].y_ == Catch::Approx(0.0f).margin(0.15f));
    CHECK(velocities[0].y_ > 20.0f);
}
#endif

#ifdef URHO3D_NAVIGATION
TEST_CASE("Navigation mesh uses collision shapes without a drawable", "[hooks]")
{
    auto context = Tests::MakePhysicsTestContext();
    RegisterNavigationLibrary(context);

    auto scene = MakeShared<Scene>(context);
    scene->CreateComponent<PhysicsWorld>();
    scene->CreateComponent<Navigable>();
    auto* navMesh = scene->CreateComponent<NavigationMesh>();
    navMesh->SetPadding({0.0f, 10.0f, 0.0f});

    Node* node = scene->CreateChild("Box");
    node->SetWorldPosition({0.0f, 1.0f, 0.0f});
    node->CreateComponent<CollisionShape>()->SetBox({10.0f, 2.0f, 10.0f});

    Node* hullNode = scene->CreateChild("Hull");
    hullNode->SetWorldPosition({20.0f, 1.0f, 0.0f});
    hullNode->CreateComponent<CollisionShape>()->SetConvexHull(Tests::CreateBoxModel(context, {10.0f, 2.0f, 10.0f}));

    REQUIRE(navMesh->Rebuild());
    const Vector3 point = navMesh->FindNearestPoint({0.0f, 2.0f, 0.0f}, Vector3::ONE);
    CHECK(point.y_ == Catch::Approx(2.0f).margin(0.3f));
    const Vector3 hullPoint = navMesh->FindNearestPoint({20.0f, 2.0f, 0.0f}, Vector3::ONE);
    CHECK(hullPoint.x_ == Catch::Approx(20.0f).margin(0.3f));
    CHECK(hullPoint.y_ == Catch::Approx(2.0f).margin(0.3f));
}
#endif
