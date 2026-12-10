// Copyright (c) 2026 the rbfx project.
// This work is licensed under the terms of the MIT license.
// For a copy, see <https://opensource.org/licenses/MIT> or the accompanying LICENSE file.

#include "TestCommon.h"

#include "Urho3D/Physics/CollisionShape.h"
#include "Urho3D/Physics/RigidBody.h"

#include <Urho3D/Graphics/Geometry.h>
#include <Urho3D/Graphics/IndexBuffer.h>
#include <Urho3D/Graphics/Model.h>
#include <Urho3D/Graphics/Terrain.h>
#include <Urho3D/Graphics/TerrainPatch.h>
#include <Urho3D/Graphics/VertexBuffer.h>
#include <Urho3D/Resource/Image.h>

#include <catch2/catch_amalgamated.hpp>

using namespace Urho3D;

namespace
{

SharedPtr<Model> CreateModel(Context* context, const ea::vector<Vector3>& vertices, const ea::vector<unsigned short>& indices)
{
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
    return model;
}

/// Box of the given size with its center at the origin.
SharedPtr<Model> CreateBoxModel(Context* context, const Vector3& size)
{
    ea::vector<Vector3> vertices;
    for (unsigned i = 0; i < 8; ++i)
        vertices.push_back(size * Vector3(i & 1 ? 0.5f : -0.5f, i & 2 ? 0.5f : -0.5f, i & 4 ? 0.5f : -0.5f));
    return CreateModel(context, vertices,
        {0, 2, 3, 0, 3, 1, 4, 5, 7, 4, 7, 6, 0, 1, 5, 0, 5, 4, 2, 6, 7, 2, 7, 3, 0, 4, 6, 0, 6, 2, 1, 3, 7, 1, 7, 5});
}

CollisionShape* CreateShapeBody(Scene* scene, const Vector3& position, float mass)
{
    Node* node = scene->CreateChild("Body");
    node->SetWorldPosition(position);
    node->CreateComponent<RigidBody>()->SetMass(mass);
    return node->CreateComponent<CollisionShape>();
}

/// Drop a sphere of diameter 1 and return its position after it comes to rest.
Vector3 DropSphere(Scene* scene, const Vector3& position)
{
    CollisionShape* sphere = CreateShapeBody(scene, position, 1.0f);
    sphere->SetSphere(1.0f);
    sphere->GetNode()->GetComponent<RigidBody>()->SetFriction(1.0f);
    sphere->GetNode()->GetComponent<RigidBody>()->SetRollingFriction(1.0f);
    Tests::StepPhysics(scene->GetComponent<PhysicsWorld>(), 120);
    return sphere->GetNode()->GetWorldPosition();
}

struct ShapeTest
{
    SharedPtr<Context> context_ = Tests::MakePhysicsTestContext();
    SharedPtr<Scene> scene_ = MakeShared<Scene>(context_);
    PhysicsWorld* world_ = scene_->CreateComponent<PhysicsWorld>();
};

} // namespace

TEST_CASE_METHOD(ShapeTest, "A sphere rests on a triangle mesh with offset and scale", "[shapes]")
{
    CollisionShape* ground = CreateShapeBody(scene_, Vector3::ZERO, 0.0f);
    ground->GetNode()->SetScale(2.0f);
    ground->SetTriangleMesh(CreateBoxModel(context_, Vector3(4.0f, 1.0f, 4.0f)), 0, Vector3::ONE, Vector3(0.0f, 1.0f, 0.0f));
    REQUIRE(ground->GetCollisionShape());

    // Offset 1 and half height 0.5, both times node scale 2, plus the sphere radius
    CHECK(DropSphere(scene_, Vector3(0.5f, 5.0f, 0.3f)).y_ == Catch::Approx(3.5f).margin(0.05f));
}

TEST_CASE_METHOD(ShapeTest, "A sphere rests on a convex hull", "[shapes]")
{
    CollisionShape* ground = CreateShapeBody(scene_, Vector3::ZERO, 0.0f);
    ground->SetConvexHull(CreateBoxModel(context_, Vector3(8.0f, 2.0f, 8.0f)));
    REQUIRE(ground->GetCollisionShape());
    auto* data = static_cast<ConvexData*>(ground->GetGeometryData());
    CHECK(data->vertexCount_ == 8);
    CHECK(data->indexCount_ == 36);

    CHECK(DropSphere(scene_, Vector3(1.0f, 4.0f, 1.0f)).y_ == Catch::Approx(1.5f).margin(0.05f));
}

TEST_CASE_METHOD(ShapeTest, "A dynamic convex hull rests on a box", "[shapes]")
{
    CreateShapeBody(scene_, Vector3::ZERO, 0.0f)->SetBox(Vector3(10.0f, 1.0f, 10.0f));
    CollisionShape* hull = CreateShapeBody(scene_, Vector3(0.0f, 3.0f, 0.0f), 1.0f);
    hull->SetConvexHull(CreateBoxModel(context_, Vector3::ONE));
    Tests::StepPhysics(world_, 180);
    CHECK(hull->GetNode()->GetWorldPosition().y_ == Catch::Approx(1.0f).margin(0.05f));
}

TEST_CASE_METHOD(ShapeTest, "A sphere rests on a terrain at the correct height", "[shapes]")
{
    // A slope along +X and a step along +Z: the heights check the orientation of both axes
    auto image = MakeShared<Image>(context_);
    image->SetSize(17, 9, 1);
    for (int y = 0; y < 9; ++y)
    {
        for (int x = 0; x < 17; ++x)
        {
            // Image rows go from +Z to -Z
            const int height = y < 4 ? 100 : (x < 8 ? 20 : 40);
            image->SetPixelInt(x, y, 0xff000000u | height);
        }
    }

    Terrain::RegisterObject(context_);
    TerrainPatch::RegisterObject(context_);
    Node* node = scene_->CreateChild("Terrain");
    node->CreateComponent<RigidBody>();
    auto* terrain = node->CreateComponent<Terrain>();
    terrain->SetPatchSize(8);
    terrain->SetSpacing(Vector3(1.0f, 0.1f, 1.0f));
    REQUIRE(terrain->SetHeightMap(image));
    auto* shape = node->CreateComponent<CollisionShape>();
    shape->SetTerrain();
    REQUIRE(shape->GetCollisionShape());

    for (const Vector3 position : {Vector3(-4.0f, 20.0f, -2.0f), Vector3(4.0f, 20.0f, -2.0f), Vector3(-3.0f, 20.0f, 2.5f)})
    {
        const float expected = terrain->GetHeight(position) + 0.5f;
        CHECK(DropSphere(scene_, position).y_ == Catch::Approx(expected).margin(0.05f));
    }
}

TEST_CASE_METHOD(ShapeTest, "A sphere rests on a static plane with an offset", "[shapes]")
{
    CollisionShape* plane = CreateShapeBody(scene_, Vector3::ZERO, 0.0f);
    plane->SetStaticPlane(Vector3(0.0f, 2.0f, 0.0f));
    REQUIRE(plane->GetCollisionShape());
    CHECK(DropSphere(scene_, Vector3(3.0f, 5.0f, 3.0f)).y_ == Catch::Approx(2.5f).margin(0.05f));
}

TEST_CASE_METHOD(ShapeTest, "The geometry cache returns the same data for the same model", "[shapes]")
{
    const auto model = CreateBoxModel(context_, Vector3::ONE);
    for (const ShapeType type : {SHAPE_TRIANGLEMESH, SHAPE_CONVEXHULL, SHAPE_GIMPACTMESH})
    {
        CollisionShape* first = CreateShapeBody(scene_, Vector3::ZERO, 0.0f);
        CollisionShape* second = CreateShapeBody(scene_, Vector3::ZERO, 0.0f);
        first->SetModel(model);
        first->SetShapeType(type);
        second->SetModel(model);
        second->SetShapeType(type);
        REQUIRE(first->GetCollisionShape());
        CHECK(first->GetGeometryData() == second->GetGeometryData());
    }
}

TEST_CASE_METHOD(ShapeTest, "Invalid geometry gives no shape and no crash", "[shapes]")
{
    CollisionShape* shape = CreateShapeBody(scene_, Vector3::ZERO, 1.0f);
    shape->SetTriangleMesh(MakeShared<Model>(context_));
    CHECK_FALSE(shape->GetCollisionShape());

    const auto flat = CreateModel(context_, {Vector3::ZERO, Vector3::RIGHT, Vector3::FORWARD, Vector3(1, 0, 1)}, {0, 1, 2});
    shape->SetConvexHull(flat);
    CHECK_FALSE(shape->GetCollisionShape());
    const auto line = CreateModel(context_, {Vector3::ZERO, Vector3::ZERO, Vector3::ZERO}, {0, 1, 2});
    shape->SetConvexHull(line);
    CHECK_FALSE(shape->GetCollisionShape());
    shape->SetTriangleMesh(line);
    CHECK_FALSE(shape->GetCollisionShape());
    Tests::StepPhysics(world_, 2);
}

TEST_CASE_METHOD(ShapeTest, "Bad indices and draw ranges are skipped", "[shapes]")
{
    const ea::vector<Vector3> vertices{Vector3::ZERO, Vector3::RIGHT, Vector3::FORWARD, Vector3::UP};
    CollisionShape* shape = CreateShapeBody(scene_, Vector3::ZERO, 0.0f);

    shape->SetTriangleMesh(CreateModel(context_, vertices, {0, 1, 60000}));
    CHECK_FALSE(shape->GetCollisionShape());
    // The good triangle stays
    shape->SetTriangleMesh(CreateModel(context_, vertices, {0, 2, 1, 0, 1, 60000}));
    CHECK(shape->GetCollisionShape());

    const auto longIndices = CreateModel(context_, vertices, {0, 2, 1});
    longIndices->GetGeometry(0, 0)->SetDrawRange(TRIANGLE_LIST, 0, 30000, 0, 4, false);
    shape->SetTriangleMesh(longIndices);
    CHECK_FALSE(shape->GetCollisionShape());

    const auto longVertices = CreateModel(context_, vertices, {0, 2, 1});
    longVertices->GetGeometry(0, 0)->SetDrawRange(TRIANGLE_LIST, 0, 3, 0, 100000, false);
    shape->SetConvexHull(longVertices);
    CHECK_FALSE(shape->GetCollisionShape());
}
