// Copyright (c) 2026 the rbfx project.
// This work is licensed under the terms of the MIT license.
// For a copy, see <https://opensource.org/licenses/MIT> or the accompanying LICENSE file.

#include <Urho3D/Core/CoreEvents.h>
#include <Urho3D/Graphics/Camera.h>
#include <Urho3D/Graphics/DebugRenderer.h>
#include <Urho3D/Graphics/Light.h>
#include <Urho3D/Graphics/Material.h>
#include <Urho3D/Graphics/Model.h>
#include <Urho3D/Graphics/Octree.h>
#include <Urho3D/Graphics/Renderer.h>
#include <Urho3D/Graphics/StaticModel.h>
#include <Urho3D/Graphics/Zone.h>
#include <Urho3D/Input/Input.h>
#include <Urho3D/Physics/CollisionShape.h>
#include <Urho3D/Physics/PhysicsWorld.h>
#include <Urho3D/Physics/RigidBody.h>
#include <Urho3D/Resource/ResourceCache.h>
#include <Urho3D/Scene/Scene.h>
#include <Urho3D/UI/Font.h>
#include <Urho3D/UI/Text.h>
#include <Urho3D/UI/Text3D.h>
#include <Urho3D/UI/UI.h>

#include <Jolt/Jolt.h>
#include <Jolt/Physics/Collision/Shape/TaperedCapsuleShape.h>

#include "Shapes.h"
#include "SampleRegistry.h"

#include <Urho3D/DebugNew.h>

namespace
{

/// A shape type that ShapeType does not have: a capsule with two different radii.
/// It has no URHO3D_OBJECT on purpose. RigidBody finds only components of the exact type CollisionShape.
class TaperedCapsule : public CollisionShape
{
public:
    using CollisionShape::CollisionShape;

protected:
    JPH::Shape* UpdateDerivedShape(int shapeType, const Vector3& newWorldScale) override
    {
        // shortcut: the node scale has no effect, add JPH::ScaledShape if a scaled node is necessary.
        shapeRef_ = JPH::TaperedCapsuleShapeSettings(0.5f, 0.25f, 0.6f).Create().Get();
        return shapeRef_.GetPtr();
    }

private:
    JPH::Ref<JPH::Shape> shapeRef_;
};

}

JOLT_SAMPLE(Shapes, "Shapes")

Shapes::Shapes(Context* context)
    : Sample(context)
{
}

void Shapes::Start()
{
    Sample::Start();
    SetLogoVisible(false);

    CreateScene();
    CreateShapeRow();
    CreateStaticStations();
    CreateMaterialStations();
    CreateInstructions();

    auto* camera = cameraNode_->GetComponent<Camera>();
    SetViewport(0, MakeShared<Viewport>(context_, scene_, camera));

    SubscribeToEvent(E_POSTRENDERUPDATE, URHO3D_HANDLER(Shapes, HandlePostRenderUpdate));

    SetMouseMode(MM_RELATIVE);
    SetMouseVisible(false);
}

void Shapes::CreateScene()
{
    scene_ = new Scene(context_);
    scene_->CreateComponent<Octree>();
    scene_->CreateComponent<PhysicsWorld>();
    scene_->CreateComponent<DebugRenderer>();

    auto* zone = scene_->CreateChild("Zone")->CreateComponent<Zone>();
    zone->SetBoundingBox(BoundingBox(-1000.0f, 1000.0f));
    zone->SetAmbientColor(Color(0.35f, 0.35f, 0.35f));
    zone->SetFogColor(Color(0.3f, 0.4f, 0.5f));
    zone->SetFogStart(300.0f);
    zone->SetFogEnd(500.0f);

    Node* lightNode = scene_->CreateChild("DirectionalLight");
    lightNode->SetDirection(Vector3(0.6f, -1.0f, 0.8f));
    auto* light = lightNode->CreateComponent<Light>();
    light->SetLightType(LIGHT_DIRECTIONAL);
    light->SetCastShadows(true);
    light->SetShadowBias(BiasParameters(0.00025f, 0.5f));
    light->SetShadowCascade(CascadeParameters(10.0f, 50.0f, 200.0f, 0.0f, 0.8f));

    // The floor is a static plane. The model only shows it.
    CreateVisual("Models/Box.mdl", "Materials/StoneTiled.xml", Vector3(0.0f, -0.5f, 0.0f), Vector3(80.0f, 1.0f, 80.0f));
    Node* planeNode = scene_->CreateChild("Floor");
    AddPhysics(planeNode, 0.0f)->SetStaticPlane();
    // The world combines friction and restitution as a product. 1 keeps the value of the other body.
    auto* floorBody = planeNode->GetComponent<RigidBody>();
    floorBody->SetFriction(1.0f);
    floorBody->SetRestitution(1.0f);

    cameraNode_ = scene_->CreateChild("Camera");
    cameraNode_->CreateComponent<Camera>()->SetFarClip(500.0f);
    cameraNode_->SetPosition(Vector3(0.0f, 24.0f, -33.0f));
    pitch_ = 35.0f;
    cameraNode_->SetRotation(Quaternion(pitch_, 0.0f, 0.0f));
}

void Shapes::CreateShapeRow()
{
    auto* cache = GetSubsystem<ResourceCache>();
    const ea::string stone = "Materials/StoneSmall.xml";
    const char* names[] = {"Box", "Sphere", "Cylinder", "Capsule", "Cone", "Convex hull", "GImpact mesh", "Custom shape"};
    const auto position = [](int i) { return Vector3(-14.0f + 4.0f * i, 3.0f, 12.0f); };
    for (int i = 0; i < 8; ++i)
        CreateLabel(names[i], position(i) + Vector3(0.0f, i % 2 ? 2.2f : 1.0f, 0.0f));

    AddPhysics(CreateVisual("Models/Box.mdl", stone, position(0)), 1.0f)->SetBox(Vector3::ONE);
    AddPhysics(CreateVisual("Models/Sphere.mdl", stone, position(1)), 1.0f)->SetSphere(1.0f);
    AddPhysics(CreateVisual("Models/Cylinder.mdl", stone, position(2)), 1.0f)->SetCylinder(1.0f, 1.0f);

    Node* capsule = scene_->CreateChild("Capsule");
    capsule->SetPosition(position(3));
    const auto addPart = [&](Node* parent, const char* model, const Vector3& offset, const Vector3& scale)
    {
        Node* part = CreateVisual(model, stone, Vector3::ZERO);
        part->SetParent(parent);
        part->SetPosition(offset);
        part->SetScale(scale);
    };
    addPart(capsule, "Models/Cylinder.mdl", Vector3::ZERO, Vector3::ONE);
    addPart(capsule, "Models/Sphere.mdl", Vector3(0.0f, 0.5f, 0.0f), Vector3::ONE);
    addPart(capsule, "Models/Sphere.mdl", Vector3(0.0f, -0.5f, 0.0f), Vector3::ONE);
    AddPhysics(capsule, 1.0f)->SetCapsule(1.0f, 2.0f);

    AddPhysics(CreateVisual("Models/Cone.mdl", stone, position(4)), 1.0f)->SetCone(1.0f, 1.0f);

    auto* teaPot = cache->GetResource<Model>("Models/TeaPot.mdl");
    AddPhysics(CreateVisual("Models/TeaPot.mdl", stone, position(5), Vector3::ONE * 3.0f), 1.0f)->SetConvexHull(teaPot);

    // A dynamic mesh does not collide with the static plane. A static box holds the GImpact body.
    CreateBox(Vector3(position(6).x_, 0.25f, position(6).z_), Vector3(2.5f, 0.5f, 2.5f), 0.0f);
    auto* torus = cache->GetResource<Model>("Models/Torus.mdl");
    AddPhysics(CreateVisual("Models/Torus.mdl", stone, position(6)), 1.0f)->SetGImpactMesh(torus);

    Node* custom = scene_->CreateChild("Custom");
    custom->SetPosition(position(7));
    addPart(custom, "Models/Sphere.mdl", Vector3(0.0f, 0.5f, 0.0f), Vector3::ONE * 0.5f);
    addPart(custom, "Models/Sphere.mdl", Vector3(0.0f, -0.5f, 0.0f), Vector3::ONE * 1.2f);
    custom->CreateComponent<RigidBody>()->SetMass(1.0f);
    auto customShape = MakeShared<TaperedCapsule>(context_);
    custom->AddComponent(customShape, 0);
    customShape->SetShapeType(static_cast<ShapeType>(SHAPE_GIMPACTMESH + 1));
}

void Shapes::CreateStaticStations()
{
    auto* cache = GetSubsystem<ResourceCache>();

    // The plane is upside down. The sphere lands on the back faces of the triangles.
    const Vector3 meshPosition(7.0f, 1.5f, -6.0f);
    Node* mesh = CreateVisual("Models/Plane.mdl", "Materials/StoneTiled.xml", meshPosition, Vector3(4.0f, 1.0f, 4.0f),
        Quaternion(180.0f, 0.0f, 0.0f));
    auto* meshObject = mesh->GetComponent<StaticModel>();
    SharedPtr<Material> twoSided = meshObject->GetMaterial()->Clone();
    twoSided->SetCullMode(CULL_NONE);
    meshObject->SetMaterial(twoSided);
    AddPhysics(mesh, 0.0f)->SetTriangleMesh(cache->GetResource<Model>("Models/Plane.mdl"));
    CreateSphere(meshPosition + Vector3(0.0f, 2.0f, 0.0f));
    CreateLabel("Triangle mesh, back face", meshPosition + Vector3(2.0f, 1.5f, 0.0f));

    const Vector3 lodPosition(15.0f, 0.0f, -5.0f);
    Node* lodNode = CreateVisual("Models/Mushroom.mdl", "Materials/Mushroom.xml", lodPosition, Vector3::ONE * 3.0f);
    CollisionShape* lodShape = AddPhysics(lodNode, 0.0f);
    lodShape->SetTriangleMesh(cache->GetResource<Model>("Models/Mushroom.mdl"));
    lodShape->SetLodLevel(1);
    CreateBox(lodPosition + Vector3(0.0f, 5.0f, 0.0f), Vector3::ONE * 0.8f, 1.0f);
    CreateLabel("Mesh with LOD level 1", lodPosition + Vector3(0.0f, 0.0f, -3.0f));
}

void Shapes::CreateMaterialStations()
{
    // Restitution 0 to 1.
    for (int i = 0; i < 5; ++i)
        CreateSphere(Vector3(-15.0f + 1.8f * i, 4.0f, 2.0f))->SetRestitution(0.25f * i);
    CreateLabel("Restitution 0 .. 1", Vector3(-11.4f, 0.0f, 0.0f));

    // Friction 0 to 1 on a tilted box. A wall stops the boxes that slide.
    const Quaternion tilt(-20.0f, 0.0f, 0.0f);
    const Vector3 rampCenter(1.0f, 1.6f, 1.0f);
    CreateBox(rampCenter, Vector3(10.0f, 0.4f, 7.0f), 0.0f, tilt)->SetFriction(1.0f);
    CreateBox(Vector3(1.0f, 0.5f, -2.8f), Vector3(10.0f, 1.0f, 0.4f), 0.0f);
    for (int i = 0; i < 5; ++i)
    {
        const Vector3 position = rampCenter + tilt * Vector3(-4.0f + 2.0f * i, 0.65f, 2.0f);
        CreateBox(position, Vector3(0.9f, 0.9f, 0.9f), 1.0f, tilt)->SetFriction(0.25f * i);
    }
    CreateLabel("Friction 0 .. 1", Vector3(rampCenter.x_, 0.1f, -3.4f));

    // The same start velocity, different rolling friction and damping. A wall stops the free sphere.
    const char* names[] = {"None", "Rolling friction 0.2", "Linear damping 0.8", "Angular damping 0.9"};
    for (int i = 0; i < 4; ++i)
    {
        const float z = -3.5f - 1.8f * i;
        RigidBody* body = CreateSphere(Vector3(-12.0f, 0.5f, z));
        body->SetFriction(1.0f);
        if (i == 1)
            body->SetRollingFriction(0.2f);
        if (i == 2)
            body->SetLinearDamping(0.8f);
        if (i == 3)
            body->SetAngularDamping(0.9f);
        body->SetLinearVelocity(Vector3(5.0f, 0.0f, 0.0f));
        CreateLabel(names[i], Vector3(-15.0f, 0.5f, z));
    }
    CreateBox(Vector3(0.0f, 0.5f, -6.2f), Vector3(0.4f, 1.0f, 8.0f), 0.0f);

    // Axis factors. Each box starts with a velocity to the side and a tilt.
    const Quaternion skew(0.0f, 0.0f, 30.0f);
    RigidBody* linear = CreateBox(Vector3(2.5f, 3.0f, -8.0f), Vector3::ONE, 1.0f, skew);
    linear->SetLinearFactor(Vector3(0.0f, 1.0f, 0.0f));
    linear->SetLinearVelocity(Vector3(4.0f, 0.0f, 4.0f));
    CreateLabel("Locked linear X/Z", Vector3(2.0f, 3.0f, -8.0f));
    RigidBody* angular = CreateBox(Vector3(8.0f, 3.0f, -10.0f), Vector3::ONE, 1.0f, skew);
    angular->SetAngularFactor(Vector3::ZERO);
    CreateLabel("Locked rotation", Vector3(8.0f, 3.0f, -10.0f));
}

void Shapes::CreateInstructions()
{
    auto* text = GetUIRoot()->CreateChild<Text>();
    text->SetText(
        "Collision shapes, static plane, triangle mesh, LOD level, custom shape\n"
        "Restitution, friction, rolling friction, damping, axis factors\n"
        "WASD and mouse to move, Space to toggle physics debug geometry");
    text->SetFont(GetSubsystem<ResourceCache>()->GetResource<Font>("Fonts/Anonymous Pro.ttf"), 10);
    text->SetTextAlignment(HA_CENTER);
    text->SetHorizontalAlignment(HA_CENTER);
    text->SetVerticalAlignment(VA_BOTTOM);
    text->SetPosition(0, -10);
}

Node* Shapes::CreateVisual(const ea::string& model, const ea::string& material, const Vector3& position,
    const Vector3& scale, const Quaternion& rotation)
{
    auto* cache = GetSubsystem<ResourceCache>();
    Node* node = scene_->CreateChild();
    node->SetTransform(position, rotation, scale);
    auto* object = node->CreateComponent<StaticModel>();
    object->SetModel(cache->GetResource<Model>(model));
    object->SetMaterial(cache->GetResource<Material>(material));
    object->SetCastShadows(true);
    return node;
}

CollisionShape* Shapes::AddPhysics(Node* node, float mass)
{
    node->CreateComponent<RigidBody>()->SetMass(mass);
    return node->CreateComponent<CollisionShape>();
}

RigidBody* Shapes::CreateBox(const Vector3& position, const Vector3& size, float mass, const Quaternion& rotation)
{
    Node* node = CreateVisual("Models/Box.mdl", "Materials/StoneSmall.xml", position, size, rotation);
    AddPhysics(node, mass)->SetBox(Vector3::ONE);
    return node->GetComponent<RigidBody>();
}

RigidBody* Shapes::CreateSphere(const Vector3& position)
{
    Node* node = CreateVisual("Models/Sphere.mdl", "Materials/StoneSmall.xml", position);
    AddPhysics(node, 1.0f)->SetSphere(1.0f);
    return node->GetComponent<RigidBody>();
}

void Shapes::CreateLabel(const ea::string& text, const Vector3& position)
{
    Node* node = scene_->CreateChild("Label");
    node->SetPosition(position);
    auto* label = node->CreateComponent<Text3D>();
    label->SetText(text);
    label->SetFont(GetSubsystem<ResourceCache>()->GetResource<Font>("Fonts/Anonymous Pro.ttf"), 60);
    label->SetAlignment(HA_CENTER, VA_BOTTOM);
    label->SetFaceCameraMode(FC_ROTATE_XYZ);
}

void Shapes::Update(float timeStep)
{
    if (GetSubsystem<UI>()->GetFocusElement())
        return;

    auto* input = GetSubsystem<Input>();
    const float moveSpeed = 20.0f * timeStep;

    const IntVector2 mouseMove = input->GetMouseMove();
    yaw_ += 0.1f * mouseMove.x_;
    pitch_ = Clamp(pitch_ + 0.1f * mouseMove.y_, -90.0f, 90.0f);
    cameraNode_->SetRotation(Quaternion(pitch_, yaw_, 0.0f));

    if (input->GetKeyDown(KEY_W))
        cameraNode_->Translate(Vector3::FORWARD * moveSpeed);
    if (input->GetKeyDown(KEY_S))
        cameraNode_->Translate(Vector3::BACK * moveSpeed);
    if (input->GetKeyDown(KEY_A))
        cameraNode_->Translate(Vector3::LEFT * moveSpeed);
    if (input->GetKeyDown(KEY_D))
        cameraNode_->Translate(Vector3::RIGHT * moveSpeed);

    if (input->GetKeyPress(KEY_SPACE))
        drawDebug_ = !drawDebug_;
}

void Shapes::HandlePostRenderUpdate(StringHash eventType, VariantMap& eventData)
{
    if (drawDebug_)
        scene_->GetComponent<PhysicsWorld>()->DrawDebugGeometry(true);
}
