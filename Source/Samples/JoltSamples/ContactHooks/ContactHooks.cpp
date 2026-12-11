// Copyright (c) 2026 the rbfx project.
// This work is licensed under the terms of the MIT license.
// For a copy, see <https://opensource.org/licenses/MIT> or the accompanying LICENSE file.

#include <Urho3D/Graphics/Light.h>
#include <Urho3D/Graphics/Model.h>
#include <Urho3D/Graphics/Octree.h>
#include <Urho3D/Graphics/StaticModel.h>
#include <Urho3D/Graphics/Zone.h>
#include <Urho3D/Physics/CollisionShape.h>
#include <Urho3D/Physics/PhysicsEvents.h>
#include <Urho3D/Physics/PhysicsWorld.h>
#include <Urho3D/Physics/RigidBody.h>
#include <Urho3D/UI/Font.h>
#include <Urho3D/UI/Text.h>
#include <Urho3D/UI/Text3D.h>

#include <Jolt/Jolt.h>

#include <Jolt/Physics/Body/Body.h>
#include <Jolt/Physics/Collision/ContactListener.h>

#include "ContactHooks.h"
#include "SampleRegistry.h"

#include <Urho3D/DebugNew.h>

JOLT_SAMPLE(ContactHooks, "ContactHooks")

namespace
{

const Vector3 BELT_START(-9.0f, 2.0f, 0.0f);
const Vector3 JUMP_START(6.0f, 0.5f, 0.0f);

}

ContactHooks::ContactHooks(Context* context) :
    Sample(context)
{
}

void ContactHooks::Start()
{
    Sample::Start();
    SetLogoVisible(false);
    CreateScene();
    SubscribeToEvents();

    auto* text = GetUIRoot()->CreateChild<Text>();
    text->SetFont(GetSubsystem<ResourceCache>()->GetResource<Font>("Fonts/Anonymous Pro.ttf"), 13);
    text->SetPosition(10, 10);
    text->SetText("Contact hooks: conveyor belt and one-way platform.\nWASD and mouse move the camera.");

    SetViewport(0, new Viewport(context_, scene_, cameraNode_->GetComponent<Camera>()));
    SetMouseMode(MM_RELATIVE);
    SetMouseVisible(false);
}

void ContactHooks::CreateScene()
{
    auto* cache = GetSubsystem<ResourceCache>();

    scene_ = new Scene(context_);
    scene_->CreateComponent<Octree>();
    scene_->CreateComponent<PhysicsWorld>();

    auto* zone = scene_->CreateChild("Zone")->CreateComponent<Zone>();
    zone->SetBoundingBox(BoundingBox(-1000.0f, 1000.0f));
    zone->SetAmbientColor(Color(0.3f, 0.3f, 0.3f));
    zone->SetFogColor(Color(0.5f, 0.6f, 0.7f));
    zone->SetFogStart(100.0f);
    zone->SetFogEnd(200.0f);

    Node* lightNode = scene_->CreateChild("DirectionalLight");
    lightNode->SetDirection(Vector3(0.6f, -1.0f, 0.8f));
    lightNode->CreateComponent<Light>()->SetLightType(LIGHT_DIRECTIONAL);

    const auto createMaterial = [cache](const Color& color)
    {
        SharedPtr<Material> material = cache->GetResource<Material>("Materials/DefaultWhite.xml")->Clone();
        material->SetShaderParameter("MatDiffColor", color);
        return material;
    };
    const auto floor = createMaterial(Color(0.25f, 0.25f, 0.28f));
    const auto blue = createMaterial(Color(0.1f, 0.3f, 0.9f));
    const auto yellow = createMaterial(Color(1.0f, 0.8f, 0.0f));
    const auto green = createMaterial(Color(0.1f, 0.8f, 0.2f));
    const auto red = createMaterial(Color(0.9f, 0.15f, 0.1f));

    CreateBox({0.0f, -0.5f, 0.0f}, {40.0f, 1.0f, 20.0f}, floor, 0.0f);

    belt_ = CreateBox({-5.0f, 0.5f, 0.0f}, {10.0f, 0.4f, 2.0f}, blue, 0.0f)->GetComponent<RigidBody>();
    cargo_ = CreateBox(BELT_START, Vector3::ONE, yellow, 1.0f);
    CreateLabel({-5.0f, 3.5f, 0.0f}, "Conveyor belt");

    platform_ = CreateBox({6.0f, 3.0f, 0.0f}, {4.0f, 0.3f, 3.0f}, green, 0.0f)->GetComponent<RigidBody>();
    jumper_ = CreateBox(JUMP_START, Vector3::ONE, red, 1.0f);
    CreateLabel({6.0f, 7.0f, 0.0f}, "One-way platform");

    cameraNode_ = scene_->CreateChild("Camera");
    cameraNode_->CreateComponent<Camera>()->SetFarClip(300.0f);
    cameraNode_->SetPosition(Vector3(0.0f, 8.0f, -18.0f));
    pitch_ = 18.0f;
    cameraNode_->SetRotation(Quaternion(pitch_, yaw_, 0.0f));
}

Node* ContactHooks::CreateBox(const Vector3& position, const Vector3& size, Material* material, float mass)
{
    Node* node = scene_->CreateChild("Box");
    node->SetPosition(position);
    node->SetScale(size);
    auto* model = node->CreateComponent<StaticModel>();
    model->SetModel(GetSubsystem<ResourceCache>()->GetResource<Model>("Models/Box.mdl"));
    model->SetMaterial(material);
    node->CreateComponent<RigidBody>()->SetMass(mass);
    node->CreateComponent<CollisionShape>()->SetBox(Vector3::ONE);
    return node;
}

void ContactHooks::CreateLabel(const Vector3& position, const ea::string& text)
{
    Node* node = scene_->CreateChild("Label");
    node->SetPosition(position);
    node->SetScale(2.5f);
    auto* label = node->CreateComponent<Text3D>();
    label->SetText(text);
    label->SetFont(GetSubsystem<ResourceCache>()->GetResource<Font>("Fonts/Anonymous Pro.ttf"), 30);
    label->SetAlignment(HA_CENTER, VA_CENTER);
    label->SetTextAlignment(HA_CENTER);
    label->SetFaceCameraMode(FC_ROTATE_XYZ);
}

void ContactHooks::SubscribeToEvents()
{
    auto* world = scene_->GetComponent<PhysicsWorld>();

    // The handlers run on job threads. They only read members that do not change during the step.
    world->OnContactSettings.Subscribe(this,
        [this](const JPH::Body& body1, const JPH::Body& body2, const JPH::ContactManifold&, JPH::ContactSettings& settings)
    {
        const auto isBelt = [this](const JPH::Body& body)
        { return reinterpret_cast<RigidBody*>(body.GetUserData()) == belt_; };
        const JPH::Vec3 speed(3.0f, 0.0f, 0.0f);
        // The relative velocity is the surface velocity of body 2 minus that of body 1
        if (isBelt(body1))
            settings.mRelativeLinearSurfaceVelocity = -speed;
        else if (isBelt(body2))
            settings.mRelativeLinearSurfaceVelocity = speed;
    });

    world->OnContactValidate.Subscribe(this, [this](const JPH::Body& body1, const JPH::Body& body2, bool& accept)
    {
        const bool first = reinterpret_cast<RigidBody*>(body1.GetUserData()) == platform_;
        if (!first && reinterpret_cast<RigidBody*>(body2.GetUserData()) != platform_)
            return;

        const JPH::Body& platform = first ? body1 : body2;
        const JPH::Body& other = first ? body2 : body1;
        // Only a body that is above the top of the platform collides with it
        if (other.GetWorldSpaceBounds().mMin.GetY() < platform.GetWorldSpaceBounds().mMax.GetY() - 0.2f)
            accept = false;
    });

    // Move the boxes back to their start every 4 seconds
    SubscribeToEvent(world, E_PHYSICSPRESTEP, [this]
    {
        const unsigned step = numSteps_++ % 240;
        if (step != 0)
            return;

        const auto restart = [](Node* node, const Vector3& position, const Vector3& velocity)
        {
            auto* body = node->GetComponent<RigidBody>();
            body->SetTransform(position, Quaternion::IDENTITY);
            body->SetLinearVelocity(velocity);
            body->SetAngularVelocity(Vector3::ZERO);
            body->Activate();
        };
        restart(cargo_, BELT_START, Vector3::ZERO);
        restart(jumper_, JUMP_START, {0.0f, 10.0f, 0.0f});
    });
}

void ContactHooks::Update(float timeStep)
{
    if (GetSubsystem<UI>()->GetFocusElement())
        return;

    auto* input = GetSubsystem<Input>();
    const IntVector2 mouseMove = input->GetMouseMove();
    yaw_ += 0.1f * mouseMove.x_;
    pitch_ = Clamp(pitch_ + 0.1f * mouseMove.y_, -90.0f, 90.0f);
    cameraNode_->SetRotation(Quaternion(pitch_, yaw_, 0.0f));
    const Vector3 move(static_cast<float>(input->GetKeyDown(KEY_D) - input->GetKeyDown(KEY_A)), 0.0f,
        static_cast<float>(input->GetKeyDown(KEY_W) - input->GetKeyDown(KEY_S)));
    cameraNode_->Translate(move * 20.0f * timeStep);
}
