// Copyright (c) 2026 the rbfx project.
// This work is licensed under the terms of the MIT license.
// For a copy, see <https://opensource.org/licenses/MIT> or the accompanying LICENSE file.

#include <Urho3D/Core/CoreEvents.h>
#include <Urho3D/Graphics/DebugRenderer.h>
#include <Urho3D/Graphics/Light.h>
#include <Urho3D/Graphics/Material.h>
#include <Urho3D/Graphics/Model.h>
#include <Urho3D/Graphics/Octree.h>
#include <Urho3D/Graphics/Skybox.h>
#include <Urho3D/Graphics/StaticModel.h>
#include <Urho3D/Graphics/Viewport.h>
#include <Urho3D/Graphics/Zone.h>
#include <Urho3D/Physics/CollisionShape.h>
#include <Urho3D/Physics/PhysicsWorld.h>
#include <Urho3D/Physics/RigidBody.h>
#include <Urho3D/UI/Font.h>
#include <Urho3D/UI/Text.h>
#include <Urho3D/UI/Text3D.h>

#include "Constraints.h"
#include "SampleRegistry.h"

#include <Urho3D/DebugNew.h>

JOLT_SAMPLE(Constraints, "Constraints")

Constraints::Constraints(Context* context) :
    Sample(context)
{
}

void Constraints::Start()
{
    Sample::Start();

    CreateScene();
    CreateInstructions();
    SetViewport(0, MakeShared<Viewport>(context_, scene_, cameraNode_->GetComponent<Camera>()));
    SubscribeToEvent(E_POSTRENDERUPDATE, URHO3D_HANDLER(Constraints, HandlePostRenderUpdate));

    SetMouseMode(MM_RELATIVE);
    SetMouseVisible(false);
}

void Constraints::CreateScene()
{
    auto* cache = GetSubsystem<ResourceCache>();

    // The sample can start again, so remove the pointers to the old scene
    constraints_.clear();
    direction_ = 1.0f;
    motorTime_ = 0.0f;

    scene_ = new Scene(context_);
    scene_->CreateComponent<Octree>();
    scene_->CreateComponent<PhysicsWorld>();
    scene_->CreateComponent<DebugRenderer>();

    auto* zone = scene_->CreateChild("Zone")->CreateComponent<Zone>();
    zone->SetBoundingBox(BoundingBox(-1000.0f, 1000.0f));
    zone->SetAmbientColor(Color(0.35f, 0.35f, 0.35f));

    Node* lightNode = scene_->CreateChild("DirectionalLight");
    lightNode->SetDirection(Vector3(0.6f, -1.0f, 0.8f));
    auto* light = lightNode->CreateComponent<Light>();
    light->SetLightType(LIGHT_DIRECTIONAL);
    light->SetCastShadows(true);
    light->SetShadowBias(BiasParameters(0.00025f, 0.5f));
    light->SetShadowCascade(CascadeParameters(10.0f, 50.0f, 200.0f, 0.0f, 0.8f));

    Node* skyNode = scene_->CreateChild("Sky");
    skyNode->SetScale(500.0f);
    auto* skybox = skyNode->CreateComponent<Skybox>();
    skybox->SetModel(cache->GetResource<Model>("Models/Box.mdl"));
    skybox->SetMaterial(cache->GetResource<Material>("Materials/Skybox.xml"));

    CreateBox(Vector3(0.0f, -0.5f, 0.0f), Vector3(100.0f, 1.0f, 100.0f), 0.0f, "StoneTiled");

    // Point: a chain of boxes below a static body
    RigidBody* link = CreateBox(Vector3(-8.0f, 7.5f, 0.0f), Vector3(1.0f, 0.4f, 0.4f), 0.0f, "StoneTiled");
    for (int i = 0; i < 6; ++i)
    {
        const float y = 6.9f - 0.75f * i;
        RigidBody* next = CreateBox(Vector3(-8.0f, y, 0.0f), Vector3(0.35f, 0.6f, 0.35f), 1.0f);
        Join(next, CONSTRAINT_POINT, link, Vector3(-8.0f, y + 0.375f, 0.0f));
        link = next;
    }
    chainEnd_ = link;
    CreateLabel(Vector3(-8.0f, 8.2f, 0.0f), "Point");

    // Hinge: a door with limits. The velocity of the center agrees with the rotation about the hinge.
    CreateModel(Vector3(-5.6f, 1.6f, 0.0f), Vector3(0.2f, 3.2f, 0.2f), "StoneTiled");
    door_ = CreateBox(Vector3(-4.4f, 1.6f, 0.0f), Vector3(2.0f, 3.0f, 0.2f), 3.0f);
    Constraint* hinge = Join(door_, CONSTRAINT_HINGE, nullptr, Vector3(-5.4f, 1.6f, 0.0f), Vector3::UP);
    hinge->SetLowLimit(Vector2(-60.0f, 0.0f));
    hinge->SetHighLimit(Vector2(60.0f, 0.0f));
    door_->SetAngularVelocity(Vector3(0.0f, 3.0f, 0.0f));
    door_->SetLinearVelocity(Vector3(0.0f, 0.0f, -3.0f));
    CreateLabel(Vector3(-4.4f, 3.6f, 0.0f), "Hinge, limits +-60");

    // Slider: the rail ends show where the body stops. CFM > 0 lets the second body go a short distance more.
    for (int i = 0; i < 2; ++i)
    {
        const Vector3 center(-0.4f, 4.2f - 2.4f * i, 0.0f);
        CreateModel(center, Vector3(3.6f, 0.08f, 0.08f), "StoneTiled");
        for (float side : {-1.0f, 1.0f})
            CreateModel(center + Vector3(side * 1.85f, 0.0f, 0.0f), Vector3(0.1f, 0.8f, 0.8f), "StoneTiled");

        sliders_[i] = CreateBox(center, Vector3(0.6f, 0.6f, 0.6f), 1.0f);
        Constraint* slider = Join(sliders_[i], CONSTRAINT_SLIDER, nullptr, center, Vector3::RIGHT);
        slider->SetLowLimit(Vector2(-1.5f, 0.0f));
        slider->SetHighLimit(Vector2(1.5f, 0.0f));
        if (i == 1)
            slider->SetCFM(0.2f);
        CreateLabel(center + Vector3(0.0f, 0.8f, 0.0f), i == 0 ? "Slider, hard limits" : "Slider, soft limits");
    }

    // Cone twist: a short pendulum. The twist axis points down.
    CreateModel(Vector3(3.4f, 4.6f, 0.0f), Vector3(0.3f, 0.3f, 0.3f), "StoneTiled");
    pendulum_ = CreateBox(Vector3(3.4f, 3.4f, 0.0f), Vector3(0.8f, 2.0f, 0.3f), 1.0f);
    Constraint* coneTwist = Join(pendulum_, CONSTRAINT_CONETWIST, nullptr, Vector3(3.4f, 4.6f, 0.0f), Vector3::DOWN);
    coneTwist->SetHighLimit(Vector2(30.0f, 35.0f)); // Twist, swing
    CreateLabel(Vector3(3.4f, 5.8f, 0.0f), "Cone twist\ntwist 30, swing 35");

    // Disable collision: each dynamic box starts inside a static box, on a slider
    for (int i = 0; i < 2; ++i)
    {
        const Vector3 base(7.0f, 4.2f - 2.4f * i, 0.0f);
        const Vector3 start = base + Vector3(0.4f, 0.0f, 0.0f);
        RigidBody* fixed = CreateBox(base, Vector3(0.8f, 0.8f, 0.8f), 0.0f, "StoneTiled");
        overlap_[i] = CreateBox(start, Vector3(0.8f, 0.8f, 0.8f), 1.0f);
        Constraint* slider = Join(overlap_[i], CONSTRAINT_SLIDER, fixed, start, Vector3::RIGHT);
        slider->SetLowLimit(Vector2(-0.4f, 0.0f));
        slider->SetHighLimit(Vector2(1.5f, 0.0f));
        slider->SetDisableCollision(i == 0);
        CreateLabel(base + Vector3(0.5f, 0.9f, 0.0f), i == 0 ? "Collision off" : "Collision on");
    }

    // Zero rest threshold: the left body can sleep, the right body can not
    for (int i = 0; i < 2; ++i)
    {
        const float x = -5.4f + 2.8f * i;
        CreateModel(Vector3(x, 7.0f, 0.0f), Vector3(0.3f, 0.3f, 0.3f), "StoneTiled");
        resting_[i] = CreateBox(Vector3(x, 6.0f, 0.0f), Vector3(0.6f, 0.6f, 0.6f), 1.0f);
        Join(resting_[i], CONSTRAINT_POINT, nullptr, Vector3(x, 7.0f, 0.0f));
        restLabels_[i] = CreateLabel(Vector3(x, 7.7f, 0.0f), EMPTY_STRING);
    }
    resting_[1]->SetLinearRestThreshold(0.0f);
    resting_[1]->SetAngularRestThreshold(0.0f);

    // Velocity motor: the powered door turns between the limits
    CreateModel(Vector3(-12.1f, 1.6f, 0.0f), Vector3(0.2f, 3.2f, 0.2f), "StoneTiled");
    RigidBody* poweredDoor = CreateBox(Vector3(-10.9f, 1.6f, 0.0f), Vector3(2.0f, 3.0f, 0.2f), 3.0f);
    poweredDoor_ = Join(poweredDoor, CONSTRAINT_HINGE, nullptr, Vector3(-11.9f, 1.6f, 0.0f), Vector3::UP);
    poweredDoor_->SetHighLimit(Vector2(90.0f, 0.0f));
    poweredDoor_->SetMotorMaxForce(100.0f);
    poweredDoor_->SetMotorMode(CONSTRAINT_MOTOR_VELOCITY);
    CreateLabel(Vector3(-10.9f, 3.6f, 0.0f), "Velocity motor");

    // Position motor: the lift carries a box
    const Vector3 liftBase(10.5f, 0.3f, 0.0f);
    RigidBody* platform = CreateBox(liftBase, Vector3(2.0f, 0.3f, 2.0f), 2.0f, "StoneTiled");
    CreateBox(liftBase + Vector3(0.0f, 0.5f, 0.0f), Vector3(0.6f, 0.6f, 0.6f), 0.5f);
    lift_ = Join(platform, CONSTRAINT_SLIDER, nullptr, liftBase, Vector3::UP);
    lift_->SetHighLimit(Vector2(3.0f, 0.0f));
    lift_->SetMotorSpringFrequency(4.0f);
    lift_->SetMotorMode(CONSTRAINT_MOTOR_POSITION);
    CreateLabel(Vector3(10.5f, 6.0f, 0.0f), "Position motor");

    cameraNode_ = scene_->CreateChild("Camera");
    cameraNode_->CreateComponent<Camera>()->SetFarClip(500.0f);
    cameraNode_->SetPosition(Vector3(0.0f, 4.6f, -24.0f));

    // The door and the resting bodies get no impulse at the start
    chainEnd_->ApplyImpulse(Vector3(4.0f, 0.0f, 1.0f));
    for (RigidBody* slider : sliders_)
        slider->ApplyImpulse(Vector3(5.0f, 0.0f, 0.0f));
    pendulum_->ApplyImpulse(Vector3(2.0f, 0.0f, 2.0f));
    pendulum_->ApplyTorqueImpulse(Vector3(0.0f, 1.0f, 0.0f));
}

void Constraints::CreateInstructions()
{
    auto* cache = GetSubsystem<ResourceCache>();

    auto* text = GetUIRoot()->CreateChild<Text>();
    text->SetText(
        "Constraints: point, hinge, slider, cone twist,\n"
        "soft limits, disable collision,\n"
        "zero rest threshold, motors\n"
        "R: impulse  Space: debug draw  WASD, mouse: move"
    );
    text->SetFont(cache->GetResource<Font>("Fonts/Anonymous Pro.ttf"), 15);
    text->SetTextAlignment(HA_CENTER);
    text->SetHorizontalAlignment(HA_CENTER);
    text->SetPosition(0, 10);
}

Node* Constraints::CreateModel(const Vector3& position, const Vector3& size, const char* material)
{
    auto* cache = GetSubsystem<ResourceCache>();

    Node* node = scene_->CreateChild("Box");
    node->SetPosition(position);
    node->SetScale(size);
    auto* model = node->CreateComponent<StaticModel>();
    model->SetModel(cache->GetResource<Model>("Models/Box.mdl"));
    model->SetMaterial(cache->GetResource<Material>(Format("Materials/{}.xml", material)));
    model->SetCastShadows(true);
    return node;
}

RigidBody* Constraints::CreateBox(const Vector3& position, const Vector3& size, float mass, const char* material)
{
    Node* node = CreateModel(position, size, material);
    auto* body = node->CreateComponent<RigidBody>();
    node->CreateComponent<CollisionShape>()->SetBox(Vector3::ONE);
    body->SetMass(mass);
    return body;
}

Constraint* Constraints::Join(RigidBody* body, ConstraintType type, RigidBody* other, const Vector3& pivot,
    const Vector3& axis)
{
    auto* constraint = body->GetNode()->CreateComponent<Constraint>();
    constraint->SetConstraintType(type);
    constraint->SetOtherBody(other);
    constraint->SetAxis(axis);
    constraint->SetOtherAxis(axis);
    constraint->SetWorldPosition(pivot);
    constraints_.push_back(constraint);
    return constraint;
}

Text3D* Constraints::CreateLabel(const Vector3& position, const ea::string& text)
{
    auto* cache = GetSubsystem<ResourceCache>();

    Node* node = scene_->CreateChild("Label");
    node->SetPosition(position);
    node->SetScale(1.7f);
    auto* label = node->CreateComponent<Text3D>();
    label->SetFont(cache->GetResource<Font>("Fonts/Anonymous Pro.ttf"), 24);
    label->SetText(text);
    label->SetAlignment(HA_CENTER, VA_CENTER);
    label->SetTextAlignment(HA_CENTER);
    label->SetTextEffect(TE_STROKE);
    label->SetEffectColor(Color::BLACK);
    return label;
}

void Constraints::Kick()
{
    direction_ = -direction_;

    chainEnd_->ApplyImpulse(Vector3(4.0f * direction_, 0.0f, 1.0f));
    // The impulse at the free edge turns the door about the hinge
    door_->ApplyImpulse(Vector3(0.0f, 0.0f, -6.0f * direction_), door_->GetNode()->GetWorldRotation() * Vector3(1.0f, 0.0f, 0.0f));
    for (RigidBody* slider : sliders_)
        slider->ApplyImpulse(Vector3(5.0f * direction_, 0.0f, 0.0f));
    pendulum_->ApplyImpulse(Vector3(2.0f * direction_, 0.0f, 2.0f));
    pendulum_->ApplyTorqueImpulse(Vector3(0.0f, direction_, 0.0f));
    for (RigidBody* body : overlap_)
        body->ApplyImpulse(Vector3(3.0f * direction_, 0.0f, 0.0f));
    for (RigidBody* body : resting_)
        body->ApplyImpulse(Vector3(2.0f * direction_, 0.0f, 0.0f));
}

void Constraints::UpdateMotors(float timeStep)
{
    motorTime_ += timeStep;
    const bool forward = static_cast<int>(motorTime_ / 3.0f) % 2 == 0;

    poweredDoor_->SetMotorTargetVelocity(forward ? 45.0f : -45.0f);

    // Move the target slowly, so that the box stays on the platform
    const float goal = forward ? 0.0f : 3.0f;
    const float position = lift_->GetMotorTargetPosition();
    lift_->SetMotorTargetPosition(position + Clamp(goal - position, -timeStep, timeStep));
}

void Constraints::Update(float timeStep)
{
    UpdateMotors(timeStep);

    for (int i = 0; i < 2; ++i)
    {
        restLabels_[i]->SetText(Format("{}\n{}", i == 0 ? "Default" : "Threshold 0",
            resting_[i]->IsActive() ? "awake" : "asleep"));
    }

    // Do not read the input if the UI has a focused element (the console)
    if (GetSubsystem<UI>()->GetFocusElement())
        return;

    auto* input = GetSubsystem<Input>();
    const float MOVE_SPEED = 20.0f;
    const float MOUSE_SENSITIVITY = 0.1f;

    const IntVector2 mouseMove = input->GetMouseMove();
    yaw_ += MOUSE_SENSITIVITY * mouseMove.x_;
    pitch_ = Clamp(pitch_ + MOUSE_SENSITIVITY * mouseMove.y_, -90.0f, 90.0f);
    cameraNode_->SetRotation(Quaternion(pitch_, yaw_, 0.0f));

    if (input->GetKeyDown(KEY_W))
        cameraNode_->Translate(Vector3::FORWARD * MOVE_SPEED * timeStep);
    if (input->GetKeyDown(KEY_S))
        cameraNode_->Translate(Vector3::BACK * MOVE_SPEED * timeStep);
    if (input->GetKeyDown(KEY_A))
        cameraNode_->Translate(Vector3::LEFT * MOVE_SPEED * timeStep);
    if (input->GetKeyDown(KEY_D))
        cameraNode_->Translate(Vector3::RIGHT * MOVE_SPEED * timeStep);

    if (input->GetKeyPress(KEY_R))
        Kick();
    if (input->GetKeyPress(KEY_SPACE))
        drawDebug_ = !drawDebug_;
}

void Constraints::HandlePostRenderUpdate(StringHash eventType, VariantMap& eventData)
{
    if (!drawDebug_)
        return;

    // No depth test, because the constraint frames are inside the bodies
    auto* debug = scene_->GetComponent<DebugRenderer>();
    for (Constraint* constraint : constraints_)
        constraint->DrawDebugGeometry(debug, false);
}
