// Copyright (c) 2026 the rbfx project.
// This work is licensed under the terms of the MIT license.
// For a copy, see <https://opensource.org/licenses/MIT> or the accompanying LICENSE file.

#include <Urho3D/Graphics/AnimationController.h>
#include <Urho3D/Graphics/Animation.h>
#include <Urho3D/Graphics/DebugRenderer.h>
#include <Urho3D/Graphics/Light.h>
#include <Urho3D/Graphics/Model.h>
#include <Urho3D/Graphics/Octree.h>
#include <Urho3D/Graphics/StaticModel.h>
#include <Urho3D/Graphics/Zone.h>
#include <Urho3D/IO/MemoryBuffer.h>
#include <Urho3D/Physics/CollisionShape.h>
#include <Urho3D/Physics/KinematicCharacterController.h>
#include <Urho3D/Physics/PhysicsEvents.h>
#include <Urho3D/Physics/PhysicsWorld.h>
#include <Urho3D/Physics/RigidBody.h>
#include <Urho3D/Physics/TriggerAnimator.h>
#include <Urho3D/UI/Font.h>
#include <Urho3D/UI/Text.h>
#include <Urho3D/UI/Text3D.h>

#include "Queries.h"
#include "SampleRegistry.h"

#include <Urho3D/DebugNew.h>

JOLT_SAMPLE(Queries, "Queries")

namespace
{

// Collision layers. Layer 1 is the default layer of the floor and of most bodies.
const unsigned LAYER_DEFAULT = 1;
const unsigned LAYER_QUERY = 2;
const unsigned LAYER_RED = 4;
const unsigned LAYER_BLUE = 8;

const Vector3 CAST_ORIGIN(-12.0f, 1.0f, 5.0f);
const Vector3 OVERLAP_CENTER(-3.0f, 0.5f, 5.0f);

}

Queries::Queries(Context* context) :
    Sample(context)
{
}

void Queries::Start()
{
    Sample::Start();
    SetLogoVisible(false);
    CreateScene();
    SubscribeToEvents();

    text_ = GetUIRoot()->CreateChild<Text>();
    text_->SetFont(GetSubsystem<ResourceCache>()->GetResource<Font>("Fonts/Anonymous Pro.ttf"), 13);
    text_->SetPosition(10, 10);

    SetViewport(0, new Viewport(context_, scene_, cameraNode_->GetComponent<Camera>()));
    SetMouseMode(MM_RELATIVE);
    SetMouseVisible(false);
}

void Queries::CreateScene()
{
    auto* cache = GetSubsystem<ResourceCache>();

    scene_ = new Scene(context_);
    scene_->CreateComponent<Octree>();
    scene_->CreateComponent<PhysicsWorld>();
    scene_->CreateComponent<DebugRenderer>();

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
    grey_ = createMaterial(Color(0.6f, 0.6f, 0.6f));
    red_ = createMaterial(Color(0.9f, 0.15f, 0.1f));
    blue_ = createMaterial(Color(0.1f, 0.3f, 0.9f));
    yellow_ = createMaterial(Color(1.0f, 0.8f, 0.0f));
    green_ = createMaterial(Color(0.1f, 0.8f, 0.2f));

    CreateBox({0.0f, -0.5f, 0.0f}, {60.0f, 1.0f, 40.0f}, createMaterial(Color(0.25f, 0.25f, 0.28f)), 0.0f);

    // Casts: a ring of static pillars around the origin. The convex shape is on a node without a rigid body.
    for (int i = 0; i < 7; ++i)
    {
        const Quaternion rotation(i * 360.0f / 7, Vector3::UP);
        CreateBox(CAST_ORIGIN + rotation * Vector3(0.0f, 0.0f, 3.5f), {1.0f, 2.0f, 1.0f}, grey_, 0.0f);
    }
    castShape_ = scene_->CreateChild("CastShape")->CreateComponent<CollisionShape>();
    castShape_->SetBox(Vector3::ONE * 0.8f);
    CreateLabel(CAST_ORIGIN + Vector3(0.0f, 3.0f, 0.0f), "Sphere cast\nconvex cast");

    // Overlap queries: a row of dynamic boxes on their own layer, so that the queries skip the floor.
    for (int i = -3; i <= 3; ++i)
    {
        Node* node = CreateBox(OVERLAP_CENTER + Vector3(i * 1.2f, 0.0f, 0.0f), Vector3::ONE * 0.9f, grey_, 1.0f);
        auto* body = node->GetComponent<RigidBody>();
        body->SetCollisionLayer(LAYER_QUERY);
        targets_.push_back(body);
    }
    CreateLabel(OVERLAP_CENTER + Vector3(0.0f, 3.0f, 0.0f), "Sphere query (yellow)\nBox query (green)");

    // Layers and masks: a red box and a blue box fall through each other. Both collide with the floor.
    for (int i = 0; i < 4; ++i)
    {
        const Vector3 position(4.0f, 1.0f + i * 1.5f, 5.0f);
        Node* red = CreateBox(position, Vector3::ONE, red_, 1.0f);
        red->GetComponent<RigidBody>()->SetCollisionLayerAndMask(LAYER_RED, LAYER_DEFAULT | LAYER_RED);
        Node* blue = CreateBox(position + Vector3(0.5f, 0.0f, -0.3f), Vector3::ONE, blue_, 1.0f);
        blue->GetComponent<RigidBody>()->SetCollisionLayerAndMask(LAYER_BLUE, LAYER_DEFAULT | LAYER_BLUE);
    }
    CreateLabel({4.0f, 6.5f, 5.0f}, "Layers and masks");

    // Collision event modes.
    const auto createCounted = [&](float x, Material* material, CollisionEventMode mode, unsigned& counter)
    {
        Node* node = CreateBox({x, 2.0f, 5.0f}, Vector3::ONE, material, 1.0f);
        node->GetComponent<RigidBody>()->SetCollisionEventMode(mode);
        SubscribeToEvent(node, E_NODECOLLISION, [&counter] { ++counter; });
    };
    createCounted(9.0f, red_, COLLISION_NEVER, numOff_);
    createCounted(11.5f, green_, COLLISION_ALWAYS, numAlways_);
    CreateLabel({10.2f, 3.5f, 5.0f}, "Events: never (red)\nalways (green)");

    // Kinematic body that pushes dynamic boxes into a trigger volume, which changes their material.
    pusher_ = CreateBox({0.0f, 0.75f, -3.0f}, {1.0f, 1.5f, 2.0f}, blue_, 1.0f);
    pusher_->GetComponent<RigidBody>()->SetKinematic(true);
    for (int i = 0; i < 3; ++i)
        CreateBox({2.5f + i * 1.2f, 0.5f, -3.0f}, Vector3::ONE * 0.9f, grey_, 1.0f);
    CreateLabel({4.0f, 2.5f, -3.0f}, "Kinematic pusher");

    Node* zoneTrigger = CreateTrigger({10.0f, 1.0f, -3.0f}, {4.0f, 2.0f, 3.0f});
    const auto setMaterial = [](VariantMap& eventData, Material* material)
    {
        auto* node = static_cast<Node*>(eventData[NodeCollisionStart::P_OTHERNODE].GetPtr());
        auto* body = static_cast<RigidBody*>(eventData[NodeCollisionStart::P_OTHERBODY].GetPtr());
        // The pusher keeps its color.
        if (node && body && !body->IsKinematic())
            node->GetComponent<StaticModel>()->SetMaterial(material);
    };
    SubscribeToEvent(zoneTrigger, E_NODECOLLISIONSTART,
        [this, setMaterial](VariantMap& eventData) { setMaterial(eventData, yellow_); });
    SubscribeToEvent(zoneTrigger, E_NODECOLLISIONEND,
        [this, setMaterial](VariantMap& eventData) { setMaterial(eventData, grey_); });
    CreateLabel({10.0f, 3.2f, -3.0f}, "Trigger changes\nmaterial");

    CreateDoor({-7.0f, 0.0f, -2.0f});

    cameraNode_ = scene_->CreateChild("Camera");
    cameraNode_->CreateComponent<Camera>()->SetFarClip(300.0f);
    cameraNode_->SetPosition(Vector3(0.0f, 18.0f, -24.0f));
    pitch_ = 29.0f;
    cameraNode_->SetRotation(Quaternion(pitch_, yaw_, 0.0f));
}

void Queries::CreateDoor(const Vector3& position)
{
    Node* trigger = CreateTrigger(position + Vector3(0.0f, 1.0f, 0.0f), {3.0f, 2.0f, 3.0f});

    Node* door = trigger->CreateChild("Door");
    door->SetScale({3.0f, 2.5f, 0.3f});
    door->SetPosition({0.0f, 0.25f, 0.0f});
    auto* model = door->CreateComponent<StaticModel>();
    model->SetModel(GetSubsystem<ResourceCache>()->GetResource<Model>("Models/Box.mdl"));
    model->SetMaterial(green_);

    const auto createAnimation = [this](const ea::string& name, float from, float to)
    {
        auto animation = MakeShared<Animation>(context_);
        animation->SetName(name);
        animation->SetLength(1.0f);
        AnimationTrack* track = animation->CreateTrack("Door");
        track->channelMask_ = CHANNEL_POSITION;
        track->AddKeyFrame({0.0f, Vector3(0.0f, from, 0.0f)});
        track->AddKeyFrame({1.0f, Vector3(0.0f, to, 0.0f)});
        return animation;
    };
    // The door positions are relative to the trigger node, which is 1 unit above the floor.
    trigger->CreateComponent<AnimationController>();
    auto* animator = trigger->CreateComponent<TriggerAnimator>();
    animator->SetEnterAnimation(createAnimation("DoorOpen", 0.25f, 3.0f));
    animator->SetExitAnimation(createAnimation("DoorClose", 3.0f, 0.25f));

    walker_ = scene_->CreateChild("Walker");
    walker_->SetPosition({position.x_, 0.0f, position.z_ - 5.0f});
    Node* body = walker_->CreateChild("Body");
    body->SetPosition({0.0f, 0.9f, 0.0f});
    body->SetScale({0.8f, 1.8f, 0.8f});
    auto* bodyModel = body->CreateComponent<StaticModel>();
    bodyModel->SetModel(GetSubsystem<ResourceCache>()->GetResource<Model>("Models/Box.mdl"));
    bodyModel->SetMaterial(red_);
    auto* character = walker_->CreateComponent<KinematicCharacterController>();
    character->SetDiameter(0.8f);
    character->SetHeight(1.8f);
    character->SetOffset({0.0f, 0.9f, 0.0f});

    CreateLabel(position + Vector3(0.0f, 1.0f, -3.0f), "TriggerAnimator door\n+ character in trigger");
}

Node* Queries::CreateBox(const Vector3& position, const Vector3& size, Material* material, float mass)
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

Node* Queries::CreateTrigger(const Vector3& position, const Vector3& size)
{
    Node* node = scene_->CreateChild("Trigger");
    node->SetPosition(position);
    node->CreateComponent<RigidBody>()->SetTrigger(true);
    node->CreateComponent<CollisionShape>()->SetBox(size);
    return node;
}

void Queries::CreateLabel(const Vector3& position, const ea::string& text)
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

void Queries::SubscribeToEvents()
{
    auto* world = scene_->GetComponent<PhysicsWorld>();

    SubscribeToEvent(world, E_PHYSICSPRESTEP, [this](VariantMap& eventData)
    {
        const float timeStep = eventData[PhysicsPreStep::P_TIMESTEP].GetFloat();
        time_ += timeStep;
        ++numSteps_;

        // A kinematic body moves with its node and pushes the dynamic bodies.
        pusher_->SetPosition({4.0f - 4.0f * Cos(time_ * 40.0f), 0.75f, -3.0f});

        // The character walks into the door trigger, waits, and walks back. The period is 8 seconds.
        const float phase = Mod(time_, 8.0f);
        const float direction = phase < 2.5f ? 1.0f : phase > 5.5f ? -1.0f : 0.0f;
        walker_->GetComponent<KinematicCharacterController>()->SetWalkIncrement(
            Vector3::FORWARD * direction * 2.0f * timeStep);
    });

    SubscribeToEvent(world, E_PHYSICSCOLLISIONSTART, [this](VariantMap& eventData)
    {
        ++numStarts_;
        MemoryBuffer contacts(eventData[PhysicsCollisionStart::P_CONTACTS].GetBuffer());
        float impulse = 0.0f;
        while (!contacts.IsEof())
        {
            contacts.ReadVector3(); // Position
            contacts.ReadVector3(); // Normal
            contacts.ReadFloat(); // Distance
            impulse += contacts.ReadFloat();
        }
        if (impulse > 0.0f)
            lastImpulse_ = impulse;
    });
}

void Queries::Update(float timeStep)
{
    if (!GetSubsystem<UI>()->GetFocusElement())
    {
        auto* input = GetSubsystem<Input>();
        const IntVector2 mouseMove = input->GetMouseMove();
        yaw_ += 0.1f * mouseMove.x_;
        pitch_ = Clamp(pitch_ + 0.1f * mouseMove.y_, -90.0f, 90.0f);
        cameraNode_->SetRotation(Quaternion(pitch_, yaw_, 0.0f));
        const Vector3 move(
            static_cast<float>(input->GetKeyDown(KEY_D) - input->GetKeyDown(KEY_A)), 0.0f,
            static_cast<float>(input->GetKeyDown(KEY_W) - input->GetKeyDown(KEY_S)));
        cameraNode_->Translate(move * 20.0f * timeStep);
    }

    auto* world = scene_->GetComponent<PhysicsWorld>();
    auto* debug = scene_->GetComponent<DebugRenderer>();
    RunCasts(world, debug);
    RunOverlaps(world, debug);
    debug->AddBoundingBox(BoundingBox(Vector3(8.0f, 0.0f, -4.5f), Vector3(12.0f, 2.0f, -1.5f)), Color::YELLOW);
    debug->AddBoundingBox(BoundingBox(Vector3(-8.5f, 0.0f, -3.5f), Vector3(-5.5f, 2.0f, -0.5f)), Color::GREEN);

    text_->SetText(Format(
        "Queries and events: casts, overlap queries, layers and masks,\n"
        "event modes, kinematic body, trigger, TriggerAnimator, character.\n"
        "WASD and mouse move the camera.\n"
        "Pre-steps: {}\nCollision starts: {}\nLast contact impulse: {:.3f}\n"
        "Node collisions, events never: {}\nNode collisions, events always: {}",
        numSteps_, numStarts_, lastImpulse_, numOff_, numAlways_));
}

void Queries::RunCasts(PhysicsWorld* world, DebugRenderer* debug)
{
    const float maxDistance = 6.0f;
    const Vector3 direction = Quaternion(time_ * 40.0f, Vector3::UP) * Vector3::FORWARD;

    PhysicsRaycastResult hit;
    world->SphereCast(hit, Ray(CAST_ORIGIN, direction), 0.4f, maxDistance);
    const Vector3 sphereEnd = CAST_ORIGIN + direction * (hit.body_ ? hit.distance_ : maxDistance);
    debug->AddLine(CAST_ORIGIN, sphereEnd, Color::YELLOW, false);
    debug->AddSphere(Sphere(sphereEnd, 0.4f), Color::YELLOW, false);
    if (hit.body_)
        debug->AddCross(hit.position_, 1.0f, Color::RED, false);

    const Vector3 end = CAST_ORIGIN - direction * maxDistance;
    world->ConvexCast(hit, castShape_, CAST_ORIGIN, Quaternion::IDENTITY, end, Quaternion::IDENTITY);
    const Vector3 boxEnd = hit.body_ ? CAST_ORIGIN.Lerp(end, hit.hitFraction_) : end;
    debug->AddLine(CAST_ORIGIN, boxEnd, Color::CYAN, false);
    debug->AddBoundingBox(BoundingBox(boxEnd - Vector3::ONE * 0.4f, boxEnd + Vector3::ONE * 0.4f), Color::CYAN, false);
    if (hit.body_)
        debug->AddCross(hit.position_, 1.0f, Color::RED, false);
}

void Queries::RunOverlaps(PhysicsWorld* world, DebugRenderer* debug)
{
    for (RigidBody* body : targets_)
        body->GetNode()->GetComponent<StaticModel>()->SetMaterial(grey_);

    const auto tint = [](const ea::vector<RigidBody*>& bodies, Material* material)
    {
        for (RigidBody* body : bodies)
            body->GetNode()->GetComponent<StaticModel>()->SetMaterial(material);
    };

    ea::vector<RigidBody*> bodies;
    const BoundingBox box(OVERLAP_CENTER + Vector3(1.8f, -0.4f, -1.0f), OVERLAP_CENTER + Vector3(3.8f, 1.0f, 1.0f));
    world->GetRigidBodies(bodies, box, LAYER_QUERY);
    tint(bodies, green_);
    debug->AddBoundingBox(box, Color::GREEN, false);

    const Sphere sphere(OVERLAP_CENTER + Vector3(-1.5f + 2.0f * Cos(time_ * 60.0f), 0.0f, 0.0f), 1.2f);
    world->GetRigidBodies(bodies, sphere, LAYER_QUERY);
    tint(bodies, yellow_);
    debug->AddSphere(sphere, Color::YELLOW, false);
}
