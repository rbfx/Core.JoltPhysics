// Copyright (c) 2008-2022 the Urho3D project.
// Copyright (c) 2022-2026 the rbfx project.
// This work is licensed under the terms of the MIT license.
// For a copy, see <https://opensource.org/licenses/MIT> or the accompanying LICENSE file.

// Port of the rbfx sample 11_Physics to the Jolt plugin.
// Environment variables for automatic runs:
// JOLTDEMO_FRAMES=<count> stops the demo after this number of frames.
// JOLTDEMO_SCREENSHOT=<path> saves a PNG of the last of these frames.

#include "Urho3D/Physics/CollisionShape.h"
#include "Urho3D/Physics/PhysicsWorld.h"
#include "Urho3D/Physics/RigidBody.h"

#include <Urho3D/Core/CoreEvents.h>
#include <Urho3D/Engine/Application.h>
#include <Urho3D/Engine/Engine.h>
#include <Urho3D/Engine/EngineDefs.h>
#include <Urho3D/Graphics/Camera.h>
#include <Urho3D/Graphics/DebugRenderer.h>
#include <Urho3D/Graphics/Graphics.h>
#include <Urho3D/Graphics/GraphicsEvents.h>
#include <Urho3D/Graphics/Light.h>
#include <Urho3D/Graphics/Material.h>
#include <Urho3D/Graphics/Model.h>
#include <Urho3D/Graphics/Octree.h>
#include <Urho3D/Graphics/Renderer.h>
#include <Urho3D/Graphics/Skybox.h>
#include <Urho3D/Graphics/StaticModel.h>
#include <Urho3D/Graphics/Viewport.h>
#include <Urho3D/Graphics/Zone.h>
#include <Urho3D/IO/Log.h>
#include <Urho3D/Input/Input.h>
#include <Urho3D/Resource/Image.h>
#include <Urho3D/Resource/ResourceCache.h>
#include <Urho3D/Scene/Scene.h>
#include <Urho3D/UI/Font.h>
#include <Urho3D/UI/Text.h>
#include <Urho3D/UI/UI.h>

#include <cstdlib>

using namespace Urho3D;

class JoltDemo : public Application
{
    URHO3D_OBJECT(JoltDemo, Application);

public:
    using Application::Application;

    void Setup() override
    {
        engineParameters_[EP_WINDOW_TITLE] = "JoltDemo";
        engineParameters_[EP_FULL_SCREEN] = false;
        engineParameters_[EP_WINDOW_WIDTH] = 1280;
        engineParameters_[EP_WINDOW_HEIGHT] = 720;
        engineParameters_[EP_RESOURCE_PREFIX_PATHS] = RBFXJOLT_RESOURCE_DIR;
    }

    void Start() override
    {
        if (const char* frames = std::getenv("JOLTDEMO_FRAMES"))
            frameLimit_ = ToUInt(frames);
        if (const char* path = std::getenv("JOLTDEMO_SCREENSHOT"))
            screenshotPath_ = path;
        // An automatic run must give the same simulated time on a fast and on a slow computer.
        if (frameLimit_)
            SubscribeToEvent(E_ENDFRAME, [this]
            {
                engine_->SetNextTimeStep(1.0f / 60.0f);
                // Engine::Exit closes the window. Do not call it during the rendering.
                if (numFrames_ >= frameLimit_)
                    engine_->Exit();
            });

        RegisterPhysicsLibrary(context_);
        CreateScene();
        CreateInstructions();

        auto* viewport = new Viewport(context_, scene_, cameraNode_->GetComponent<Camera>());
        GetSubsystem<Renderer>()->SetViewport(0, viewport);

        GetSubsystem<Input>()->SetMouseMode(MM_RELATIVE);
        GetSubsystem<Input>()->SetMouseVisible(false);

        SubscribeToEvent(E_UPDATE, [this](VariantMap& eventData) { Update(eventData[Update::P_TIMESTEP].GetFloat()); });
        SubscribeToEvent(E_POSTRENDERUPDATE, [this]
        {
            if (drawDebug_)
                scene_->GetComponent<PhysicsWorld>()->DrawDebugGeometry(true);
        });
        SubscribeToEvent(E_ENDRENDERING, [this] { CheckFrameLimit(); });
    }

private:
    void CreateScene()
    {
        auto* cache = GetSubsystem<ResourceCache>();

        scene_ = MakeShared<Scene>(context_);
        scene_->CreateComponent<Octree>();
        scene_->CreateComponent<PhysicsWorld>();
        scene_->CreateComponent<DebugRenderer>();

        auto* zone = scene_->CreateChild("Zone")->CreateComponent<Zone>();
        zone->SetBoundingBox(BoundingBox(-1000.0f, 1000.0f));
        zone->SetAmbientColor(Color(0.15f, 0.15f, 0.15f));
        zone->SetFogColor(Color(1.0f, 1.0f, 1.0f));
        zone->SetFogStart(300.0f);
        zone->SetFogEnd(500.0f);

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

        // The floor is a static body: its mass is zero. Its top is at zero Y.
        Node* floorNode = scene_->CreateChild("Floor");
        floorNode->SetPosition(Vector3(0.0f, -0.5f, 0.0f));
        floorNode->SetScale(Vector3(1000.0f, 1.0f, 1000.0f));
        auto* floorObject = floorNode->CreateComponent<StaticModel>();
        floorObject->SetModel(cache->GetResource<Model>("Models/Box.mdl"));
        floorObject->SetMaterial(cache->GetResource<Material>("Materials/StoneTiled.xml"));
        floorNode->CreateComponent<RigidBody>();
        floorNode->CreateComponent<CollisionShape>()->SetBox(Vector3::ONE);

        // A pyramid of dynamic boxes.
        for (int y = 0; y < 8; ++y)
        {
            for (int x = -y; x <= y; ++x)
                CreateBox(Vector3((float)x, 8.0f - (float)y, 0.0f), 1.0f);
        }

        cameraNode_ = scene_->CreateChild("Camera");
        cameraNode_->CreateComponent<Camera>()->SetFarClip(500.0f);
        cameraNode_->SetPosition(Vector3(0.0f, 5.0f, -20.0f));
    }

    RigidBody* CreateBox(const Vector3& position, float mass)
    {
        auto* cache = GetSubsystem<ResourceCache>();

        Node* node = scene_->CreateChild("Box");
        node->SetPosition(position);
        auto* object = node->CreateComponent<StaticModel>();
        object->SetModel(cache->GetResource<Model>("Models/Box.mdl"));
        object->SetMaterial(cache->GetResource<Material>("Materials/StoneSmall.xml"));
        object->SetCastShadows(true);

        auto* body = node->CreateComponent<RigidBody>();
        body->SetMass(mass);
        body->SetFriction(0.75f);
        node->CreateComponent<CollisionShape>()->SetBox(Vector3::ONE);
        return body;
    }

    void CreateInstructions()
    {
        UIElement* root = GetSubsystem<UI>()->GetRoot();
        auto* text = root->CreateChild<Text>();
        text->SetText("Use WASD keys and mouse to move\n"
                      "LMB to spawn physics objects\n"
                      "Space to toggle physics debug geometry\n"
                      "Esc to exit");
        text->SetFont(GetSubsystem<ResourceCache>()->GetResource<Font>("Fonts/Anonymous Pro.ttf"), 15);
        text->SetTextAlignment(HA_CENTER);
        text->SetHorizontalAlignment(HA_CENTER);
        text->SetVerticalAlignment(VA_CENTER);
        text->SetPosition(0, root->GetHeight() / 4);
    }

    void Update(float timeStep)
    {
        auto* input = GetSubsystem<Input>();
        if (input->GetKeyPress(KEY_ESCAPE))
            engine_->Exit();

        const float moveSpeed = 20.0f;
        const float mouseSensitivity = 0.1f;

        const IntVector2 mouseMove = input->GetMouseMove();
        yaw_ += mouseSensitivity * mouseMove.x_;
        pitch_ = Clamp(pitch_ + mouseSensitivity * mouseMove.y_, -90.0f, 90.0f);
        cameraNode_->SetRotation(Quaternion(pitch_, yaw_, 0.0f));

        if (input->GetKeyDown(KEY_W))
            cameraNode_->Translate(Vector3::FORWARD * moveSpeed * timeStep);
        if (input->GetKeyDown(KEY_S))
            cameraNode_->Translate(Vector3::BACK * moveSpeed * timeStep);
        if (input->GetKeyDown(KEY_A))
            cameraNode_->Translate(Vector3::LEFT * moveSpeed * timeStep);
        if (input->GetKeyDown(KEY_D))
            cameraNode_->Translate(Vector3::RIGHT * moveSpeed * timeStep);

        if (input->GetMouseButtonPress(MOUSEB_LEFT))
            SpawnObject();
        if (input->GetKeyPress(KEY_SPACE))
            drawDebug_ = !drawDebug_;
    }

    void SpawnObject()
    {
        RigidBody* body = CreateBox(cameraNode_->GetPosition(), 0.25f);
        body->GetNode()->SetRotation(cameraNode_->GetRotation());
        body->GetNode()->SetScale(0.25f);
        body->SetLinearVelocity(cameraNode_->GetRotation() * Vector3(0.0f, 0.25f, 1.0f) * 10.0f);
    }

    void CheckFrameLimit()
    {
        if (!frameLimit_ || ++numFrames_ != frameLimit_)
            return;

        if (!screenshotPath_.empty())
        {
            Image image(context_);
            if (!GetSubsystem<Graphics>()->TakeScreenShot(image) || !image.SavePNG(screenshotPath_))
            {
                URHO3D_LOGERROR("Cannot save the screenshot to {}", screenshotPath_);
                exitCode_ = EXIT_FAILURE;
            }
        }
    }

    SharedPtr<Scene> scene_;
    Node* cameraNode_{};
    float yaw_{};
    float pitch_{};
    bool drawDebug_{};
    unsigned frameLimit_{};
    unsigned numFrames_{};
    ea::string screenshotPath_;
};

URHO3D_DEFINE_APPLICATION_MAIN(JoltDemo);
