// Copyright (c) 2026 the rbfx project.
// This work is licensed under the terms of the MIT license.
// For a copy, see <https://opensource.org/licenses/MIT> or the accompanying LICENSE file.

// Samples of the Jolt plugin. Use "--sample <name> [args...]" to select a sample.
// PageUp and PageDown go to the previous and to the next sample.
// Environment variables for automatic runs:
// JOLTSAMPLES_FRAMES=<count> stops the application after this number of frames.
// JOLTSAMPLES_SCREENSHOT=<path> saves a PNG of the last of these frames.

#include "SampleRegistry.h"

#include "Urho3D/Physics/PhysicsWorld.h"

#include <Urho3D/Core/CommandLine.h>
#include <Urho3D/Core/CoreEvents.h>
#include <Urho3D/Graphics/GraphicsEvents.h>
#include <Urho3D/Resource/Image.h>

#include <EASTL/sort.h>

#include <cstdlib>

class JoltSamples : public Application
{
    URHO3D_OBJECT(JoltSamples, Application);

public:
    using Application::Application;

    void Setup() override
    {
        engineParameters_[EP_WINDOW_TITLE] = "JoltSamples";
        engineParameters_[EP_FULL_SCREEN] = false;
        engineParameters_[EP_WINDOW_WIDTH] = 1280;
        engineParameters_[EP_WINDOW_HEIGHT] = 720;
        engineParameters_[EP_RESOURCE_PREFIX_PATHS] = RBFXJOLT_RESOURCE_DIR;
        GetCommandLineParser().add_option("--sample", sampleArgs_);
    }

    void Start() override
    {
        if (const char* frames = std::getenv("JOLTSAMPLES_FRAMES"))
            frameLimit_ = ToUInt(frames);
        if (const char* path = std::getenv("JOLTSAMPLES_SCREENSHOT"))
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

        // The first argument is the sample name. The samples read the next arguments.
        for (const std::string& arg : sampleArgs_)
            args_.push_back(arg.c_str());

        samples_ = GetSampleRegistry();
        ea::sort(samples_.begin(), samples_.end(),
            [](const SampleEntry& lhs, const SampleEntry& rhs) { return ea::string(lhs.name_) < rhs.name_; });

        const ea::string name = args_.empty() ? "Physics" : args_[0];
        const auto iter = ea::find_if(samples_.begin(), samples_.end(),
            [&](const SampleEntry& entry) { return name == entry.name_; });
        if (iter == samples_.end())
        {
            ea::string names;
            for (const SampleEntry& entry : samples_)
                names += ea::string(" ") + entry.name_;
            URHO3D_LOGERROR("Unknown sample '{}'. The samples are:{}", name, names);
            exitCode_ = EXIT_FAILURE;
            engine_->Exit();
            return;
        }

        RegisterPhysicsLibrary(context_);
        for (const SampleEntry& entry : samples_)
            entry.register_(context_);

        SubscribeToEvent(GetSubsystem<Input>(), E_KEYUP,
            [this](VariantMap& eventData) { HandleKey(eventData[KeyUp::P_KEY].GetInt()); });
        SubscribeToEvent(E_SAMPLE_EXIT_REQUESTED, [this] { engine_->Exit(); });
        SubscribeToEvent(E_ENDRENDERING, [this] { CheckFrameLimit(); });

        StartSample(iter - samples_.begin());
    }

    void Stop() override { GetSubsystem<StateManager>()->Reset(); }

private:
    void StartSample(unsigned index)
    {
        current_ = index;
        StringVariantMap bundle;
        bundle["Args"] = args_;
        GetSubsystem<StateManager>()->EnqueueState(samples_[current_].type_, bundle);
    }

    void HandleKey(int key)
    {
        const unsigned count = samples_.size();
        if ((key == KEY_PAGEUP || key == KEY_PAGEDOWN) && count > 1)
            StartSample((current_ + (key == KEY_PAGEUP ? count - 1 : 1)) % count);

        auto* sample = dynamic_cast<Sample*>(GetSubsystem<StateManager>()->GetState());
        if (key != KEY_ESCAPE || (sample && !sample->IsEscapeEnabled()))
            return;
#if URHO3D_SYSTEMUI
        // Escape closes an open console first.
        if (auto* console = GetSubsystem<Console>(); console && console->IsVisible())
        {
            console->SetVisible(false);
            return;
        }
#endif
        engine_->Exit();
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

    std::vector<std::string> sampleArgs_;
    ea::vector<ea::string> args_;
    ea::vector<SampleEntry> samples_;
    unsigned current_{};
    unsigned frameLimit_{};
    unsigned numFrames_{};
    ea::string screenshotPath_;
};

URHO3D_DEFINE_APPLICATION_MAIN(JoltSamples);
