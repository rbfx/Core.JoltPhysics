// Copyright (c) 2026 the rbfx project.
// This work is licensed under the terms of the MIT license.
// For a copy, see <https://opensource.org/licenses/MIT> or the accompanying LICENSE file.

#pragma once

// Sample.h declares E_SAMPLE_EXIT_REQUESTED.
#include "Sample.h"

struct SampleEntry
{
    const char* name_;
    StringHash type_;
    void (*register_)(Context* context);
};

/// Return the list of samples. The order is not defined.
inline ea::vector<SampleEntry>& GetSampleRegistry()
{
    static ea::vector<SampleEntry> samples;
    return samples;
}

/// Add one sample to the list. Use it one time in the source file of the sample.
#define JOLT_SAMPLE(Class, Name) \
    static const bool isRegistered##Class = (GetSampleRegistry().push_back( \
        {Name, Class::GetTypeStatic(), [](Context* context) { context->AddFactoryReflection<Class>(); }}), true);
