// Copyright (c) 2026 the rbfx project.
// This work is licensed under the terms of the MIT license.
// For a copy, see <https://opensource.org/licenses/MIT> or the accompanying LICENSE file.

#include "TestCommon.h"

#include "Urho3D/Physics/Constraint.h"

#include <catch2/catch_amalgamated.hpp>

using namespace Urho3D;

TEST_CASE("A Constraint component is created", "[constraint]")
{
    auto context = Tests::MakePhysicsTestContext();
    auto scene = MakeShared<Scene>(context);
    Node* node = scene->CreateChild("Node");
    CHECK(node->CreateComponent<Constraint>() != nullptr);
}
