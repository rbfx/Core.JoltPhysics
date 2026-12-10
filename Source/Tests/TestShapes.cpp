// Copyright (c) 2026 the rbfx project.
// This work is licensed under the terms of the MIT license.
// For a copy, see <https://opensource.org/licenses/MIT> or the accompanying LICENSE file.

#include "TestCommon.h"

#include "Urho3D/Physics/CollisionShape.h"

#include <catch2/catch_amalgamated.hpp>

using namespace Urho3D;

TEST_CASE("A CollisionShape component is created", "[shapes]")
{
    auto context = Tests::MakePhysicsTestContext();
    auto scene = MakeShared<Scene>(context);
    Node* node = scene->CreateChild("Node");
    CHECK(node->CreateComponent<CollisionShape>() != nullptr);
}
