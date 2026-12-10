// Copyright (c) 2017-2026 the rbfx project.
// This work is licensed under the terms of the MIT license.
// For a copy, see <https://opensource.org/licenses/MIT> or the accompanying LICENSE file.

#include "SceneUtils.h"

#include <Urho3D/Scene/PrefabWriter.h>

namespace Tests
{

SharedPtr<PrefabResource> ConvertNodeToPrefab(Node* node)
{
    auto prefab = MakeShared<PrefabResource>(node->GetContext());
    prefab->GetMutableNodePrefab() = node->GeneratePrefab();
    prefab->NormalizeIds();
    return prefab;
}

} // namespace Tests
