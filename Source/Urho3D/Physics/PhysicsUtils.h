// Copyright (c) 2008-2022 the Urho3D project.
// Copyright (c) 2022-2026 the rbfx project.
// This work is licensed under the terms of the MIT license.
// For a copy, see <https://opensource.org/licenses/MIT> or the accompanying LICENSE file.

/// @nobindfile

#pragma once

#include "Urho3D/Math/Quaternion.h"
#include "Urho3D/Math/Vector3.h"

#include <Jolt/Jolt.h>
#include <Jolt/Math/Quat.h>
#include <Jolt/Math/Vec3.h>

namespace Urho3D
{

inline JPH::Vec3 ToJoltVec3(const Vector3& vector)
{
    return JPH::Vec3(vector.x_, vector.y_, vector.z_);
}

inline JPH::Quat ToJoltQuat(const Quaternion& quaternion)
{
    return JPH::Quat(quaternion.x_, quaternion.y_, quaternion.z_, quaternion.w_);
}

inline Vector3 ToVector3(JPH::Vec3 vector)
{
    return Vector3(vector.GetX(), vector.GetY(), vector.GetZ());
}

inline Quaternion ToQuaternion(JPH::Quat quaternion)
{
    return Quaternion(quaternion.GetW(), quaternion.GetX(), quaternion.GetY(), quaternion.GetZ());
}

inline bool HasWorldScaleChanged(const Vector3& oldWorldScale, const Vector3& newWorldScale)
{
    Vector3 delta = newWorldScale - oldWorldScale;
    float dot = delta.DotProduct(delta);
    return dot > 0.01f;
}

}
