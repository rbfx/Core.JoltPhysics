// Copyright (c) 2008-2022 the Urho3D project.
// Copyright (c) 2023-2026 the rbfx project.
// This work is licensed under the terms of the MIT license.
// For a copy, see <https://opensource.org/licenses/MIT> or the accompanying LICENSE file.

#include "Urho3D/Physics/RaycastVehicle.h"

#include "Urho3D/Core/Context.h"
#include "Urho3D/IO/Log.h"
#include "Urho3D/Physics/PhysicsUtils.h"
#include "Urho3D/Physics/PhysicsWorld.h"
#include "Urho3D/Physics/RigidBody.h"
#include "Urho3D/Scene/Scene.h"

// stub: this file stores the attributes and the wheel list only. A later step adds the Jolt vehicle simulation.

namespace Urho3D
{

const IntVector3 RaycastVehicle::RIGHT_UP_FORWARD(0, 1, 2);
const IntVector3 RaycastVehicle::RIGHT_FORWARD_UP(0, 2, 1);
const IntVector3 RaycastVehicle::UP_FORWARD_RIGHT(1, 2, 0);
const IntVector3 RaycastVehicle::UP_RIGHT_FORWARD(1, 0, 2);
const IntVector3 RaycastVehicle::FORWARD_RIGHT_UP(2, 0, 1);
const IntVector3 RaycastVehicle::FORWARD_UP_RIGHT(2, 1, 0);

struct RaycastWheelData
{
    SharedPtr<RaycastVehicleWheel> wheel_;
    bool isStaticDirty_{};
    bool isDynamicDirty_{true};
};

struct RaycastVehicleData
{
    void AddWheel(RaycastVehicleWheel* wheel)
    {
        if (!wheel)
            return;

        RaycastWheelData wheelData;
        wheelData.wheel_ = wheel;
        wheel->SetWheelIndex(wheels_.size());
        wheels_.emplace_back(wheelData);
    }

    void RemoveWheel(unsigned index)
    {
        wheels_[index].wheel_->SetWheelIndex(UINT_MAX);
        wheels_.erase_at(index);
        for (; index < wheels_.size(); ++index)
            wheels_[index].wheel_->SetWheelIndex(index);
    }

    ea::vector<RaycastWheelData> wheels_;
};

RaycastVehicle::RaycastVehicle(Context* context) :
    LogicComponent(context)
{
    // fixed update() for inputs and post update() to sync wheels for rendering
    SetUpdateEventMask(USE_FIXEDUPDATE | USE_FIXEDPOSTUPDATE | USE_POSTUPDATE);
    vehicleData_ = new RaycastVehicleData();
    coordinateSystem_ = RIGHT_UP_FORWARD;
    activate_ = false;
    inAirRPM_ = 0.0f;
    maxSideSlipSpeed_ = 4.0f;
}

RaycastVehicle::~RaycastVehicle()
{
    delete vehicleData_;
}

void RaycastVehicle::RegisterObject(Context* context)
{
    context->AddFactoryReflection<RaycastVehicle>(Category_Physics);

    URHO3D_ACCESSOR_ATTRIBUTE(
        "Engine Force", GetEngineForce, SetEngineForce, float, DefaultEngineForce, AM_DEFAULT);
    URHO3D_ACCESSOR_ATTRIBUTE("Braking Force", GetBrakingForce, SetBrakingForce, float, DefaultBrakingForce, AM_DEFAULT);
    URHO3D_ATTRIBUTE("Maximum side slip threshold", float, maxSideSlipSpeed_, 4.0f, AM_DEFAULT);
    URHO3D_ATTRIBUTE("RPM for wheel motors in air (0=calculate)", float, inAirRPM_, 0.0f, AM_DEFAULT);
    URHO3D_ATTRIBUTE("Coordinate system", IntVector3, coordinateSystem_, RIGHT_UP_FORWARD, AM_DEFAULT);
}

void RaycastVehicle::OnNodeSet(Node* previousNode, Node* currentNode)
{
    if (node_)
        node_->AddListener(this);

    OnSetEnabled();
}

void RaycastVehicle::RemoveWheel(RaycastVehicleWheel* wheel)
{
    if (!wheel)
        return;

    const unsigned index = wheel->GetWheelIndex();
    if (index < vehicleData_->wheels_.size() && vehicleData_->wheels_[index].wheel_ == wheel)
    {
        vehicleData_->RemoveWheel(index);
        wheel->SetWheelIndex(UINT_MAX);
    }
}

RaycastVehicleWheel* RaycastVehicle::GetWheel(unsigned index) const
{
    if (index >= vehicleData_->wheels_.size())
        return nullptr;

    return vehicleData_->wheels_[index].wheel_;
}

void RaycastVehicle::SetMaxSideSlipSpeed(float speed)
{
    maxSideSlipSpeed_ = speed;
}

float RaycastVehicle::GetMaxSideSlipSpeed() const
{
    return maxSideSlipSpeed_;
}

void RaycastVehicle::UpdateInput(float steering, float engineForceFactor, float brakingForceFactor)
{
    for (unsigned wheelIndex=0; wheelIndex<GetNumWheels(); ++wheelIndex)
    {
        auto* wheel = GetWheel(wheelIndex);
        wheel->SetSteeringValue(wheel->GetSteeringFactor() * steering);
        wheel->SetEngineForce(wheel->GetEngineFactor() * engineForceFactor * engineForce_);
        wheel->SetBrakeValue(wheel->GetBrakeFactor() * brakingForceFactor * brakingForce_);
    }
}

void RaycastVehicle::SetInAirRPM(float rpm)
{
    inAirRPM_ = rpm;
}

float RaycastVehicle::GetInAirRPM() const
{
    return inAirRPM_;
}

void RaycastVehicle::ResetWheels()
{
    ResetSuspension();
    for (int i = 0; i < GetNumWheels(); i++)
    {
        UpdateWheelTransform(i, true);
        Vector3 origin = GetWheelPosition(i);
        Node* wheelNode = GetWheel(i)->GetNode();
        wheelNode->SetWorldPosition(origin);
    }
}

void RaycastVehicle::InvalidateStaticWheelParameters(unsigned wheelIndex)
{
    if (wheelIndex < vehicleData_->wheels_.size())
    {
        vehicleData_->wheels_[wheelIndex].isStaticDirty_ = true;
    }
}

void RaycastVehicle::InvalidateDynamicWheelParameters(unsigned wheelIndex)
{
    if (wheelIndex < vehicleData_->wheels_.size())
    {
        vehicleData_->wheels_[wheelIndex].isDynamicDirty_ = true;
    }
}

void RaycastVehicle::DrawWheelDebugGeometry(unsigned wheelIndex, DebugRenderer* debug, bool depthTest) const
{
}

void RaycastVehicle::OnMarkedDirty(Node* node)
{
}

void RaycastVehicle::OnSetEnabled()
{
}

void RaycastVehicle::ApplyAttributes()
{
    hullBody_ = GetComponent<RigidBody>();
}

void RaycastVehicle::ApplyWheelAttributes(unsigned index)
{
}

void RaycastVehicle::AddWheel(RaycastVehicleWheel* wheel)
{
    vehicleData_->AddWheel(wheel);
}

void RaycastVehicle::Init()
{
    hullBody_ = GetComponent<RigidBody>();
}

void RaycastVehicle::FixedUpdate(float timeStep)
{
}

void RaycastVehicle::PostUpdate(float timeStep)
{
}

void RaycastVehicle::FixedPostUpdate(float timeStep)
{
}

void RaycastVehicle::ResetSuspension()
{
}

void RaycastVehicle::UpdateWheelTransform(int wheel, bool interpolated)
{
}

Vector3 RaycastVehicle::GetWheelPosition(int wheel) const
{
    RaycastVehicleWheel* component = GetWheel(wheel);
    return component && component->GetNode() ? component->GetNode()->GetWorldPosition() : Vector3::ZERO;
}

Quaternion RaycastVehicle::GetWheelRotation(int wheel) const
{
    RaycastVehicleWheel* component = GetWheel(wheel);
    return component && component->GetNode() ? component->GetNode()->GetWorldRotation() : Quaternion::IDENTITY;
}

Vector3 RaycastVehicle::GetWheelConnectionPoint(int wheel) const
{
    RaycastVehicleWheel* component = GetWheel(wheel);
    return component ? component->GetConnectionPoint() : Vector3::ZERO;
}

int RaycastVehicle::GetNumWheels() const
{
    return static_cast<int>(vehicleData_->wheels_.size());
}

void RaycastVehicle::SetCoordinateSystem(const IntVector3& coordinateSystem)
{
    coordinateSystem_ = coordinateSystem;
}

} // namespace Urho3D
