// Copyright (c) 2008-2020 the Urho3D project.
// Copyright (c) 2020-2026 the rbfx project.
// This work is licensed under the terms of the MIT license.
// For a copy, see <https://opensource.org/licenses/MIT> or the accompanying LICENSE file.

#include "Urho3D/Core/Context.h"
#include "Urho3D/IO/Log.h"
#include "Urho3D/Physics/KinematicCharacterController.h"
#include "Urho3D/Physics/PhysicsEvents.h"
#include "Urho3D/Physics/PhysicsWorld.h"
#include "Urho3D/Scene/Scene.h"

// stub: this file stores the attributes only. A later step adds the Jolt character simulation.

namespace Urho3D
{

KinematicCharacterController::KinematicCharacterController(Context* context)
    : Component(context)
{
    physicsCollisionData_[PhysicsCollision::P_TRIGGER] = true;
    physicsCollisionData_[PhysicsCollision::P_CONTACTS] = VariantVector{};

    nodeCollisionData_[NodeCollision::P_TRIGGER] = true;
    nodeCollisionData_[NodeCollision::P_CONTACTS] = VariantVector{};
}

KinematicCharacterController::~KinematicCharacterController()
{
    ReleaseKinematic();
}

void KinematicCharacterController::RegisterObject(Context* context)
{
    context->AddFactoryReflection<KinematicCharacterController>(Category_Physics);

    URHO3D_ACCESSOR_ATTRIBUTE("Is Enabled", IsEnabled, SetEnabled, bool, true, AM_DEFAULT);
    URHO3D_ACCESSOR_ATTRIBUTE("Gravity", GetGravity, SetGravity, Vector3, Vector3(0.0f, -14.0f, 0.0f), AM_DEFAULT);
    URHO3D_ATTRIBUTE("Collision Layer", int, colLayer_, 1, AM_DEFAULT);
    URHO3D_ATTRIBUTE("Collision Mask", int, colMask_, 0xffff, AM_DEFAULT);
    URHO3D_ACCESSOR_ATTRIBUTE("Linear Damping", GetLinearDamping, SetLinearDamping, float, 0.2f, AM_DEFAULT);
    URHO3D_ACCESSOR_ATTRIBUTE("Angular Damping", GetAngularDamping, SetAngularDamping, float, 0.2f, AM_DEFAULT);
    URHO3D_ACCESSOR_ATTRIBUTE("Height", GetHeight, SetHeight, float, 1.8f, AM_DEFAULT);
    URHO3D_ACCESSOR_ATTRIBUTE("Diameter", GetDiameter, SetDiameter, float, 0.7f, AM_DEFAULT);
    URHO3D_ACCESSOR_ATTRIBUTE("Offset", GetOffset, SetOffset, Vector3, Vector3(0.0f, 0.9f, 0.0f), AM_DEFAULT);
    URHO3D_ACCESSOR_ATTRIBUTE("Step Height", GetStepHeight, SetStepHeight, float, 0.4f, AM_DEFAULT);
    URHO3D_ACCESSOR_ATTRIBUTE("Max Jump Height", GetMaxJumpHeight, SetMaxJumpHeight, float, 2.0f, AM_DEFAULT);
    URHO3D_ACCESSOR_ATTRIBUTE("Fall Speed", GetFallSpeed, SetFallSpeed, float, 55.0f, AM_DEFAULT);
    URHO3D_ACCESSOR_ATTRIBUTE("Jump Speed", GetJumpSpeed, SetJumpSpeed, float, 9.0f, AM_DEFAULT);
    URHO3D_ACCESSOR_ATTRIBUTE("Max Slope", GetMaxSlope, SetMaxSlope, float, 45.0f, AM_DEFAULT);
    URHO3D_ACCESSOR_ATTRIBUTE("Is Trigger", IsTrigger, SetTrigger, bool, true, AM_DEFAULT);
    URHO3D_ATTRIBUTE("Activate Triggers", bool, activateTriggers_, true, AM_DEFAULT);
}

void KinematicCharacterController::OnSetAttribute(const AttributeInfo& attr, const Variant& src)
{
    Serializable::OnSetAttribute(attr, src);

    readdToWorld_ = true;
}

void KinematicCharacterController::ApplyAttributes()
{
    ActivateIfEnabled();
    readdToWorld_ = false;
}

void KinematicCharacterController::OnSetEnabled()
{
    ActivateIfEnabled();
}

void KinematicCharacterController::ReleaseKinematic()
{
    RemoveKinematicFromWorld();
}

void KinematicCharacterController::OnNodeSet(Node* previousNode, Node* currentNode)
{
    if (node_)
        node_->AddListener(this);
}

void KinematicCharacterController::OnSceneSet(Scene* previousScene, Scene* scene)
{
    if (scene)
    {
        if (scene == node_)
            URHO3D_LOGWARNING(GetTypeName() + " should not be created to the root scene node");

        physicsWorld_ = scene->GetOrCreateComponent<PhysicsWorld>();
        ActivateIfEnabled();
    }
    else
        RemoveKinematicFromWorld();
}

void KinematicCharacterController::HandlePhysicsPreUpdate(StringHash eventType, VariantMap& eventData)
{
}

void KinematicCharacterController::HandlePhysicsPostStep(StringHash eventType, VariantMap& eventData)
{
}

void KinematicCharacterController::HandlePhysicsPostUpdate(StringHash eventType, VariantMap& eventData)
{
}

void KinematicCharacterController::SendCollisionEvent(StringHash physicsEvent, StringHash nodeEvent, RigidBody* otherBody)
{
}

void KinematicCharacterController::ActivateTriggers()
{
}

JPH::Shape* KinematicCharacterController::GetOrCreateShape()
{
    return shape_;
}

void KinematicCharacterController::ResetShape()
{
}

void KinematicCharacterController::ActivateIfEnabled()
{
    const bool isEnabled = IsEnabledEffective();
    if (isEnabled != IsAddedToWorld())
    {
        if (isEnabled)
            AddKinematicToWorld();
        else
            RemoveKinematicFromWorld();
    }
}

void KinematicCharacterController::AddKinematicToWorld()
{
    if (physicsWorld_ && node_)
    {
        addedToWorld_ = true;
        WarpKinematic(node_->GetWorldPosition());
    }
}

void KinematicCharacterController::ApplySettings(bool readdToWorld)
{
}

void KinematicCharacterController::RemoveKinematicFromWorld()
{
    addedToWorld_ = false;
}

bool KinematicCharacterController::IsAddedToWorld() const
{
    return addedToWorld_;
}

void KinematicCharacterController::SetCollisionLayerAndMask(unsigned layer, unsigned mask)
{
    colLayer_ = layer;
    colMask_ = mask;
}

bool KinematicCharacterController::IsTrigger() const
{
    return trigger_;
}

Vector3 KinematicCharacterController::GetRawPosition() const
{
    return nextPosition_;
}

void KinematicCharacterController::AdjustRawPosition(const Vector3& offset, float smoothConstant)
{
    smoothingConstant_ = smoothConstant;
    positionOffset_ -= offset;
    WarpKinematic(GetRawPosition() + offset);
    node_->SetWorldPosition(latestPosition_);
}

void KinematicCharacterController::WarpKinematic(const Vector3& position)
{
    latestPosition_ = position + positionOffset_;
    previousPosition_ = position;
    nextPosition_ = position;
}

void KinematicCharacterController::SetLinearDamping(float value)
{
    linearDamping_ = value;
}

void KinematicCharacterController::SetAngularDamping(float value)
{
    angularDamping_ = value;
}

void KinematicCharacterController::SetGravity(const Vector3& value)
{
    gravity_ = value;
}

void KinematicCharacterController::SetHeight(float value)
{
    height_ = value;
}

void KinematicCharacterController::SetDiameter(float value)
{
    diameter_ = value;
}

void KinematicCharacterController::SetActivateTriggers(bool value)
{
    activateTriggers_ = value;
}

void KinematicCharacterController::SetOffset(const Vector3& value)
{
    colShapeOffset_ = value;
}

void KinematicCharacterController::SetStepHeight(float value)
{
    stepHeight_ = value;
}

void KinematicCharacterController::SetMaxJumpHeight(float value)
{
    maxJumpHeight_ = value;
}

void KinematicCharacterController::SetFallSpeed(float value)
{
    fallSpeed_ = value;
}

void KinematicCharacterController::SetJumpSpeed(float value)
{
    jumpSpeed_ = value;
}

void KinematicCharacterController::SetMaxSlope(float value)
{
    maxSlope_ = value;
}

void KinematicCharacterController::SetWalkIncrement(const Vector3& value)
{
    walkIncrement_ = value;
}

void KinematicCharacterController::SetAngularVelocity(const Vector3& value)
{
    angularVelocity_ = value;
}

void KinematicCharacterController::SetLinearVelocity(const Vector3& value)
{
    linearVelocity_ = value;
}

void KinematicCharacterController::SetTrigger(bool value)
{
    trigger_ = value;
}

void KinematicCharacterController::SetCollisionLayer(unsigned value)
{
    colLayer_ = value;
}

void KinematicCharacterController::SetCollisionMask(unsigned value)
{
    colMask_ = value;
}

bool KinematicCharacterController::OnGround() const
{
    return false;
}

void KinematicCharacterController::Jump(const Vector3& jump)
{
}

bool KinematicCharacterController::CanJump() const
{
    return false;
}

void KinematicCharacterController::ApplyImpulse(const Vector3& impulse)
{
}

const Vector3 KinematicCharacterController::GetAngularVelocity() const
{
    return angularVelocity_;
}

const Vector3 KinematicCharacterController::GetLinearVelocity() const
{
    return linearVelocity_;
}

void KinematicCharacterController::DrawDebugGeometry()
{
}

}
