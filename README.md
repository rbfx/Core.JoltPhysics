# rbfx-jolt

Jolt physics plugin for rbfx. It uses Jolt Physics v5.7.0.
It is a port of the rbfx Bullet physics module with the same interface.

## Requirements

Build the rbfx engine with these settings:

- `URHO3D_PHYSICS=OFF`. The plugin replaces the builtin physics.
- `Patches/rbfx-physics-hooks.patch`. It adds the physics events that the plugin handles.
  It also adds `PredictedKinematicControllerBase`, the base class of `PredictedKinematicController`.

The patch also removes the `URHO3D_PHYSICS || URHO3D_PHYSICS2D` guards in `LogicComponent`. The engine then includes `PhysicsEvents.h` in all builds. With builtin physics the behavior does not change.

Apply the patch in the engine source directory:

```bash
git apply /path/to/rbfx-jolt/Patches/rbfx-physics-hooks.patch
```

## Build and test

Configure with a prefix that contains the installed rbfx SDK:

```bash
cmake --preset linux-gcc-x64-dll -DCMAKE_PREFIX_PATH=/path/to/rbfx/sdk
cmake --build --preset linux-gcc-x64-dll-release
```

See `CMakePresets.json` for all presets.

For an SDK that has only the `RelWithDebInfo` configuration (the SDK must have `URHO3D_TESTING=ON` for the tests):

```bash
cmake -S . -B cmake-build/dev -G "Ninja Multi-Config" -DCMAKE_PREFIX_PATH=/path/to/rbfx/sdk -DCMAKE_CONFIGURATION_TYPES=RelWithDebInfo -DBUILD_SHARED_LIBS=ON
cmake --build cmake-build/dev --config RelWithDebInfo
cmake-build/dev/bin/RelWithDebInfo/Tests.Jolt
```

## CI

`.github/workflows/build.yml` builds and tests the plugin on Linux (gcc) and Windows (MSVC). The steps are in `ci_build.sh`.
CI builds its own engine SDK from the engine source with the patch and without physics. CI caches this SDK.
The repository variables `RBFX_REPOSITORY` (default `rbfx/rbfx`) and `RBFX_REF` (default `master`) select the engine.
CI does not build the engine unit tests, because they need builtin physics. CI runs every sample for 30 frames on Linux in a virtual display (`xvfb`). CI does not run the samples on Windows.

## Samples

`JoltSamples` contains the samples in `Source/Samples/JoltSamples`.

| Name | Content |
| --- | --- |
| `AdvancedNetworking` | Network replication with prediction and server-side raycasts. |
| `Constraints` | All constraint types, limits and motors. |
| `ContactHooks` | A conveyor belt and a one-way platform. |
| `KinematicCharacter` | A character with a kinematic controller. |
| `Physics` | Static and dynamic boxes, debug geometry, scene save and load. |
| `Queries` | Physics queries and collision events. |
| `Ragdolls` | Characters that become ragdolls on collision. |
| `RayCast` | A physics ray cast and a scene ray cast. |
| `RaycastVehicle` | A vehicle with ray cast wheels. |
| `SceneReplication` | Network replication of a physics scene. |
| `Shapes` | The collision shape types. |
| `StressTest` | Many bodies on a mesh scene. |

Run one sample. PageUp and PageDown change the sample.

```bash
cmake-build/dev/bin/RelWithDebInfo/JoltSamples --sample <Name>
```

For an automatic run, set `JOLTSAMPLES_FRAMES` (frame limit) and `JOLTSAMPLES_SCREENSHOT` (PNG path).

The network samples need two processes. The client connects to `localhost`.

```bash
cmake-build/dev/bin/RelWithDebInfo/JoltSamples --sample SceneReplication StartServer
cmake-build/dev/bin/RelWithDebInfo/JoltSamples --sample SceneReplication Connect
```

```bash
cmake-build/dev/bin/RelWithDebInfo/JoltSamples --sample AdvancedNetworking StartServer
cmake-build/dev/bin/RelWithDebInfo/JoltSamples --sample AdvancedNetworking Connect
```

## Copied engine files

The files in `Source/Samples/JoltSamples/` and `Source/Tests/Replica/` are copies of files from `Source/Samples/` in the rbfx engine.
The copies come from the engine commit `eff8f3671d15aa5e9395e7b1814d7b60f8da14a9`.
Change the copies only to follow the engine files.

## Use

Load `Plugin.Core.JoltPhysics` as an rbfx plugin. The plugin registers the physics components.
As an alternative, link `Plugin.Core.JoltPhysics` to the application and call `RegisterPhysicsLibrary(context)`.
Include the headers as `Urho3D/Physics/*.h` from the `Source` directory of this project.

The network prediction is supported: `PredictedKinematicController` and physics tick synchronization.

## Types in the public API

Jolt types replace the Bullet types:

| Function | Jolt type |
| --- | --- |
| `PhysicsWorld::GetWorld` | `JPH::PhysicsSystem*` |
| `PhysicsWorld::GetGroupFilter` | `JPH::GroupFilter*` |
| `PhysicsWorld::ConvexCast` (shape argument) | `const JPH::Shape*` |
| `RigidBody::GetBody` | `JPH::Body*` |
| `RigidBody::GetCompoundShape` | `const JPH::Shape*` |
| `CollisionShape::GetCollisionShape`, `UpdateDerivedShape` | `JPH::Shape*` |
| `Constraint::GetConstraint` | `JPH::Constraint*` |
| `KinematicCharacterController::GetCharacter` | `JPH::CharacterVirtual*` |
| `PhysicsWorld::OnContactValidate`, `OnContactSettings` (handler arguments) | `JPH::Body`, `JPH::ContactManifold`, `JPH::ContactSettings` |

A user constraint that you attach to `RigidBody::GetBody()` stays when the wrapper destroys the body. Remove the constraint first.

## Constraint motors

Hinge and slider constraints have a motor. The motor settings are attributes of `Constraint`.

| Attribute | Hinge | Slider | Default |
| --- | --- | --- | --- |
| Motor Mode | `Off`, `Velocity`, `Position` | same | `Off` |
| Motor Target Velocity | degrees per second | units per second | 0 |
| Motor Target Position | degrees | length | 0 |
| Motor Max Force | torque | force | `M_LARGE_VALUE` |
| Motor Spring Frequency | Hz, position mode | same | 2 |
| Motor Spring Damping | damping ratio, position mode | same | 1 |

The limits apply to the motor. Equal limits lock the axis. A low limit above the high limit removes the limit.
Point and cone twist constraints ignore the motor.

## Contact hooks

`PhysicsWorld::OnContactValidate` rejects contacts. `PhysicsWorld::OnContactSettings` changes the contact settings.
Subscribe with `signal.Subscribe(receiver, handler)`. Remove the handlers with `signal.Unsubscribe(receiver)`.
The handlers run on Jolt job threads and must be thread-safe.
Call `Subscribe` and `Unsubscribe` only on the main thread and outside of the Jolt update.
The `RigidBody` of a `JPH::Body` is `reinterpret_cast<RigidBody*>(body.GetUserData())`. It can be null.
The sample `JoltSamples --sample ContactHooks` shows a conveyor belt and a one-way platform.

## Differences and limits

- A dynamic body with a triangle mesh or GImpact mesh shape does not collide with a mesh, a terrain or a static plane.
- Non-zero rest thresholds are stored only. Jolt uses one global sleep threshold.
- Anisotropic friction, contact processing threshold and CCD motion threshold are stored only.
- Rolling friction is an emulation. The contact impulse in collision events is an estimate for each manifold.
- CCD ignores back faces.
- A linear or angular factor locks an axis (0) or leaves it free. There are no partial factors.
- Split impulse is stored only.
- Internal Edge Utility is stored only.
- `PhysicsWorld::UpdateCollisions` finds no new contacts and sends no events. Queries see moved bodies.
- Constraint ERP and CFM apply only to the linear limits of hinge and slider constraints, and only when CFM > 0.
- The angular velocity of `KinematicCharacterController` does not rotate its shape.
- The Jolt solver gives results that differ from Bullet.
- The physics system has fixed capacities: 65536 bodies, 65536 body pairs and 65536 contact constraints.
  For a big scene, set `PhysicsWorld::config.maxBodies_`, `maxBodyPairs_` and `maxContactConstraints_` before you create the first `PhysicsWorld`.
