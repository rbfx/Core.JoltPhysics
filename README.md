# rbfx-jolt

Jolt physics plugin for rbfx. It uses Jolt Physics v5.7.0.
It is a port of the rbfx Bullet physics module with the same interface.

## Requirements

Build the rbfx engine with these settings:

- `URHO3D_PHYSICS=OFF`. The plugin replaces the builtin physics.
- `URHO3D_PHYSICS2D=ON`.
- `Patches/rbfx-fixed-update-source.patch`. Without it, `LogicComponent::FixedUpdate` does not run.

Apply the patch in the engine source directory:

```bash
git apply /path/to/rbfx-jolt/Patches/rbfx-fixed-update-source.patch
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
cmake-build/dev/bin/RelWithDebInfo/JoltDemo
```

`JoltDemo` is a port of the sample `11_Physics`. The option `RBFXJOLT_SAMPLES` controls it.
For an automatic run, set `JOLTDEMO_FRAMES` (frame limit) and `JOLTDEMO_SCREENSHOT` (PNG path).

## Use

Load `Plugin.Jolt` as an rbfx plugin. The plugin registers the physics components.
As an alternative, link `Plugin.Jolt` to the application and call `RegisterPhysicsLibrary(context)`.
Include the headers as `Urho3D/Physics/*.h` from the `Source` directory of this project.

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

## Differences and limits

- There is no `PredictedKinematicController`.
- There is no physics tick synchronization over the network.
- Particles do not bounce on physics objects.
- Navigation ignores `CollisionShape`.
- A dynamic body with a triangle mesh or GImpact mesh shape does not collide with a mesh, a terrain or a static plane.
- Rest thresholds are stored only. Jolt uses one global sleep threshold.
- Anisotropic friction, rolling friction, contact processing threshold and CCD motion threshold are stored only.
- A linear or angular factor locks an axis (0) or leaves it free. There are no partial factors.
- Split impulse is stored only.
- Constraint ERP and CFM are stored only.
- A ray or a body does not hit the back face of a triangle mesh or a terrain.
- The contact impulse in collision events is always 0.
- A shape cast does not sweep a rotation. It uses the start rotation.
- `PhysicsWorld::UpdateCollisions` does nothing.
- The angular velocity of `KinematicCharacterController` does not rotate its shape.
- `PhysicsWorld` raycasts and queries do not find a `KinematicCharacterController`.
- Dynamic bodies can push a trigger `KinematicCharacterController` that they move into.
- The physics system has fixed capacities: 65536 bodies, 65536 body pairs and 10240 contact constraints.
  For a big scene, set `PhysicsWorld::config.maxBodies_`, `maxBodyPairs_` and `maxContactConstraints_` before you create the first `PhysicsWorld`.
