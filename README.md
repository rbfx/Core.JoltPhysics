# rbfx-jolt

Jolt physics plugin for rbfx. The engine must not have builtin physics.

## Build

Configure with a prefix that contains the installed rbfx SDK:

```bash
cmake --preset linux-gcc-x64-dll -DCMAKE_PREFIX_PATH=/path/to/rbfx/sdk
cmake --build --preset linux-gcc-x64-dll-release
```

See `CMakePresets.json` for all presets.

For an SDK that has only the `RelWithDebInfo` configuration (the SDK must have `URHO3D_TESTING=ON` for the tests):

```bash
cmake -S . -B cmake-build/dev -G "Ninja Multi-Config" -DCMAKE_PREFIX_PATH=/path/to/rbfx/sdk -DCMAKE_CONFIGURATION_TYPES=RelWithDebInfo -DBUILD_SHARED_LIBS=ON && cmake --build cmake-build/dev --config RelWithDebInfo
```

## Physics limits

A dynamic body with a triangle mesh or GImpact mesh shape does not collide with a mesh, a terrain or a static plane.

The Jolt physics system has fixed capacities. The defaults are 65536 bodies, 65536 body pairs and 10240 contact constraints.
A big scene can need more. Set `PhysicsWorld::config.maxBodies_`, `maxBodyPairs_` and `maxContactConstraints_` before the first `PhysicsWorld` is created.
