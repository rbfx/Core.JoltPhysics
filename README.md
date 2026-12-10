# rbfx-jolt

Jolt physics plugin for rbfx. The engine must not have builtin physics.

## Build

Configure with a prefix that contains the installed rbfx SDK:

```bash
cmake --preset linux-gcc-x64-dll -DCMAKE_PREFIX_PATH=/path/to/rbfx/sdk
cmake --build --preset linux-gcc-x64-dll-release
```

See `CMakePresets.json` for all presets.
