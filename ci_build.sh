#!/usr/bin/env bash

# ci_build.sh <action>
# ci_platform:       linux|windows
# ci_action:         dependencies|cache-key|sdk|generate|build|test|samples
# ci_source_dir:     plugin source directory
# ci_engine_dir:     engine source directory
# ci_build_dir:      engine build directory (the plugin build directory comes from CMakePresets.json)
# ci_sdk_dir:        engine SDK installation directory

set -euo pipefail

ci_action=$1; shift;
ci_source_dir=${ci_source_dir%/};   # remove trailing slash if any

echo "ci_platform=$ci_platform"
echo "ci_action=$ci_action"
echo "ci_source_dir=$ci_source_dir"
echo "ci_engine_dir=$ci_engine_dir"
echo "ci_build_dir=$ci_build_dir"
echo "ci_sdk_dir=$ci_sdk_dir"

declare -A build_preset=(
    [linux]='linux-gcc-x64-dll'
    [windows]='windows-msvc-x64-dll'
)
preset=${build_preset[$ci_platform]}
config=RelWithDebInfo
patch_file=$ci_source_dir/Patches/rbfx-physics-hooks.patch

function action-dependencies() {
    # Windows runners have all the tools.
    if [[ "$ci_platform" == "linux" ]] && command -v apt-get > /dev/null; then
        sudo apt-get update
        sudo apt-get install -y ninja-build uuid-dev \
            libgl1-mesa-dev libgl1-mesa-dri xvfb libegl1-mesa-dev libdrm-dev libgbm-dev \
            libx11-dev libxext-dev libxrandr-dev libxrender-dev libxi-dev libxcursor-dev \
            libxss-dev libxfixes-dev libxxf86vm-dev libxtst-dev libxkbcommon-dev \
            libwayland-dev wayland-protocols libdecor-0-dev \
            libasound2-dev libpulse-dev libpipewire-0.3-dev libdbus-1-dev libibus-1.0-dev libudev-dev
    fi
}

# Everything that changes the SDK: engine commit, patch, this script, OS and compiler.
function action-cache-key() {
    local compiler
    if [[ "$ci_platform" == "windows" ]]; then
        compiler=msvc-$("${PROGRAMFILES} (x86)/Microsoft Visual Studio/Installer/vswhere.exe" -latest -property installationVersion)
    else
        compiler=gcc-$(gcc -dumpfullversion)
    fi
    local engine patch script
    engine=$(git -C "$ci_engine_dir" rev-parse HEAD)
    patch=$(git hash-object "$patch_file")
    script=$(git hash-object "$ci_source_dir/ci_build.sh")
    echo "key=sdk-$ci_platform-${ImageOS:-local}-$compiler-$engine-$patch-$script" >> "$GITHUB_OUTPUT"
}

# Patch, build and install the engine.
function action-sdk() {
    git -C "$ci_engine_dir" apply --verbose "$patch_file"
    # The SDK contains Catch2 only with URHO3D_TESTING=ON. Tests.Jolt needs Catch2.
    # The engine tests include Bullet headers and do not compile without physics. Remove them.
    sed -i '/^add_subdirectory *(Tests)/d' "$ci_engine_dir/Source/CMakeLists.txt"

    local params=(
        "-B" "$ci_build_dir"
        "-S" "$ci_engine_dir"
        "-DCMAKE_CONFIGURATION_TYPES=$config"
        "-DBUILD_SHARED_LIBS=ON"
        "-DURHO3D_PHYSICS=OFF"
        "-DURHO3D_PHYSICS2D=OFF"
        "-DURHO3D_URHO2D=OFF"
        "-DURHO3D_EDITOR=OFF"
        "-DURHO3D_PLAYER=OFF"
        "-DURHO3D_TOOLS=OFF"
        "-DURHO3D_EXTRAS=OFF"
        "-DURHO3D_SAMPLES=OFF"
        "-DURHO3D_GLOW=OFF"
        "-DURHO3D_XR=OFF"
        "-DURHO3D_TESTING=ON"
    )
    if [[ "$ci_platform" == "windows" ]]; then
        params+=("-G" "Visual Studio 17 2022" "-A" "x64")
    else
        params+=("-G" "Ninja Multi-Config")
    fi

    cmake "${params[@]}"
    cmake --build "$ci_build_dir" --parallel "$(nproc)" --config $config
    cmake --install "$ci_build_dir" --config $config --prefix "$ci_sdk_dir"
}

function action-generate() {
    cd "$ci_source_dir"
    # The SDK has only one configuration.
    cmake --preset $preset "-DCMAKE_PREFIX_PATH=$ci_sdk_dir" "-DCMAKE_CONFIGURATION_TYPES=$config"
}

function action-build() {
    cd "$ci_source_dir"
    cmake --build --preset $preset-release --parallel "$(nproc)"
}

function action-test() {
    if [[ "$ci_platform" == "windows" ]]; then
        # The engine DLL is in the SDK.
        PATH="$(cygpath -u "$ci_sdk_dir")/bin:$(cygpath -u "$ci_sdk_dir")/bin/$config:$PATH"
    fi
    ctest --test-dir "$ci_source_dir/cmake-build/$preset" -C $config --output-on-failure --no-tests=error
}

# Run each sample for 30 frames on a virtual display. Linux only.
function action-samples() {
    local exe=$ci_source_dir/cmake-build/$preset/bin/$config/JoltSamples
    local name
    for name in AdvancedNetworking Constraints ContactHooks KinematicCharacter Physics Queries \
        Ragdolls RayCast RaycastVehicle SceneReplication Shapes StressTest; do
        echo "Sample $name"
        JOLTSAMPLES_FRAMES=30 env -u WAYLAND_DISPLAY SDL_VIDEODRIVER=x11 xvfb-run -a \
            "$exe" --sample "$name" --nosound
    done
}

action-$ci_action
