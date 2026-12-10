// Copyright (c) 2026 the rbfx project.
// This work is licensed under the terms of the MIT license.
// For a copy, see <https://opensource.org/licenses/MIT> or the accompanying LICENSE file.

#include "Replica/CommonUtils.h"

#include <catch2/catch_amalgamated.hpp>

int main(int argc, char* argv[])
{
    const int result = Catch::Session().run(argc, argv);
    // The shared context must not outlive the static objects of the engine
    Tests::ResetContext();
    return result;
}
