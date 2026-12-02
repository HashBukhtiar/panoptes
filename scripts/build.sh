#!/bin/bash

# Usage: `source scripts/build.sh [package_name] [--demo]`

PACKAGE=""
BUILD_DEMO=OFF

for arg in "$@"; do
    if [ "$arg" = "--demo" ]; then
        BUILD_DEMO=ON
    else
        PACKAGE="$arg"
    fi
done

CMAKE_ARGS=(-DCMAKE_EXPORT_COMPILE_COMMANDS=ON -DBUILD_DEMO="$BUILD_DEMO")

if [ -z "$PACKAGE" ]; then
    colcon build --cmake-args "${CMAKE_ARGS[@]}"
else
    colcon build --packages-up-to "$PACKAGE" --cmake-args "${CMAKE_ARGS[@]}"
fi

if [ $? -eq 0 ]; then
    source install/setup.bash
    echo "Build complete. Workspace sourced."
else
    echo "Build failed."
    return 1
fi