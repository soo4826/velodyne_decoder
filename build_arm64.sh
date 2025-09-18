#!/bin/bash

cmake --preset aarch64_linux -DCMAKE_BUILD_TYPE=Release -DUSE_ARM_TOOLCHAIN=ON

cmake --build build-arm64 -j `nproc`