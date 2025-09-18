#!/bin/bash

cmake --preset x86_64_linux -DBUILD_TYPE=Release -DUSE_ARM_TOOLCHAIN=OFF

cmake --build build-x64 -j `nproc`