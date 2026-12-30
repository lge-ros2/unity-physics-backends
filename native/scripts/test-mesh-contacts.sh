#!/bin/bash
# Copyright (c) 2026 LG Electronics Inc.
# SPDX-License-Identifier: MIT
set -euo pipefail

NATIVE="$(cd "$(dirname "$0")/.." && pwd)"
BUILD="${NATIVE}/build-contacts"
cmake -S "${NATIVE}" -B "${BUILD}" -DBUILD_TESTS=ON -DPHYSX_SDK=5 \
  -DCMAKE_BUILD_TYPE=RelWithDebInfo -DBACKEND_SANITIZE=address,undefined
cmake --build "${BUILD}" --target mesh_test --parallel 4
for THREADS in 0 4; do
  echo "Mesh contacts: PHYSX_BACKEND_THREADS=${THREADS}"
  PHYSX_BACKEND_THREADS="${THREADS}" ctest --test-dir "${BUILD}" \
    -R '^mesh_test$' --repeat until-fail:10 --output-on-failure
done
