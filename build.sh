#!/usr/bin/env bash
set -euo pipefail
root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
mkdir -p "$root/build"
cd "$root/build"
qmake "$root/cl_preview.pro"
make -j"${JOBS:-4}"
