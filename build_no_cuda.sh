#!/bin/bash
ROOT="$(dirname "$(readlink -f "${BASH_SOURCE[0]}")")"
exec bash "$ROOT/build.sh" --cmake-args -DNO_CUDA=ON -DCMAKE_BUILD_TYPE=RelWithDebInfo -DCMAKE_CXX_FLAGS="-g -rdynamic" "$@"
