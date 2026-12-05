#!/bin/sh
# Copies opencodies' Zig sim, whose world rb-rowser links, into vendor/opencodies from its repo beside this one, at its
# last commit. It is never committed here: rb-rowser moves into opencodies later. A change to it is made in opencodies.
set -eu
cd "$(dirname "$0")"
from=${OPENCODIES:-../opencodies}
rm -rf vendor/opencodies
mkdir -p vendor/opencodies
git -C "$from" archive HEAD sim/build.zig sim/src sim/data | tar -x -f - -C vendor/opencodies
echo "vendor/opencodies  $(git -C "$from" rev-parse HEAD)"
