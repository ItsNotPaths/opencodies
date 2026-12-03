#!/bin/sh
# Builds the vendored libraries, then the importer into build/. Run download-deps.sh first.
set -eu
cd "$(dirname "$0")"
vendor/forms/libforms/build.sh
cmake -S vendor/unicorn -B vendor/unicorn/build -G Ninja -DCMAKE_BUILD_TYPE=Release -DUNICORN_ARCH=x86 \
	-DUNICORN_BUILD_TESTS=OFF -DUNICORN_INSTALL=OFF -DBUILD_SHARED_LIBS=OFF >/dev/null
ninja -C vendor/unicorn/build >/dev/null
mkdir -p build
odin build import -out:build/rbr-import -vet -strict-style
echo build/rbr-import
