#!/bin/sh
# Fills vendor/ from each repo at its pinned commit. A change to vendored code is made and pushed in its own repo,
# then its pin moves here.
set -eu
cd "$(dirname "$0")"

# vendor/<name>  repo  commit
pins='
forms  https://github.com/cornucopia-desktop/forms  66b622bf3fcb3c7ee09a4338dd1409163139b94b
unicorn  https://github.com/unicorn-engine/unicorn  8028ec436f2d9376525352dd38ed9ed6b9f6be10
'

# unicorn 2.1.4 keeps only x86: the other targets go, each keeping the one header uc.c includes
trim_unicorn() {
	rm -rf vendor/unicorn/bindings vendor/unicorn/docs vendor/unicorn/tests vendor/unicorn/samples
	for target in vendor/unicorn/qemu/target/*/; do
		[ "$target" = vendor/unicorn/qemu/target/i386/ ] || find "$target" -type f ! -name unicorn.h -delete
	done
}

clones=$(mktemp -d)
trap 'rm -rf "$clones"' EXIT

echo "$pins" | while read -r name repo commit; do
	[ -n "$name" ] || continue
	git clone -q --bare --filter=blob:none "$repo" "$clones/$name"
	git -C "$clones/$name" archive -o "$clones/$name.tar" "$commit"
	rm -rf "vendor/$name"
	mkdir -p "vendor/$name"
	tar -x -f "$clones/$name.tar" -C "vendor/$name"
	[ "$name" != unicorn ] || trim_unicorn
	echo "vendor/$name  $commit"
done
