#!/bin/sh
# Fills vendor/ from each repo at its pinned commit. A change to vendored code is made and pushed in its own repo,
# then its pin moves here.
set -eu
cd "$(dirname "$0")"

# vendor/<name>  repo  commit
pins='
forms  https://github.com/cornucopia-desktop/forms  f5b64d0eb9646b388e97d7a7fd496acdf7e887fc
'

clones=$(mktemp -d)
trap 'rm -rf "$clones"' EXIT

echo "$pins" | while read -r name repo commit; do
	[ -n "$name" ] || continue
	git clone -q --bare --filter=blob:none "$repo" "$clones/$name"
	git -C "$clones/$name" archive -o "$clones/$name.tar" "$commit"
	rm -rf "vendor/$name"
	mkdir -p "vendor/$name"
	tar -x -f "$clones/$name.tar" -C "vendor/$name"
	echo "vendor/$name  $commit"
done
