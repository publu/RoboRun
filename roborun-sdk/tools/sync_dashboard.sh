#!/bin/sh
set -eu
dest="$(dirname "$0")/../src/roborun_sdk/viewer/dashboard"
mkdir -p "$dest"
for name in index.html roving.html local-robot.js dashboard.css dashboard.js; do
  cp "$1/$name" "$dest/$name"
  cmp "$1/$name" "$dest/$name"
done
diff -qr "$1" "$dest"
