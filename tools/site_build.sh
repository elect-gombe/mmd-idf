#!/bin/sh
# Assemble the GitHub Pages site in build/site (the CI pages job publishes it):
#   /                 the player (host/web, 240 x 320)
#   /notes/           the notes (site/notes): guide, fps history, UV figure, web comparison
#   /notes/web/       its builds: mmd_web.js (current, 320 x 480) and mmd_web_phys65.js (65 Hz physics);
#                     the older comparison builds are loaded from the mmd-notes archive
# Preview: python3 -m http.server -d build/site 8000
set -e
cd "$(dirname "$0")/.."
OUT=${1:-build/site}
rm -rf "$OUT"
tools/web_build.sh "$OUT" >/dev/null
cp -R site/notes "$OUT/notes"
DEFS="-DTALL480=1" tools/web_build.sh build/web_tall >/dev/null
cp build/web_tall/mmd_web.js "$OUT/notes/web/mmd_web.js"
EXPORT_NAME=createMMDphys65 DEFS="-DTALL480=1 -DMMD_PHYS_HZ=65" tools/web_build.sh build/web_tall65 >/dev/null
cp build/web_tall65/mmd_web.js "$OUT/notes/web/mmd_web_phys65.js"
touch "$OUT/.nojekyll"
echo "built $OUT"
