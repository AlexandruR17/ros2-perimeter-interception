#!/usr/bin/env bash
# SAII4.0 P3: assembles the mission kit from the course kit and this repository.
#
#   scripts/make_p3_kit.sh <saii4_p3_nav2.zip> [kit folder]     first time: unpacks the course kit
#   scripts/make_p3_kit.sh --update [kit folder]                 later: refreshes the files of this repository
#
# Kit folder: ~/p3_rizea_marian_alexandru by default. Copied from the repository:
#   p3/config.sh, p3/CITESTE.md, p3/interfete.md, p3/SCHELET.md                -> kit folder
#   p3/noduri/{misiune,pas,pas_predare,emulator,decizie}.py                    -> kit folder/noduri/
#   p3/date/scenarii.json                                                      -> kit folder/date/
#   the perimeter_defense* packages                                            -> kit folder/ws/src/
# The course files (saii4.py, compara.py, _comun.sh, the 0_..6_ scripts, impacheteaza.sh,
# dovezi/colecteaza.sh) are not touched; with --update, rezultate/ and dovezi/ are kept as well.
# The course example's own nodes (emulator_posturi.py) are removed: this project has its own.
set -euo pipefail
REPO=$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)
NODURI=(misiune.py pas.py pas_predare.py emulator.py decizie.py jurnal.py final.py tablou.py urmarire.py)

if [ "${1:-}" = "--update" ]; then
    DEST=${2:-$HOME/p3_rizea_marian_alexandru}
    [ -f "$DEST/noduri/saii4.py" ] || { echo "no kit in $DEST (run first with the kit zip)"; exit 1; }
    # The repository files are replaced: keep a copy of what CITESTE.md holds now
    # (results and comments written by hand after a run).
    [ -f "$DEST/CITESTE.md" ] && cp "$DEST/CITESTE.md" "$DEST/CITESTE.md.bak"
else
    ZIP=${1:?usage: make_p3_kit.sh <saii4_p3_nav2.zip> [kit folder]  or  make_p3_kit.sh --update [kit folder]}
    DEST=${2:-$HOME/p3_rizea_marian_alexandru}
    [ -e "$DEST" ] && { echo "$DEST already exists: use --update, or remove it first"; exit 1; }
    TMP=$(mktemp -d)
    unzip -q "$ZIP" -d "$TMP"
    KIT=$(dirname "$(find "$TMP" -maxdepth 3 -name _comun.sh | head -1)")
    [ -f "$KIT/noduri/saii4.py" ] || { echo "not a SAII4 P3 kit: $ZIP"; rm -rf "$TMP"; exit 1; }
    [ -f "$KIT/noduri/misiune.py" ] || { echo "this is a P2 kit, not P3: $ZIP"; rm -rf "$TMP"; exit 1; }
    mkdir -p "$(dirname "$DEST")"
    mv "$KIT" "$DEST"
    rm -rf "$TMP"
    rm -f "$DEST"/rezultate/*.csv "$DEST"/rezultate/*.md     # results of the course example
fi

cp "$REPO/p3/config.sh" "$REPO/p3/CITESTE.md" "$REPO/p3/interfete.md" "$REPO/p3/SCHELET.md" "$DEST/"
for n in "${NODURI[@]}"; do
    cp "$REPO/p3/noduri/$n" "$DEST/noduri/"
done
rm -f "$DEST/noduri/emulator_posturi.py"      # the course example's data source, not used here
mkdir -p "$DEST/date"
cp "$REPO/p3/date/scenarii.json" "$DEST/date/"
SRC="$DEST/ws/src"
rm -rf "$SRC"
mkdir -p "$SRC"
for pkg in "$REPO"/perimeter_defense*/; do
    cp -r "$pkg" "$SRC/"
done
cp "$REPO/README.md" "$SRC/"
find "$SRC" \( -name __pycache__ -o -name .pytest_cache \) -type d -prune -exec rm -rf {} +
# Windows line endings, in the files of the kit only. ws/build, ws/install and ws/log are
# left out on purpose: with --symlink-install the files there are symlinks into ws/src, and
# sed -i replaces a symlink with a frozen copy, after which colcon never refreshes it again
# and a launch file changed here would never reach the simulation. -type f skips symlinks.
find "$DEST" \( -path "$DEST/ws/build" -o -path "$DEST/ws/install" -o -path "$DEST/ws/log" \) \
     -prune -o -type f \( -name '*.sh' -o -name '*.py' -o -name '*.md' \) -print0 \
  | xargs -0 sed -i 's/\r$//'
# Repairs a kit left behind by an earlier version of this script, which did walk into
# ws/install: the data files of the packages just replaced are dropped from the install
# tree, so the next colcon build puts the current ones back. Only data, nothing compiled.
for pkg in "$SRC"/perimeter_defense*/; do
    name=$(basename "$pkg")
    rm -rf "$DEST/ws/install/$name/share/$name"
done
chmod +x "$DEST"/*.sh "$DEST"/noduri/*.py
chmod +x "$DEST"/dovezi/*.sh 2>/dev/null || true      # the course kit puts colecteaza.sh there
# Only when the kit is unpacked: on --update the workspace is kept, so colcon rebuilds what
# changed instead of everything, and a simulation already running from ws/install survives.
[ "${1:-}" = "--update" ] || rm -rf "$DEST/ws/build" "$DEST/ws/install" "$DEST/ws/log"
echo "kit ready: $DEST ($(du -sh "$DEST" | cut -f1))"
echo "next: cd $DEST && ./0_verifica.sh && ./1_mediu.sh"
