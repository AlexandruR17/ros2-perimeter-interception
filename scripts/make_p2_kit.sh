#!/usr/bin/env bash
# SAII4.0 P2: assembles the measured-step kit from the course kit and this repository.
#
#   scripts/make_p2_kit.sh <saii4_p2_nav2.zip> [kit folder]     first time: unpacks the course kit
#   scripts/make_p2_kit.sh --update [kit folder]                 later: refreshes the files of this repository
#
# Kit folder: ~/p2_rizea_marian_alexandru by default. Copied from the repository:
#   p2/config.sh, p2/CITESTE.md, p2/interfete.md, p2/noduri/{pas,emulator}.py  -> kit folder
#   the perimeter_defense* packages                                            -> kit folder/ws/src/
# The course files (saii4.py, _comun.sh, 0_..3_ scripts, impacheteaza.sh, dovezi/colecteaza.sh)
# are not touched; with --update, rezultate/ and dovezi/ are kept as well.
set -euo pipefail
REPO=$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)

if [ "${1:-}" = "--update" ]; then
    DEST=${2:-$HOME/p2_rizea_marian_alexandru}
    [ -f "$DEST/noduri/saii4.py" ] || { echo "no kit in $DEST (run first with the kit zip)"; exit 1; }
    # The p2 files are replaced: keep a copy of what CITESTE.md holds now (results written by hand).
    [ -f "$DEST/CITESTE.md" ] && cp "$DEST/CITESTE.md" "$DEST/CITESTE.md.bak"
else
    ZIP=${1:?usage: make_p2_kit.sh <saii4_p2_nav2.zip> [kit folder]  or  make_p2_kit.sh --update [kit folder]}
    DEST=${2:-$HOME/p2_rizea_marian_alexandru}
    [ -e "$DEST" ] && { echo "$DEST already exists: use --update, or remove it first"; exit 1; }
    TMP=$(mktemp -d)
    unzip -q "$ZIP" -d "$TMP"
    KIT=$(dirname "$(find "$TMP" -maxdepth 3 -name _comun.sh | head -1)")
    [ -f "$KIT/noduri/saii4.py" ] || { echo "not a SAII4 P2 kit: $ZIP"; rm -rf "$TMP"; exit 1; }
    mkdir -p "$(dirname "$DEST")"
    mv "$KIT" "$DEST"
    rm -rf "$TMP"
    rm -f "$DEST/rezultate/rulari.csv"          # results of the course example
fi

cp "$REPO/p2/config.sh" "$REPO/p2/CITESTE.md" "$REPO/p2/interfete.md" "$DEST/"
cp "$REPO/p2/noduri/pas.py" "$REPO/p2/noduri/emulator.py" "$DEST/noduri/"
SRC="$DEST/ws/src"
rm -rf "$SRC"
mkdir -p "$SRC"
for pkg in "$REPO"/perimeter_defense*/; do
    cp -r "$pkg" "$SRC/"
done
cp "$REPO/README.md" "$SRC/"
find "$SRC" \( -name __pycache__ -o -name .pytest_cache \) -type d -prune -exec rm -rf {} +
find "$DEST" \( -name '*.sh' -o -name '*.py' -o -name '*.md' \) -print0 | xargs -0 sed -i 's/\r$//'
chmod +x "$DEST"/*.sh "$DEST"/dovezi/*.sh "$DEST"/noduri/*.py
rm -rf "$DEST/ws/build" "$DEST/ws/install" "$DEST/ws/log"     # rebuilt by 1_mediu.sh
echo "kit ready: $DEST ($(du -sh "$DEST" | cut -f1))"
echo "next: cd $DEST && ./0_verifica.sh && ./1_mediu.sh"
