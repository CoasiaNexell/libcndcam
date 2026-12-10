#!/usr/bin/env bash
# make_manifest.sh - (kit maintainers) write MANIFEST.sha256 over the shipped kit files.
# Run from anywhere; covers app/ sources, run_all.sh, README.md and cases/.
set -eu
KIT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
cd "$KIT"
{
    find app -type f \( -path 'app/src/*' -o -name CMakeLists.txt -o -name CASE_FORMAT.md -o -path 'app/tools/*' \) -print
    printf '%s\n' run_all.sh README.md
    [ -d cases ] && find cases -type f -print
} | LC_ALL=C sort -u | xargs -d '\n' sha256sum > MANIFEST.sha256
echo "MANIFEST.sha256: $(wc -l < MANIFEST.sha256) files"
