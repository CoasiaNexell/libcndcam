#!/usr/bin/env bash
# run_all.sh - build swisp_conform (once) and run every case of the kit.
#
#   ./run_all.sh                       # all cases under ./cases, results in ./results
#   ./run_all.sh --engine tone         # options go to swisp_conform (see --help)
#   CASES=/path/to/cases OUT=/tmp/r ./run_all.sh
#
# Exit status: 0 = no FAIL/ERROR, 1 = some case FAIL/ERROR, 2 = setup problem.
set -u
KIT="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
CASES="${CASES:-$KIT/cases}"
OUT="${OUT:-$KIT/results}"
BUILD="${BUILD:-$KIT/build}"
BIN="$BUILD/swisp_conform"

die() { echo "run_all.sh: $*" >&2; exit 2; }

[ -d "$CASES" ] || die "no cases directory: $CASES"

# 1. The kit files are what we shipped (when the manifest is there).
if [ -f "$KIT/MANIFEST.sha256" ] && [ "${SKIP_MANIFEST:-0}" != 1 ]; then
    echo "== checking kit files (MANIFEST.sha256)"
    (cd "$KIT" && sha256sum --quiet -c MANIFEST.sha256) || die "kit files do not match MANIFEST.sha256 (damaged or edited copy)"
fi

# 2. Build against the installed libnexell-swisp, once (or when the source is newer).
if [ ! -x "$BIN" ] || [ -n "$(find "$KIT/app/src" "$KIT/app/CMakeLists.txt" -newer "$BIN" 2>/dev/null)" ]; then
    echo "== building swisp_conform"
    command -v cmake >/dev/null || die "cmake not found (sudo apt install cmake g++)"
    cmake -S "$KIT/app" -B "$BUILD" -DCMAKE_BUILD_TYPE=Release >"$BUILD.cmake.log" 2>&1 \
        || { cat "$BUILD.cmake.log" >&2; die "cmake failed - is libnexell-swisp installed? (dpkg -l libnexell-swisp)"; }
    cmake --build "$BUILD" -j"$(nproc)" >>"$BUILD.cmake.log" 2>&1 \
        || { cat "$BUILD.cmake.log" >&2; die "build failed"; }
fi
"$BIN" --version || die "swisp_conform does not run"

# 3. Run.
echo "== running cases in $CASES"
mkdir -p "$OUT"
"$BIN" --out "$OUT" "$@" "$CASES"
rc=$?
echo "== report: $OUT/report.txt, $OUT/report.json"
exit $rc
