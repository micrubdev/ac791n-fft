#!/usr/bin/env bash
# Headless SPECTRUM-page regression test against an fm1_open checkout.
#
#   tools/fm1-sim/run.sh /path/to/fm1_open [out_dir]
#
# Needs: cargo (host toolchain), gcc. Optional: python3 + Pillow for PNGs.
set -euo pipefail

FM1_OPEN=$(cd "${1:?usage: $0 /path/to/fm1_open [out_dir]}" && pwd)
ROOT=$(cd "$(dirname "$0")/../.." && pwd)
OUT=$(mkdir -p "${2:-$ROOT/target/fm1-sim}" && cd "${2:-$ROOT/target/fm1-sim}" && pwd)
HOST=$(rustc -vV | awk '/host:/ {print $2}')

[[ -f "$FM1_OPEN/web/engine/Simulator.c" ]] || { echo "not an fm1_open checkout: $FM1_OPEN" >&2; exit 2; }

echo "== build fm1-spectrum for $HOST"
cargo build --quiet --release -p fm1-spectrum --target "$HOST" --manifest-path "$ROOT/Cargo.toml"
LIB="$ROOT/target/$HOST/release/libfm1_spectrum.a"
NATIVE=$(cargo rustc --quiet --release -p fm1-spectrum --target "$HOST" --manifest-path "$ROOT/Cargo.toml" \
    -- --print native-static-libs 2>&1 | sed -n 's/.*native-static-libs: //p' | tail -1)

echo "== build simulator (FM1_HOST_TEST + FM1_SPECTRUM)"
mapfile -t SRCS < <(cd "$FM1_OPEN" && find app web third_party/synth -name '*.c' ! -path 'app/board/*' | sort)
(
    cd "$FM1_OPEN"
    # shellcheck disable=SC2086 # NATIVE is a list of linker flags
    gcc -std=c11 -O1 -fwrapv -fno-fast-math -ffp-contract=off -w \
        -DFM1_HOST_TEST -DFM1_OPEN_WEB -DFM1_SPECTRUM \
        -Iweb/engine -Iweb/synth -Ithird_party/synth -Isdk/include -Iapp/synth -Iapp \
        -I"$ROOT/fm1-spectrum/include" \
        "${SRCS[@]}" "$ROOT/tools/fm1-sim/harness.c" "$LIB" $NATIVE -o "$OUT/fm1sim"
)

echo "== run"
rm -f "$OUT"/*.ppm "$OUT"/*.png
status=0
"$OUT/fm1sim" "$OUT" || status=$?

if python3 -c 'import PIL' 2>/dev/null; then
    python3 - "$OUT" <<'PY'
import glob, sys
from PIL import Image
for p in sorted(glob.glob(sys.argv[1] + "/*.ppm")):
    Image.open(p).resize((480, 480), Image.NEAREST).save(p[:-4] + ".png")
PY
fi
echo "screenshots: $OUT"
exit $status
