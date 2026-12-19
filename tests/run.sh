#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")/.."
tmp=$(mktemp -d)
trap 'rm -rf "$tmp"' EXIT
flags=(-std=c++17 -Wall -Wextra -Werror -Ishared -Ishared/vendor)
g++ "${flags[@]}" -fsanitize=undefined -fno-sanitize-recover=all tests/test_migration.cpp -o "$tmp/test"
"$tmp/test"
g++ "${flags[@]}" -Itests/stubs -Ibluepill_ws/config -c bluepill_ws/src/main.cpp -o "$tmp/module.o"
g++ "${flags[@]}" -Itests/stubs -c teensy_ws/src/main.cpp -o "$tmp/master.o"
# Also compile the commissioned configuration path with a mock E-stop pin.
g++ "${flags[@]}" -Itests/stubs -Ibluepill_ws/config -DSWERVE_COMMISSIONED=1 -DSWERVE_ESTOP_PIN=42 -DMODULE_ID=3 -c bluepill_ws/src/main.cpp -o "$tmp/module-commissioned.o"
echo "Both firmware translation units compile against host stubs; no board toolchain used."
