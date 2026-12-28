#!/bin/sh
# Host tests of the hardware watchdog's register writes and timing.
set -eu
H=$(CDPATH= cd -- "$(dirname -- "$0")" && pwd)
W=$(mktemp -d)
trap 'rm -rf "$W"' EXIT
/usr/bin/clang++ -std=c++20 -O1 -g -Wall -Wextra -Werror -fsanitize=address,undefined \
    -I "$H/../../platform/bcm2712" "$H/watchdog_host_test.cpp" -o "$W/watchdog"
"$W/watchdog"
