#!/bin/sh
# tests/lai.sh - MCC, MNC, LAC, cell id forced in SI3, SI4, SI6 and LU ACCEPT (src/lai_dl.h)
set -e
cd "$(dirname "$0")/.."; t=$(mktemp -d); trap 'rm -rf "$t"' EXIT
${CC:-cc} -Wall -Wextra -Werror -o "$t/lai" tests/lai/lai_dl.c && "$t/lai"
