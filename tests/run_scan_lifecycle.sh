#!/bin/bash
set -euo pipefail
ROOT=$(cd "$(dirname "$0")/.." && pwd)
WORK=$(mktemp -d)
trap 'rm -rf "$WORK"' EXIT
${CXX:-c++} -std=c++14 -Wall -Wextra -Werror "$ROOT/tests/scan_lifecycle.cpp" -o "$WORK/scan-test"
"$WORK/scan-test"
python3 "$ROOT/tests/scan_source_checks.py"
