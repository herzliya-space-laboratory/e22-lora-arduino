#!/bin/sh
# Builds satsim (the network in orbit) and check (physics sanity checks).
# The SatNode sources are compiled straight from examples/SatNode, so the
# simulation always runs the firmware's current Node and Parser.
set -e
here=$(cd "$(dirname "$0")" && pwd)
node="$here/../examples/SatNode"
out="${1:-$here/bin}"
mkdir -p "$out"
cxx=${CXX:-c++}
flags="-std=c++17 -O2 -Wall -Wextra -I$here/src -I$node"
$cxx $flags "$here/src/main.cpp" "$here/src/sky.cpp" "$node/Frame.cpp" "$node/Node.cpp" -o "$out/satsim"
$cxx $flags "$here/src/check.cpp" -o "$out/check"
echo "built $out/satsim and $out/check"
