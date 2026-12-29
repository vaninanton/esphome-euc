#!/bin/sh
# Builds and runs the host tests for the protocol code. Needs only a C++20 compiler.
set -e
cd "$(dirname "$0")/.."
mkdir -p build
status=0
for test in tests/test_*.cpp; do
  name=$(basename "$test" .cpp)
  component=${name#test_}
  sources=$(ls components/*"$component"*/protocol.cpp)
  c++ -std=c++20 -Wall -Wextra -Werror -O1 -fsanitize=address,undefined -o "build/$name" "$test" "$sources"
  "build/$name" || status=1
done
exit $status
