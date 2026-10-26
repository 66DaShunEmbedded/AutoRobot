#!/usr/bin/env bash
set -euo pipefail
project_dir="$(cd "$(dirname "$0")/.." && pwd)"
test_dir="$(mktemp -d "${TMPDIR:-/tmp}/ar-attitude-tests.XXXXXX")"
trap 'rm -rf "$test_dir"' EXIT
"${CXX:-c++}" -std=c++17 -Wall -Wextra -Werror -pedantic -g \
    -fsanitize=address,undefined -fno-omit-frame-pointer \
    -I"$project_dir/application" \
    "$project_dir/application/attitude_estimator.cpp" \
    "$project_dir/tests/attitude_estimator_test.cpp" \
    -o "$test_dir/attitude_tests"
"$test_dir/attitude_tests"
