#!/usr/bin/env bash
set -euo pipefail
if [[ $# -ne 1 || ! -x "$1" ]]; then
  echo 'Usage: tests/run_tests.sh /absolute/path/to/matlab' >&2
  exit 2
fi
matlab_binary="$1"
script_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
cd "$script_dir/.."
exec "$matlab_binary" -batch "addpath('tests'); run_repository_tests"
