#!/usr/bin/env bash
set -euo pipefail
if [[ $# -ne 1 || ! -x "$1" ]]; then
  echo 'Usage: tests/run_tests.sh /absolute/path/to/matlab' >&2
  exit 2
fi
matlab_binary="$1"
script_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
cd "$script_dir/.."
regression_inputs=(rg --files --hidden -0 -g '!.git/**' -g '*.m' -g '*.h' -g '*.hpp' -g '*.c' -g '*.cpp' -g '*.py' -g '*.json' -g '*.ini' -g '*.sh' -g '.githooks/*' -g '*_validation.mat' -g '*_open_loop.mat')
input_hashes_before="$("${regression_inputs[@]}" | xargs -0 shasum -a 256 -- | LC_ALL=C sort)"
test_status=0
"$matlab_binary" -batch "addpath('tests'); run_repository_tests" || test_status=$?
input_hashes_after="$("${regression_inputs[@]}" | xargs -0 shasum -a 256 -- | LC_ALL=C sort)"
if [[ "$input_hashes_before" != "$input_hashes_after" ]]; then
  echo 'Regression gate failed: source files or canonical hardware captures changed during testing. Rerun the complete gate after editing and hardware acquisition finish.' >&2
  exit 1
fi
exit "$test_status"
