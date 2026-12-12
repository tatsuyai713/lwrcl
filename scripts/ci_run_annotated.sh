#!/usr/bin/env bash
# Run a command in CI and, if it fails, surface the error lines as GitHub
# Actions annotations. Annotations are readable through the public REST API,
# while full job logs need authentication.
#
#   scripts/ci_run_annotated.sh <title> <command> [args...]
set -uo pipefail

if [[ $# -lt 2 ]]; then
  echo "Usage: $(basename "$0") <title> <command> [args...]" >&2
  exit 2
fi

title="$1"
shift
log="$(mktemp "${RUNNER_TEMP:-/tmp}/ci_run_annotated.XXXXXX")"

"$@" 2>&1 | tee "${log}"
status=${PIPESTATUS[0]}

if [[ ${status} -ne 0 ]]; then
  # Compiler/linker/CMake errors and failed tests; keep the first ones, which
  # are usually the cause. GitHub shows at most 10 error annotations per step.
  grep -E "error:|Error [0-9]+|CMake Error|\[ERROR\]|ld: |Undefined symbols|FAILED|Failed|\*\*\*Failed|Assertion" "${log}" \
    | grep -v "^-- " \
    | awk '!seen[$0]++' \
    | head -n 9 \
    | while IFS= read -r line; do
        line="${line//'%'/'%25'}"
        echo "::error title=${title}::${line:0:900}"
      done
  echo "::error title=${title}::exit status ${status}; see the step log for details"
fi

exit "${status}"
