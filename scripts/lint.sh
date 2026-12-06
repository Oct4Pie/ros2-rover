#!/usr/bin/env bash
set -euo pipefail
mapfile -d '' cpp < <(find src/rover_core -type f \( -name '*.cpp' -o -name '*.hpp' \) -print0)
mapfile -d '' python < <(find src/rover_bringup tooling -type f \( -name '*.py' -o -perm /111 \) -print0)
if [[ ${1:-} == --fix ]]; then
  clang-format -i "${cpp[@]}"
  ruff check --fix "${python[@]}"
  ruff format "${python[@]}"
else
  clang-format --dry-run --Werror "${cpp[@]}"
  ruff check "${python[@]}"
  ruff format --check "${python[@]}"
fi
export MYPYPATH=src/rover_bringup
python3 -m mypy --scripts-are-modules "${python[@]}"
for script in scripts/*.sh; do
  bash -n "$script"
done
