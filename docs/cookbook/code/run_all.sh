#!/usr/bin/env bash
# Build and run every demo; each checks its own claims. Exit status 1 if any check fails.
#
#   ./run_all.sh                 Release build in build/, then the figures
#   ./run_all.sh --sanitize      AddressSanitizer + UndefinedBehaviorSanitizer build in build-asan/ (slower)
#   ./run_all.sh --tsan          ThreadSanitizer build in build-tsan/
#   ./run_all.sh ch08 ch11       only demos whose names start with these
#
#   ROBOPLAN_PREFIX=<site-packages>/cmeel.prefix (default: ~/.venv-roboplan's)   PLOT_PYTHON=python with matplotlib
set -u
here="$(cd "$(dirname "$0")" && pwd)"
build="$here/build"; san=""; filters=()
for a in "$@"; do
  case "$a" in
    --sanitize) build="$here/build-asan"; san="address;undefined" ;;
    --tsan)     build="$here/build-tsan"; san="thread" ;;
    *)          filters+=("$a") ;;
  esac
done
# Uninstrumented wheel libraries (Pinocchio, Coal) can trip container-overflow checks on std::vector they fill.
export ASAN_OPTIONS="${ASAN_OPTIONS:-detect_container_overflow=0:abort_on_error=0:halt_on_error=1}"
export UBSAN_OPTIONS="${UBSAN_OPTIONS:-print_stacktrace=1:halt_on_error=1}"
cmake -S "$here" -B "$build" -DCMAKE_BUILD_TYPE=Release -DMC_SANITIZE="$san" >/dev/null || exit 1
cmake --build "$build" -j"${JOBS:-6}" 2>&1 | grep -E "error|warning" ; [ "${PIPESTATUS[0]}" -eq 0 ] || exit 1
failed=(); n=0
for exe in $(ls "$build"/ch* | sort); do
  name=$(basename "$exe")
  if [ ${#filters[@]} -gt 0 ]; then
    keep=0; for f in "${filters[@]}"; do [[ "$name" == "$f"* ]] && keep=1; done; [ $keep -eq 1 ] || continue
  fi
  n=$((n + 1))
  t0=$(date +%s.%N)
  out=$("$exe" 2>&1); rc=$?
  dt=$(echo "$(date +%s.%N) - $t0" | bc)
  status=ok; [ $rc -ne 0 ] && status=FAIL; echo "$out" | tail -1 | grep -q '^skipped' && status=skipped
  printf "%-26s %-8s %6.1f s\n" "$name" "$status" "$dt"
  if [ $rc -ne 0 ]; then failed+=("$name"); echo "$out" | tail -40; fi
done
if [ -z "$san" ]; then
  py="${PLOT_PYTHON:-$HOME/.venv-roboplan/bin/python}"
  "$py" "$here/plot_figures.py" >/dev/null 2>&1 || echo "(figures not drawn: needs python with matplotlib)"
fi
echo; echo "$((n - ${#failed[@]}))/$n demos passed${san:+ under sanitizers ($san)}${failed:+; failed: ${failed[*]}}"
[ ${#failed[@]} -eq 0 ]
