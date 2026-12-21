#!/usr/bin/env bash
# Re-run the reliability benchmark and compare every metric and CI column of
# results_<mode>.csv with the committed files (latency is host-dependent and
# not compared). The gradient-trained RND row depends on the SIMD kernels of
# the matrix products, so a difference there is reported as a warning only.
#   scripts/check_benchmark_reproduces.sh <path/to/phm_benchmark>
set -euo pipefail

exe="${1:?usage: check_benchmark_reproduces.sh <phm_benchmark>}"
root="$(git rev-parse --show-toplevel)"
out="$(mktemp -d)"
trap 'rm -rf "$out"' EXIT
"$exe" --out-dir "$out" --latency-repeats 1 --mlp-latency-repeats 1 >/dev/null

status=0
for mode in collapse shift; do
  # Strip the latency column; compare row by row.
  while IFS= read -r line; do
    name="${line%%,*}"
    case "$line" in
      *"gradient-trained"*) severity=warning ;;
      *) severity=error ;;
    esac
    if ! grep -qxF -- "$line" <(cut -d, -f1-10 "$root/benchmark/results_$mode.csv" |
      sed 's/"//g' | tr -d '\r'); then
      echo "$severity: $mode row $name differs from the committed results" >&2
      [ "$severity" = error ] && status=1
    fi
  done < <(cut -d, -f1-10 "$out/results_$mode.csv" | sed 's/"//g' | tr -d '\r')
done
[ "$status" -eq 0 ] && echo "Benchmark metrics reproduce the committed results"

fault_exe="$(dirname "$exe")/phm_fault_benchmark"
if [ -x "$fault_exe" ] && [ -f "$root/benchmark/results_multifault.csv" ]; then
  fout="$(mktemp -d)"
  trap 'rm -rf "$out" "$fout"' EXIT
  "$fault_exe" --out-dir "$fout" >/dev/null
  if ! awk -F, '
    function clean(s) { gsub(/"|\r/, "", s); return s }
    NR == FNR {
      if (FNR == 1) next
      key = clean($1) "|" clean($2)
      for (i = 3; i <= 12; i++) ref[key, i] = clean($i)
      nref++
      next
    }
    FNR == 1 { next }
    {
      key = clean($1) "|" clean($2)
      ncur++
      for (i = 3; i <= 7; i++) {
        d = clean($i) - ref[key, i]
        if (d < 0) d = -d
        if (d > 0.005) {
          printf "error: multifault %s col %d differs (%s vs %s)\n", key, i, clean($i), ref[key, i] > "/dev/stderr"
          bad = 1
        }
      }
      if (clean($9) != ref[key, 9]) {
        printf "error: multifault %s total_eps differs (%s vs %s)\n", key, clean($9), ref[key, 9] > "/dev/stderr"
        bad = 1
      }
      de = clean($8) - ref[key, 8]
      if (de < 0) de = -de
      if (de > 1) {
        printf "error: multifault %s det_eps differs (%s vs %s)\n", key, clean($8), ref[key, 8] > "/dev/stderr"
        bad = 1
      }
    }
    END {
      if (nref == 0 || nref != ncur) {
        printf "error: multifault row count mismatch (%d vs %d)\n", ncur, nref > "/dev/stderr"
        bad = 1
      }
      exit bad ? 1 : 0
    }
  ' "$root/benchmark/results_multifault.csv" "$fout/results_multifault.csv"; then
    status=1
  else
    echo "Multi-fault benchmark metrics reproduce the committed results"
  fi
fi
exit "$status"
