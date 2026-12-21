#!/usr/bin/env bash
# Re-run the reduced synthetic evaluation and the example recordings, and
# compare with the committed CSVs. Simulated trajectories go through libm, whose
# last digits differ between systems, so counts may differ by one episode or
# event and rates by the matching amount; timing.csv is not compared.
#   scripts/check_fault_eval_reproduces.sh <path/to/phm_fault_eval>
set -euo pipefail

exe="${1:?usage: check_fault_eval_reproduces.sh <phm_fault_eval>}"
root="$(git rev-parse --show-toplevel)/benchmark/fault_eval"
out="$(mktemp -d)"
trap 'rm -rf "$out"' EXIT
mkdir "$out/synthetic_quick" "$out/example" "$out/example_splits"
"$exe" synthetic --quick 1 --seed 0 --out "$out/synthetic_quick" >/dev/null
"$exe" recordings --data "$root/example_recordings" --out "$out/example" >/dev/null
"$exe" split-sensitivity --data "$root/example_recordings" --max-splits 12 \
  --out "$out/example_splits" >/dev/null

status=0
# same <file> <key columns> <column:tolerance ...>
same() {
  local file="$1" keys="$2"
  shift 2
  awk -F, -v keys="$keys" -v checks="$*" -v file="$file" '
    function key(   i, k) { k = ""; for (i = 1; i <= nk; i++) k = k "|" $(K[i]); return k }
    BEGIN { nk = split(keys, K, " "); nc = split(checks, C, " ") }
    FNR == 1 { header[++files] = $0; next }
    files == 1 { ref[key()] = $0; n++; next }
    {
      m++
      if (!(key() in ref)) { print "error: " file ": unexpected row " key(); bad = 1; next }
      split(ref[key()], r, ",")
      for (i = 1; i <= nc; i++) {
        split(C[i], c, ":")
        d = $(c[1]) - r[c[1]]
        if (d < 0) d = -d
        if (d > c[2] + 1e-9) {
          print "error: " file key() " column " c[1] ": " $(c[1]) " vs committed " r[c[1]]
          bad = 1
        }
      }
    }
    END {
      if (header[1] != header[2] || n != m || n == 0) { print "error: " file ": layout differs"; bad = 1 }
      exit bad
    }' "$root/results/$file" "$out/$file" >&2 || status=1
}
same example_splits/splits.csv "1" 3:0 4:0.01 5:0.01 6:0.01 7:0.01 10:1 11:1 12:1 13:1
for set in synthetic_quick example; do
  same "$set/healthy.csv" "1" 4:0 5:0 7:1
  same "$set/summary.csv" "1" 2:0 3:0.01 6:0.01 9:0.01 12:0.01 15:0.01
  # unit fields hold commas; drop them before comparing
  for f in "$root/results/$set/faults.csv" "$out/$set/faults.csv"; do
    sed -E 's/"[^"]*"/unit/' "$f" > "$out/$(basename "$(dirname "$f")").$([ "${f#"$out"}" = "$f" ] && echo ref || echo new)"
  done
  if ! paste -d, "$out/$set.ref" "$out/$set.new" | awk -F, -v set="$set" '
      NR > 1 {
        n = NF / 2
        d = $7 - $(n + 7); if (d < 0) d = -d
        if ($1 != $(n + 1) || $2 != $(n + 2) || $4 != $(n + 4) || $6 != $(n + 6) || d > 1) {
          print "error: " set "/faults.csv " $1 " " $2 " " $4 ": detected " $(n + 7) " vs " $7
          bad = 1
        }
      }
      END { exit bad }' >&2; then
    status=1
  fi
done
[ "$status" -eq 0 ] && echo "Fault evaluation reproduces the committed results"
exit "$status"
