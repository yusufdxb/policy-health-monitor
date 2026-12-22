#!/usr/bin/env bash
# Rehearse stage 1 from acquisition to verdict on synthetic recordings: preflight before
# and check after every recording, seal both days, stop rule and restart summary. Then
# break day B in every known way and require that it is refused.
#   scripts/rehearse_stage1.sh <phm_stage1> [work dir] [seconds] [recordings per power cycle]
# With RECORDINGS=<dir> (p1A/ and p1B/ written by an exporter, plus policy_mlp.npz and
# plan.csv) the first part runs on those files instead of synthetic ones.
set -euo pipefail

exe="${1:?usage: rehearse_stage1.sh <phm_stage1> [work dir] [seconds] [per cycle]}"
work="${2:-$(mktemp -d)}"
seconds="${3:-24}"
per_cycle="${4:-2}"
mkdir -p "$work"
root="$work/campaign"
source="$work/source"
log="$work/rehearsal.log"
: >"$log"

fail() {
  echo "rehearsal failed: $1" >&2
  tail -n 20 "$log" >&2
  exit 1
}
refused() {  # $1 = expected words, rest = command that must fail with them
  local words="$1" out
  shift
  if out="$("$@" 2>&1)"; then fail "accepted: $*"; fi
  echo "$out" >>"$log"
  grep -q -- "$words" <<<"$out" || fail "refused for another reason, wanted '$words': $out"
  echo "refused as it should be: $words"
}

if [ -n "${RECORDINGS:-}" ]; then
  cp -r "$RECORDINGS" "$source"
else
  "$exe" rehearse --root "$source" --seconds "$seconds" --per-cycle "$per_cycle" >>"$log"
fi

# --- Acquisition: recordings arrive one by one, each after its preflight ---
mkdir -p "$root"
cp "$source/plan.csv" "$source/policy_mlp.npz" "$root/"
for day in p1A p1B; do
  mkdir -p "$root/$day"
  number=0
  for file in $(cd "$source/$day" && printf '%s\n' *.npz | sort -t r -k 2); do
    number=$((number + 1))
    # The identity the robot side would write: the start values of the same log.
    unzip -p "$source/$day/$file" meta.npy | tail -c +129 | grep -a = >"$work/identity.txt"
    "$exe" preflight --root "$root" --day "$day" --number "$number" --identity "$work/identity.txt" \
      >>"$log" 2>&1 || fail "preflight of $file"
    cp "$source/$day/$file" "$root/$day/"
    "$exe" check --root "$root" --day "$day" --number "$number" >>"$log" 2>&1 || fail "check of $file"
  done
  if [ "$day" = p1A ]; then
    refused "day.csv" "$exe" seal --root "$root" --day p1A
    cp "$source/$day/day.csv" "$root/$day/"
    "$exe" seal --root "$root" --day p1A >>"$log" 2>&1 || fail "sealing p1A"
    refused "not sealed" "$exe" stop-rule --root "$root"
  else
    cp "$source/$day/day.csv" "$root/$day/"
  fi
done
echo "acquired: $number recordings per day"

# --- Failures on day B, each on a fresh copy ---
if [ -z "${RECORDINGS:-}" ]; then
  while IFS='|' read -r kind words; do
    rm -rf "$work/broken"
    cp -r "$root" "$work/broken"
    "$exe" break --root "$work/broken" --kind "$kind" >>"$log" 2>&1
    refused "$words" "$exe" seal --root "$work/broken" --day p1B --reference p1A
    refused "p1B is not sealed" "$exe" stop-rule --root "$work/broken"
  done <<'LIST'
missing|missing
policy|does not run the planned policy
restart|no restart since
warm-reboot|not a power cycle
truncated|length
duplicate|repeats data of p1A
format|recording format
schedule|no restart since
LIST
  rm -rf "$work/broken"
fi

# --- Verdict ---
"$exe" seal --root "$root" --day p1B --reference p1A >>"$log" 2>&1 || fail "sealing p1B"
"$exe" stop-rule --root "$root" >>"$log" 2>&1 || fail "stop rule"
refused "scored already" "$exe" stop-rule --root "$root"
grep -E "^verdict" "$root/stage1_results/stop_rule.csv"
[ "$(wc -l <"$root/stage1_results/restart_variability.csv")" -eq 3 ] || fail "restart summary"
echo "Stage 1 rehearsal passed ($work)"
