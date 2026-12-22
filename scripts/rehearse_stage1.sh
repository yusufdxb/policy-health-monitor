#!/usr/bin/env bash
# Rehearse stage 1 from acquisition to verdict on synthetic recordings: preflight before
# and check after every recording, seal both days, stop rule and restart summary. Then
# break day B in every known way and require that it is refused.
#   scripts/rehearse_stage1.sh <phm_stage1> [work dir] [seconds] [recordings per power cycle]
# With RECORDINGS=<dir> all of it runs on files from an exporter: p1A/ and p1B/ with day.csv,
# policy_mlp.npz and plan.csv (written with --rehearsal 1). If it has stopped/, the raw files
# of a run that was stopped, those are used for the stopped trial.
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

# The identity the robot side would write: the start values of the same log. Its time is taken as
# the present, which the tool allows in a rehearsal only.
identity() {
  unzip -p "$1" meta.npy | tail -c +129 | grep -a = >"$work/identity.txt"
  now="$(sed -n 's/^utc_start=//p' "$work/identity.txt")"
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
  first="$(cd "$source/$day" && printf '%s\n' *.npz | sort -t r -k 2 | head -n 1)"
  identity "$source/$day/$first"
  refused "day.csv" "$exe" preflight --root "$root" --day "$day" --number 1 \
    --identity "$work/identity.txt" --now "$now"
  cp "$source/$day/day.csv" "$root/$day/"
  for file in $(cd "$source/$day" && printf '%s\n' *.npz | sort -t r -k 2); do
    number=$((number + 1))
    identity "$source/$day/$file"
    begin() {
      "$exe" preflight --root "$root" --day "$day" --number "$number" \
        --identity "$work/identity.txt" --now "$now" >>"$log" 2>&1 || fail "preflight of $file"
    }
    begin
    if [ "$day$number" = p1A2 ]; then  # a trial is stopped, kept and repeated
      kept="$work/stopped_run.jsonl"
      if [ -d "$source/stopped" ]; then
        kept="$(printf '%s,' "$source"/stopped/*)"
        kept="${kept%,}"
      else
        echo '{"outcome": "stopped"}' >"$kept"
      fi
      stop=("$exe" stopped --root "$root" --day "$day" --number "$number" --note rehearsal --now "$now")
      refused "not a reason" "${stop[@]}" --reason bad_score --files "$kept"
      refused "ran to its end" "${stop[@]}" --reason battery_warning --files "$source/$day/$file"
      "${stop[@]}" --reason battery_warning --files "$kept" >>"$log" 2>&1 ||
        fail "logging a stopped trial"
      refused "cause was resolved" "$exe" preflight --root "$root" --day "$day" \
        --number "$number" --identity "$work/identity.txt" --now "$now"
      "$exe" resolved --root "$root" --day "$day" --number "$number" --note changed \
        --now "$now" >>"$log" 2>&1 ||
        fail "resolving a stopped trial"
      begin
    elif [ "$day$number" = p1B1 ] && [ ! -e "$root/repeated" ]; then  # a natural event repeats the day
      "$exe" natural --root "$root" --day "$day" --number 1 --reason stumble --note rehearsal \
        --now "$now" >>"$log" 2>&1 || fail "logging a natural event"
      refused "whole day is repeated" "$exe" preflight --root "$root" --day "$day" --number 1 \
        --identity "$work/identity.txt" --now "$now"
      "$exe" repeat-day --root "$root" --day "$day" --note rehearsal --now "$now" >>"$log" 2>&1 ||
        fail "repeating a day"
      cp "$source/$day/day.csv" "$root/$day/"
      begin
    fi
    if [ "$number" = 3 ]; then  # one clearance per trial
      refused "already cleared" "$exe" preflight --root "$root" --day "$day" --number "$number" \
        --identity "$work/identity.txt" --now "$now"
    fi
    if [ "$number" = 4 ]; then  # the run before, copied under the new name, then half a file
      cp "$previous" "$root/$day/$file"
      refused "PROBLEM" "$exe" check --root "$root" --day "$day" --number "$number" --now "$now"
      head -c 100000 "$source/$day/$file" >"$root/$day/$file"
      refused "not readable" "$exe" check --root "$root" --day "$day" --number "$number" --now "$now"
    fi
    previous="$source/$day/$file"
    cp "$source/$day/$file" "$root/$day/"
    if [ "$number" = 3 ]; then  # the finished file in place counts, whatever is given
      echo '{"outcome": "stopped"}' >"$work/other_run.jsonl"
      refused "ran to its end" "$exe" stopped --root "$root" --day "$day" --number "$number" \
        --reason battery_warning --note rehearsal --files "$work/other_run.jsonl" --now "$now"
    fi
    "$exe" check --root "$root" --day "$day" --number "$number" --now "$now" >>"$log" 2>&1 || fail "check of $file"
  done
  if [ "$day" = p1A ]; then
    "$exe" seal --root "$root" --day p1A >>"$log" 2>&1 || fail "sealing p1A"
    refused "not sealed" "$exe" stop-rule --root "$root"
  fi
done
echo "acquired: $number recordings per day"
refused "is complete" "$exe" repeat-day --root "$root" --day p1B --note "wanted another one"

# --- Failures on day B, each on a fresh copy ---
while IFS='|' read -r kind words; do
  # The simulator's policy has no action head to replay.
  if [ "$kind" = swap ] && [ -z "${RECORDINGS:-}" ]; then continue; fi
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
sign|dq is not the speed of q
swap|does not reproduce the logged actions
format|recording format
schedule|no restart since
LIST
rm -rf "$work/broken"

# --- Verdict ---
"$exe" seal --root "$root" --day p1B --reference p1A >>"$log" 2>&1 || fail "sealing p1B"
start="$(date +%s)"
"$exe" stop-rule --root "$root" >>"$log" 2>&1 || fail "stop rule"
echo "verdict after $(($(date +%s) - start)) s"
refused "scored already" "$exe" stop-rule --root "$root"
grep -E "^verdict" "$root/stage1_results/stop_rule.csv"
[ "$(wc -l <"$root/stage1_results/restart_variability.csv")" -eq 3 ] || fail "restart summary"
for word in preflight check_failed battery_warning stumble day_repeated scoring_started; do
  grep -q "$word" "$root/stage1_results/exclusions.csv" || fail "exclusions.csv lacks $word"
done
echo "Stage 1 rehearsal passed ($work)"
