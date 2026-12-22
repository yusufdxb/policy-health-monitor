#!/usr/bin/env bash
# Reduce a recorded shadow-mode session to one CSV row per trial (docs/go2/trials_2026-10-06.csv).
#   scripts/go2_trial_table.sh <phm_go2_summarize> <session_dir>
# The session directory is private; each row carries the sha256 of the files it was computed from.
# Needs jq and sha256sum.
set -euo pipefail
summarize=$1
session=$2
sha() { sha256sum "$session/$1" | cut -d' ' -f1; }

summary=$("$summarize" "$session")
echo "trial,fault,verdict,first_non_ok_s,stop_s,stop_source,health_msgs_before_fault,non_ok_before_fault,health_msgs_after_fault,stop_msgs_after_fault,recording_sha256,fault_log_sha256"
jq -r --arg s "$(sha nominal.jsonl)" '.nominal
  | ["nominal", "none", (.state_counts | keys | join("+")), "", "", "",
     .health_msgs, (.health_msgs - (.state_counts.OK // 0)), "", "", $s, ""] | @csv' <<<"$summary" | tr -d '"'
for kind in freeze stop; do
  for n in $(jq -r ".fault_$kind.trials[].trial" <<<"$summary"); do
    jq -r --arg k "$kind" --argjson n "$n" \
      --arg s "$(sha "fault_${kind}_$n.jsonl")" --arg l "$(sha "embedder_${kind}_$n.log")" '
      .["fault_" + $k].trials[] | select(.trial == $n)
      | [$n, (if $k == "freeze" then "freeze_obs" else $k end),
         (if .first_health_stop then "STOP" else "no STOP" end),
         .first_health_degraded_or_worse.latency_s, .first_health_stop.latency_s, .first_health_stop.source,
         .before_fault.health_msgs, (.before_fault.health_msgs - (.before_fault.state_counts.OK // 0)),
         .after_fault.health_msgs, (.after_fault.state_counts.STOP // 0), $s, $l] | @csv' <<<"$summary" | tr -d '"'
  done
done
