#!/usr/bin/env bash
# Print the per-fault Markdown table of benchmark/fault_eval/README.md from a
# result directory: detected / scored episodes over all severities, and the
# mildest severity from which at least 80 percent of episodes are detected at
# that and every higher severity.
#   scripts/fault_eval_table.sh benchmark/fault_eval/results/recorded
set -euo pipefail
awk -F, '
  NR == 1 { next }
  {
    # The quoted unit may contain commas; count fields from the end instead.
    d = $(NF - 12); f = $1; s = $2; act = $(NF - 10); hit = $(NF - 9)
    if (d !~ /^(existing_combined|fusion_baselines|fusion_all)$/ || act == 0) next
    if (!(f in seen)) { seen[f] = 1; order[++n] = f }
    A[f, d] += act; H[f, d] += hit
    if (hit >= 0.8 * act) { if (from[f, d] == "") from[f, d] = s } else from[f, d] = ""
    lat = $(NF - 4)
    if (hit > 0) { L[f, d] = lat }
  }
  function cell(f, d) {
    return H[f, d] + 0 "/" A[f, d] + 0 " (" (from[f, d] == "" ? "none" : from[f, d]) ")"
  }
  END {
    print "| Fault | Existing | Simple baselines, fused | All detectors, fused | Median latency at highest severity (s) |"
    print "|---|---|---|---|---|"
    for (i = 1; i <= n; i++) {
      f = order[i]
      printf "| %s | %s | %s | %s | %s |\n", f, cell(f, "existing_combined"),
        cell(f, "fusion_baselines"), cell(f, "fusion_all"),
        (((f, "fusion_all") in L) ? L[f, "fusion_all"] : "none")
    }
  }' "${1:?usage: fault_eval_table.sh <result dir>}/faults.csv"
