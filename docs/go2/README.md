# GO2 shadow-mode session, 2026-10-06

[trials_2026-10-06.csv](trials_2026-10-06.csv) has one row for the 300 s nominal window and one per induced fault. It backs the
"10 of 10" and "0 of 6,001" figures. The robot stood still; the policy commanded nothing.

- `freeze_obs`: the policy sees one stale observation, so its latent becomes constant. The latent detector raised every `STOP`.
- `stop`: the policy node stops publishing while its process stays up. The topic-rate check raised every `STOP`.
- Times are seconds from the injection. Columns ending in `_before_fault` cover the 20 s before it.

The raw recordings and logs are private and are not in this repository, so readers cannot recompute the table; the sha256
columns identify the exact files it came from. Command (needs `jq` and the standalone build):

```bash
scripts/go2_trial_table.sh build/standalone/phm_go2/phm_go2_summarize <session_dir> > docs/go2/trials_2026-10-06.csv
```
