# Stage 1 runbook: one pair of days

How to run stage 1 of [JANUARY_VALIDATION.md](JANUARY_VALIDATION.md), with its amendment of 2026-12-21. That file decides;
this one only says who does what, in which order. Status: rehearsed on synthetic recordings, nothing recorded. No robot
time is scheduled.

**What stage 1 is for**: the variability between restarts, whether the calibration procedure is feasible on the robot, and
the registered stop rule on one pair. **Two days do not establish day-to-day effects.** Stage 1 commits nobody to stage 2 or 3.

**Schedule, the same on both days**: 20 recordings of 60 s in five power cycles of 4.

| Power cycle | Recordings | Used for |
|---|---|---|
| c1, c2 | 01 to 08 | fitting the detectors |
| c3, c4, c5 | 09 to 20 | setting the thresholds, 4 in each cycle |

About 2.2 h of robot time per day (4.9 minutes per recording and 30 of setup), plus two more restarts than first planned (5 minutes
each, assumed) and battery changes, which are not in any estimate. PHM does not run on the robot: scoring is offline, after both
days. Injected faults only ever touch software copies of the recordings.

`phm_stage1` is built with the benchmark (`build/standalone/benchmark/phm_stage1`). It reads and writes files and contacts no robot.

## Open before day 1

Each needs an answer in writing. **Without the first five, stage 1 cannot start.**

| Question | How to answer it without spending a day |
|---|---|
| Can the controller run the 60 s command sequence? | It belongs to the controller's repository (go2-phoenix, `configs/sequences/phm_stage1_v1.csv`), with its own review, limits, stop paths and gates; its document lists what still has to be carried into the harness that ran in October. PHM only needs standing, walking at 0.2 to 0.5 m/s, turns, 2 starts and 2 stops. |
| Does the exporter write [RECORDING_FORMAT.md](RECORDING_FORMAT.md)? | Run the rehearsal below on files from the exporter. |
| Does the robot's `tick` count milliseconds and restart with the robot? | Read `/lowstate` once before and once after a power cycle, no motion. The restart check relies on it. |
| Does a real turn pass the sign and unit checks? | Their limits come from the October recordings, which hold no turn. Before day 1, one real log with a commanded turn, exported, has to pass `phm_stage1 check`. The first single-turn trial of the controller's own plan will do. |
| Is it the policy the latent limit was set on? | `phm_stage1 plan` refuses a policy without a derived limit, and `preflight` compares the files the robot reports. The limit 0.008572 belongs to the October walking policy only. With another policy the existing detectors, which are part of candidate and comparator, stopped a synthetic rehearsal on their own (`benchmark/stage1/rehearsal/stop_rule_wrong_latent_limit.csv`). |
| Does the room allow it? | go2-phoenix `docs/phm_stage1_recording.md` gives the floor for its sequence from the measured tracking of this policy, 6.91 m x 5.53 m at 28890e2, off centre around the start mark, some margins being judgement. **The lab floor is not confirmed.** `phm_stage1 footprint --sequence FILE` prints only the ideal path, which the robot does not follow. Measure the floor, mark the box and the start pose. |
| Does the battery last? | On 2026-10-17 it fell from 63 to 50 percent in 34 minutes with 11 short runs (private session logs), far less walking than here. Make two 60 s recordings 4.9 minutes apart on another day and note the charge: d percent for the two means 2 d for a cycle of 4, above the 20 percent floor. Change the battery only at a power cycle. |

Recordings made to answer these are not part of the study: keep them outside the campaign directory and do not score them.

## Once, before day 1

```bash
scripts/rehearse_stage1.sh build/standalone/benchmark/phm_stage1                 # synthetic, 1 minute
RECORDINGS=DIR scripts/rehearse_stage1.sh build/standalone/benchmark/phm_stage1  # files from the exporter,
                                                      # see EXPORTER_REHEARSAL.md

mkdir -p CAMPAIGN/p1A CAMPAIGN/p1B
cp policy_mlp.npz CAMPAIGN/       # weights of the policy in control
phm_stage1 plan --root CAMPAIGN --sequence "$(sha256sum SEQUENCE.csv | cut -d' ' -f1)"
```

The plan binds the policy weights, the policy files on the robot, the latent limit derived for that policy, the command sequence, the
recording format and the schedule. It is written once. `CAMPAIGN` is private storage, never this repository.

## Each day

**Two people.** The operator holds the remote and watches the robot whenever it is powered. A second person runs the exports, the
checks and the notes, and is not in the area while the robot moves. With one person there is no recording. The
robot stands still and stopped while a check runs.

Before the first recording:

- [ ] floor clear and marked, nobody inside, the operator has tested the robot's own stop today
- [ ] firmware version read from the robot and written to `day.csv`
- [ ] this computer and the robot's have the right time; preflight refuses a robot clock more than an hour off
- [ ] no PHM process is needed; if one runs, `phm_recovery` is not among them and its output is not shown
- [ ] battery above the level worked out above, disk space for the day's logs

`CAMPAIGN/p1A/day.csv`:

```
date,2027-01-12
firmware,<version>
```

`date` is the local date of the first recording. `day.csv` is there before the first preflight, which compares it: on day B the
firmware equals day A and the date is at least two calendar days later.

For recording N = 1 to 20:

1. Before 1, 5, 9, 13 and 17 the robot is **switched off and on**. Rebooting its computer is not enough, and the log shows the
   difference. Same warm-up every time. Never restart inside a cycle: if it happens, the cycle is broken and the day is
   repeated.
2. The robot side writes its identity file, one per power cycle. Second person, **before the robot moves**:
   `phm_stage1 preflight --root CAMPAIGN --day p1A --number N --identity FILE`. It refuses a wrong policy, sequence, format, latent
   limit, controller, configuration, firmware or date, a missing restart, a restart in the wrong place and an unsealed day A.
   No `OK to record`, no motion.
3. Robot on the start mark. Start the 60 s sequence with the controller's own command. The operator watches the robot, not a screen.
4. Export the log to the name `preflight` printed, for example `p1A_c1_r01.npz`.
5. Second person: `phm_stage1 check --root CAMPAIGN --day p1A --number N`. It checks metadata, clocks, restart, missing ticks (at
   most 1 percent), length, commands, tilt, signs and units against physics, repeated data against both days and the
   logged actions against the policy file.
   It computes no detector score.
6. `OK`: the recording is final, go on. `PROBLEM` on missing ticks or arrays: the protocol stops the day.

### When something goes wrong

The rules are the owner's, amendment of 2026-12-22 of the January plan. Its two readings, that a repeat is not topping up and the list of
reasons, are **pending the owner's confirmation**. `trials.csv` of the day logs every step with its time; only the tool writes it.

- **Stop the trial** for any fall, stumble, tilt over 25 degrees, controller fault, motor or battery warning, lost link, or person in
  the area.
- **Repeat a stopped trial**, same number, same power cycle, once the cause is resolved and the whole preflight passes again:

  ```bash
  phm_stage1 stopped --root CAMPAIGN --day p1A --number N --reason battery_warning --note "..." --files RUN.parquet,RUN.jsonl
  phm_stage1 resolved --root CAMPAIGN --day p1A --number N --note "..."
  ```

  Reasons are fixed: `battery_warning`, `motor_warning`, `lost_operator_link`, `person_in_area`. The original files are kept under
  `stopped/`. One of them has to show that the trial was stopped: the sequence record (`.jsonl`) or an export with its `end_reason`. The tool
  refuses this if any file of the trial, the one in its place included, says that it ran to its end. A detector result cannot be a
  reason: none exists before both days are sealed, and after scoring no trial can be changed.
- **One clearance per trial.** `OK to record` stays valid until the recording is accepted or the stop is logged; a second preflight is
  refused. A file that `check` refuses is kept under `refused/`. Copy or export the right one and check again: a damaged file or one of another
  recording, copied by mistake, costs nothing. If the refused file was of this trial, only the same run may follow.
- **The log of a stopped run is lost**: either the sequence record or an export is enough. With neither, the original cannot be
  kept and the trial cannot be repeated. The day is incomplete: `repeat-day`, with a note that says so.
- **Natural fault** (`slip`, `stumble`, `fall`, `tilt`, `sensor_dropout`, `controller_fault`): the whole day is repeated.
  `phm_stage1 natural ... --reason stumble --note "left rear at 23 s"`, then `phm_stage1 repeat-day ... --note "..."`. This also works after
  sealing, for example after watching the video, until the stage is scored. After that the event is reported with the result.
- **Second stopped trial, or an incomplete day**: also `repeat-day`. It moves the whole day to `repeated/`, where nothing is deleted
  and nothing is scored. It refuses a complete day. A short day cannot be topped up: preflight refuses a recording more than 12 h after
  the first of its day.

The 12 h are counted on the clock of the computer that runs the tool, so a day may cross midnight. If the robot's clock is wrong,
preflight says so before the robot moves; if it jumps later, `check` warns and the recording counts. If this computer's clock goes back during a day, preflight refuses too.

`stop-rule` writes `exclusions.csv`: every preflight, refused file, stopped trial, natural event and repeated day with its time, next to the times
of sealing and scoring. It refuses to score unless all of them come first.

At the end of the day:

```bash
phm_stage1 seal --root CAMPAIGN --day p1A                      # day A
phm_stage1 seal --root CAMPAIGN --day p1B --reference p1A      # day B
```

Sealing repeats every check, wants all 20 recordings in the schedule above, and stores a hash of each file. A day that does not seal
is repeated in full, not topped up. Back up the sealed directory.

## Blinding

- Until both days are sealed nobody runs a detector on them, plots a score or looks at PHM output. The checks print
  integrity only.
- `stop-rule` refuses to run before both seals exist, if a sealed file changed, or a second time.
- The operator's notes are finished before it runs.

This guards against accidents, not against intent: `phm_fault_eval` would score a day if asked to.

## What the tool cannot prevent

It guards against accidents, not against intent. These still work:

- setting aside or swapping a finished run before its first `check`;
- deleting the last line of `trials.csv` and then replacing the file;
- giving `check` a damaged copy first and another run afterwards. This one is logged and appears in `exclusions.csv`.

What helps is simple: run `check` right after every recording, with the second person watching, and at the end of each power cycle copy the
day's `trials.csv` and recordings to a second place. Compare that copy with the sealed day before scoring.

## The stop rule and the restart summary

```bash
phm_stage1 stop-rule --root CAMPAIGN
```

Day A calibrates and B is tested, then the reverse, with the published evaluation code, the deployed limits of the existing
detectors and level 1/13. It stops if either holds:

- the candidate (`fusion_all` or existing) raises **16 or more** false alarms over both transfers;
- its detection, averaged over the two transfers, is **not higher** than the comparator's (simple limits or existing).

| Outcome | Means | Does not mean |
|---|---|---|
| Stop | a registered futility rule was met on this pair; final, goes through the decision steps | that days differ, or which of restart, chance or day caused it |
| Continue | no futility rule was met on this pair | that the calibration holds from day to day, that the candidate is good, or that stage 2 will run |

`stage1_results/restart_variability.csv` holds the summary defined in the amendment: the spread between recordings and between
restarts, with an interval, and thresholds from two power cycles tested on the third. No decision reads it. With 4 degrees of freedom
the interval is wide. Either way the pair is reported.

**Rehearsed** with `scripts/rehearse_stage1.sh` at full size on two synthetic days (20 recordings of 60 s each): preflight and check
for every recording, sealing, stop rule and restart summary. A missing recording, a wrong policy, a restart that did not happen, a
reboot of the computer alone, a truncated log, a copy from day A, joint speeds with the wrong sign, an unknown format and a threshold recording from a fitting cycle were each
refused at sealing, and the stop rule refused to run. The numbers (`benchmark/stage1/rehearsal/`) say that the path works
and nothing about the robot.

**Rehearsed with the controller's exporter**, through to the verdict: go2-phoenix 28890e2, merged as 7c18a70, with the tool
of this repository at the commit that added this line. 40 runs of its 60 s sequence went through its own policy node, bridges and export, with a kinematic robot
model, the October policy weights and the deployed latent limit. Preflight, check, a stopped and repeated trial with its raw files, a natural
event that repeated the day, sealing, and the verdict after 128 s on three desktop threads. The same nine broken days were
refused on these files, and a tenth: two swapped thighs, which only the policy replay can find. Steps: [EXPORTER_REHEARSAL.md](EXPORTER_REHEARSAL.md). Results: `benchmark/stage1/rehearsal/exporter/`; they say nothing about the robot.

## If 60 s does not fit

Then stage 1 does not start. The tool accepts only the registered schedule for a campaign, because the limit of 16 alarms is a
count for 40 recordings of 60 s. Another length needs an amendment of JANUARY_VALIDATION.md and of the tool first.

## Not in the tool

The pooled leave-one-day-out calibration of the amendment is defined but not coded. Stage 1 does not need it.
