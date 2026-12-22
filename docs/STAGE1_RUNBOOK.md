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

Each needs an answer in writing. **Without the first four, stage 1 cannot start.**

| Question | How to answer it without spending a day |
|---|---|
| Can the controller run the 60 s command sequence? | It belongs to the controller's repository (go2-phoenix, `configs/sequences/phm_stage1_v1.csv`), with its own review, limits, stop paths and gates; its document lists what still has to be carried into the harness that ran in October. PHM only needs standing, walking at 0.2 to 0.5 m/s, turns, 2 starts and 2 stops. |
| Does the exporter write [RECORDING_FORMAT.md](RECORDING_FORMAT.md)? | Run the rehearsal below on files from the exporter. |
| Does the robot's `tick` count milliseconds and restart with the robot? | Read `/lowstate` once before and once after a power cycle, no motion. The restart check relies on it. |
| Is it the policy the latent limit was set on? | `phm_stage1 plan` refuses a policy without a derived limit, and `preflight` compares the files the robot reports. The limit 0.008572 belongs to the October walking policy only. With another policy the existing detectors, which are part of candidate and comparator, stopped a synthetic rehearsal on their own (`benchmark/stage1/rehearsal/stop_rule_wrong_latent_limit.csv`). |
| Does the room allow it? | The controller's document gives the floor for its sequence from the measured tracking of this policy: 5.71 m x 4.33 m for `phm_stage1_v1`, off centre around the start mark, two of its margins being judgement. `phm_stage1 footprint --sequence FILE` prints only the ideal path, 1.4 m x 1.0 m, which the robot does not follow. Measure the floor, mark the box and the start pose. |
| Does the battery last? | On 2026-10-17 it fell from 63 to 50 percent in 34 minutes with 11 short runs (private session logs), far less walking than here. Make two 60 s recordings 4.9 minutes apart on another day and note the charge: d percent for the two means 2 d for a cycle of 4, above the 20 percent floor. Change the battery only at a power cycle. |

Recordings made to answer these are not part of the study: keep them outside the campaign directory and do not score them.

## Once, before day 1

```bash
scripts/rehearse_stage1.sh build/standalone/benchmark/phm_stage1                 # synthetic, 1 minute
RECORDINGS=DIR scripts/rehearse_stage1.sh build/standalone/benchmark/phm_stage1  # files from the exporter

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
- [ ] firmware version read from the robot and written to `day.csv`; on day B it equals day A
- [ ] no PHM process is needed; if one runs, `phm_recovery` is not among them and its output is not shown
- [ ] battery above the level worked out above, disk space for the day's logs

`CAMPAIGN/p1A/day.csv`:

```
date,2027-01-12
firmware,<version>
stopped_trials,0
events_noted,none
```

For recording N = 1 to 20:

1. Before 1, 5, 9, 13 and 17 the robot is **switched off and on**. Rebooting its computer is not enough, and the log shows the
   difference. Same warm-up every time. Never restart inside a cycle: if it happens, the cycle is broken and the day is
   repeated.
2. The robot side writes its identity file, one per power cycle. Second person, **before the robot moves**:
   `phm_stage1 preflight --root CAMPAIGN --day p1A --number N --identity FILE`. It refuses a wrong policy, sequence, format or latent
   limit, a missing restart and a restart in the wrong place. No `OK to record`, no motion.
3. Robot on the start mark. Start the 60 s sequence with the controller's own command. The operator watches the robot, not a screen.
4. Export the log to the name `preflight` printed, for example `p1A_c1_r01.npz`.
5. Second person: `phm_stage1 check --root CAMPAIGN --day p1A --number N`. It checks metadata, clocks, restart, missing ticks (at
   most 1 percent), length, commands, tilt, repeated data against both days and the logged actions against the policy file.
   It computes no detector score.
6. `OK`: go on. `PROBLEM` on missing ticks or arrays: the protocol stops the day.

Stop the trial for any fall, stumble, tilt over 25 degrees, controller fault, motor or battery warning, lost link, or person in the
area. Count it in `stopped_trials`; the number is recorded again at once, in the same power cycle. The second one ends the day. If something
natural happens (slip, sensor dropout), write time and recording into `events_noted` before anything is scored.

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
reboot of the computer alone, a truncated log, a copy from day A, an unknown format and a threshold recording from a fitting cycle were each
refused at sealing, and the stop rule refused to run. The numbers (`benchmark/stage1/rehearsal/`) say that the path works
and nothing about the robot.

**Rehearsed with the controller's exporter** (go2-phoenix, 324a1ef): 40 runs of its 60 s sequence through its own policy node, bridges and
export, with a kinematic robot model and the October policy weights. All 40 passed preflight and check, the policy file reproduced
the logged actions, and both days sealed under the deployed latent limit. A missing recording, a wrong policy, a missing restart, a reboot of the
computer alone, a truncated file and a copy from day A were refused.

## If 60 s does not fit

The protocol asks for the longest duration that fits, the same healthy time per day, and new times and nominal level before the
first recording. Example with 40 s: 30 recordings, `phm_stage1 plan ... --seconds 40 --per-cycle 6`, level 1/19. The schedule
of 2 and 3 power cycles stays. Write the change into JANUARY_VALIDATION.md first.

## Two readings of the protocol to confirm

- One stopped trial does not end the day, but a short day may not be topped up. Read here as: repeat the stopped number at once, in
  the same power cycle.
- A natural event takes its recording out of the healthy set, which leaves the day short. Read here as: the day is repeated in full
  and the event is still reported as a case. `seal` enforces this.
