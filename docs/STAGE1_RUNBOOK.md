# Stage 1 runbook: one pair of days

How to run stage 1 of [JANUARY_VALIDATION.md](JANUARY_VALIDATION.md). That file decides; this one only
says who does what, in which order. Status: rehearsed on synthetic recordings, nothing recorded.

Two days at least two calendar days apart, 20 recordings of 60 s each: about 2.2 h of robot time per
day, 4.3 h for the pair (an estimate, see the protocol). PHM is not running on the robot: scoring is
offline, after both days. Injected faults only ever touch software copies of the recordings.

`phm_stage1` is built with the benchmark (`build/standalone/benchmark/phm_stage1`). It reads and writes
files and contacts no robot.

## Open before day 1

Each needs an answer in writing before the first recording. **Without the first three, stage 1 cannot
start.**

| Question | How to answer it without spending a day |
|---|---|
| Can the controller run the 60 s command sequence? | The walking runs so far used fixed presets of 2 to 4 s straight ahead. `phm_stage1 profile --out profile.csv` writes the sequence this runbook assumes (standing, 0.2, 0.3 and 0.5 m/s, two half turns, an arc). It has to be added to the controller's own reviewed presets, limits and stop paths, in the controller's repository, and pass its own gates. |
| Does the controller's log export to the recording format? | One `.npz` per recording: `t` [T] in seconds, `gyro`, `gravity`, `cmd` [T,3], `q`, `dq`, `action` [T,12], 50 Hz, policy joint order, as the policy read them. Export any old log and run `phm_stage1 check` on it: only the length and command lines may complain. |
| Is it the policy the deployed latent limit was set on? | `phm_stage1 plan` answers it: it knows the October walking policy by its weights and refuses any other, because no limit was derived for it. The limit (0.008572) belongs to one policy's latent, and the existing detectors are part of both the candidate and the comparator. On any other policy they can alarm all the time and stop the stage by themselves: in the first synthetic rehearsal they raised all 151 false alarms of both (`benchmark/stage1/rehearsal/stop_rule_wrong_latent_limit.csv`, made before the tool refused this). `check` also recomputes the logged actions from the policy file and refuses a log it does not reproduce. `stop_rule.csv` lists the limit, the policy and the existing detectors' alarms. |
| Does the room allow it? | `phm_stage1 profile` prints the area the body centre covers if the robot follows exactly: 2.1 m x 0.4 m. The policy drifts, and the robot is about 0.7 m long, so this runbook asks for a clear 5 m x 4 m: about 1.5 m on every side. That margin is a judgement, not a measurement. Measure the floor with a tape, mark the box and the start pose. If it does not fit, see "If 60 s does not fit". |
| Does the battery last? | On 2026-10-17 it fell from 63 to 50 percent in 34 minutes with 11 short runs (private session logs). That is 0.4 percent per minute, or about 40 percent for the 98 minutes of 20 recordings, with far less walking than planned here. Measure it: on a separate day make two 60 s recordings 4.9 minutes apart and note the charge before and after. With d percent for the two, a cycle of n recordings needs n x d / 2 percent above the 20 percent floor. The longest cycle has 12. A battery may be changed at a power cycle, not within one. |

If a rehearsal recording is made for these answers, it is not part of the study: keep it outside
the campaign directory and do not score it.

## Once, before day 1

```bash
# practice, on synthetic days
phm_stage1 rehearse --root REHEARSAL
phm_stage1 seal --root REHEARSAL --day p1A
phm_stage1 seal --root REHEARSAL --day p1B --reference p1A
phm_stage1 stop-rule --root REHEARSAL
mkdir -p CAMPAIGN/p1A CAMPAIGN/p1B
cp policy_mlp.npz CAMPAIGN/       # weights of the policy in control, before the plan
phm_stage1 plan --root CAMPAIGN   # 60 s; power cycles of 4, 4, 12; bound to that policy and its latent limit
```

`CAMPAIGN` is private storage, never this repository.

## Each day

**Two people.** The operator holds the remote and watches the robot whenever it is powered. A second person
runs the exports, `check` and the notes, and is not in the area while the robot moves. With one person
there is no recording. The robot stands still and stopped while a check runs.

Before the first recording:

- [ ] floor clear and marked, nobody inside, operator holds the robot's own remote and has tested its
      stop today
- [ ] policy, controller and firmware versions read from the robot and written to `day.csv`; on
      day B they equal day A
- [ ] no PHM process is needed; if one runs, `phm_recovery` is not among them and its output is not shown
- [ ] battery above the level worked out above
- [ ] disk space for the day's logs

`CAMPAIGN/p1A/day.csv`:

```
date,2027-01-12
policy,<hash of the policy file>
controller,<commit>
firmware,<version>
stopped_trials,0
events_noted,none
```

For recording N = 1 to 20:

1. Robot on the start mark. Before 5 and 9: **full power cycle** (this is what separates the fitting
   recordings from the ones that set the limits). Same warm-up every time.
2. Start the 60 s sequence with the controller's own command. The operator watches the robot, not a
   screen.
3. Export the log to the name the previous check printed, `p1A_c1_r01.npz` first: pair, day, power
   cycle, running number.
4. Second person: `phm_stage1 check --root CAMPAIGN --day p1A --number N`. It checks arrays, NaN, timestamps,
   repeated data against every recording of both days, the logged actions against the policy file, at most
   1 percent missing ticks, length, the mix of commands and tilt, and prints the next name. It computes
   no detector score.
5. `OK`: go on. `PROBLEM` on missing ticks or arrays: the protocol stops the day.

Stop the trial for any fall, stumble, tilt over 25 degrees, controller fault, motor or battery
warning, lost link, or person in the area. Count it in `stopped_trials`; the number is recorded again at
once, in the same power cycle. The second one ends the day. If something natural happens (slip, sensor
dropout), write time and recording into `events_noted` before anything is scored.

At the end of the day:

```bash
phm_stage1 seal --root CAMPAIGN --day p1A                      # day A
phm_stage1 seal --root CAMPAIGN --day p1B --reference p1A      # day B, compares versions and dates
```

Sealing repeats every check, wants all 20 recordings, refuses repeated data and stores a hash of each
file. A day that does not seal is repeated in full, not topped up. Back up the sealed directory.

## Blinding

- Until both days are sealed nobody runs a detector on them, plots a score or looks at PHM output. The
  checks print integrity only.
- `stop-rule` refuses to run before both seals exist, if a sealed file changed, or a second time.
- The operator's notes are finished before it runs.

This guards against accidents, not against intent: `phm_fault_eval` would score a day if asked to.

## The stop rule

```bash
phm_stage1 stop-rule --root CAMPAIGN
```

Day A calibrates and B is tested, then the reverse, with the published evaluation code, the deployed
limits of the existing detectors and level 1/13. It stops if either holds:

- the candidate (`fusion_all` or existing) raises **16 or more** false alarms over both transfers;
- its detection, averaged over the two transfers, is **not higher** than the comparator's (simple limits
  or existing).

The output is `stage1_results/stop_rule.csv` and the full tables per transfer. "Continue" is not a
result: no stage before the last can end in "keep". A stop is not proof of a day effect either: see
[what January can test](../benchmark/exploratory/calibration_transfer/README.md#what-january-can-test). A stop is final and goes through the decision steps of
the protocol. Either way the pair is reported.

**Rehearsed** at full size on two synthetic days (2 x 20 recordings of 60 s, `phm_stage1 rehearse`): check,
seal, refusal before both seals, and the rule, 10 minutes on 3 desktop threads. The real policy network is
larger, so expect longer. The rehearsal's numbers (`benchmark/stage1/rehearsal/stop_rule.csv`: 7 false alarms,
"continue") say that the path works and nothing about the robot.

## If 60 s does not fit

The protocol asks for the longest duration that fits, the same healthy time per day, and new times and
nominal level before the first recording. Example with 40 s: 30 recordings, `phm_stage1 plan --root CAMPAIGN
--seconds 40 --cycles 6,6,18`, level 1/19. The tool takes the level from the last power cycle. Write the
change into JANUARY_VALIDATION.md first.

## Two readings of the protocol to confirm

- One stopped trial does not end the day, but a short day may not be topped up. Read here as: repeat the
  stopped number at once, in the same power cycle.
- A natural event takes its recording out of the healthy set, which leaves the day short. Read here as:
  the day is repeated in full and the event is still reported as a case. `seal` enforces this.
