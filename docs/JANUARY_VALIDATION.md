# January hardware validation of the stream detectors

Status: planned, nothing collected. Thresholds and criteria below are fixed before any January
recording. Offline basis: [benchmark/fault_eval/README.md](../benchmark/fault_eval/README.md).

## Fixed in advance

- **PHM is advisory only.** It reads topics and logs verdicts. `phm_recovery` is not launched,
  nothing PHM publishes is subscribed to by a controller, and no trial depends on a PHM verdict to
  be safe. The operator holds the robot's own stop at all times.
- **Configuration.** `fusion_all` as committed for the offline evaluation (same members, windows,
  1.0 s warm-up, mode scaling), next to the existing latent and exact-repeat checks with their
  deployed limits (0.008572, 5 and 12 ticks). `fusion_baselines` is the comparator.
- **Scoring.** `phm_fault_eval recordings` on the logs after each session. No live node for the new
  detectors exists, so no claim about live operation can come from this campaign.
- **Independent unit.** One recording: one policy start to stop. A session is one power cycle and
  goes to one split only.

## Recordings

| Block | Content | Recordings | Use |
|---|---|---|---|
| Fit | stand, walk 0.2 to 0.5 m/s, turns, stops; 60 s each | 20, at least 3 sessions | fit only |
| Threshold | same content, other sessions | 39, at least 3 sessions | thresholds only |
| Healthy test | same content, other sessions, at least 2 other days | 60 (59 min judged) | false alarms, and carriers for injected faults |

The threshold is the 38th smallest of the 39 recording maxima (level 0.05 per recording). Fit and
threshold files are hashed and the thresholds committed before the first healthy test recording.
No refit, no threshold change and no dropped recording afterwards, except a recording aborted for a
reason written down before it is scored.

## Tests and success criteria

1. **False alarms.** Success: `fusion_all` alarms on at most 5 of the 60 healthy recordings.
   If the true rate is 0.05 per recording this passes with probability 0.92; at 0.15 it passes with
   probability 0.10. Events per hour are reported with the exact Poisson interval; one hour cannot
   show a rate below about 3.7 per hour even with zero events, so none will be claimed.
2. **Injected faults on new recordings.** `phm_fault_eval` adds each fault to a software copy of
   every healthy test recording, at the middle of every phase of constant command. The policy and
   the robot never see it. Success, per fault: detection within 2 s of at least 0.80 with a lower
   95 percent limit (bootstrap over recordings) of at least 0.70.

   | Fault | Severity |
   |---|---|
   | freeze_all | exact hold |
   | gyro_spike | 2 rad/s |
   | joint_spike | 0.1 rad |
   | encoder_drift | 0.3 rad/s |
   | gyro_bias | 0.5 rad/s |
   | gyro_clip | 0.1 rad/s, scored where the limit is reached |

3. **Against the simple limits.** Success: the 95 percent interval, over recordings, of mean
   detection of `fusion_all` minus `fusion_baselines` on the full severity grid is above zero, and
   `fusion_all` alarms on no more healthy recordings. Otherwise the simple limits are recommended.
4. **Cost onboard.** `fusion_all` p99 under 200 us per tick on the robot's computer, measured
   offline there (`timing.csv`) with the robot idle.

All four are reported whatever the outcome. A miss is reported as a miss, with no second threshold.

## Natural failures

None will be provoked. If a slip, stumble, sensor dropout or controller abort happens during a
recording, the recording leaves the healthy set, the onset is marked from the operator's note and
the robot's own log before PHM scores are looked at, and it is reported as a case, not a rate.

## Stop and abort

- Stop the trial: any fall or stumble, tilt over 25 degrees, controller fault, motor or battery
  warning, lost operator link, or a person inside the test area. The operator stops the robot with
  its own remote.
- Stop the session: two stopped trials, a log with missing topics or more than 1 percent missing
  ticks, or a policy, controller or firmware version other than the one used for the fit block.
- Stop the campaign and report: more than 5 healthy test recordings alarmed (test 1 has failed), or
  any sign that a PHM process affected control timing.

Changes that make a fault reach the policy in control, or connect PHM to anything that moves the
robot, are outside this protocol and need their own review.
