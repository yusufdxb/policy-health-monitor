# Recording format `phm-recording/1`

What an exporter writes and `phm_stage1` reads, for the recordings of [JANUARY_VALIDATION.md](JANUARY_VALIDATION.md).
This file owns the format. A change of meaning gets a new version number, and `phm_stage1` refuses every version it
does not know.

One recording is one `.npz` file (NumPy, stored or deflated, no pickled objects), written to a temporary name and
renamed when complete. One row per policy tick, 50 Hz nominal. T is the number of ticks the log holds: **missing
ticks are left out, never filled, interpolated or repeated.**

## Arrays

| Name | Shape | Type | Meaning |
|---|---|---|---|
| `t` | [T] | float64 | time of the tick on the onboard monotonic clock, s, strictly increasing |
| `gyro` | [T, 3] | float32 | body angular rate as the policy read it, rad/s, x forward, y left, z up |
| `gravity` | [T, 3] | float32 | projected gravity as the policy read it, unit vector, about (0, 0, -1) when level |
| `cmd` | [T, 3] | float32 | velocity command as the policy read it: vx, vy in m/s, yaw rate in rad/s |
| `q` | [T, 12] | float32 | joint positions as the policy read them, rad, not relative to the default pose |
| `dq` | [T, 12] | float32 | joint velocities, rad/s |
| `action` | [T, 12] | float32 | raw policy output of this tick, before scaling, clipping or slew limits |
| `meta` | [N] | uint8 | the metadata below, UTF-8 |

Joints are in policy order: hips FL, FR, RL, RR, then thighs, then calves, in the same leg order. The values are those of the observation
that produced `action`, not a later resampling: `phm_stage1` recomputes `action` from them with the policy file, using
the action of the previous row as the last action, and refuses a log it cannot reproduce (median error over 0.0001; logs of
the robot come out at 0.0000003).

## Metadata

Lines `key=value`, no spaces around `=`, no quotes, any order. In NumPy:
`np.frombuffer("\n".join(f"{k}={v}" for k, v in meta.items()).encode(), np.uint8)`. Every key is required. A value the robot side
does not know is an error in the exporter, not an empty field.

| Key | Value | Source |
|---|---|---|
| `format` | `phm-recording/1` | constant |
| `recording` | `p1A_c3_r09`, the file name without `.npz` | operator's argument |
| `boot_id` | UUID | `/proc/sys/kernel/random/boot_id` of the onboard computer, read **on the robot when the recording starts**, not at export |
| `boot_id_end` | UUID | the same, read on the robot when it ends |
| `uptime_start_s`, `uptime_end_s` | decimal seconds | time since that boot at the first and last tick: `/proc/uptime`, or the absolute CLOCK_MONOTONIC tick times |
| `robot_tick_start_ms`, `robot_tick_end_ms` | integer | `tick` of the robot's own `/lowstate` message, first and last tick |
| `utc_start` | `2027-01-12T14:03:22Z` | wall clock of the robot when the recording starts. Preflight refuses it more than 1 h off the clock of the checking computer; after a recording that is a warning. Days and order are timed by the checking computer |
| `policy_onnx_sha256` | 64 hex digits | the file the policy node loaded, hashed on the robot |
| `policy_data_sha256` | 64 hex digits | its external weights file (`policy.onnx.data`) |
| `controller` | commit of the controller code | running tree, which must be clean |
| `config_sha256` | 64 hex digits | the deploy configuration in use |
| `sequence_sha256` | 64 hex digits | the command sequence file in use |
| `ticks_planned` | integer, 3000 for 60 s | the sequence |
| `end_reason` | `completed`, `stopped` or `fault` | the controller; only `completed` counts as a recording |

`boot_id` and the robot's tick are both there because a power cycle has to be a real one. `boot_id` changes on any reboot of the onboard
computer, also a warm one. The robot's own tick counter only restarts when the robot does. Both are needed, neither is
typed by a person.

**To confirm on the robot before day 1** (one read of `/lowstate`, no motion): that `tick` counts milliseconds and
starts again after a power cycle. `phm_stage1` relies on it.

## Identity file, before any motion

The robot side writes the same `key=value` lines as a plain text file before the first recording of every power cycle:
all keys except `recording`, `boot_id_end`, `uptime_end_s`, `robot_tick_end_ms` and `end_reason`. `phm_stage1 preflight` checks it
against the plan, so that a wrong policy, configuration, sequence or format is refused before robot time is spent.

The two start values in it are read when it is written; the checks need them only to see that computer and robot were switched on
together (within 120 s).

## Names

`<day>_<cycle>_r<number>.npz`, for example `p1A_c3_r09.npz`: pair 1, day A, power cycle 3, ninth recording of the day. Cycles c1 and c2
are the fitting cycles, c3, c4 and c5 the threshold cycles, 4 recordings each; numbers run from 01 to 20 through the day.

## Physical checks

`phm_stage1 check` refuses a recording in which a sign, unit or column is wrong: joint speed must be the change of joint position
(least-squares factor 0.7 to 1.4 over all joints, 0.4 to 1.6 for each joint while a command is given), gravity must turn with the body
rate about x and y (0.7 to 1.4), a commanded turn must show in the gyro with its sign, and gravity must point down while the robot stands.
The 16 development recordings of October lie at 0.91 to 0.97, 0.74 to 0.97, 1.00 to 1.14 and 0.999; the four walks are the only ones
with a command, and none has a turn.

Swapped joints pass these checks, because each stays consistent with itself. The replay of the policy finds them: over all 18 swaps of two hips,
two thighs or two calves, the smallest median error on the October recordings is 0.0007, seven times the limit. A policy without an action
head cannot be replayed.

## Checks an exporter can run on itself

- all arrays have T rows and are finite;
- `t` ends about `ticks_planned` x 0.02 s after it starts, and T is at least 99 percent of `ticks_planned`;
- `boot_id` equals `boot_id_end`; uptime, robot tick and `t` advance by the same time within 1 s.
