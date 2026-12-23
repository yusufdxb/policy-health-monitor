# What a false-alarm level means in use

**Exploratory. For the owner's open question; no number is recommended.** The monitor is **advisory today: it publishes a status and stops nothing.** It must not be relied on to protect a person.
Labels: **S** simulated, **R** recorded GO2 data with faults injected afterwards, **C** arithmetic, **J** judgement.

**In short.** Allowing 24 times more false alarms (12 instead of 0.5 per hour) lowers the share of missed faults only from 64 to 50 percent (S). Which faults are missed depends far more on their kind and size than on the alarm level.

## Faults missed, in percent, by false alarms per hour

New detector (`fusion_all`), missed = no new alarm within 2 s (**S**, last column **R**). Each value is the mean over five sizes of the fault, from hardly visible to large.

| Fault | 0.5 | 1 | 2 | 4 | 6 | 12 | Seconds to alarm if found, at 4: median (90%) | Recorded, missed |
|---|---|---|---|---|---|---|---|---|
| all sensors frozen | 0 | 0 | 0 | 0 | 0 | 1 | 0.10 (0.16) | 0 |
| gyro frozen | 0 | 0 | 0 | 0 | 0 | 1 | 0.12 (0.18) | 0 |
| one joint frozen | 0 | 0 | 0 | 0 | 0 | 1 | 0.12 (0.18) | 0 |
| repeated short freezes | 29 | 24 | 19 | 15 | 13 | 10 | 0.12 (0.54) | 55 |
| joint drift, speed agrees | 52 | 50 | 47 | 46 | 45 | 43 | 0.48 (1.42) | 55 |
| joint drift, position only | 52 | 50 | 48 | 46 | 45 | 43 | 0.44 (1.38) | 54 |
| joint speed clipped | 47 | 43 | 40 | 37 | 36 | 33 | 0.84 (1.00) | 88 |
| gyro clipped | 50 | 47 | 44 | 42 | 41 | 39 | 0.68 (1.40) | 50 |
| gyro spikes | 34 | 30 | 27 | 24 | 22 | 20 | 0.00 (0.00) | 8 |
| joint spikes | 58 | 54 | 51 | 48 | 47 | 44 | 0.00 (0.00) | 20 |
| joint stuck, with noise | 71 | 64 | 56 | 49 | 46 | 40 | 0.24 (0.78) | 78 |
| gyro drift | 92 | 90 | 87 | 85 | 84 | 83 | 1.26 (1.84) | 62 |
| gyro offset | 88 | 86 | 84 | 82 | 80 | 77 | 0.00 (0.00) | 52 |
| sensors delayed | 94 | 91 | 87 | 82 | 80 | 75 | 0.00 (0.14) | 95 |
| gyro stuck, with noise | 95 | 95 | 94 | 92 | 91 | 87 | 0.08 (1.22) | 84 |
| **mean, without the three exact freezes** | **64** | **60** | **57** | **54** | **52** | **50** | 0.14 (1.04) | 59 |

- Large faults do better, but not all: at 4 per hour the largest joint drift is missed in under 1 percent, the largest sensor delay (0.16 s) in 50, the largest gyro offset in 48 ([by size](results/round2/operational_by_fault.csv)).
- Time to an alarm hardly changes with the level: median 0.22 s at 0.5 per hour, 0.12 s at 12. Slow drifts take 1 s or more whatever the level.
- **Simulated:** 80 simulated detectors, each with a limit set to reach the level on its own 1000 recordings. In 95 percent intervals the mean is known to about 1 point. How far the simulator is from the robot is not in that interval, and on a robot the level cannot be set this exactly.
- **Recorded:** [published replay](../../fault_eval/results/recorded/faults.csv), 17 fault starts in 70 s of recording. Zero false alarms in 70 s fits anything up to 190 per hour, so this column has **no known alarm level**. Compared with the simulation it finds more spikes and gyro drifts or offsets, and fewer short freezes, clipped speeds and joints stuck with noise.
- On the standing robot, in shadow mode, two easy faults (frozen latent, silent policy) were found 10 of 10 times, in 0.6 and 2.1 s (measured, existing checks). **No natural fault has been observed.**

## What the alarms cost (C, from assumed times J)

"Working day" is 8 hours of policy running; batteries will make it less. Assumed per alarm: message 10 s of attention, pause 15 s, stop with release by a person 2 min.

| False alarms per hour | In a one-hour session | In a working day | Message: attention per day | Pause: lost per day | Stop and release: lost per day |
|---|---|---|---|---|---|
| 0.5 | 0 or 1 | 4 | 1 min | 1 min | 8 min |
| 1 | 1 | 8 | 1 min | 2 min | 16 min |
| 2 | 2 | 16 | 3 min | 4 min | 32 min |
| 4 | 4 | 32 | 5 min | 8 min | 1 h 04 |
| 6 | 6 | 48 | 8 min | 12 min | 1 h 36 |
| 12 | 12 | 96 | 16 min | 24 min | 3 h 12 |

- **Message:** cheap in time; the cost is that people stop reading it (J). If a real fault came once in 10 hours and half were found, 1 false alarm per hour would make about 1 alarm in 20 real, 4 per hour about 1 in 80 (C, the fault rate is invented; nobody knows it).
- **Pause:** breaks the walk; a sudden halt beside a person can itself surprise them (J).
- **Stop with release:** needs a person at hand each time. A legged robot that stops must also stay standing, which this project has not tested with a monitor-triggered stop (J).

## What a missed fault can cost beside a person

- At 0.5 m/s, the fastest walk in the January plan, the robot covers 0.25 m in 0.5 s and 1 m in 2 s (C). An alarm after 1 to 2 s therefore comes after 0.5 to 1 m, before any reaction.
- Wrong body rate (gyro offset, drift, delay): may lean, sidestep or fall towards the person. Wrong joint value: may stumble or place a leg wrongly. Small faults may do nothing at all (J). Which of these happens has not been measured: the faults were injected into recordings, not into a walking robot.
- So a lower alarm level does not make it safe, and a higher one does not either: about half of the simulated faults are missed at every level here.

## Questions for the owner

| Question | What January could show | What it could not |
|---|---|---|
| 1. What should an alarm **do**: message, pause, or stop with release? Each has its own bearable level. | Whether false alarms come at command changes or in steady walking, which decides how disturbing a pause would be | The effect of a pause or stop; the monitor stays advisory |
| 2. Which faults, and from what size, **must not be missed**, and within how many metres? A mean over all faults does not answer this. | Detection within 2 s on longer walks of the real policy, by fault; any natural failure, as a single case | How often real faults happen; what they do to a walking robot |
| 3. How many interruptions in a day are bearable before alarms are **ignored**? | A rough count: Stage 1 judges 0.66 h, so 4 per hour gives about 3 alarms and 1 per hour about 1. No alarm at all has a chance of 7 and 52 percent (C, independent alarms). It can show "far too many", not tell 1 from 4 | How people react over weeks |

The registered criteria do not change with the answers.

Reproduce: `phm_redesign operational --cache cache --out out --threads 4`, after `large` ([README](README.md#reproduce)). It scores the stored simulated faults of the third bank again to get times, and stops if one differs; no new recordings are simulated.
