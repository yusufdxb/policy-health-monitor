# Documentation

## Results

- [RESULTS.md](RESULTS.md): worked example, every on-robot trial with its scope, benchmark summary.
- [go2/README.md](go2/README.md): per-trial table of the 10-fault session, and how it was computed.
- [VALIDATION.md](VALIDATION.md): evidence per component and its limits.
- [benchmark/RESULTS.md](../benchmark/RESULTS.md): collapse and shift benchmark on synthetic streams.
- [benchmark/fault_eval/README.md](../benchmark/fault_eval/README.md): new stream detectors against simple limits, on recordings with injected faults and on a synthetic robot.

## Using and developing PHM

- [DEVELOPMENT.md](DEVELOPMENT.md): packages, installation, running the OOD detector, checks, roadmap.
- [integrations/go2/README.md](../integrations/go2/README.md): reproducing the GO2 trials.

## Plans and calibration studies (not results on the robot)

The January hardware test has not been run. These documents fix its rules in advance or explore how to calibrate it.

- [JANUARY_VALIDATION.md](JANUARY_VALIDATION.md): criteria for the planned hardware test, with amendments made before any data.
- [STAGE1_RUNBOOK.md](STAGE1_RUNBOOK.md): operator runbook for its first stage.
- [RECORDING_FORMAT.md](RECORDING_FORMAT.md): recording format; [EXPORTER_REHEARSAL.md](EXPORTER_REHEARSAL.md): rehearsal of the exporter.
- [calibration_transfer](../benchmark/exploratory/calibration_transfer/README.md): why the calibration changes with the sessions (exploratory).
- [calibration_sample_size](../benchmark/exploratory/calibration_sample_size/README.md): how many recordings must set the limit (exploratory).
- [acceptance_redesign](../benchmark/exploratory/acceptance_redesign/README.md): proposal, not adopted: what the January test can and cannot decide (exploratory).
