# Rehearsal of stage 1 on files from the controller's exporter

Makes 40 recordings of 60 s and one stopped run with the nodes, bridges and exporter of
[go2-phoenix](https://github.com/yusufdxb/go2-phoenix) in its simulated ROS fabric, and takes them from preflight to the verdict. No robot, no
ROS. The robot is a kinematic model, so the numbers mean nothing.

Needed: a clean go2-phoenix checkout at the commit under test with its Python environment, this repository built, and `policy_mlp.npz`, the
weights of the October policy, which are private. This page holds the generator because it runs inside go2-phoenix and this repository
carries no Python; its place is that repository's tests.

1. Save the program below as `make_recordings.py` outside both repositories.
2. In the go2-phoenix checkout, with absolute paths, about 3 minutes:

   ```bash
   PYTHONPATH="$PWD/src:$PWD" python3 make_recordings.py /abs/OUT /abs/WORK 0 1 /abs/policy_mlp.npz
   ```

3. In this repository:

   ```bash
   cp policy_mlp.npz OUT/
   printf 'date,2026-12-14\nfirmware,rehearsal\n' > OUT/p1A/day.csv
   printf 'date,2026-12-16\nfirmware,rehearsal\n' > OUT/p1B/day.csv
   phm_stage1 plan --root OUT --rehearsal 1 --sequence "$(sha256sum GO2_PHOENIX/configs/sequences/phm_stage1_v1.csv | cut -d' ' -f1)"
   RECORDINGS=OUT scripts/rehearse_stage1.sh build/standalone/benchmark/phm_stage1 WORK2
   ```

4. Expected: `Stage 1 rehearsal passed`, and `WORK2/campaign/stage1_results/stop_rule.csv` equal to
   `benchmark/stage1/rehearsal/exporter/stop_rule.csv`. Random numbers are seeded. Last run with go2-phoenix 28890e2.

The dates have to lie in the past, because the tool refuses a trial that was logged after its day was sealed.

```python
import os, shutil, sys
from datetime import datetime, timedelta
from pathlib import Path
import numpy as np, pytest
from tests import ros_fabric as rf
from phoenix.real_world.export_phm import ExportError, build_export, write_export
from phoenix.sim2real.command_sequence import load_sequence
out, work, only, of, npz = Path(sys.argv[1]), Path(sys.argv[2]), int(sys.argv[3]), int(sys.argv[4]), sys.argv[5]
assert out.is_absolute() and work.is_absolute()
seq = load_sequence(rf.SEQUENCE)
policy = {k: v for k, v in np.load(npz).items() if k in ("q0", "obs_scale") or (k[0] in "wb" and k[1:].isdigit())}
DAYS = {"p1A": datetime(2026, 12, 14, 14), "p1B": datetime(2026, 12, 16, 14)}

def run(d, i, tmp, stop_at=None):
    c = (i - 1) // 4 + 1
    tmp.mkdir(parents=True)
    utc = (DAYS[d] + timedelta(minutes=5 * (i - 1) + 10 * (c - 1))).strftime("%Y-%m-%dT%H:%M:%SZ")
    with pytest.MonkeyPatch.context() as mp:
        def init(self, _o=rf.Fabric.__init__, s=600 + 300 * ((i - 1) % 4)):
            _o(self); self.now_ns = s * rf.NS
        def install(self, m, mlp, _o=rf.Stack._install):
            _o(self, m, mlp)
            self.boot = f"00000000-0000-4000-8000-0000000{1 if d == 'p1A' else 2}{c:04d}"
            m.setattr(self.modules["command_sequence_node"], "utc_now", lambda: utc)
        mp.setattr(rf.Fabric, "__init__", init); mp.setattr(rf.Stack, "_install", install)
        st = rf.Stack(mp, tmp, policy, follow=FOLLOW)
        st.rng = np.random.default_rng(1000 * (d == "p1B") + i)
        st.fabric.run_for(2.0); runner = st.start_sequence(seq)
        if stop_at is not None:
            st.run_to(runner, stop_at); st.deadman_held = False
            st.fabric.run_for(3.0); st.runner_node.close()
            return None
        st.finish()
        return build_export(tmp / "run.parquet", tmp / "run.jsonl", seq, f"{d}_c{c}_r{i:02d}")

FOLLOW = 0.3  # how far the kinematic joints follow; at 1 the October policy walks them away
if only == 0:
    t = work / "stopped"; run("p1A", 2, t, stop_at=23.0)
    try: build_export(t / "run.parquet", t / "run.jsonl", seq, "p1A_c1_r02"); print("EXPORTED A STOPPED RUN")
    except ExportError as e: print("exporter refuses the stopped run:", e)
    (out / "stopped").mkdir(parents=True, exist_ok=True)
    for f in ("run.jsonl", "run.run.json", "run.parquet"):
        if (t / f).exists(): shutil.copy(t / f, out / "stopped" / f)
n = 0
for d in DAYS:
    for i in range(1, 21):
        n += 1
        if n % of != only: continue
        t = work / f"{d}_{i}"
        arrays, side = run(d, i, t)
        (out / d).mkdir(parents=True, exist_ok=True)
        name = f"{d}_c{(i - 1) // 4 + 1}_r{i:02d}"
        write_export(out / d / f"{name}.npz", arrays, side)
        if n == 1: shutil.copy(t / "run.jsonl", out / "completed_run.jsonl")
        shutil.rmtree(t); print(name, len(arrays["t"]), flush=True)
```
