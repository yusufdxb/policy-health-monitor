# Development

Packages, installation, usage notes and development checks, moved from the top-level README.

## Packages

- **`phm_msgs`**: ROS 2 messages: `PolicyHealthStatus`, `PolicyEmbedding`, `DetectorVerdict`.
- **`phm_core`**: ROS-independent C++ library: detector interface, hysteresis, severity bands, rolling-spread calibration, the OOD core (plain / Eigen / optional LibTorch kernels), health detectors, worst-wins arbitration, recovery logic, synthetic streams, NumPy-compatible random streams and `.npy` / `.npz` I/O. Builds with plain CMake as well as colcon.
- **`phm_tools`**: Header-only offline helpers: JSON, SVG charts, and a small MLP trainer for the benchmark and demo. No ROS dependency.
- **`phm_detectors`**: Topic-rate, dead-topic and host CPU / memory / GPU-temperature detectors; the node watches topics with raw generic subscriptions (arrival times only).
- **`phm_ood`**: The OOD lifecycle node with the `phm_ood` interface (configurable topic, `.npz` calibration file, `embed_dim`, source `phm_ood`).
- **`phm_ood_cpp`**: The OOD lifecycle node with the `phm_ood_cpp` interface (`ood_node`, source `phm_ood_cpp`), the lifecycle node library both interfaces share, and `bench_latency`.
- **`phm_arbiter`**: Worst-wins arbiter that fuses detector verdicts + node/sensor health into one `PolicyHealthStatus` (total ordering, stale-critical safety).
- **`phm_recovery`**: Safe-fallback layer (`cmd_vel` hold + rewind hook), actuation off unless `recovery.enabled` is true.
- **`phm_sim`**: Synthetic policy-stream publisher for end-to-end tests, and `phm_chain_bench`, which times a running graph from embedding to verdict, health and recovery output.
- **`phm_go2`**: [`integrations/go2/`](../integrations/go2/README.md): runs PHM onboard a Unitree GO2 with a shadow-mode policy (ONNX Runtime C++) that publishes a real policy latent, a probe that calibrates PHM and records its output, a trial runner that injects faults, and tools that reduce a trial to numbers and figures. Nothing in it commands the robot.

Every package is C++ (`ament_cmake`). The repository contains no project Python; ROS 2's
own tooling (`ros2 launch`, `ros2 lifecycle`, colcon, rosidl's generated message bindings)
is used as shipped.

The full signal flow, including the recovery layer, is also available as a vector image
in [architecture.svg](architecture.svg).

## Installation

### ROS-independent library and tools (CMake)

`phm_core` (with `phm_tools`, the benchmark, the demo and the GO2 trial tools) builds
without ROS. Requirements: a C++17 compiler, CMake 3.16 or newer, zlib, Eigen 3 and
GoogleTest (`sudo apt install cmake g++ zlib1g-dev libeigen3-dev libgtest-dev`).

```bash
git clone https://github.com/yusufdxb/policy-health-monitor.git
cd policy-health-monitor
cmake -S standalone -B build/standalone -DCMAKE_BUILD_TYPE=Release
cmake --build build/standalone -j
ctest --test-dir build/standalone --output-on-failure
```

To use the library from another CMake project, install it and use `find_package`:

```bash
cmake -S src/phm_core -B build/phm_core -DCMAKE_BUILD_TYPE=Release
cmake --build build/phm_core -j
cmake --install build/phm_core --prefix /opt/phm
```

```cmake
find_package(phm_core REQUIRED)        # CMAKE_PREFIX_PATH=/opt/phm
target_link_libraries(my_target phm_core::phm_core)
```

### ROS 2 graph (colcon)

On a sourced ROS 2 Humble environment:

```bash
source /opt/ros/humble/setup.bash
rosdep install --from-paths src integrations --ignore-src -y --rosdistro humble
colcon build --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
scripts/check_install_overlay.sh
```

The overlay check resolves every package through the ament index, checks that every
executable is installed with all its shared libraries resolvable, that the launch files
and configs are installed, that no project Python was installed, and that a CMake
consumer of `phm_core` builds and runs. The GO2 shadow-policy node is built only when
ONNX Runtime (`-DONNXRUNTIME_ROOT=...`) and Unitree's `unitree_go` messages are found; see
[integrations/go2/README.md](../integrations/go2/README.md).

Each node package ships an XML launch file:

```bash
ros2 launch phm_detectors detectors.launch.xml
ros2 launch phm_arbiter arbiter.launch.xml staleness_sec:=2.0
ros2 launch phm_ood phm_ood.launch.xml threshold:=0.019 window:=30
ros2 launch phm_recovery recovery.launch.xml    # recovery.enabled: false by default
ros2 launch phm_sim sim.launch.xml
```

### Running the OOD detector

`ood_node` (package `phm_ood_cpp`) and `phm_ood_node` (package `phm_ood`) are managed
lifecycle nodes, so they do not publish until configured and activated. Parameters are
read once in `on_configure`:

```bash
ros2 run phm_ood_cpp ood_node --ros-args -p window:=30 -p threshold:=0.05
# in another shell:
ros2 lifecycle set /phm_ood_cpp configure
ros2 lifecycle set /phm_ood_cpp activate
```

Embedding frames that arrive while the node is not ACTIVE are not scored. Deactivating
`ood_node` clears the rolling window so a re-activation never blends pre- and
post-activation state; `phm_ood_node` keeps its window until cleanup, as it always did.
The spread kernel is selected with `PHM_BACKEND=plain|eigen|libtorch`; unset, the node
prefers Eigen when it was built. On both the GO2 and a desktop x86-64 machine the plain
kernel measured faster, and it reproduces NumPy's arithmetic exactly, so
`PHM_BACKEND=plain` is the recommended setting.

### Non-finite inputs

The OOD detector never scores a window whose rolling spread is NaN or Inf as in
distribution. Because `NaN < threshold` evaluates false, a naive threshold comparison would
pass exactly the input a broken upstream policy emits. The shared C++ detector core tests
the spread for finiteness first and returns a verdict with score 0.5 (`BAD_INPUT_SCORE`,
the intervene boundary), no suggested action, and the reason
`non-finite spread: embedding contains NaN or Inf`. The verdict is marked non-violating,
since a non-finite embedding is a detector-health fault rather than evidence of OOD, and it
is cached so the frequency gate carries it forward instead of replaying the last good
verdict. `phm_core/test/test_ood_core.cpp` covers it.

Behavior: the arbiter does not escalate a fresh non-violating verdict (a fixed rule since
0.1.0), so this verdict is visible on `/phm/verdicts` but leaves `/phm/health` at `OK`. The
same holds for the dimension-mismatch and oversized-embedding verdicts. A consumer that
needs to act on bad input must watch `/phm/verdicts` for these reasons. Raising bad-input
verdicts to a health degradation is an open design decision.

## Development

```bash
# ROS-free build and tests
cmake -S standalone -B build/standalone -DCMAKE_BUILD_TYPE=Release
cmake --build build/standalone -j && ctest --test-dir build/standalone --output-on-failure

# ROS 2 packages: gtest on live rclcpp graphs, cpplint, xmllint
source /opt/ros/humble/setup.bash
colcon build --cmake-args -DCMAKE_BUILD_TYPE=Release
colcon test && colcon test-result --verbose

# Repository checks (also run in CI)
scripts/check_public_hygiene.sh
scripts/check_no_project_python.sh
scripts/check_benchmark_reproduces.sh build/standalone/benchmark/phm_benchmark
scripts/check_fault_eval_reproduces.sh build/standalone/benchmark/phm_fault_eval

# End-to-end timing of the running chain on this machine (isolated, synthetic input)
source install/setup.bash && scripts/measure_chain.sh /tmp/phm_chain
```

The decision logic was ported from a Python implementation and checked against it before
that implementation was removed: the OOD core, health detectors, arbiter and recovery
logic produced identical verdicts, states, scores and reason strings on randomized
scenarios, and the random streams, rolling spread and calibration reproduce NumPy
bit for bit. The tests pin those behaviors with fixtures.

## Roadmap

- Run the Phoenix walking policy in control for longer walks, turns and other speeds.
- Inject faults on the robot while a policy is in control, with `phm_recovery` connected to
  the robot's command path.
- Decide between the stream detectors and simple limits on January recordings, then publish the
  chosen one from a ROS node, advisory only ([JANUARY_VALIDATION.md](JANUARY_VALIDATION.md)).
- Check whether redundant readings agree, for example angular rate against the gravity vector.

## Signal flow

```mermaid
flowchart TD
    P["Policy latent"] --> L["Latent detector: rolling spread too low"]
    S["Robot sensor topics"] --> C["Stale-input, topic-rate and dead-topic checks"]
    H["Host CPU, memory, GPU temperature"] --> C
    L --> A["Arbiter: worst verdict wins"]
    C --> A
    A --> O["/phm/health: status, reason, recommended action"]
    O -.-> R["Recovery layer: off by default, not connected to the robot"]
```

Hysteresis keeps one noisy frame from raising a stop. The watched policy comes from [go2-phoenix](https://github.com/yusufdxb/go2-phoenix); [integrations/go2](../integrations/go2/README.md) runs PHM beside it.
