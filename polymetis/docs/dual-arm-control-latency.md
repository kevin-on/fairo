# Dual-arm control latency

This fork runs one Polymetis server and one 1 kHz control client per arm on the
same NUC. During blocking resets, the longest gap between replies fell from
**89.64 ms to 4.23 ms** in matched 55-second mock runs. Both runs skipped full
episode downloads. The main delay occurred **after the server sent its reply**.

The comparison starts at [the native baseline](./native-runtime-baseline.md)
(`286f925`). The [Python log option](../polymetis/python/polymetis/robot_interface.py)
was already present in that baseline. [Franka recovery](#franka-recovery) changed
separately and was outside the mock test.

## What a reset does

Each arm has two kinds of traffic. The native client needs a torque reply every
millisecond. DROID changes the active controller or its targets much less often.

```text
Native client → ControlUpdate(robot state) → active controller.forward() → torques
               repeats throughout the reset, including controller loading

DROID update_joints(blocking=True)              Polymetis
  terminate_current_policy(return_log=False) → TerminateController if a policy is running
  move_to_joint_positions(blocking=True,     → SetController(JointTrajectoryExecutor)
                          return_log=False)    poll GetEpisodeInterval until completion
  start_cartesian_impedance()                → SetController(HybridJointImpedanceControl)

Subsequent target changes                    → UpdateController → controller.update()
```

A single blocking move loads two controllers. Between policies, the default
controller supplies torques. The server constructs the replacement outside
`controller_mtx` and swaps it in under that lock. Loading can still delay the
client if the kernel cannot deliver a reply in time.

### Blocking and log retrieval

`send_torch_policy` defaults to `blocking=True, return_log=True`. DROID requests
`return_log=False` for both termination and the blocking move. This skips the
`GetRobotStateLog` download and returns `None`. The move still waits for
completion and honors the timeout. With `blocking=False`, the caller skips
both the completion wait and download regardless of `return_log`.

The server still records states. `GetRobotState` reads the latest state and
`GetEpisodeInterval` reads episode boundaries. Neither downloads the trajectory.

## Where time went

### A reply could wait behind the controller loader

One baseline trace captured a 40.068 ms `ControlUpdate` RPC on localhost.
Times are relative to the start of that call.

```text
 0.000 ms   client starts ControlUpdate
 0.152 ms   server sends the reply on loopback
 0.153 ms   CPU 6 raises NET_RX
 0.166 ms   CPU 6 resumes the FIFO 40 controller loader
40.017 ms   ksoftirqd/6 starts processing NET_RX
40.027 ms   client wakes
40.068 ms   RPC returns
```

The receive work waited **39.864 ms** on CPU 6. CPU isolation kept unrelated
tasks off the pair, but the loader still outranked the CPU-local kernel worker.
A separate trace showed a 20.436 ms receive delay during a bulk log read with
no reset. The intermediate `SCHED_OTHER` build still showed delays under load.

[The server](../polymetis/src/polymetis_server.cpp) now limits the priority of
long-running work. These are the transitions for a FIFO 80 worker in the test.

```text
ControlUpdate          FIFO 80 throughout
SetController          FIFO 40 receive → SCHED_IDLE load and warm up
                       → FIFO 40 before locking and swapping → FIFO 80 on exit
UpdateController       FIFO 40 during the update → FIFO 80 on exit
GetRobotStateLog       SCHED_IDLE while serving the request → FIFO 80 on exit
GetRobotStateStream    SCHED_IDLE while streaming → FIFO 80 on exit
```

gRPC can reuse one worker for different RPCs. `ScopedThreadPriority` saves the
worker's scheduling policy and priority and restores them on scope exit,
including early returns and exceptions. It only lowers FIFO or RR workers above
the requested ceiling. A zero ceiling selects `SCHED_IDLE`. A query or lowering
failure returns `UNAVAILABLE`. A failed restore logs `MARKER_PRIORITY_RESTORE_FAILED`.
The old controller is still destroyed outside the swap lock at the outer priority.

### The second target update could hold the control lock

The constructor warms up `forward()`. TorchScript could still optimize
[`update()`](../polymetis/python/torchcontrol/_module.py) on the second target
change while holding the same mutex that `ControlUpdate` needs. This method
copies target tensors. Its compilation cost landed directly in the control path.

[`param_dict_update_module()`](../polymetis/torch_isolation/src/torch_server_ops.cpp)
now scopes `GraphOptimizerEnabledGuard(false)` to that method call. The torque
calculation in `forward()` keeps its existing optimization settings and gains.
Across six native comparisons, second-call time fell from 2,062–2,168 µs to
11.6–12.4 µs. All seven torques matched at nine significant digits for 300
sampled states.

## Franka recovery

The [physical client](../polymetis/src/clients/franka_panda_client/franka_panda_client.cpp)
again uses the upstream control loop from `ce763fd`. The previous deployment
latched a stop and returned. The current loop enters automatic recovery after
`control()` returns or throws. It can re-enter control without a separate operator
command. The [retry settings](../polymetis/include/polymetis/clients/franka_panda_client.hpp)
allow up to three recovery attempts per pass and wait 100 ms before each attempt,
down from upstream's one second.

This changes what happens after control ends. The mock never enters that branch,
so the latency results say nothing about physical recovery or the pose after a stop.

## NUC mock results · 2026-12-14

Two independent native clients generated 1 kHz callbacks at FIFO 99 with a
fixed rest state. The two server/client pairs ran on CPU sets `2,6` and `3,7`.
The harness called DROID's Franka methods directly, with 10 Hz Cartesian
commands, IK, asynchronous target updates, independent 5 Hz state reads,
blocking resets and a simulated gripper.

### Matched runs

Each arm completed three single-move resets, three four-move resets, 31
controller loads and 180 target updates. Both runs used the same workload,
isolation, initial state and tmpfs logging, with tracing and bulk reads off.

| 55 s trial | R0 max RPC | R1 max RPC | RPCs ≥10 ms (R0 / R1) | Largest gap between replies |
|---|---:|---:|---:|---:|
| Baseline (`before_equal`) | 29.70 ms | 88.90 ms | 2 / 10 | 89.64 ms |
| Updated (`deployed`) | 3.42 ms | 3.31 ms | 0 / 0 | 4.23 ms |

RPC duration measures one call. The reply gap measures time between consecutive
completions on the same arm, including any delay before the next call starts.
Each updated loop completed 54,973 calls with 24 missed deadlines and 27 skipped
ticks. The client counts a miss when completion is more than 1 ms after the
scheduled start. It skips elapsed ticks instead of sending a burst to catch up.

### Additional load and limits

Across `idle1`, `idle2`, `dual_repeat` and `deployed`, **619,672 calls** had a
maximum RPC of 6.86 ms and a maximum reply gap of 7.41 ms. There were no
10 ms outliers or controller RPC errors, but 290 missed 1 ms deadlines and
328 skipped ticks. This establishes the observed range for those trials only.

- `dual_repeat` ran for 112 seconds with 71 loads, 420 target updates and eight
  additional reads of 5,000 states per arm. `idle2` kept four general CPUs busy
  while one arm reset repeatedly and the other kept receiving targets.
- Separate readers called `GetRobotStateLog`. The DROID loop used
  `return_log=False` throughout. The integrated `return_log=True` path and
  `GetRobotStateStream` still lack an end-to-end latency measurement.
- The totals exclude `long_dual`. A late asynchronous update arrived after
  termination and stopped the R1 workload early. The revised harness chooses
  one action or reset per tick. The DROID race remains unverified.
- The mock excludes the physical arms, grippers, Franka UDP transport, remote
  workstation and ZeroRPC. It cannot establish a hardware latency bound.

## Checking a checkout

The Python tests use mock RPCs. Run them from `polymetis/polymetis` in the
configured Polymetis environment.

```sh
python -m pytest -q tests/python/polymetis/test_robot_interface_logs.py
```

Changing branches alone leaves installed native code untouched. Build
`run_server`, `torch_server_ops` and `franka_panda_client` in a private build
directory configured for this checkout. The NUC deployment directory contains
links to shared CMake files, so use a separate build tree. Check which library
the server resolves and compare the installed files with the tested artifacts.

```sh
ldd ./run_server | grep libtorch_server_ops
sha256sum ./run_server ./kevin-libs/libtorch_server_ops.so ./franka_panda_client
```

| NUC artifact | SHA-256 on 2026-12-14 |
|---|---|
| Mock-tested server | `452f6f11ae0c4159f7a16f2bcb2aabace74cf0613aa8e9dc618fc1467c45bf94` |
| Mock-tested Torch library | `cd8a1742eeb34c5696e4920cfabc2af5caaad96e2a25a7602628433b10ee8d6e` |
| Installed physical client, excluded from mock | `5b07d6ff310684888388829e67388b5752f2c8d946a037cdab4e7dbb46df1286` |

These hashes identify the installed files. The private build, measurement
harness and trace archive are separate from the source checkout.
