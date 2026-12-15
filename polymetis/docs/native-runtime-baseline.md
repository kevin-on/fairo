# Native runtime baseline

> Historical snapshot at `286f925`. See [Dual-arm control latency](./dual-arm-control-latency.md)
> for the current scheduler and automatic recovery behavior. The fault latch and
> binary hashes below describe the earlier deployment.

The deployed native runtime includes two archived patches on upstream Fairo
`ce763fd63475a413907626b5b53a5a8936ee7a80`. This change records their exact prepared
source snapshots alongside the Python-only optional-log change in
`29a69cd5829db52d17761b5fb3c975e4898b5fbd`.

Both original source files match the archived preparation manifests and the Git
base blobs. Both installed binaries match their archived release artifacts by
SHA-256. No binaries were rebuilt or replaced while recording this baseline.

## Franka client: retain faults until explicit recovery

Archived preparation identifier: `e1314a54ea03c3c6646fa6e17c46316adfbb7256`.
The archive contains `manifest.json`, `native-fault-latch.patch`, the prepared
`franka_panda_client.cpp`, and release build and installation records.

The physical control path runs one `robot_ptr_->control(...)` session. An
exception or normal completion emits `MARKER_CONTROL_STOP_LATCHED` and returns.
It does not call `automaticErrorRecovery()` or automatically re-enter control.
Mock and read-only paths are unchanged. Returning does not guarantee a physical
hold; operator recovery remains explicit.

| Artifact | SHA-256 |
|---|---|
| Original `src/clients/franka_panda_client/franka_panda_client.cpp` | `94c3b2a439167eb1ac41795e88ddf642939c842c39eef27983bd29f6f7d39635` |
| Recorded prepared source | `295dc90ef7a18f6b283a995c3c062546fafffddaf6fad0b5fccfada8d450ccaa` |
| Installed and archived `franka_panda_client` | `6193d3e71f50f06533281b15a533e28241df2d73b3cb41731e52932bb18e7885` |

## Controller server: lower bulk-log worker priority

Archived preparation identifier: `4236ec4a2b531a79623cf938a45768debd6defe6`.
The archive contains `manifest.json`, `native-log-priority.patch`, the prepared
`polymetis_server.cpp`, and release build and installation records.

`GetRobotStateLog` and `GetRobotStateStream` temporarily lower `SCHED_FIFO` or
`SCHED_RR` workers above `RT_LOW_PRIO` (40) to that priority, then restore the
original scheduling state on exit. Other scheduling policies and workers already
at or below the ceiling retain their priority. Failure to query or lower priority
returns gRPC `UNAVAILABLE`; restoration failure logs
`MARKER_LOG_PRIORITY_RESTORE_FAILED` without throwing.

| Artifact | SHA-256 |
|---|---|
| Original `src/polymetis_server.cpp` | `1b2c66971135bca839a5c74ec4a66ee98209ceaad610ff0caa699aeb18fe1a73` |
| Recorded prepared source | `9cc47a000ee7918de7e434c79aa1de8343435cc400b4d133d4a7942c5d4c434a` |
| Installed and archived `run_server` | `75a68d4df01573559a22a6fe2b299137a647886b3cca83e884e6b5059a69618f` |

The archived build records identify the prepared compilation inputs and commands.
These records and matching release hashes establish provenance; they do not
assert bit-for-bit reproducibility with another toolchain or build environment.
