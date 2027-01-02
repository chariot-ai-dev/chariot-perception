# chariot-perception

Runtime perception: camera ingest, METEOR inference, calibration, live capture.

| | |
|---|---|
| Boundary | L2 perception (runtime) |
| Governing docs | [CH-DES-002-camera-and-perception](https://github.com/chariot-ai-dev/chariot-docs/blob/main/design/CH-DES-002-camera-and-perception.md) |
| Layout decision | [ADR-005](https://github.com/chariot-ai-dev/chariot-docs/blob/main/adr/ADR-005-repository-layout-and-locks.md), [CH-ARC-002](https://github.com/chariot-ai-dev/chariot-docs/blob/main/architecture/CH-ARC-002-platform-and-repositories.md) |
| Prototype provenance | chariot_ws/packages/camingest, chariot_ws/packages/meteor (accept5 composition goes to the master) |
| Status | Moved from the prototype for the software-only simulation release. **No visual model is in this repository: without one `SprMeteor` publishes nothing.** In the simulator the map is fed by a drawn scene (`SprScene`). See [MIGRATION.md](MIGRATION.md). |

## Layout

| Path | Purpose |
|---|---|
| `camingest/` | cameras in, lens pictures to the network in the same process, the health of each camera; rectified views on RDS for tests; raw UDP frames only in this build |
| `meteor/` | the perception network's backend and the SprMeteor node; no model ([README](meteor/README.md)) |
| `groundmap/` | GroundMapper, the node of the ground map. Cores: chariot-spatial `ground/` and `tracks/`. Views come from the network's node in the same process (`meteor/net_sink.hh`); only the map and the tracks leave it |
| `third_party/` | the C header of ONNX Runtime (MIT) |
| `sim/` | SprScene, a simulation stand-in: drawn boxes as SPR frames marked `SIM_TRUTH` |
| `system/`, `proto/`, `*/lib` | the node models, and the code `tools/gen_code.sh` generates from them |
| `calib/` | fisheye model, remap tables, the rig reader, the calibration tool; one provisional lens file |
| `capture/` | live capture on the deployed recorder (V2), writing the contracts recording schema |
| `test/` | unit and contract tests |

## Rules

- Depends only on `chariot-contracts`, the pinned platform (Theia/Artheia), and libraries approved in `chariot/manifests/dependencies.yaml`. No production dependency on chariot-workbench, chariot-testing or chariot-learning.
- System compositions live in the `chariot` master, not here.
- No binaries, model weights, datasets or key material in Git: artefacts are referenced by id and hash.

## What is open

- No model here. The network's backend has run on the board with one (`meteor/tools/look_bench`), the node has not yet.
- RTSP and recordings: `camingest/rtsp_source.cc` is in no target, because it needs FFmpeg and FFmpeg is not pinned here
  yet. A URL other than `rawudp://` gives a camera that stays without frames and says why in its health.
- The lens calibration is provisional: one camera was measured, the other three borrow its values.
- Nothing here has run on the chair or with its cameras. The NEON kernels are tested on the board, not on the host.
- `SprScene` sees every cell within its range, also behind a box. It proves the wiring to the map, not perception.

## What a fitted model must deliver

See [meteor/README.md](meteor/README.md).
