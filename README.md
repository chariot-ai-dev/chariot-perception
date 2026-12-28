# chariot-perception

Runtime perception: camera ingest, METEOR inference, calibration, live capture.

| | |
|---|---|
| Boundary | L2 perception (runtime) |
| Governing docs | [CH-DES-002-camera-and-perception](https://github.com/chariot-ai-dev/chariot-docs/blob/main/design/CH-DES-002-camera-and-perception.md) |
| Layout decision | [ADR-005](https://github.com/chariot-ai-dev/chariot-docs/blob/main/adr/ADR-005-repository-layout-and-locks.md), [CH-ARC-002](https://github.com/chariot-ai-dev/chariot-docs/blob/main/architecture/CH-ARC-002-platform-and-repositories.md) |
| Prototype provenance | chariot_ws/packages/camingest, chariot_ws/packages/meteor (accept5 composition goes to the master) |
| Status | Skeleton. No code migrated yet; each move is its own PR with a [migration record](https://github.com/chariot-ai-dev/chariot-docs/blob/main/migration/README.md). |

## Layout

| Path | Purpose |
|---|---|
| `camingest/` | RTSP/file/RDS ingest, decode, remap |
| `meteor/` | SprMeteor node: ORT CPU/CUDA backends, TIDL backend |
| `calib/` | calibration algorithms and tools; measured bundles are versioned artefacts, not committed here |
| `capture/` | live capture on the deployed recorder (V2), writing the contracts recording schema |
| `test/` | unit and contract tests |

## Rules

- Depends only on `chariot-contracts`, the pinned platform (Theia/Artheia), and libraries approved in `chariot/manifests/dependencies.yaml`. No production dependency on chariot-workbench, chariot-testing or chariot-learning.
- System compositions live in the `chariot` master, not here.
- No binaries, model weights, datasets or key material in Git: artefacts are referenced by id and hash.
