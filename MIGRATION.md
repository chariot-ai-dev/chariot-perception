# Migration record

## 2026-12-29: camera ingest, calibration and the SprMeteor node from chariot_ws@7a03231

| Field | Content |
|---|---|
| Source | chariot_ws, branch `main`, `7a03231`, paths `packages/camingest` and `packages/meteor`. |
| Destination | `calib/`, `camingest/`, `meteor/`, `sim/`, `system/`. |
| Method | Clean snapshot, without the prototype's history. |
| Changed | camingest: package layout, no stereo views, poses and lenses from two files instead of one rig file, no nominal lens as a fallback, health with state, age and lens. SprMeteor: rewritten around an empty model slot. Its scene mode became a node of its own, SprScene, with source `SIM_TRUTH` and the layers elevation and points added. |
| Left behind | The ONNX Runtime backend, the lift of network output into cells, SprCheck, the test compositions and recordings, board decoders. |
| Compatibility | TIPC addresses of the kept nodes unchanged (0xD07D2801 to 2803, 0xD07D2901); new: 0xD07D2903. The messages `CamStat`, `CamHealth` and `MeteorStat` changed. |
| Open | See README, "What is open". |
