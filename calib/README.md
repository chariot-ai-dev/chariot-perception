# calib

The fisheye model (Kannala-Brandt), the remap tables, and the reader of the rig.

- Poses come from the master's generated `config/geometry/cameras/rig_poses.json`. No pose is in this repository;
  `test/data/fixture_poses.json` has round numbers and is not the chair.
- `lenses.json` is **provisional**: one camera was measured, the other three borrow its values. Each entry says which.
- `tools/calibrate_fisheye.py` makes a lens from board images (`tools/requirements.txt`).
