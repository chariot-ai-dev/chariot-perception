# meteor

The perception network: pictures of the four cameras in, what each cell of a view shows out. **No model is in this repository.**

| File | What |
|---|---|
| `net_out.hh` | `NetView`: one view's answer, with its own time and geometry. The header to build against |
| `net_sink.hh` | who wants the answers, in the same process: ground map and tracks |
| `net_chunk.hh` | the same as one block of bytes (RDS stream `views` of `NetProbe`), for recordings on a PC |
| `views.hh` | the table of views: four straight, two to the sides from the front lenses |
| `view_maker.*` | a view from the lens picture, straight into the network's input; on the A72 |
| `cells.*` | the network's raw outputs to class, ground use, distance and how sure |
| `net.hh`, `net_tidl.cc` | the network on the C7x, through ONNX Runtime's C interface; libraries opened at run time |
| `stretch.*` | near distances repaired from the floor, which is where geometry says |
| `ti_access.*` | the five ranges of physical memory TI's library may map, and that one process alone uses the accelerator |
| `board/` | files for a board where the process needs no administrator rights; not installed by this repository |
| `looker.*` | the pipeline: make, run, read side by side; newest wins |
| `tools/look_bench.cc` | the whole way on the board, from a file or live over Ethernet, with times |
| `impl/` | the node `SprMeteor`, without RDS; `NetProbe` for a PC, needs iox-roudi |

## What a model must deliver

In the folder for 4 views also `near.txt`: how this model's near distances are repaired (`stretch.hh`). Without it they are not, and the log says so.
Two compiled folders of the same network (`model.onnx`, `artifacts/`), one for 4 views a call, one for 1.
Input `images`: views x 3 x 288 x 384, RGB, normalised as in `view_maker.cc`. Outputs, before softmax, views x channels x 36 x 48:
`sem` 13 classes, `depth` 33 distance bins along the ray (edges in `cells.cc`; the last: 8 m or farther), `gu` 1 to 9 ground uses in the order of SprGroundUse.

## Rules in the code

- A picture without a time on this computer's monotonic clock gives no view. The time of receipt is never put in its place.
- Where the lens sees nothing, or farther off its axis than it was measured, a cell is unknown. So are values that are no numbers.
- Stairs, kerb and ramp are one class of the network; it is handed on as stairs or drop. Grass is floor with ground use terrain.
- No large `thread_local` in this process: it is taken from the stack of every thread, TI starts some with 160 KB, and without them the first call never returns.
- A side view never holds back a straight one that waits. If the accelerator does not answer for a second, the report says `STUCK`.

## Measured on the board (BeagleBone AI-64, 15 sets a second, one network of 16 bit)

| | pictures in memory | live, four cameras of 640 x 480 NV12 over Ethernet |
|---|---|---|
| sets lost | 0 of 300 | 0 of 225; 2 side views gave way |
| exposure to result, straight | 55 ms median, 58 p99 | 92 ms median, 102 p99; 24 of it until all four are received |
| side view | 62 ms | 100 ms |
| A72 | 29 % of one core | 51 % of one core |

Making a view takes 1.8 ms, reading one 0.75 ms (A72); the network 40 ms for four views, 10.6 ms for one.

Not measured: with everything else of the chair running. Not run: with real cameras.

The nodes themselves (CamCtrl, CamSource, SprMeteor in one process, built for the board with -O2), live: 15 sets a second, 101 to 108 ms median,
62 % of one core, 142 MB. Built without an optimisation flag: 160 ms and 110 %.
