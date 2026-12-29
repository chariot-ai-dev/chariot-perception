# camingest

CamSource (one thread per camera), CamCtrl (publishes the views and the health at 1 Hz) and CamCheck (reads back, for
tests). The health says for each camera: state, time and age of the last frame, whose lens calibration was used and
whether it is provisional. The nodes report; they do not react.

**This build opens `rawudp://` only.** `rtsp_source.cc` (RTSP, recordings) is not compiled: it waits for a pinned FFmpeg.
A camera whose stream has no calibration at its resolution gives no view (`CAM_NO_LENS`).
