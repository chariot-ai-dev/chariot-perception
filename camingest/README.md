# camingest

On the chair: CamSource (one thread per camera; the whole lens pictures go to the network in the same process, `lens_hub.hh`)
and CamCtrl (the health at 1 Hz and on request). On a PC besides: CamViews (rectified views on RDS, with `pixels` = view) and
CamCheck (reads them back, for tests). **The last two need iox-roudi, the chair has none**: a process with one of them does not
start there. The health says for each camera: state, time and age of the last frame, whose lens calibration was used and
whether it is provisional. The nodes report; they do not react.

**This build opens `rawudp://` only.** `rtsp_source.cc` (RTSP, recordings) is not compiled: it waits for a pinned FFmpeg.
A camera whose stream has no calibration at its resolution gives no view (`CAM_NO_LENS`).

**Time.** Every stamp is `CLOCK_MONOTONIC` of this computer. The sender stamps with its own wall clock, which PTP or chrony keeps in
step with ours; the receiver maps it. A stamp that is missing, more than 5 ms in the future or older than 500 ms cannot be mapped: then
`capture_ns` is 0, the picture is **invalid**, and the camera's state says `CAM_NO_TIME`. The receive time is never put in its place.
Chunk version 2 (version 1 had wall clock stamps) is the only one readers take.
