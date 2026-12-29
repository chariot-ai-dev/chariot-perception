# sim

SprScene draws boxes, given in the map frame, at the chair's pose and publishes them as SPR frames with source
`SIM_TRUTH`. It is for the simulator only: no camera and no network is involved. Parameter `scene` and the call
`SetScene`: `"x0,y0,x1,y1;..."` in metres. Without a new pose there is no new frame.
