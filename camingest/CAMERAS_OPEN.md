# Open points until the cameras are chosen

The assumption today: every camera sends 640 x 480 NV12, uncompressed, 15 a second, over its own 100 Mbit link. 460 800 bytes
take 37 ms. Measured with pictures sent that way to the AI-64, exposure until the answer is handed on: median 93 ms, p99 107 ms.
The network itself takes 44 ms, the pictures' way 28 to 37 ms (as the sender paces them), cutting the views 7 ms, reading the answer 8 ms.

## 1. Pictures in slices of rows (not built)

The views could be cut while the last rows still arrive. All it can hide is the cutting: **at most 7 ms of 93**, since the
network needs all four views whole. It costs a packet format with rows, a cutter that knows which rows each tile needs, and
new rules for a picture that stays incomplete. Not worth it for now. A gigabit link gives more: 37 ms become 4.

## 2. Compressed video (read, not measured)

- The TDA4VM has a hardware decoder (D5520, H.264 and H.265 among others). TI's 11.02 Linux documentation gives 8 streams of
  1080p at 30 a second; four small ones are far below that. On the board's Debian the driver (`vxd-dec`) is loaded; nobody has
  decoded with it there yet. TI publishes throughput, **no delay per picture**.
- What decides the delay is the stream, not the decoder's speed: a stream whose pictures refer to later ones (B frames), or
  whose header does not say "no reordering", makes a decoder hold pictures back. At 15 a second **each one held costs 67 ms**,
  more than compression saves on the wire (at most 37 ms). The camera must offer: no B frames, reorder depth 0 in the header.
- The encoder inside the camera adds its own delay, often undocumented. Ask for it, or measure exposure to last byte.
- Lost packets: raw loses one picture, a compressed stream is damaged until the next full picture. Short distance between
  full pictures, or intra refresh.
- The network was trained on uncompressed pictures. What compression costs in recognition must be measured before a choice.

**To ask of a camera:** the exposure's time stamp in every picture (PTP or ours), fixed exposure limits, raw output, gigabit if raw.

Sources: [TI, Multimedia Video Codec, 11.02](https://software-dl.ti.com/jacinto7/esd/processor-sdk-linux-jacinto7/11_02_00_04/exports/docs/linux/Foundational_Components_Multimedia_D5520_VXE384.html),
[TI, where decoding delay comes from (sister chip)](https://e2e.ti.com/support/processors-group/processors/f/processors-forum/1358638/faq-tda4vh-q1-analysis-on-latency-wave521cl-codec-ip)
