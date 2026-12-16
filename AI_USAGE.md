# AI Usage

**Tool:** Claude (Anthropic), through the claude.ai chat.

## Where I used it

1. **Learning and setup**: explaining the brief and the packet format, little-endian, signed integers, CRC,
   and the WSL / git / VS Code setup and basic C++.
2. **Guided steps 1-5** (read bytes, decode a packet, CRC, validate `clean.bin`, resync): the AI gave
   skeletons with TODOs and reviewed my compile errors; I compiled and ran each step.
3. **Core library and tool**: the architecture of `ImuMonitor`, the detection logic, the health state
   machine and the CSV writer were drafted by the AI and applied to my repo (several as small patch
   scripts). I built them, ran them on my own machine and compared the output with the answer key.
4. **Unit tests**: drafted by the AI, which also ran mutation checks (deliberately breaking the core) in
   its own environment using synthetic streams it generated, not my data.
5. **DESIGN.md, README.md and this file**: drafted with the AI. The numbers in them come from runs on
   my machine (see DESIGN.md section 5).
6. **Study guide**: I also had the AI write a study guide for my own interview preparation. It is not part
   of this repository.

## What I verified myself

- Clean build with `-fno-exceptions -fno-rtti`; `./test.sh` gives 92 checks, 0 failed.
- `clean.bin`: 240,000 samples and 0 events. `dirty.bin`: 28 events, all matching the answer key.
- The stuck/saturation thresholds and the timing tolerance were checked against measurements of
  `clean_samples.csv`.
- A fresh `git clone` builds, passes the tests and reproduces `events.csv`.

## Not done

- No ROS2 work. No vibration-burst detector (see DESIGN.md section 6).
