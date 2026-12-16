# IMU Stream Health Monitor: Design

## 1. Architecture

- **Core** (`include/imu_mon.h`, `src/imu_mon.cpp`): class `ImuMonitor` with the required interface. No I/O,
  no heap, no exceptions, no RTTI; builds with `-fno-exceptions -fno-rtti`.
- **Tool** (`tools/imu_check.cpp`): the only code that touches files. Feeds the log in 64-byte chunks,
  drains samples and events, writes `events.csv`.
- **Fixed memory**: `sizeof(ImuMonitor)` = 3176 bytes (128 B receive buffer, 64-sample ring, 64-event ring).
  If the consumer is slow the rings drop the *oldest* entry; they never grow.

## 2. Parsing and recovery

- 26-byte little-endian packet; CRC-16/CCITT-FALSE (poly 0x1021, init 0xFFFF) over bytes 2-23. I found the
  variant by testing candidates on the first packet; all 240,000 packets of `clean.bin` then pass.
- No `A5 5A 15` at the front: drop one byte, count it as junk, report `NOISE_BURST` on the next good packet
  (where the answer key places it).
- CRC failure: report `CRC_ERROR`, look for another `A5 5A` inside the 26 bytes (a real packet may start
  there); if none, drop all 26, so a corrupted packet is not counted as noise.
- `seq` and `t_us` differences use `uint16_t` / `int32_t` arithmetic: wrap-around is safe.

## 3. Detection rules and thresholds

| Event | Rule | Threshold and why |
|---|---|---|
| CRC_ERROR | CRC mismatch | A test flips every bit of bytes 3-25 (184 cases): all caught. |
| SEQ_GAP | `(uint16_t)(seq - last) > 1` | missing = diff - 1. |
| DUPLICATE | diff == 0 or "backwards"; not emitted as a sample | After 8 in a row, assume a sensor reset. |
| NOISE_BURST | junk bytes between good packets | >= 1 byte. |
| TIME_JUMP / RATE_CHANGE | dt per sample = (t - last) / diff | Normal = within +/-25% of current dt. Every dt in `clean.bin` is exactly 2500 us, so 25% is conservative; a real sensor may need more. A 400 -> 200 Hz change is 100%. |
| STUCK_AXIS | same raw value on one axis for >= 200 samples (0.5 s) | Longest natural repeat in `clean_samples.csv`: ax 4, ay 3, az 4, gx 11, gy 12, gz 10; 200 is ~17x that. |
| SATURATION | >= 5 samples at 32767 / -32768 | `clean.bin` never reaches the rails; 5 samples (12.5 ms) ignore a single glitch. |

A change in dt is confirmed by the next interval: if it persists it is `RATE_CHANGE`, if it returns it is a
one-off `TIME_JUMP`. Cost: such an event appears one sample late.

## 4. Health state

- Each event adds weight to a leaky-bucket score (CRC/noise 10, gap 5-25, duplicate 3, rate change 20, time
  jump 30, stuck/saturation 10); it drops by 1 per 10 good samples (cap 200).
- **FAILED**: an axis is stuck now, or score >= 100, or > 1040 bytes discarded without one good packet.
  **DEGRADED**: score > 0 or an axis saturated now. Otherwise **OK**.
- **No flicker**: getting worse is immediate; getting better needs calm time (FAILED -> DEGRADED 800 good
  samples, DEGRADED -> OK 1200), one level at a time; FAILED is entered at 100 and left below 40.
- On `dirty.bin`, 28 events form 23 separate episodes (48 transitions); none splits in two.

## 5. Results

- `clean.bin`: 240,000 samples, 0 events, health stays OK.
- `dirty.bin`: 237,847 samples, 28 events; all match the answer key on `(t_us, seq, type)`. I did not compare
  the `detail` text (e.g. which bit flipped); I do not recover that.
- `./test.sh`: 92 checks with address/undefined-behaviour sanitizers. I also broke the core on purpose in 10
  ways (wrong CRC init, non-wrap-safe seq/time, no dwell, `>` for `>=`...) and added tests until all were caught.

## 6. Judgment call: motor vibration vs abnormal bursts

Std. deviation in `clean_samples.csv` per phase (counts; `az` includes real motion, so it is an upper bound):

| phase | ground | spin_up | takeoff | hover | forward | landing | spin_down |
|---|---|---|---|---|---|---|---|
| az std | 12.3 | 151.7 | 303.9 | 261.3 | 261.1 | 278.1 | 150.7 |
| gx std | 0.9 | 8.0 | 13.9 | 27.1 | 48.5 | 14.0 | 8.1 |

Vibration in flight is 12-25x stronger than on the ground, and the monitor does not know the phase (it is not
in the packet), so **no fixed threshold separates normal vibration from a burst**. **I did not implement a
burst detector**: the answer key has no such event and the brief names none. Proposal: high-pass the accel
magnitude, take RMS over ~100 ms, compare with a slowly adapting baseline, flag only above ~3x baseline for a
short time (steady vibration has stable RMS; a burst is a sudden rise). Untested.

## 7. What this monitor would miss

- A bit flip in the sync/length bytes (offsets 0-2) is treated as junk, not `CRC_ERROR`.
- Stuck shorter than 0.5 s or with tiny noise; saturation that is not exactly constant; slow drift;
  temperature faults (decoded, not checked); spikes with a valid CRC.
- Stuck/saturation events appear when the run ends; an open run at end of stream is not reported.
- Timing is counted in samples, not seconds: at 200 Hz dwell lasts twice as long (seen in `dirty.bin`).
- Thresholds were tuned on one log and checked on one clean log; not validated on others.

## 8. What a flight version still needs

- A hardware watchdog (with no bytes arriving, health does not change; an empty stream stays OK).
- Real-time dwell; a reason bitmask in the health output.
- A lock-free single-producer/single-consumer queue for use from an interrupt, and counters for dropped
  samples/events (drops are silent now). Table-driven CRC, static analysis, fault injection on hardware.

## 9. ROS2 stretch goal: not implemented (plan only)

`imu_monitor_node` would link the core, replay the `.bin`, publish `popSample()` as `/imu/data` (SI units,
frame `imu_link`) and `health()` as `/diagnostics` at >= 1 Hz.
**QoS:** `/imu/data` best-effort with a small queue (a late sample is worth less than a fresh one);
`/diagnostics` reliable. **header.stamp:** the sensor clock is unsynchronized, wraps every 71.6 min and can
jump, so I would stamp with ROS time at arrival and keep sensor time for analysis. **Falling behind:** never
block the callback; bounded queues drop the oldest; count drops and report WARN.
