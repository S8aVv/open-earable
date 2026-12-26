# Pre-exam smoke test: BLE protocol

Shared contract between the firmware (`open-earable`) and the web dashboard (`dashboard`).
All multi-byte integers are little-endian. Every status message is at most 20 bytes so it
fits the default ATT MTU of 23.

## What the smoke test checks

1. **Speaker + microphone**: the device records while it plays a test signal: a slow chirp from 20 to
   50 Hz (default) or a pure tone. The recording has a silent part first, then the signal. The
   signal must be found in the second part (rules: LOOPBACK_RESULT, bit3).
2. **SD card write**: the recording is written to the SD card as a WAV file, then read back
   by the firmware and checked (header, size, non-zero data).
3. **Test recording on the computer**: when the user asks for it, the dashboard downloads
   `/smoke_test.wav` over BLE and verifies size and CRC32, as proof that recording and
   playback worked.

Only the test recording is transferred over BLE. Copy other recordings over USB:
`tools/earable_dump.py --ls /Recordings` lists them and
`tools/earable_dump.py <path> [output.wav]` copies one file and checks its CRC32.

## GATT service

| Item | UUID | Properties |
|---|---|---|
| Service | `a1b2c3d4-1234-5678-abcd-000000000010` | |
| Control | `a1b2c3d4-1234-5678-abcd-000000000011` | Write |
| Status | `a1b2c3d4-1234-5678-abcd-000000000012` | Read, Notify |
| Data | `a1b2c3d4-1234-5678-abcd-000000000013` | Notify |

The smoke test recording is always written to `/smoke_test.wav` (root of the card,
overwritten on every run).

## Control: commands written by the dashboard

Byte 0 is the opcode.

| Opcode | Name | Payload |
|---|---|---|
| `0x01` | START_LOOPBACK | `[1..4]` u32 sample rate (Hz) · `[5..6]` u16 tone frequency (Hz), 0 = chirp · `[7..8]` u16 silence ms · `[9..10]` u16 signal ms (duration of the chirp or tone) · `[11]` u8 mic gain (0..80, 40 = 0 dB) · `[12]` u8 signal amplitude (0..100 % of full scale) |
| `0x02` | ABORT | none. Stops a running loopback test or file transfer |
| `0x11` | OPEN | `[1..2]` u16 file index: `0xFFFF` = `/smoke_test.wav`, any other index is answered with ERROR(0x11, 3) |
| `0x12` | READ | `[1..4]` u32 offset · `[5..8]` u32 length (0 = to end of file) · `[9]` u8 payload bytes per data packet (0 = firmware default, 100) |
| `0x13` | CLOSE | none |

Rules:
- **Chirp mode and tone mode**: tone frequency 0 selects the chirp, any other value a pure tone of
  that frequency. There is no default tone frequency any more (it was 1000 Hz).
- A zero in another field of START_LOOPBACK means "firmware default":

  | Field | Chirp mode | Tone mode |
  |---|---|---|
  | rate | 50000 | 50000 |
  | silence ms | 1000 | 500 |
  | signal ms | 3000 | 1500 |
  | mic gain | 40 | 40 |
  | amplitude | 50 (at every rate) | 5, or 20 at 100000 Hz |

- OPEN and READ are refused with ERROR `busy` while recording or playing.
- START_LOOPBACK closes any open transfer file first.
- READ may be sent again at any offset on the open file (resume after a gap).
- A lost connection ends the transfer and closes the file. After a reconnect: OPEN, then READ from
  the last good offset.
- Any other opcode, including `0x10`, is answered with ERROR(opcode, 6).

## Status: messages notified by the firmware

Byte 0 is the message type.

### `0x01` STATE
`[1]` state · `[2]` error code (0 if none)

| State | Meaning |
|---|---|
| 0 | idle |
| 1 | recording, silent part |
| 2 | recording while the chirp or tone plays |
| 3 | stopping and checking the file on the SD card |
| 4 | done, a LOOPBACK_RESULT follows |
| 5 | failed, see error code |

### `0x02` LOOPBACK_RESULT (20 bytes)
| Bytes | Field |
|---|---|
| `[1]` | flags: bit0 file exists and WAV header valid · bit1 data size plausible (at least 80 % of the expected samples) · bit2 data not all zero · bit3 signal detected, see "Detection rule" below |
| `[2..5]` | u32 actual sample rate |
| `[6..9]` | u32 WAV data bytes |
| `[10..11]` | u16 RMS of the silent part (int16 units, DC removed) |
| `[12..13]` | u16 RMS of the signal part (DC removed) |
| `[14..15]` | u16 amplitude, silent part (int16 units, rounded, saturating) |
| `[16..17]` | u16 amplitude, signal part |
| `[18..19]` | u16 peak absolute sample in the signal part (DC not removed) |

The message has the same layout in both modes and does not say which mode was used; the client
knows it from its START_LOOPBACK. Time in the file is counted from the first sample; S = silence
ms, T = signal ms.

| Field | Tone mode | Chirp mode |
|---|---|---|
| `[10..11]` | RMS from 150 to S | RMS from 250 to S |
| `[12..13]`, `[18..19]` | RMS and peak from S + 250 to S + T | RMS and peak from S + 50 to S + T (whole chirp, 20–50 Hz) |
| `[14..15]` | amplitude at the tone frequency, 150 to S | median segment amplitude at 33 Hz, max(250, S − 2000) to S |
| `[16..17]` | amplitude at the tone frequency, S + 250 to S + T | median segment amplitude against the chirp reference, 28–38 Hz section only: S + ⌊T/6⌋ + 50 to S + ⌊5T/6⌋ − 50 |

The skipped parts cover the microphone start-up transient and the playback latency (20 to 35 ms).
In tone mode the amplitude is 2·|X|/N over the whole window at the tone frequency, no window
function, DC removed. The chirp estimator is described in the next section.

**Detection rule (bit3)**, with A = `[16..17]` and B = `[14..15]`:

- Tone mode: A ≥ 30 and A ≥ 10 × B.
- Chirp mode: A ≥ 15 and A ≥ 2 × B.

## Chirp

### Signal

T is the signal duration in seconds, t the time since the start of the chirp. The frequency is
continuous and piecewise linear; two thirds of the time are spent in 28–38 Hz:

| Time | Frequency f(t) in Hz | Phase φ(t) in turns |
|---|---|---|
| 0 ≤ t < T/6 | 20 + 48·t/T (20 → 28) | 20·t + 24·t²/T |
| T/6 ≤ t < 5T/6, s = t − T/6 | 28 + 15·s/T (28 → 38) | 4·T + 28·s + 7.5·s²/T |
| 5T/6 ≤ t ≤ T, s = t − 5T/6 | 38 + 72·s/T (38 → 50) | 26·T + 38·s + 36·s²/T |

φ is the integral of f, starts at 0 and ends at 100·T/3 turns. The played signal is

    x(t) = 32767 · amplitude/100 · e(t) · sin(2π·φ(t)),  zero after T

with a raised-cosine fade over 20 ms at both ends: e = 0.5 − 0.5·cos(π·d/0.02) for
d = min(t, T − t) < 0.02 s, otherwise 1. The firmware evaluates φ every 256 samples and keeps the
frequency constant in between (the envelope is interpolated linearly), so it follows the formula
to within a small fraction of a degree of phase.

The played data has one block of zeros before the chirp (2048 samples; playback is started that much
earlier, so the chirp still begins at S) and zeros for 50 ms after T. Without the first block the
start of the chirp clicked at 50000 Hz playback.

### Estimator

Reference for the sample at file time t_file (seconds), without any correction for the latency:
φ_ref = φ(t_file − S). For the silent part: φ_ref = 33·t_file.

1. A window of L ms (integer) is cut into n = ⌊(L + 100)/200⌋ (1 to 10) segments of equal length,
   ⌊samples/n⌋ samples each; samples left over at the end are not used. A time in ms is converted to
   a sample index as ⌊ms · rate / 1000⌋. n is at most 10; a longer window gets longer segments. The
   silent window is never longer than 2000 ms, so its segments stay at about 200 ms.
2. For each segment of N samples: remove its mean, X = Σ x[i]·exp(−j·2π·φ_ref[i]) (the sign does not
   matter), amplitude = 2·|X|/N. No window function.
3. The result is the median of the segment amplitudes (for an even n the mean of the middle two), so
   a short noise does not count. It is not a coherent sum: the unknown latency turns the phase by a
   different angle at every frequency.

With the defaults (S = 1000, T = 3000):

| Part | Window in the file (ms) | Segments | Reported in |
|---|---|---|---|
| silent, 33 Hz | 250–1000 | 4 × 187.5 ms | `[14..15]` |
| 20–28 Hz | 1050–1450 | 2 × 200 ms | USB serial only |
| 28–38 Hz | 1550–3450 | 10 × 190 ms | `[16..17]` and bit3 |
| 38–50 Hz | 3550–3950 | 2 × 200 ms | USB serial only |

In general the outer windows are S + 50 to S + ⌊T/6⌋ − 50 and S + ⌊5T/6⌋ + 50 to S + T − 50.

### `0x11` FILE_INFO (answer to OPEN)
`[1..2]` u16 index · `[3..6]` u32 file size · `[7..10]` u32 CRC32 of the whole file
(IEEE 802.3, the same as zlib `crc32`)

### `0x12` READ_DONE
`[1..4]` u32 next offset · `[5]` reason: 0 complete, 1 aborted, 2 read error

### `0x7F` ERROR
`[1]` opcode that failed · `[2]` error code

| Code | Meaning |
|---|---|
| 1 | busy (recording, playing or transferring) |
| 2 | no SD card / card error |
| 3 | file not found or index other than `0xFFFF` |
| 4 | recorder failed to start |
| 5 | player failed to start |
| 6 | bad parameter or unknown opcode |
| 7 | no file open |
| 8 | file check failed (cannot read back) |

## Data: file content notified by the firmware

`[0..3]` u32 offset of this packet in the file · `[4..]` payload.

The dashboard checks that offsets are contiguous. On a gap it sends ABORT, waits for
READ_DONE, and sends READ again from the last good offset.

Packet size: the dashboard asks for a payload size in READ. If the first packet arrives
with a shorter payload than asked (and it is not the end of the file), the link truncated
it; the dashboard then aborts and reads again asking for the payload size it actually got.

## Behaviour added during implementation

- **START_LOOPBACK limits** (otherwise ERROR 6): chirp mode: silence ≥ 500 ms and
  duration ≥ 1500 ms; tone mode: silence ≥ 300 ms, duration ≥ 400 ms and tone frequency from 100 Hz to 45 % of the lower of the
  recording and playback rates; gain ≤ 80; amplitude ≤ 100. The upper limit of silence and duration is
  the u16 field (65535 ms).
  Playback runs at 100000 Hz when recording at 100000 Hz and at 50000 Hz for every other
  rate. Accepted recording rates: 16000, 20000, 25000, 31250, 33333, 40000, 41667, 50000,
  62500, 100000.
- **STATE 1** is sent as soon as START_LOOPBACK is accepted. A refusal (busy, bad
  parameter) is ERROR(0x01, code); a later failure (no card, recorder, player) is STATE 5
  with the code.
- **ABORT during a loopback test** is answered with STATE 0. ABORT with nothing running
  and CLOSE have no answer.
- **ABORT or START_LOOPBACK while OPEN is still computing the CRC** is answered with
  ERROR(0x11, 7) and the file is closed.
- **The recording is longer than silence + signal**: the signal starts one recorder block late
  (the WAV writer drops the first block) and recording continues for 6 blocks (of 3072 samples)
  after the playback was stopped; about 5 of these are not in the file. Measurement windows are counted from the first sample in the file.
- **Duration and size with the defaults (chirp)**: about 4.5 s from START_LOOPBACK to the check of the
  file at 50000 Hz and 100000 Hz (about 5.5 s at 16000 Hz), plus the time to read the file back. The
  file has about 430 kB at 50000 Hz and 850 kB at 100000 Hz, so a transfer at the default speed
  (6.6 kB/s at most) takes at least 65 s and 130 s.
- **USB serial**: `smoke [rate] [amplitude]` runs the loopback test with defaults (chirp) and prints
  `SMOKE chirp amplitude 20-28,28-38,38-50 Hz: a b c` (median segment
  amplitude of each section) and
  `SMOKE flags,rate,bytes,rms_silent,rms_tone,amp_silent,amp_tone,peak: ... PASS|FAIL`.
  `dump <path>` sends a file from the card and `ls [directory]` lists files
  (host script: `tools/earable_dump.py`).
- **Audio path at 20–50 Hz**: with playback at 50000 Hz the equalizer has a flat gain of 0.76 below
  200 Hz (0.32 at 1 kHz). At 100000 Hz the equalizer is bypassed and the gain is 0.076 at every
  frequency, so the chirp is played 10 times (20 dB) weaker there. The digital signal to the amplifier
  does not clip at any amplitude setting.
- **Chirp levels measured** on one device in open air (speaker next to the microphone, not in an ear),
  default settings, unit as in `[16..17]`:

  | Recording rate | With the chirp (amplitude 50) | No signal played | Result |
  |---|---|---|---|
  | 50000 | 38 to 45 (14 runs) | 2 to 4 (12 runs) | detected 14/14, no signal 0/12 |
  | 62500, 41667, 16000 | 34, 33, 42 (1 run each) | not measured with these settings | detected |
  | 100000 | 3 (3 runs) | 1 (2 runs) | **never detected** |

  **At 100000 Hz the chirp test always fails in open air** (bit3 cleared), also on a working device, because
  of the lower playback gain. Use another recording rate for the chirp, or a tone. The level is
  proportional to the amplitude setting.
- **Noise during the silent part**: `[14..15]` is usually 1 to 9. Low-frequency noise of 0.5 to 1 s
  (door, footsteps) raised it to 18 to 30 in a few of about 100 runs in a noisy room; above half of
  the chirp level (about 20) the test fails although the chirp was recorded. Repeat the test then.
- **First test after power-on**: the microphone's start-up offset decays with a time constant of
  about 80 ms, therefore the silent part is measured from 250 ms in chirp mode.
- **Levels measured on one device with the tone, not the chirp** (speaker next to the microphone, 1 kHz, gain 40): amplitude
  5 at 50000 Hz gives about 16500, 20 at 100000 Hz about 8900; the silent part gives 0 to 5 in
  a quiet room and up to about 350 with noise in the room. The recording clips from about 10 %
  at 50000 Hz. Amplitude 50 (the first default) clipped hard. A clipped recording has a peak
  of 32767 or 32768 and can report a tone amplitude above 32767.
- **Tone onset** in the file: 520 to 535 ms with 500 ms silence (full level by 580 ms), so it
  is well before the tone window starts at 750 ms.
- **Transfer speed**: the default is slow on purpose: 100 bytes per packet, at most 2 packets in
  flight, at least 15 ms between packets, so at most 6.6 kB/s. The connection interval usually
  limits it further. A READ payload above 100 (up to 240, limited by the MTU) selects a faster
  mode: no gap and 3 packets in flight.
- **Slave latency** is switched off in the BLE controller of the device: it listens to every
  connection event, also if the computer allows it to skip some.
- **Transfer diagnostics** are printed on USB serial as `XFER ...` lines: `link` (connection
  parameters), `start`, `progress` (every 5 s), `late` (no packet completed for 2 s), `end` and
  `disconnect` (with the HCI reason code). The USB command `xfer` prints the last ones again.
