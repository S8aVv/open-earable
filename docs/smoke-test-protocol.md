# Pre-exam smoke test: BLE protocol

Shared contract between the firmware (`open-earable`) and the web dashboard (`dashboard`).
All multi-byte integers are little-endian. Every status message is at most 20 bytes so it
fits the default ATT MTU of 23.

## What the smoke test checks

1. **Speaker + microphone**: the device records while it plays a tone. The recording has a
   silent part first, then the tone. The tone must be clearly stronger in the tone part.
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
| `0x01` | START_LOOPBACK | `[1..4]` u32 sample rate (Hz) · `[5..6]` u16 tone frequency (Hz) · `[7..8]` u16 silence ms · `[9..10]` u16 tone ms · `[11]` u8 mic gain (0..80, 40 = 0 dB) · `[12]` u8 tone amplitude (0..100 %) |
| `0x02` | ABORT | none. Stops a running loopback test or file transfer |
| `0x11` | OPEN | `[1..2]` u16 file index: `0xFFFF` = `/smoke_test.wav`, any other index is answered with ERROR(0x11, 3) |
| `0x12` | READ | `[1..4]` u32 offset · `[5..8]` u32 length (0 = to end of file) · `[9]` u8 payload bytes per data packet (0 = firmware default, 100) |
| `0x13` | CLOSE | none |

Rules:
- A zero field in START_LOOPBACK means "firmware default" (rate 50000, tone 1000 Hz,
  silence 500 ms, tone 1500 ms, gain 40, amplitude 5, or 20 at 100000 Hz).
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
| 2 | recording while the tone plays |
| 3 | stopping and checking the file on the SD card |
| 4 | done, a LOOPBACK_RESULT follows |
| 5 | failed, see error code |

### `0x02` LOOPBACK_RESULT (20 bytes)
| Bytes | Field |
|---|---|
| `[1]` | flags: bit0 file exists and WAV header valid · bit1 data size plausible (at least 80 % of the expected samples) · bit2 data not all zero · bit3 tone detected (tone-part amplitude at the tone frequency ≥ 10 × silent-part amplitude, and ≥ 30) |
| `[2..5]` | u32 actual sample rate |
| `[6..9]` | u32 WAV data bytes |
| `[10..11]` | u16 RMS of the silent part (int16 units, DC removed) |
| `[12..13]` | u16 RMS of the tone part |
| `[14..15]` | u16 amplitude at the tone frequency, silent part (Goertzel, int16 units, saturating) |
| `[16..17]` | u16 amplitude at the tone frequency, tone part |
| `[18..19]` | u16 peak absolute sample in the tone part |

The firmware skips the first 150 ms of the silent part and the first 250 ms of the tone
part when it measures (microphone start-up transient, playback buffer latency).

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

- **START_LOOPBACK limits** (otherwise ERROR 6): silence ≥ 300 ms, tone duration ≥ 400 ms,
  tone frequency from 100 Hz to 45 % of the lower of the recording and playback rates.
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
- **The recording is longer than silence + tone**: the tone starts one recorder block late
  (the WAV writer drops the first block) and recording continues for 6 blocks after the
  tone. Measurement windows are counted from the first sample in the file.
- **Amplitude** is 2·|X|/N at the tone frequency, no window function, DC removed.
- **USB serial**: `smoke [rate] [amplitude]` runs the loopback test with defaults and prints
  `SMOKE flags,rate,bytes,rms_silent,rms_tone,amp_silent,amp_tone,peak: ... PASS|FAIL`.
  `dump <path>` sends a file from the card and `ls [directory]` lists files
  (host script: `tools/earable_dump.py`).
- **Levels measured on one device** (speaker next to the microphone, 1 kHz, gain 40): amplitude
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
