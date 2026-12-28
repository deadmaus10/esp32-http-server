# Continuous recording and S1 commissioning

## Select the board

Use the matching PlatformIO environment. Both builds use the ADS1015 at I²C address 0x48 with four signed, single-ended inputs. The ADS1015 conversion register is left aligned. Firmware sign-extends the upper 12 bits once and records counts from −2048 to 2047.

| Image | RUN | NET | ERR | MEAS | GPIO25 and GPIO26 |
| --- | --- | --- | --- | --- | --- |
| `esp32` (Rev B) | 25 | disabled | 14 | 13 | Rev B wiring, NET left as input |
| `esp32_s1` (S1) | 32 | 33 | 14 | 13 | Inputs for ADC ALERT and W5500 INT |

On S1 all four indicators participate in the boot test. RUN is the loop heartbeat. NET requires a link, Internet connectivity and a recent successful cloud response. MEAS blinks while waiting for an SD write and lights steadily after confirmed writes. ERR blinks rapidly for a storage fault, stays on for a debounced alarm and double flashes for an unavailable ADC or a recorded ADC failure. The Arduino loop drives the LEDs, so slow network calls can delay changes.

## Start and verify

1. Insert a writable SD card. In commissioning mode, use the local portal at `http://192.168.4.1/`. Save the channel mask, gain, rate, actual shunt resistance, travel and offset. Check each active channel with known input values. The configured rate is a target, while `frame_hz` measures complete scans per second.
2. Keep the existing server destination and credentials. Enable cloud telemetry to queue completed parts for that device. If disabled, the recording stays local even if cloud is enabled later. Keep commissioning mode enabled if local controls are needed.
3. Select **Continuous recording (AM1 v3)** and save. Leave retention at zero to keep all data. Reboot if networking changed. Start from the measurement controls, or use the existing signed remote `measure_start` action. Saving settings alone does not start recording.
4. Refresh the lightweight portal page. Confirm **Recording to SD**, increasing frame and byte counts, and sensible channel readings. The portal exposes `/measure/status` and `/status`. While the full portal is actively in use, transfers wait until HTTP activity has been idle for 15 seconds. Close the full portal after commissioning.
5. Press **Stop measurement** or send `measure_stop`. Stop clears the NVS resume intent and drains the writer. Background retries continue while continuous mode and cloud stay enabled. Neither part rotation nor an upload triggers a reboot in this mode.

Use `device_serial` (12 uppercase eFuse hex digits) for a physical label and the AM1 serial. The configured `device_id` identifies the device to the current server. Keep API keys, command secrets and portal tokens off printed labels. Telemetry also includes `hardware_revision`, `firmware_build`, `adc_model`, `calibration_version`, channel settings, `ads.readings[].conversion_ok` and `ads.readings[].valid`.

## Storage and recovery

The ADC task sends timestamped scans to a 1,024-frame RAM queue. An SD task writes up to 128 frames per batch or flushes after a second, verifies the length and closes the file. The network loop handles TLS separately. The SD and W5500 drivers share the Arduino SPI bus and require transaction locking. When storage cannot keep up, `queue_stalls` increases and sampling waits for space. Validate timing from the recorded ticks. A power cut can lose buffered samples and can damage a FAT file.

Every 120 seconds the writer closes a part. Every four hours it changes run ID and restarts the tick counter without restarting acquisition. A normal power cycle resumes a previously started continuous recording in a new run, including without Ethernet. Storage faults follow the existing recovery reboot policy and then require an explicit Start after repair. The device retains pending data on a full card.

- Cloud parts move from `.am1.open` to `.am1` within `/queue_<serial>_<device-ID digest>/`. The digest is the first 12 bytes of SHA-256 in hexadecimal. Restoring the original device ID makes that ID's backlog available again.
- Boot recovery checks identity, header, part name and whole-frame length before sealing interrupted files. Torn files stay on SD for inspection. Check `damaged_parts`, `queued_parts`, `upload_failures`, `last_write_age_ms` and `last_upload_age_ms`. A successful length check cannot detect every form of media corruption.
- The existing ingest endpoint receives `sess_<run>/part_NNNN.am1` as a stable upload name. Retries reuse it after a timeout or lost receipt. The device requires HTTP 201 and matching `stored` and `bytes` fields before moving the file to `/meas/sess_<run>/`. Retry delays grow from 30 seconds to five minutes. Uploads require a sane system clock for TLS.
- Local-only files move from `/local_<serial>/` to `/meas/local_<run>/`. Automatic cleanup skips them, pending files, legacy files and runs without UTC. With cloud and continuous mode enabled, the hourly retention pass uses synchronized time and only removes validated acknowledged archives for this instrument older than the configured days plus four hours. Allow approximately 121 MB per day per 100 frames/s, plus filesystem and log overhead.

## AM01 v3 binary format

All numbers are little endian. Strings are zero-terminated ASCII within fixed-width fields. The header is 212 bytes. Offsets and packed structures are defined in [am1_format.h](../src/am1_format.h).

| Offset | Type | Field |
| --- | --- | --- |
| 0 | char[4], u16, u16 | AM01, version 3, header size 212 |
| 8 | u32, u32 | UTC run start seconds, microseconds per tick (10) |
| 16 | u16[4], u8[4] | Target SPS per channel, gain codes 0–5 |
| 28 | 3 × float32[4] | Shunt Ω, full scale mm, offset mm |
| 76 | 4 × u8 | Channel count 4, ADC 1 (ADS1015), enabled mask, flags (bit 0 indicates UTC) |
| 80 | u32, u32 | Zero-based part index, calibration revision |
| 88 | float32, u32 | Most recent measured frame Hz (0 if unknown), run start fractional microseconds |
| 96 | char[32], char[16] | Hardware serial, PCB revision |
| 144 | char[32], char[32] | Firmware build, run ID |
| 208 | u16, u16 | Frame size 14, reserved zero |

Each 14-byte frame holds a u32 tick, four signed i16 counts, a u8 successful-conversion mask and a u8 range-fault mask. Bit 0 corresponds to A0. The fault mask marks positive saturation or current outside 4–20 mA. The smoothed alarm has separate thresholds. Use engineering displacement only for enabled, converted channels with no range fault. Gain codes 0–5 select 3, 2, 1, 0.5, 0.25 and 0.125 mV per count. Divide mV by shunt Ω for mA.

Ticks are relative to the **run**. For a synchronized run add the fractional start and `tick × 0.000010` seconds to the UTC start. Never add a part duration. Unsynchronized runs keep both UTC fields zero until the next run even if NTP recovers. The run ID contains the start seconds, a random nonce and a generation number, each eight lowercase hexadecimal digits, separated by underscores after `v3_`.

## Rollback and bench checks

Continuous mode defaults off. Both profiles retain the AM1 v2 session writer and the legacy upload-on-stop workflow. Finish pending legacy uploads before switching. To roll back, stop, let the queue drain or back it up, clear the continuous checkbox and save. Pending v3 files remain on SD while this mode is disabled. Stay on the matching board profile. A Rev B image drives GPIO25 and is unsuitable for an S1 board.

Before production use, check LEDs and input levels on the actual board, compare 4, 12 and 20 mA against the CSV export, then run at the highest intended channel rate for at least 24 hours. Disconnect Ethernet, power-cycle offline, reconnect, inspect gaps and upload receipts across part and run boundaries, and verify one retained copy per part. On a spare card test insufficient space, torn files, rollback and an interrupted upload. Host tests and compiled images cannot establish sustained SPI throughput or power-loss durability.
