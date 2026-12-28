# AlbaSqueeze ESP32 firmware

This PlatformIO project records four ADS1015 channels on SD, provides a local commissioning portal and uses the existing W5500 HTTPS service.

## Building

Use the image matching the PCB. The default `esp32` image keeps the Rev B pin map. The S1 image moves RUN and NET to GPIO32 and GPIO33. Both start with legacy AM1 v2 sessions unless the operator opts into continuous recording.

```sh
pio run -e esp32
pio run -e esp32_s1
```

See [continuous recording](docs/continuous-recording.md) for commissioning, AM1 v3, offline recovery, rollback and board checks.

## Hardware-Free Tests

The repository includes a native PlatformIO test suite for firmware logic that
does not require the ESP32 hardware. This gives you a fast regression net for
the parts of the firmware that are safe to validate on a workstation.

Run the host-side tests with:

```
pio test -e native
python3 -B tests/am1_reader_test.py
c++ -std=c++17 -Wall -Wextra tests/continuous_queue_host.cpp -o /tmp/esp32-outbox-test
/tmp/esp32-outbox-test
c++ -std=c++17 -Wall -Wextra tests/remote_ota_host.cpp -o /tmp/esp32-ota-test
/tmp/esp32-ota-test
```

The host-side tests and both ESP32 builds run automatically in
GitHub Actions on every push and pull request.

The native suite currently covers:

- engineering scaling and gain-code helpers
- alarm hysteresis behavior
- automatic measurement session rollover before the 32-bit sample timer limit
- upload-wait and retry behavior before auto-restarting a measurement
- remote-control cooldown and poll backoff logic
- AM1 header and frame layout regression checks

## Simulating

To simulate this project, install [Wokwi for VS Code](https://marketplace.visualstudio.com/items?itemName=wokwi.wokwi-vscode). Open the project directory in Visual Studio Code, press **F1** and select "Wokwi: Start Simulator".

Once the simulation is running, open http://localhost:8180 in your web browser to interact with the simulated HTTP server.

## Measurement exports

The firmware stores measurement sessions as binary `.am1` files (header plus
packed samples). The command-line tool uses the Python 3.10+ standard library.
It assumes ADS1115 for v1 and ADS1015 for v2. Use `--adc ADS1015` or
`--adc ADS1115` for older files with a known different ADC. The v3 header
identifies the converter and rejects conflicting overrides.

### Inspect a capture

```
python3 scripts/am1tool.py info /path/to/sess_2024-05-18_09-55-12.am1
```

The `info` subcommand prints the session metadata (start time, configured
gains, engineering scaling, etc.) along with sample counts and timing stats.

### Convert to CSV

```
python3 scripts/am1tool.py csv /path/to/sess_2024-05-18_09-55-12.am1 --cols full --output sess.csv
```

Use `--cols raw`, `--cols rawmv`, or `--cols full` (default). The CLI groups columns by unit, while the device pairs mA and mm by channel. If you omit `--output` the
tool streams CSV rows to standard output, which allows piping into other tools
for offline analysis.

## TLS certificate renewal and domain migration

SSLClient 1.6.11 initializes certificate verification with its own compilation
timestamp. The firmware now supplies the current UTC system time before every
TLS connection, including retries. A correct timestamp in the device log alone
did not previously mean that certificate verification used that time. Cached
library objects can retain an old compilation date even in a newer firmware build.

After boot, a device without a sane system clock reports `tls_time_unsynced`
and waits for time synchronization instead of using the library build date.
Keep NTP (UDP port 123) available to the instrument. TLS failures now include
`bearssl_err` in addition to the Arduino write error (`ssl_err`): certificate
validation can fail while `ssl_err` is zero. BearSSL code 54 indicates a
certificate validity-date failure; 62 indicates an untrusted certificate chain.

The September 2026 domain-migration check used the live
`dashboard.albasqueeze.com` certificate chain, the bundled BearSSL TLS 1.2
profile, and the firmware trust anchors. Validation returned 54 with a June 18,
2026 verification date and 0 with the current date. The server also accepted
`ECDHE-RSA-AES128-GCM-SHA256` with an RSA/SHA-256 handshake signature.

Build and install the updated application firmware on both instruments. Keep
the server URL, device IDs, API keys, and command secrets unchanged. The fix
preserves certificate-chain and hostname verification; physical-device
connectivity must be checked after installation.

## Fixed production destination

Production firmware uses `https://dashboard.albasqueeze.com` automatically.
The URL is immutable in the application configuration, overrides any previously
saved destination at boot, and is displayed read-only in the AP portal. Submitted
`serverUrl` overrides are ignored. Only the saved URL is migrated; device IDs,
API keys, command secrets, and all other settings remain intact. Existing
instruments need only the firmware update, with no manual URL change.

New or factory-reset instruments still need their individual credentials and
cloud/remote settings provisioned; this firmware does not embed shared secrets.

## Remote maintenance

Restart history, remote diagnostic log uploads, and verified remote OTA updates are documented in [docs/remote-maintenance.md](docs/remote-maintenance.md). Install the new firmware once locally and deploy the accompanying dashboard files to enable the new remote commands.
