# Utils

Code generators for the SBF block definitions and the RTCM message layouts.

## SBF blocks: `src/sbfBlocks/sbfXxx.h`

The SBF block headers are generated from the mosaic-G5 and mosaic-X5 Firmware Reference Guides. Blocks defined in both guides
are generated from the mosaic-G5 guide (the shared blocks have identical layouts):

```
pdftotext -layout "mosaic-G5 Firmware v1.1.1 Reference Guide.pdf" g5.txt
pdftotext -layout "mosaic-X5 Firmware v4.16.0 Reference Guide.pdf" x5.txt
python3 sbf_extract.py g5.txt g5.json g5B.json > g5_report.txt
python3 sbf_extract.py x5.txt x5.json x5B.json > x5_report.txt
python3 sbf_generate.py ../src/sbfBlocks \
    "mosaic-G5:mosaic-G5 Firmware v1.1.1 Reference Guide" g5.json g5B.json g5.txt \
    "mosaic-X5:mosaic-X5 Firmware v4.16.0 Reference Guide" x5.json x5B.json x5.txt
```

`sbf_extract.py` reads every block table (header fields, sub-blocks and nested sub-blocks) and computes the field offsets.
The reports list every block, field and offset, for checking. `sbf_generate.py` writes one header per block, and
`src/sbfBlockIncludes.inc` (grouped, so that groups can be excluded - see `src/septentrio_config.h`).

## RTCM messages: `src/rtcmDataFields.cpp` and `src/rtcmMessages/rtcmNNNN.h`

The RTCM data field table and message layouts are generated from [pyrtcm](https://github.com/semuconsulting/pyrtcm)
(BSD 3-Clause License):

```
git clone https://github.com/semuconsulting/pyrtcm.git
python3 rtcm_generate.py pyrtcm/src/pyrtcm ../src
```

The field descriptions (e.g. "GPS L1 Pseudorange" for DF011) are stored in one string, `rtcmDataFieldDescriptions`, with each
description null-terminated and identical descriptions stored only once. Each field stores the offset of its description as a
`uint16_t`, in what would otherwise be padding before the 8-byte aligned `resolution`, so the table itself does not grow. The Greek
letters and symbols used in pyrtcm's descriptions are spelled out in ASCII (e.g. "GPS Delta n", "GPS A^1/2", "GPS OmegaDOT").

## Example hardware tests: `test_examples.py`

`test_examples.py` compiles each example in Docker (using `Arduino.Dockerfile` and `IDF.Dockerfile`), uploads it to a
SparkFun Thing Plus - ESP32 WROOM (USB-C) with esptool, captures its serial output and checks it. Each example has a list of
lines that must appear (e.g. at least 20 `TOW:` lines in 30 seconds), lines that must not appear (crashes, `failed! Freezing`),
and its expected output rate. Missing position fixes, RTCM 1033 or RTK Fixed are reported as warnings, not failures. Where an
example waits for a key press (the datalogging and NTRIP examples), the script sends one.

```
pip install esptool pyserial
python Utils/test_examples.py                       # Both platforms, all examples
python Utils/test_examples.py --platform idf --examples PeriodicExample1_PVTGeodetic
python Utils/test_examples.py --list                # The examples and their checks
python Utils/test_examples.py --help
```

The Thing Plus port is detected automatically (CH340 or CP210x); use `--port COM7` if more than one is connected. The logs,
binaries, `summary.md` and `summary.json` are written to `test_logs/<date>_<time>/`. `--analyze test_logs/<date>_<time>`
re-checks the logs of an earlier run; `--skip-build --bin-dir <folder>` reuses its binaries.

NTRIPExample1 needs your WiFi and NTRIP caster credentials. Copy `test_secrets_template.h` (in the repo root) to `test_secrets.h`,
and enter your details in the copy (or use `--secrets <file>`). The script creates `test_secrets.h` from the template if it does
not exist. Don't enter your details in the template: it is committed. `test_secrets.h` is in `.gitignore` and `.dockerignore`. The script passes it to the
build with `docker build --secret`: the Dockerfile uses it in place of the example's `secrets.h` for the compile only, so the
example's own `secrets.h` keeps its placeholders and Docker does not store the file in the image. The compiled firmware does
contain the credentials, so don't share the binaries in `test_logs`. NTRIPExample1 is skipped if no credentials are found.
The two Dockerfiles work as before when no secret is given (e.g. from the `.bat` files). The script exits with 1 if any example fails, so it can be used in a script
or a self-hosted CI runner.


## Log file integrity checker: `GNSS_Log_Integrity_Checker.py`

Checks the integrity of a GNSS log file - e.g. one written by the datalogging examples - which can contain any mix of
u-blox UBX, Septentrio SBF, Unicore binary, Unicore ASCII, NMEA and RTCM v3. Every message's checksum / CRC is checked. When
sync is lost, the checker rewinds to the byte after the start of the failed message and searches from there, so a valid
message is never skipped. It reports the message types and totals for each protocol, and can write a repaired file which
contains only the valid messages. Based on `UBX_Integrity_Checker.py` from the SparkFun u-blox GNSS v4 library.

```
python GNSS_Log_Integrity_Checker.py pvt_log.sbf
python GNSS_Log_Integrity_Checker.py PVT_GEO.sbf -r PVT_GEO_repaired.sbf    # Also write a repaired file
python GNSS_Log_Integrity_Checker.py --help
```

Unicore ASCII (`#`) messages can have an 8-digit CRC-32 (e.g. `#VERSIONA`) or a 2-digit NMEA-style checksum (e.g. `#MODE`). The
Unicore UM980 includes the `#` or `$` in some 2-digit checksums - e.g. its `#MODE` messages and `$command,...,response: OK` replies -
so these are accepted with or without the start character, and counted in the report. Unicore abbreviated ASCII has no CRC, so it
cannot be checked.

## SBF ExtEvent plotter: `SBF_ExtEvent_Plotter.py`

Extracts every valid (CRC-checked) ExtEvent block (5924) from an SBF log, and plots the event timing as a scatter plot, saved as a
PDF: the event count on the Y axis, the event TOW (s) on the X axis. EventA and EventB have separate counts, each starting at zero.
Use it to check that each event occurs at a later TOW than the previous one (the points form a rising line), and to find any
events with a Do-Not-Use TOW or WNc.

```
python SBF_ExtEvent_Plotter.py events.sbf                   # Saves events_ExtEvent.pdf
python SBF_ExtEvent_Plotter.py events.sbf -o plot.pdf
```

Out-of-order events (not later than the previous event from the same source, compared by WNc and TOW, so the end-of-week TOW
roll-over is not reported) are plotted as orange diamonds. Do-Not-Use events cannot be placed on the TOW axis, so they are plotted
as red crosses at the TOW of the previous event from the same source. Both are also listed on the console, with the
full-resolution event times (TOW / 1000 + Offset - RxClkBias) of the out-of-order events. Needs matplotlib
(`pip install matplotlib`).
