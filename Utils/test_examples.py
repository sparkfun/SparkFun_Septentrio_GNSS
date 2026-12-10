#!/usr/bin/env python3
"""
Automated hardware test for the SparkFun Septentrio GNSS library examples.

For each example (Arduino and / or ESP-IDF), this script:
  1. compiles it in Docker, using Arduino.Dockerfile or IDF.Dockerfile, and copies out the binaries
  2. uploads it to the SparkFun Thing Plus - ESP32 WROOM (USB-C) with esptool
  3. resets the ESP32 and captures its serial output for a set time, sending key presses where the example needs them
  4. analyzes the output: required lines, forbidden lines (crashes, failures) and the output rate

The logs, binaries and a summary (summary.md and summary.json) are written to test_logs/<date>_<time>/.

Requirements (on the host):
  Docker (Docker Desktop on Windows), and:  pip install esptool pyserial

Hardware:
  Thing Plus C connected by USB. The mosaic COM1 connected to the Thing Plus UART (GNSS TX to GPIO16; GNSS RX to GPIO17)
  A GNSS antenna with a clear view of the sky - otherwise the examples run, but report "No PVT solution"
  DataloggingExample1 and 3: an SD card in the mosaic breakout. DataloggingExample2 and 4: a microSD card in the Thing Plus
  CallbackExample4: a dual-antenna mosaic-G5 P6 with two antennas. Only tested when named with --examples
  NTRIPExample1: your WiFi and NTRIP caster credentials in test_secrets.h in the repo root (or use --secrets).
                 test_secrets.h is created from the committed template, test_secrets_template.h, if it does not exist. test_secrets.h is git-ignored and Docker-ignored: it is passed to the build with
                 docker build --secret, so it is not stored in the Docker image, and the example's secrets.h keeps its
                 placeholders. The example is skipped if no credentials are found.

Usage examples (run from anywhere):
  python Utils/test_examples.py                                   # Everything: both platforms, all examples
  python Utils/test_examples.py --platform arduino                # Arduino examples only
  python Utils/test_examples.py --examples PollingExample2_PVTCartesian PeriodicExample1_PVTGeodetic
  python Utils/test_examples.py --port COM7                       # Don't auto-detect the Thing Plus port
  python Utils/test_examples.py --skip-build --bin-dir test_logs/20261204_140000/bin   # Reuse binaries
  python Utils/test_examples.py --analyze test_logs/20261204_140000                    # Re-analyze existing logs
  python Utils/test_examples.py --secrets C:/private/ntrip.h      # Use credentials from another file
  python Utils/test_examples.py --verbose                         # Show all of the build / upload output
  python Utils/test_examples.py --list                            # List the examples and their checks
"""

import argparse
import datetime
import json
import os
import re
import shutil
import statistics
import subprocess
import sys
import time

REPO = os.path.abspath(os.path.join(os.path.dirname(__file__), '..'))
COMPONENT = 'sparkfun_septentrio_gnss'
BAUD = 115200

# =====================================================================================================================
# The examples, in the recommended test order, and what to check in their output
# =====================================================================================================================
#
# duration: seconds to capture, from reset
# actions:  [(seconds after reset, text to send)] - e.g. a key press to stop logging
# require:  [(regex, minimum count)] - the test fails if a pattern is seen fewer times
# warn:     [(regex, minimum count, hint)] - a warning (not a failure) if a pattern is seen fewer times
# cadence:  (regex, expected seconds between lines) - warn if the median interval is more than 25% out
# value:    (regex, description) - group(1) of the last match must be a number > 0
#
# Every example must print the banner and "Connected on". FORBIDDEN applies to every example.

BANNER = (r'SparkFun Septentrio GNSS Example', 1)
CONNECTED = (r'Connected on (COM|USB)\d', 1)

FORBIDDEN = [
    r'Guru Meditation',
    r'Backtrace:',
    r'abort\(\) was called',
    r'task_wdt',
    r'Brownout',
    r'failed! Freezing',
    r'configuration failed',
    r'Card failed',
    r'Failed to create',
    r'FAILED to push',
]

TOW = r'^TOW: \d+ WNc: \d+'
GEO_FIX = r'Lat: -?\d+\.\d{7} Long: -?\d+\.\d{7} Height: -?\d+\.\d{3} Undulation: -?\d+\.\d{3}'
CART_FIX = r'X: -?\d+\.\d{3} Y: -?\d+\.\d{3} Z: -?\d+\.\d{3} Undulation: -?\d+\.\d{3}'
TIME_OK = r'Date: \d{4}-\d{2}-\d{2} Time: \d{2}:\d{2}:\d{2}'
NO_FIX_HINT = 'no position solution: check the antenna has a clear view of the sky'

EXAMPLES = {
    'PollingExample1_PVTGeodetic': dict(
        duration=30, require=[(TOW, 20)], warn=[(GEO_FIX, 10, NO_FIX_HINT)], cadence=(TOW, 1.0)),
    'PollingExample2_PVTCartesian': dict(
        duration=30, require=[(TOW, 20)], warn=[(CART_FIX, 10, NO_FIX_HINT)], cadence=(TOW, 1.0)),
    'PollingExample3_ReceiverTime': dict(
        duration=30, require=[(TOW, 20)], warn=[(TIME_OK, 10, 'the UTC date / time is not valid yet')], cadence=(TOW, 1.0)),
    'PeriodicExample1_PVTGeodetic': dict(
        duration=30, require=[(TOW, 20)], warn=[(GEO_FIX, 10, NO_FIX_HINT)], cadence=(TOW, 1.0)),
    'PeriodicExample2_PVTCartesian': dict(
        duration=30, require=[(TOW, 20)], warn=[(CART_FIX, 10, NO_FIX_HINT)], cadence=(TOW, 1.0)),
    'PeriodicExample3_ReceiverTime': dict(
        duration=30, require=[(TOW, 20)], warn=[(TIME_OK, 10, 'the UTC date / time is not valid yet')], cadence=(TOW, 1.0)),
    'CallbackExample1_NMEA_GGA': dict(
        duration=30, require=[(r'^UTC time: \d{6}', 20)],
        warn=[(r'Lat: \d+\.\d+ [NS] Long: \d+\.\d{7} [EW] Alt: -?\d', 10, NO_FIX_HINT)], cadence=(r'^UTC time: ', 1.0)),
    'CallbackExample2_PVTGeodetic': dict(
        duration=30, require=[(TOW, 20)], warn=[(GEO_FIX, 10, NO_FIX_HINT)], cadence=(TOW, 1.0)),
    'CallbackExample3_RTCM3_1033': dict(
        duration=40, require=[(r'Waiting for RTCM 1033', 1)],
        warn=[(r'Reference Station ID \(DF003\): \d+', 4,
               'no RTCM 1033 received: try useStaticMode = true (Static / base mode)'),
              (r'Receiver Firmware Version \(DF230\): \S', 1, 'DF230 (firmware version) is empty')],
        cadence=(r'^RTCM 1033:', 5.0)),
    'CallbackExample4_DualAntenna': dict(
        # Needs a dual-antenna mosaic-G5 P6: only tested when named with --examples. The first run may reset the
        # receiver (setFrontendMode needs a reset), so allow time for that
        hardware='a dual-antenna mosaic-G5 P6 with two antennas',
        duration=60, require=[(r'^TOW: \d+ WNc: \d+ Mode: \d', 10)],
        warn=[(r'Mode: [1-4] ', 1, 'no attitude solution: are both antennas connected, with a clear view of the sky?'),
              (r'^Aux1 baseline: \d', 1, 'no Aux1 baseline (AuxAntPositions): is the Aux1 antenna connected?')],
        cadence=(r'^TOW: ', 1.0)),
    'DataloggingExample1_NMEA_GGA_Internal': dict(
        duration=40, actions=[(32, 'x')],
        # "writing" is the DISK_ACTIVITY bit: set for one second each time data is written. (On the mosaic-G5,
        # LOGGING_ENABLED - "file open" - was not seen while logging NMEA: the file may be closed between writes)
        require=[(r'Logging GGA to DSK1', 1), (r'^DSK1: mounted', 10), (r'^DSK1: mounted, writing', 10), (r'Logging stopped', 1)],
        warn=[(r'^DSK1: mounted.*Used: \d', 1, 'the disk usage was not reported')],
        cadence=(r'^DSK1: ', 1.0)),
    'DataloggingExample2_NMEA_GGA_External': dict(
        # Allow time for the GNSS to provide valid UTC time before logging starts
        duration=60, actions=[(50, 'x')],
        require=[(r'SD card initialized', 1), (r'ESP32 clock set to UTC', 1), (r'^Bytes written to SD: \d+', 20),
                 (r'Logging stopped\. \d+ bytes written', 1)],
        value=(r'Logging stopped\. (\d+) bytes written', 'bytes written to the SD card'),
        warn=[(r'Bytes written to SD: [1-9]', 1, 'no complete 512-byte block was written before the key press')],
        cadence=(r'^Bytes written to SD: ', 1.0)),
    'DataloggingExample3_PVTGeodetic_Internal': dict(
        duration=40, actions=[(32, 'x')],
        require=[(r'Logging PVTGeodetic to DSK1', 1), (r'^DSK1: mounted', 10), (r'^DSK1: mounted, writing', 10), (r'Logging stopped', 1)],
        warn=[(r'^DSK1: mounted.*Used: \d', 1, 'the disk usage was not reported')],
        cadence=(r'^DSK1: ', 1.0)),
    'DataloggingExample4_PVTGeodetic_External': dict(
        # Allow time for the GNSS to provide valid UTC time before logging starts
        duration=60, actions=[(50, 'x')],
        require=[(r'SD card initialized', 1), (r'ESP32 clock set to UTC', 1), (r'^Bytes written to SD: \d+', 20),
                 (r'Logging stopped\. \d+ bytes written', 1)],
        value=(r'Logging stopped\. (\d+) bytes written', 'bytes written to the SD card'),
        warn=[(r'Bytes written to SD: [1-9]', 1, 'no complete 512-byte block was written before the key press')],
        cadence=(r'^Bytes written to SD: ', 1.0)),
    'DataloggingExample5_RTCM_for_PPP': dict(
        # The RTCM messages are output every 30 seconds: run long enough for two MSM4 bursts
        duration=75, actions=[(70, 'x')],
        require=[(r'SD card initialized', 1), (r'ESP32 clock set to UTC', 1), (r'Logging RTCM to the SD card', 1), (r'^Bytes written to SD: \d+', 50),
                 (r'Logging stopped\. \d+ bytes written', 1)],
        value=(r'Logging stopped\. (\d+) bytes written', 'bytes written to the SD card'),
        warn=[(r'Bytes written to SD: [1-9]', 1, 'no complete 512-byte block was written: does the antenna see satellites?')],
        cadence=(r'^Bytes written to SD: ', 1.0)),
    'SundriesExample1_PPS2_EVENT': dict(
        # Needs a wire from PPS2 to EVENTA or EVENTB: only tested when named with --examples
        hardware='a mosaic-G5 with PPS2 connected to EVENTA or EVENTB',
        duration=30, require=[(r'Waiting for events', 1), (r'^TOW: \d+ WNc: \d+ Source: Event[AB] Polarity: Rising Edge', 10)],
        warn=[(r'Event time: \d+\.\d{9} s', 10, 'no valid event time: is there a PVT solution?')],
        cadence=(r'^TOW: ', 1.0)),
    'SundriesExample2_IM19_IMU': dict(
        # Needs a GNSS Flex Module (mosaic-G5 P3 with IM19), and NTRIP credentials: only tested when named with --examples
        hardware='a GNSS Flex Module - mosaic-G5 P3 with IM19 - wired to Serial2 / UART2',
        duration=180, actions=[(170, 'x')], needs_secrets=True,
        require=[(r'IM19 configured', 1), (r'WiFi connected with IP', 1), (r'Connected to the NTRIP caster!', 1),
                 (r'^UTC: \S* Lat: ', 50)],
        warn_if=[(r'IM19 diagnostic: checksum error', 'IM19 $GPFMI checksum errors'),
                 (r'^IM19: Error', 'the IM19 replied Error to a command')],
        warn=[(r'IM19: OK', 10, 'the IM19 did not reply OK to the commands: check the TXD3 / RXD3 wiring'),
              (r'SyncReady', 1, 'the IM19 is not synchronized with the PPS'),
              (r'FInitOk', 1, 'the IM19 filter did not initialize: RTK Fixed is needed - then rock the pole')]),
    'NTRIPExample1_NTRIPClient': dict(
        duration=180, actions=[(170, 'x')], needs_secrets=True,
        require=[(r'WiFi connected with IP', 1), (r'Connected to the NTRIP caster!', 1), (r'Pushed \d+ RTCM bytes', 20),
                 (r'Mode: \d+', 60), (r'Closing the connection to the NTRIP caster', 1)],
        warn_if=[(r'Connection dropped!|RTCM timeout!', 'the connection to the caster dropped or timed out'),
                 (r'is not available!', 'the mount point was not available: is its base online?')],
        warn=[(r'Pushing GGA to server: \$G.GGA', 5, 'no GGA was pushed to the caster'),
              (r'Mode: 5 \(RTK Float\)|Mode: 4 \(RTK Fixed\)', 1, 'RTK Float / Fixed was not reached'),
              (r'Mode: 4 \(RTK Fixed\)', 1, 'RTK Fixed was not reached')],
        cadence=(r'Mode: \d+', 1.0)),
}

PLATFORMS = ['arduino', 'idf']

# =====================================================================================================================


def log(msg):
    print(msg, flush=True)


QUIET = False           # --quiet: don't echo the example's serial output to the console
VERBOSE = False         # --verbose: echo every line of the build / upload output to the console
PROGRESS_INTERVAL = 10  # Otherwise: print the latest line every PROGRESS_INTERVAL seconds


def run(cmd, logfile=None, cwd=REPO):
    """Run a command. Write its output to logfile (if given), and show progress on the console. Return the exit code."""
    log('  $ ' + ' '.join(cmd))
    if logfile is None:
        return subprocess.call(cmd, cwd=cwd)
    log('    (output: %s)' % logfile)
    start = time.monotonic()
    last_progress = start
    with open(logfile, 'a', encoding='utf-8', errors='replace') as f:
        f.write('$ ' + ' '.join(cmd) + '\n')
        f.flush()
        p = subprocess.Popen(cmd, cwd=cwd, stdout=subprocess.PIPE, stderr=subprocess.STDOUT)
        for raw in p.stdout:
            line = raw.decode('utf-8', errors='replace')
            f.write(line)
            f.flush()
            line = line.strip()
            now = time.monotonic()
            if VERBOSE:
                log('    ' + line)
            elif line and (now - last_progress) >= PROGRESS_INTERVAL:
                log('    [%4.0f s] %s' % (now - start, line[:150]))
                last_progress = now
        code = p.wait()
        if code != 0 and not VERBOSE:  # Show the end of the output, to help find the error
            f.flush()
            with open(logfile, encoding='utf-8', errors='replace') as r:
                tail = r.readlines()[-15:]
            log('    Failed (exit code %d). The last lines of the output:' % code)
            for l in tail:
                log('    | ' + l.rstrip())
        return code


def bin_names(platform, example):
    """The binaries and their flash addresses, as written by build()"""
    if platform == 'arduino':
        p = 'Arduino_%s.ino' % example
        return [(0x1000, p + '.bootloader.bin'), (0x8000, p + '.partitions.bin'), (0xe000, p + '.boot_app0.bin'), (0x10000, p + '.bin')]
    p = 'IDF_%s' % example
    return [(0x1000, p + '.bootloader.bin'), (0x8000, p + '.partitions.bin'), (0x10000, p + '.bin')]


def build(platform, example, bindir, logfile, secrets=None):
    """Compile the example in Docker. Copy the binaries into bindir. Return True on success.
    secrets: a private secrets.h, passed to the build with --secret (it replaces the example's secrets.h)"""
    if platform == 'arduino':
        dockerfile, tag, cname = 'Arduino.Dockerfile', 'arduino_example_container', 'arduino_example_test'
        copies = [('/%s.ino.bin' % example, 'Arduino_%s.ino.bin' % example),
                  ('/%s.ino.elf' % example, 'Arduino_%s.ino.elf' % example),
                  ('/%s.ino.bootloader.bin' % example, 'Arduino_%s.ino.bootloader.bin' % example),
                  ('/%s.ino.partitions.bin' % example, 'Arduino_%s.ino.partitions.bin' % example),
                  ('/boot_app0.bin', 'Arduino_%s.ino.boot_app0.bin' % example)]
        args = ['--build-arg', 'EXAMPLE=' + example]
    else:
        dockerfile, tag, cname = 'IDF.Dockerfile', 'idf_example_container', 'idf_example_test'
        copies = [('/%s.bin' % example, 'IDF_%s.bin' % example),
                  ('/%s.elf' % example, 'IDF_%s.elf' % example),
                  ('/bootloader.bin', 'IDF_%s.bootloader.bin' % example),
                  ('/partition-table.bin', 'IDF_%s.partitions.bin' % example)]
        args = ['--build-arg', 'COMPONENT=' + COMPONENT, '--build-arg', 'EXAMPLE=' + example]

    if secrets:
        args += ['--secret', 'id=ntrip_secrets,src=' + os.path.abspath(secrets)]  # Only the path is logged, not the contents
    if run(['docker', 'build', '-f', dockerfile, '-t', tag, '--progress=plain', '--no-cache-filter', 'deployment'] + args + ['.'],
           logfile) != 0:
        return False
    subprocess.call(['docker', 'rm', '-f', cname], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)  # Remove any leftover
    if run(['docker', 'create', '--name=' + cname, tag + ':latest'], logfile) != 0:
        return False
    ok = True
    for src, dst in copies:
        ok &= run(['docker', 'cp', '%s:%s' % (cname, src), os.path.join(bindir, dst)], logfile) == 0
    run(['docker', 'container', 'rm', cname], logfile)
    return ok


def flash(platform, example, bindir, port, logfile):
    """Upload the binaries with esptool (the same settings as Flasher.bat). Return True on success"""
    cmd = [sys.executable, '-m', 'esptool', '--chip', 'esp32', '-p', port, '-b', '460800',
           '--before', 'default-reset', '--after', 'hard-reset', 'write-flash', '-z',
           '--flash-mode', 'dio', '--flash-size', 'detect', '--flash-freq', '80m']
    for addr, name in bin_names(platform, example):
        path = os.path.join(bindir, name)
        if not os.path.isfile(path):
            log('  Missing binary: ' + path)
            return False
        cmd += ['0x%x' % addr, path]
    return run(cmd, logfile) == 0


def capture(port, duration, actions, logfile):
    """Reset the ESP32 and record its output for duration seconds. Return [(seconds, line)]"""
    import serial  # pyserial

    ser = serial.Serial()
    ser.port = port
    ser.baudrate = BAUD
    ser.timeout = 0.05
    ser.dtr = False  # Thing Plus auto-reset: keep EN high and IO0 high while the port opens
    ser.rts = False
    ser.open()

    # Reset the ESP32 (RTS pulls EN low), so the log starts at boot
    ser.rts = True
    time.sleep(0.1)
    ser.rts = False
    ser.reset_input_buffer()

    lines = []
    pending = sorted(actions or [])
    buf = b''
    start = time.monotonic()
    with open(logfile, 'w', encoding='utf-8', errors='replace') as f:
        while True:
            now = time.monotonic() - start
            if now >= duration:
                break
            while pending and now >= pending[0][0]:
                t, text = pending.pop(0)
                ser.write(text.encode())
                note = '>>> sent %r' % text
                lines.append((now, note))
                f.write('[%8.3f] %s\n' % (now, note))
                log('  ' + note)
            data = ser.read(4096)
            if data:
                buf += data
                while b'\n' in buf:
                    raw, buf = buf.split(b'\n', 1)
                    line = raw.decode('utf-8', errors='replace').rstrip('\r')
                    t = time.monotonic() - start
                    lines.append((t, line))
                    f.write('[%8.3f] %s\n' % (t, line))
                    f.flush()
                    if not QUIET:
                        log('  | [%6.1f] %s' % (t, line))
        if buf:
            line = buf.decode('utf-8', errors='replace').rstrip('\r')
            lines.append((duration, line))
            f.write('[%8.3f] %s\n' % (duration, line))
    ser.close()
    return lines


def read_log(logfile):
    """Read a log written by capture()"""
    lines = []
    with open(logfile, encoding='utf-8', errors='replace') as f:
        for l in f:
            m = re.match(r'\[\s*([\d.]+)\] ?(.*)$', l.rstrip('\n'))
            if m:
                lines.append((float(m.group(1)), m.group(2)))
    return lines


def analyze(example, lines):
    """Check the output. Return (status, [messages]). status: PASS, WARN or FAIL"""
    cfg = EXAMPLES[example]
    fails, warns, info = [], [], []
    text = [l for _, l in lines]

    def count(pattern):
        r = re.compile(pattern)
        return sum(1 for l in text if r.search(l))

    for pattern, minimum in [BANNER, CONNECTED] + cfg.get('require', []):
        n = count(pattern)
        if n < minimum:
            fails.append('expected >= %d lines matching /%s/, got %d' % (minimum, pattern, n))
        else:
            info.append('%d x /%s/' % (n, pattern))

    for pattern in FORBIDDEN:
        hits = [l for l in text if re.search(pattern, l)]
        if hits:
            fails.append('forbidden /%s/: %s' % (pattern, hits[0].strip()[:120]))

    retries = count(r'not detected\. Retrying')
    if retries:
        warns.append('begin() needed %d retries' % retries)

    for pattern, hint in cfg.get('warn_if', []):
        n = count(pattern)
        if n:
            warns.append('%s (%d lines matching /%s/)' % (hint, n, pattern))

    for pattern, minimum, hint in cfg.get('warn', []):
        n = count(pattern)
        if n < minimum:
            warns.append('%s (%d lines matching /%s/)' % (hint, n, pattern))

    if 'cadence' in cfg:
        pattern, expected = cfg['cadence']
        r = re.compile(pattern)
        times = [t for t, l in lines if r.search(l)]
        if len(times) >= 3:
            intervals = [b - a for a, b in zip(times, times[1:])]
            med = statistics.median(intervals)
            info.append('median interval %.2f s (expected %.1f s); max %.2f s' % (med, expected, max(intervals)))
            if abs(med - expected) > 0.25 * expected:
                warns.append('median interval %.2f s, expected %.1f s' % (med, expected))

    if 'value' in cfg:
        pattern, desc = cfg['value']
        values = [re.search(pattern, l) for l in text]
        values = [int(m.group(1)) for m in values if m]
        if not values or values[-1] <= 0:
            fails.append('%s: expected > 0, got %s' % (desc, values[-1] if values else 'nothing'))
        else:
            info.append('%s: %d' % (desc, values[-1]))

    if example == 'NTRIPExample1_NTRIPClient':
        modes = [int(m.group(1)) for m in (re.search(r'Mode: (\d+)', l) for l in text) if m]
        if modes:
            names = {0: 'No PVT', 1: 'Stand-Alone', 2: 'Differential', 4: 'RTK Fixed', 5: 'RTK Float', 6: 'SBAS'}
            info.append('PVT modes seen: ' + ', '.join('%s x%d' % (names.get(m, str(m)), modes.count(m)) for m in sorted(set(modes))))
            fixed = [t for t, l in lines if 'Mode: 4 (RTK Fixed)' in l]
            if fixed:
                info.append('first RTK Fixed at %.0f s' % fixed[0])

    status = 'FAIL' if fails else ('WARN' if warns else 'PASS')
    return status, fails + warns + info


PLACEHOLDERS = ('"yourSSID"', '"yourPassword"', '"yourMountPoint"', 'myEmail@test.com')


def has_credentials(path):
    """True if path is a secrets.h which no longer contains any of the placeholders"""
    try:
        s = open(path, encoding='utf-8', errors='replace').read()
    except OSError:
        return False
    return not any(p in s for p in PLACEHOLDERS)


def find_secrets(platform, example, secrets_file):
    """Decide where the NTRIP credentials come from.
    Return (ok, secrets_to_pass, message). secrets_to_pass is the private file to pass with --secret, or None"""
    template = os.path.join(REPO, 'test_secrets_template.h')
    if secrets_file and not os.path.isfile(secrets_file) and os.path.isfile(template):
        shutil.copyfile(template, secrets_file)  # Create the private copy, ready to edit
        return False, None, 'created %s from test_secrets_template.h: enter your WiFi and caster details in it' % secrets_file
    if secrets_file and os.path.isfile(secrets_file):
        if has_credentials(secrets_file):
            return True, secrets_file, 'using the credentials in ' + secrets_file
        return False, None, secrets_file + ' still contains placeholder credentials: enter your WiFi and caster details in it'
    in_repo = os.path.join(REPO, 'examples', example, 'secrets.h') if platform == 'arduino' else \
        os.path.join(REPO, 'idf_examples', example, 'main', 'secrets.h')
    if has_credentials(in_repo):  # The example's own secrets.h has been edited
        return True, None, 'using the credentials in the example\'s own secrets.h (take care not to commit it!)'
    return False, None, 'no credentials: copy test_secrets_template.h to %s and enter your WiFi and caster details' % secrets_file


def find_port():
    """Find the Thing Plus C: a CH340 (VID 0x1A86) or CP210x (VID 0x10C4) USB-serial port"""
    from serial.tools import list_ports
    candidates = [p for p in list_ports.comports() if p.vid in (0x1A86, 0x10C4)]
    if len(candidates) == 1:
        return candidates[0].device
    if not candidates:
        sys.exit('Could not find the Thing Plus C serial port. Use --port. Ports: ' +
                 ', '.join('%s (%s)' % (p.device, p.description) for p in list_ports.comports()))
    ch340 = [p for p in candidates if p.vid == 0x1A86]  # The Thing Plus C uses a CH340C
    if len(ch340) == 1:
        return ch340[0].device
    sys.exit('More than one possible Thing Plus C port. Use --port. Candidates: ' +
             ', '.join('%s (%s)' % (p.device, p.description) for p in candidates))


def write_summary(outdir, results):
    with open(os.path.join(outdir, 'summary.json'), 'w') as f:
        json.dump(results, f, indent=2)
    with open(os.path.join(outdir, 'summary.md'), 'w') as f:
        f.write('# Example test results: %s\n\n' % os.path.basename(outdir))
        f.write('| Platform | Example | Result | Details |\n| --- | --- | --- | --- |\n')
        for r in results:
            details = '<br>'.join(m.replace('|', '\\|') for m in r['messages'])
            f.write('| %s | %s | **%s** | %s |\n' % (r['platform'], r['example'], r['status'], details))


def main():
    ap = argparse.ArgumentParser(description='Compile, upload and test the library examples on a Thing Plus C',
                                 formatter_class=argparse.RawDescriptionHelpFormatter, epilog=__doc__.split('Usage examples')[1])
    ap.add_argument('--platform', choices=PLATFORMS + ['both'], default='both')
    ap.add_argument('--examples', nargs='+', metavar='NAME', help='Examples to test (default: all)')
    ap.add_argument('--port', help='The Thing Plus serial port (default: auto-detect)')
    ap.add_argument('--skip-build', action='store_true', help="Don't compile: use the binaries in --bin-dir")
    ap.add_argument('--bin-dir', help='Where the binaries are (default: test_logs/<run>/bin)')
    ap.add_argument('--skip-flash', action='store_true', help="Don't upload: test whatever is running")
    ap.add_argument('--build-only', action='store_true', help='Only compile the examples')
    ap.add_argument('--duration', type=float, help='Override the capture time (seconds) for every example')
    ap.add_argument('--analyze', metavar='RUN_DIR', help='Re-analyze the logs of an earlier run')
    ap.add_argument('--secrets', default=os.path.join(REPO, 'test_secrets.h'),
                    help='A private copy of secrets.h, with your NTRIP credentials (default: test_secrets.h in the repo root)')
    ap.add_argument('--verbose', action='store_true', help='Show all of the build and upload output on the console')
    ap.add_argument('--quiet', action='store_true', help="Don't show the example's serial output on the console while capturing")
    ap.add_argument('--list', action='store_true', help='List the examples and their checks')
    a = ap.parse_args()
    global VERBOSE, QUIET
    VERBOSE = a.verbose
    QUIET = a.quiet

    if a.list:
        for name, cfg in EXAMPLES.items():
            log('%s: %ds%s%s' % (name, cfg['duration'], '  (needs NTRIP credentials: test_secrets.h)' if cfg.get('needs_secrets') else '',
                                 '  (needs %s: only tested when named with --examples)' % cfg['hardware'] if cfg.get('hardware') else ''))
            for p, n in cfg.get('require', []):
                log('    require >= %d  /%s/' % (n, p))
            for p, n, h in cfg.get('warn', []):
                log('    warn if < %d  /%s/' % (n, p))
        return 0

    platforms = PLATFORMS if a.platform == 'both' else [a.platform]
    # Examples which need special hardware are only tested when named with --examples
    examples = a.examples or [e for e in EXAMPLES if not EXAMPLES[e].get('hardware')]
    for e in examples:
        if e not in EXAMPLES:
            sys.exit('Unknown example: %s. Use --list' % e)

    if a.analyze:
        results = []
        for platform in platforms:
            for example in examples:
                path = os.path.join(a.analyze, '%s_%s.log' % (platform, example))
                if os.path.isfile(path):
                    status, msgs = analyze(example, read_log(path))
                    results.append(dict(platform=platform, example=example, status=status, messages=msgs))
                    log('%-8s %-40s %s' % (platform, example, status))
                    for m in msgs:
                        log('    ' + m)
        write_summary(a.analyze, results)
        return 1 if any(r['status'] == 'FAIL' for r in results) else 0

    outdir = os.path.join(REPO, 'test_logs', datetime.datetime.now().strftime('%Y%m%d_%H%M%S'))
    bindir = a.bin_dir or os.path.join(outdir, 'bin')
    os.makedirs(bindir, exist_ok=True)
    log('Results: ' + outdir)

    if a.skip_build and not a.bin_dir and not a.skip_flash:
        sys.exit('--skip-build needs --bin-dir: the folder containing the binaries from an earlier run')

    port = None
    if not a.build_only:
        try:
            import serial  # noqa: F401
            if not a.skip_flash:
                import esptool  # noqa: F401
        except ImportError as err:
            sys.exit('%s. Please: pip install esptool pyserial' % err)
        port = a.port or find_port()
        log('Thing Plus C port: ' + port)

    results = []
    for platform in platforms:
        for example in examples:
            cfg = EXAMPLES[example]
            tag = '%s_%s' % (platform, example)
            log('\n=== %s / %s' % (platform, example))
            result = dict(platform=platform, example=example, status='', messages=[])
            results.append(result)

            secrets = None
            if cfg.get('needs_secrets'):
                ok, secrets, msg = find_secrets(platform, example, a.secrets)
                if not ok and not a.build_only:
                    result.update(status='SKIP', messages=[msg])
                    log('  SKIP: ' + msg)
                    continue
                log('  ' + msg)

            buildlog = os.path.join(outdir, tag + '_build.log')
            if not a.skip_build:
                t0 = time.monotonic()
                if not build(platform, example, bindir, buildlog, secrets):
                    result.update(status='FAIL', messages=['compile failed: see ' + os.path.basename(buildlog)])
                    log('  FAIL: compile. See ' + buildlog)
                    continue
                log('  Compiled in %.0f s' % (time.monotonic() - t0))
            if a.build_only:
                result.update(status='BUILT')
                continue

            if not a.skip_flash:
                if not flash(platform, example, bindir, port, buildlog):
                    result.update(status='FAIL', messages=['upload failed: see ' + os.path.basename(buildlog)])
                    log('  FAIL: upload. See ' + buildlog)
                    continue
                time.sleep(1.0)  # Let the USB-serial port settle after esptool closes it

            duration = a.duration or cfg['duration']
            actions = [(t, k) for t, k in cfg.get('actions', []) if t < duration]
            log('  Capturing for %.0f s...' % duration)
            lines = capture(port, duration, actions, os.path.join(outdir, tag + '.log'))
            status, msgs = analyze(example, lines)
            result.update(status=status, messages=msgs)
            log('  %s' % status)
            for m in msgs:
                log('    ' + m)

    write_summary(outdir, results)
    log('\n=== Summary')
    for r in results:
        log('%-8s %-40s %s' % (r['platform'], r['example'], r['status']))
    log('\nDetails: ' + os.path.join(outdir, 'summary.md'))
    return 1 if any(r['status'] == 'FAIL' for r in results) else 0


if __name__ == '__main__':
    sys.exit(main())
