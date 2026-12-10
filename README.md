# SparkFun Septentrio GNSS Library

An Arduino and ESP-IDF library for the Septentrio **mosaic** family of GNSS modules - primarily the **mosaic-G5** - using the
Septentrio Binary Format (SBF), NMEA 0183 and RTCM v3, over a UART (Serial) connection.

<table class="table table-hover table-striped table-bordered">
  <tr align="center">
   <td><a href="https://www.sparkfun.com/sparkfun-allband-gnss-rtk-breakout-mosaic-g5-p3.html"><img src="https://raw.githubusercontent.com/sparkfun/SparkFun_Septentrio_GNSS/main/img/29208-mosaic-G5-P3.jpg"></a></td>
   <td><a href="https://www.sparkfun.com/sparkfun-triband-gnss-rtk-breakout-mosaic-x5.html"><img src="https://raw.githubusercontent.com/sparkfun/SparkFun_Septentrio_GNSS/main/img/23088-mosaic-X5.jpg"></a></td>
   <td><a href="https://www.sparkfun.com/sparkfun-timing-gnss-breakout-mosaic-t.html"><img src="https://raw.githubusercontent.com/sparkfun/SparkFun_Septentrio_GNSS/main/img/28731-mosaic-T.png"></a></td>
  </tr>
  <tr align="center">
    <td><a href="https://www.sparkfun.com/sparkfun-allband-gnss-rtk-breakout-mosaic-g5-p3.html">SparkFun Allband GNSS RTK Breakout - mosaic-G5 P3 (GPS-29208)</a></td>
    <td><a href="https://www.sparkfun.com/sparkfun-triband-gnss-rtk-breakout-mosaic-x5.html">SparkFun Triband GNSS RTK Breakout - mosaic-X5 (GPS-23088)</a></td>
    <td><a href="https://www.sparkfun.com/sparkfun-timing-gnss-breakout-mosaic-t.html">SparkFun Timing GNSS Breakout - mosaic-T (GPS-28731)</a></td>
  </tr>
</table>

![GitHub License](https://img.shields.io/github/license/sparkfun/SparkFun_Septentrio_GNSS)
![Release](https://img.shields.io/github/v/release/sparkfun/SparkFun_Septentrio_GNSS)
![Release Date](https://img.shields.io/github/release-date/sparkfun/SparkFun_Septentrio_GNSS)
![Documentation - build](https://img.shields.io/github/actions/workflow/status/sparkfun/SparkFun_Septentrio_GNSS/build-deploy-ghpages.yml?label=doc%20build)
[![Compile Test](https://github.com/sparkfun/SparkFun_Septentrio_GNSS/actions/workflows/compile-sketch.yml/badge.svg)](https://github.com/sparkfun/SparkFun_Septentrio_GNSS/actions/workflows/compile-sketch.yml)
[![IDF Compile Test](https://github.com/sparkfun/SparkFun_Septentrio_GNSS/actions/workflows/compile-idf-example.yml/badge.svg)](https://github.com/sparkfun/SparkFun_Septentrio_GNSS/actions/workflows/compile-idf-example.yml)
![GitHub issues](https://img.shields.io/github/issues/sparkfun/SparkFun_Septentrio_GNSS)

## Arduino and ESP-IDF

This library is compatible with both the Arduino IDE and the Espressif ESP-IDF (v5.3 or later).
[**examples**](examples) contains the Arduino examples; [**idf_examples**](idf_examples) contains the ESP-IDF examples.

The library uses its own namespace, `SparkFun_Septentrio_GNSS`, so it can be used in the same sketch as the SparkFun u-blox GNSS v4,
SSD168x and Iridium 9604 libraries. The main class, `SFE_SEPTENTRIO_GNSS`, is also available outside the namespace.

The ESP8266 is not supported. The ESP8266 core keeps all constant data in RAM, and the library's SBF and RTCM tables do not fit
in its 80 kB of data RAM. We recommend an ESP32 - e.g. the SparkFun Thing Plus - ESP32 WROOM (USB-C) used by the examples.

## Overview

```c++
#include <SparkFun_Septentrio_GNSS.h>

SFE_SEPTENTRIO_GNSS myGNSS;

void setup()
{
  Serial1.begin(115200);
  myGNSS.begin(Serial1); // Detects which mosaic connection (COM1, COM2...) we are on
}

void loop()
{
  if (myGNSS.getPVTGeodetic()) // Poll the PVTGeodetic block (4007)
  {
    double lat = myGNSS.getLatitude(); // degrees
    double lon = myGNSS.getLongitude();
  }
}
```

### SBF blocks

Every SBF block supported by the mosaic-G5 and mosaic-X5 (124 blocks: all of the blocks in Appendix B of both Firmware Reference
Guides) has its own header in [src/sbfBlocks](src/sbfBlocks), e.g. `sbfPVTGeodetic.h`. Each header contains the block's field table:
the field names, types and offsets are exactly as in the Reference Guide. Fields are read **by name**:

```c++
sbfAnyType value;
myGNSS.getSBFfield("PVTGeodetic", "HAccuracy", &value); // value converts implicitly to double
```

Blocks with sub-blocks (e.g. SatVisibility, MeasEpoch, ChannelStatus) are fully supported, including nested sub-blocks:
`getSBFsubBlockCount`, `getSBFsubBlockField`, `getSBFnestedSubBlockCount`, `getSBFnestedSubBlockField`.

### Polling and Periodic messages

Septentrio receivers output SBF blocks and NMEA sentences in **Streams**: each of the ten SBF Streams (and each of the ten NMEA
Streams) has one connection descriptor (e.g. COM1), one interval (e.g. sec1) and a list of blocks. A block can also be output once,
with `exeSBFOnce`.

* **Polling** (blocking): `getSBF("PVTGeodetic")` - or the helper `getPVTGeodetic()` - sends `exeSBFOnce` and waits for the block.
* **Periodic** (non-blocking): `setAutoSBF("PVTGeodetic", SEPT_INTERVAL_SEC1)` adds the block to a Stream on our connection.
  `getPVTGeodetic()` then returns true each time fresh data arrives. Add a callback with `setAutoSBFcallbackPtr`.

The library allocates the Streams automatically: a block joins an existing Stream with the same connection and interval, or takes a free
Stream. At `begin()`, the library reads the current Stream configuration, so it never overwrites a Stream set up by you - e.g. for logging
to the internal disk. The raw `setSBFOutput` and `setNMEAOutput` methods are available for complete control.

The receiver keeps its Streams when the microcontroller restarts, so a Stream the library allocated before a restart looks like one of
yours afterwards. `clearStreams()` removes every Stream on our connection (`clearStreams("DSK1")` does the same for the internal disk).
The examples call it straight after `begin()`, so that each one starts from a clean slate.

NMEA works the same way: `getNMEA("GGA")`, `setAutoNMEA("GGA", SEPT_INTERVAL_SEC1)`, `setAutoNMEAcallbackPtr`, with fields read by name.

### RTCM v3

RTCM output is configured with `setRTCMv3Output`, `setRTCMv3Interval` and `setDataInOut`. Every RTCM message is CRC-checked and can be passed to
`processRTCM`, the RTCM buffer and the logging buffer. Callbacks can be registered for any of the 134 standard and MSM message types,
and their data fields (e.g. DF003) read by name. Character fields (e.g. DF030, the antenna descriptor) are read as a complete string with
`getRtcmMessageStringCallback`. `getRtcmDataFieldDescription("DF011")` returns the field's text description: "GPS L1 Pseudorange".
The RTCM data field definitions and message layouts are generated from
[pyrtcm](https://github.com/semuconsulting/pyrtcm) (BSD 3-Clause License) - see [Utils](Utils).

### Datalogging

The same methods log to the module's internal disk (DSK1) or to external storage connected to the microcontroller:

```c++
myGNSS.logSBF("PVTGeodetic", SEPT_INTERVAL_SEC1, true, SEPT_LOG_INTERNAL); // A DSK1 Stream
myGNSS.startInternalLogging();

myGNSS.logNMEA("GGA", SEPT_INTERVAL_SEC1, true, SEPT_LOG_EXTERNAL); // Copied into the file buffer
// ... fileBufferAvailable(), extractFileBufferData() ...
```

`logRTCMv3` adds RTCM messages to the file buffer. (The mosaic receivers do not support RTCM output to DSK1.)

### Memory

One object for every SBF block, NMEA sentence and RTCM message is created when `SFE_SEPTENTRIO_GNSS` is constructed - about 20 kB of
RAM on ESP32 with everything included. (The storage for the message data is only allocated when a message is actually used.)
Groups of messages can be excluded at compile time to save memory - e.g. the blocks which are only supported by the other mosaic
receiver, the raw navigation blocks, or all RTCM classes. See [src/septentrio_config.h](src/septentrio_config.h). With ESP-IDF, use
`idf.py menuconfig` -> Component config -> SparkFun Septentrio GNSS. The RTCM data field descriptions take about 12 kB of program memory:
define `SFE_SEPTENTRIO_GNSS_EXCLUDE_RTCM_DESCRIPTIONS` to leave them out.

## Repository Contents

* **/examples** - Arduino examples
* **/idf_examples** - ESP-IDF examples
* **/src** - Source files for the library (.cpp, .h)
* **/test** - Desktop unit tests
* **/Utils** - The SBF and RTCM code generators
* **keywords.txt** - Keywords from this library that will be highlighted in the Arduino IDE
* **library.properties** - General library properties for the Arduino package manager
* **idf_component.yml**, **CMakeLists.txt**, **Kconfig** - ESP-IDF component files

## License Information

This product is _**open source**_!

Please use, reuse, and modify these files as you see fit. Please maintain attribution to SparkFun Electronics and release anything derivative under the same license.

The RTCM data field definitions and message layouts are derived from pyrtcm, Copyright (c) 2020, semuadmin (Steve Smith), BSD 3-Clause License.

Distributed as-is; no warranty is given.

- Your friends at SparkFun.
