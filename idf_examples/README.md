# SparkFun Septentrio GNSS: ESP-IDF Examples

These are ESP-IDF versions of the Arduino examples in the [examples](../examples) folder. Each one is a complete ESP-IDF project, with the application in `main/main.cpp`. The library is C++, so the examples are C++ too, with `extern "C" void app_main()`.

To build, flash and monitor an example:

```
cd idf_examples/PollingExample1_PVTGeodetic
idf.py set-target esp32
idf.py menuconfig    # Optional: "Example Configuration" sets the UART and GPIO pins
idf.py -p PORT flash monitor
```

Each example's `main/idf_component.yml` pulls in the library with `override_path: "../../../"`, so it builds against the library in this repository. (`override_path` is removed automatically when an example is downloaded from the ESP-IDF Component Registry.) Each example's `sdkconfig.defaults` sets `CONFIG_FREERTOS_HZ=1000`. This is recommended: it makes the library's short (1ms) delays true sleeps.

**Important:** ESP-IDF uses the directory name as the component name. The component is called `sparkfun_septentrio_gnss`, so the folder containing this repository must be called `sparkfun_septentrio_gnss` (all lower case) when you build these examples. Otherwise the build fails with: `Failed to resolve component 'sparkfun__sparkfun_septentrio_gnss' required by component 'main': unknown name`. If you cloned the repo or installed it with the Arduino Library Manager, the folder is called `SparkFun_Septentrio_GNSS`: clone it again into a folder with the lower-case name, or rename it. On Windows, renaming only the case takes two steps:

```
cd C:\Users\<you>\Documents\Arduino\libraries
Rename-Item SparkFun_Septentrio_GNSS sparkfun_septentrio_gnss_tmp
Rename-Item sparkfun_septentrio_gnss_tmp sparkfun_septentrio_gnss
```

The Arduino IDE does not mind the lower-case name. This only affects building the examples from this repository: when you add the component from the Component Registry (`idf.py add-dependency`), the Component Manager names the folder for you.

The examples show the ways the library can read messages from a Septentrio mosaic GNSS module: polling (`exeSBFOnce` / `exeNMEAOnce`), periodic (Streams), and periodic with callback. See the [Arduino examples README](../examples/README.md) for details. On ESP-IDF, NMEA fields are returned as a `std::string`: use `.c_str()` to print them with `printf`.

The user installs the UART driver (`uart_driver_install()`, `uart_param_config()`, `uart_set_pin()`) and passes the UART to `begin()`. Unless stated otherwise, the examples use UART1 at 115200 baud (the mosaic COM port default): TX GPIO 17, RX GPIO 16. These can be changed with `idf.py menuconfig` -> "Example Configuration". To print the library's debug messages on the console, uncomment `myGNSS.enableDebugging(SparkFun_Septentrio_GNSS::sfeStdout);`.

Like the Arduino examples, each example calls `clearStreams()` straight after `begin()`, to remove any Streams left on its connection by a previous example. The examples which do not block (periodic, callback, datalogging and NTRIP) call `vTaskDelay(pdMS_TO_TICKS(10))` in their main loop, to give the other tasks - and the task watchdog - a chance to run. The UART driver buffers the incoming data in the meantime. The examples which wait for a key press read the console with `fgetc(stdin)`, which does not block.

## Polling

| Example | Block | Fields read |
| --- | --- | --- |
| PollingExample1_PVTGeodetic | SBF PVTGeodetic (4007) | `getPVTGeodetic()`, then the helper methods `getTOW()`, `getWNc()`, `getLatitude()`, `getLongitude()`, `getHeight()`, `getUndulation()`. Prints once per second: the polling itself sets the pace |
| PollingExample2_PVTCartesian | SBF PVTCartesian (4006) | `getPVTCartesian()`, then the helper methods `getECEFX()`, `getECEFY()`, `getECEFZ()` etc. `Mode` and `Error` are read by name with `getSBFfield()` |
| PollingExample3_ReceiverTime | SBF ReceiverTime (5914) | `getReceiverTime()`, then the helper methods `getYear()`, `getMonth()`, `getDay()`, `getHour()`, `getMinute()`, `getSecond()` etc. |

## Periodic

| Example | Block | Fields read |
| --- | --- | --- |
| PeriodicExample1_PVTGeodetic | SBF PVTGeodetic (4007), `setAutoSBF("PVTGeodetic", SEPT_INTERVAL_SEC1)` | As PollingExample1 |
| PeriodicExample2_PVTCartesian | SBF PVTCartesian (4006), `setAutoSBF("PVTCartesian", SEPT_INTERVAL_SEC1)` | As PollingExample2 |
| PeriodicExample3_ReceiverTime | SBF ReceiverTime (5914), `setAutoSBF("ReceiverTime", SEPT_INTERVAL_SEC1)` | As PollingExample3 |

## Periodic with callback

| Example | Message | Fields read |
| --- | --- | --- |
| CallbackExample1_NMEA_GGA | NMEA GGA, `setAutoNMEAcallbackPtr()` | `time`, `lat`, `NS`, `lon`, `EW`, `alt` (as `std::string`) |
| CallbackExample2_PVTGeodetic | SBF PVTGeodetic (4007), `setAutoSBFcallbackPtr()` | `TOW`, `WNc`, `Mode`, `Error`, `Latitude`, `Longitude`, `Height`, `Undulation` |
| CallbackExample3_RTCM3_1033 | RTCM3 1033, every 5 seconds, `setRTCMcallbackPtr()` | `DF003`, `DF030`, `DF033`, `DF230`, `DF232`, labelled with `getRtcmDataFieldDescription()` |
| CallbackExample4_DualAntenna | AttEuler (5938) once per second, `setAutoSBFcallbackPtr()`. Dual-antenna attitude: `setFrontendMode, DualAnt`, `setAttitudeOffset, 0.0, 0.0`, `setGNSSAttitude, MultiAntenna, Fixed` | `TOW`, `WNc`, `Mode` (as text), `Info`, `Heading`, `Pitch`, `Roll`. Also AuxAntPositions (5942): the Aux1 baseline (East, North, Up and length). Needs a dual-antenna mosaic-G5 P6 and two antennas |

## Datalogging

| Example | Message | Description |
| --- | --- | --- |
| DataloggingExample1_NMEA_GGA_Internal | NMEA GGA, logged to the mosaic's own SD card (DSK1) | As the Arduino example |
| DataloggingExample2_NMEA_GGA_External | NMEA GGA, logged to an SD card on the ESP32 | The card is mounted with `esp_vfs_fat_sdspi_mount()`, using SPI. The default pins suit the microSD socket on the Thing Plus: MOSI GPIO23, MISO GPIO19, SCK GPIO18, CS GPIO5. Change them with `idf.py menuconfig` -> "Example Configuration". The file is `/sdcard/NMEA_GGA.TXT` |
| DataloggingExample3_PVTGeodetic_Internal | SBF PVTGeodetic (4007), logged to the mosaic's own SD card (DSK1) | As the Arduino example. The file is `pvt_log.sbf` |
| DataloggingExample4_PVTGeodetic_External | SBF PVTGeodetic (4007), logged to an SD card on the ESP32 | As DataloggingExample2. The file is `/sdcard/PVT_GEO.SBF` |
| DataloggingExample5_RTCM_for_PPP | RTCM v3 for Precise Point Positioning (MSM4 and ephemerides, every 30 seconds by default), logged to an SD card on the ESP32 | As DataloggingExample2. The file is `/sdcard/PPP_RTCM.rtcm3` (long file names are enabled in `sdkconfig.defaults`). Convert it to RINEX (e.g. with RTKLIB convbin) for NRCan CSRS-PPP |
| SundriesExample1_PPS2_EVENT | PPS2 at 1 Hz with a 100 ms pulse (`setPPS2Parameters`); ExtEvent (5924) OnChange, `setAutoSBFcallbackPtr()` | `TOW`, `WNc`, `Source`, `Polarity` and the event time `TOW/1000 + Offset - RxClkBias` (%.9f s). Needs a mosaic-G5 (P3 or P6), with PPS2 connected to EVENTA or EVENTB |
| SundriesExample2_IM19_IMU | GNSS Flex Module - mosaic-G5 P3 with IM19: NTRIP corrections (as NTRIPExample1), NMEA GGA / RMC / GST at 200 ms on COM1, PPS1, IM19 AT configuration on UART2 (GPIO21 TX, GPIO22 RX - set in menuconfig) | The IM19 `$GPFMI` message: UTC, Lat, Lon, Hgt, Roll, Pitch, Yaw and the STATUS bit names, with diagnostics. Needs a Flex Module with IM19 and credentials in `main/secrets.h` |

## NTRIP

| Example | Description |
| --- | --- |
| NTRIPExample1_NTRIPClient | As the Arduino example. Enter your WiFi and caster credentials in `main/secrets.h`. Uses the ESP-IDF WiFi station, lwIP sockets and mbedTLS base64 |
