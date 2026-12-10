# SparkFun Septentrio GNSS: Arduino Examples

These examples show the ways the library can read messages from a Septentrio mosaic GNSS module:

* **Polling**: the code asks the module for a block, and waits for it to arrive. For example `getPVTGeodetic()` or `getSBF("PVTGeodetic")`, which send `exeSBFOnce`; or `getNMEA("GGA")`, which sends `exeNMEAOnce`. The receiver replies at its next PVT epoch, so with the default 1Hz PVT rate a poll takes up to one second.
* **Periodic**: the module outputs the block in a Stream, at a set interval. The code checks whether a fresh block has arrived. For example `setAutoSBF("PVTGeodetic", SEPT_INTERVAL_SEC1)` then `getPVTGeodetic()`. The library allocates the Streams automatically, and never uses a Stream which is already in use.
* **Periodic with callback**: the module outputs the block in a Stream. The library calls your callback function when it arrives. For example `setAutoSBFcallbackPtr()`, `setAutoNMEAcallbackPtr()` or `setRTCMcallbackPtr()`. Call `checkSeptentrio()` and `checkCallbacks()` regularly in `loop()`.

Fields are read by name, exactly as in the Firmware Reference Guide:

* SBF: `getSBFfield()` / `getSbfMessageFieldCallback()` return an `sbfAnyType`, which converts to `double` or can be read as its true type (e.g. `.U4`). Blocks with sub-blocks (e.g. SatVisibility) use `getSBFsubBlockField()` / `getSbfMessageSubBlockFieldCallback()`.
* NMEA: `getNMEAfield()` / `getNmeaMessageFieldCallback()` return a `String`.
* RTCM: `getRtcmMessageFieldCallback()` returns an `rtcmAnyType`, holding the raw and scaled values. Data fields are named as in the RTCM standard, e.g. `DF003`.

Unless stated otherwise, the examples connect to the mosaic module using `Serial1` at 115200 baud (the mosaic COM port default), and print to `Serial` at 115200 baud. `begin()` sends the escape sequence (`SSSSSSSSSS`) and detects which mosaic connection (COM1, COM2...) it is connected to.

The receiver keeps its SBF and NMEA Stream settings when the microcontroller restarts. Each example calls `clearStreams()` straight after `begin()`, to remove any Streams left on its connection by a previous example. Comment that line out if you have set up Streams on that connection which you want to keep. Settings made with other commands (the PVT mode, the RTCM output, internal logging) are also kept by the receiver, until it is restarted.

## Polling

| Example | Block | Fields read |
| --- | --- | --- |
| PollingExample1_PVTGeodetic | SBF PVTGeodetic (4007) | `getPVTGeodetic()`, then the helper methods `getTOW()`, `getWNc()`, `getLatitude()`, `getLongitude()`, `getHeight()`, `getUndulation()` |
| PollingExample2_PVTCartesian | SBF PVTCartesian (4006) | `getPVTCartesian()`, then the helper methods `getTOWFromPVTCartesian()`, `getWNcFromPVTCartesian()`, `getECEFX()`, `getECEFY()`, `getECEFZ()`, `getUndulationFromPVTCartesian()`. `Mode` and `Error` are read by name with `getSBFfield()` |
| PollingExample3_ReceiverTime | SBF ReceiverTime (5914) | `getReceiverTime()`, then the helper methods `getTOWFromReceiverTime()`, `getWNcFromReceiverTime()`, `getYear()`, `getMonth()`, `getDay()`, `getHour()`, `getMinute()`, `getSecond()`, `getDateValid()`, `getTimeValid()` |

## Periodic

| Example | Block | Fields read |
| --- | --- | --- |
| PeriodicExample1_PVTGeodetic | SBF PVTGeodetic (4007), added to a Stream with `setAutoSBF("PVTGeodetic", SEPT_INTERVAL_SEC1)` | `getPVTGeodetic()` returns true when fresh data arrives: as PollingExample1 |
| PeriodicExample2_PVTCartesian | SBF PVTCartesian (4006), added to a Stream with `setAutoSBF("PVTCartesian", SEPT_INTERVAL_SEC1)` | `getPVTCartesian()` returns true when fresh data arrives: as PollingExample2 |
| PeriodicExample3_ReceiverTime | SBF ReceiverTime (5914), added to a Stream with `setAutoSBF("ReceiverTime", SEPT_INTERVAL_SEC1)` | `getReceiverTime()` returns true when fresh data arrives: as PollingExample3 |

## Periodic with callback

| Example | Message | Fields read |
| --- | --- | --- |
| CallbackExample1_NMEA_GGA | NMEA GGA, added to an NMEA Stream with `setAutoNMEAcallbackPtr("GGA", SEPT_INTERVAL_SEC1, &printGGA)` | `getNmeaMessageFieldCallback()`: `time`, `lat`, `NS`, `lon`, `EW`, `alt` |
| CallbackExample2_PVTGeodetic | SBF PVTGeodetic (4007), added to a Stream with `setAutoSBFcallbackPtr("PVTGeodetic", SEPT_INTERVAL_SEC1, &printPVT)` | `getSbfMessageFieldCallback()`: `TOW` (as `.U4`), `WNc`, `Mode`, `Error`, `Latitude`, `Longitude` (radians), `Height`, `Undulation` |
| CallbackExample3_RTCM3_1033 | RTCM3 1033, every 5 seconds: `setRTCMv3Interval("RTCM1033", 5.0)`, `setRTCMv3Output(nullptr, "RTCM1033")`, `setDataInOut(<Cd>, "", "+RTCMv3")`, `setRTCMcallbackPtr(1033, &printRTCM1033)`. Rover mode by default; set `useStaticMode` to `true` for Static (base) mode | `getRtcmMessageFieldCallback()`: `DF003`. `getRtcmMessageStringCallback()`: `DF030`, `DF033`, `DF230`, `DF232`. Each field is labelled with its description from `getRtcmDataFieldDescription()` |
| CallbackExample4_DualAntenna | AttEuler (5938), once per second: `setAutoSBFcallbackPtr("AttEuler", SEPT_INTERVAL_SEC1, &printAttitude)`. (OnChange would be the default PVT rate: 100 Hz on the P6). The receiver is configured with `setFrontendMode, DualAnt`, `setAttitudeOffset, 0.0, 0.0` and `setGNSSAttitude, MultiAntenna, Fixed`. If the receiver is not already in DualAnt mode, the configuration is saved to the boot configuration and the receiver is reset | `TOW`, `WNc`, `Mode` (as text), `Info`, `Heading`, `Pitch`, `Roll`. Also AuxAntPositions (5942): the Aux1 `DeltaEast`, `DeltaNorth`, `DeltaUp` relative to Main and the baseline length, read with `getSbfMessageSubBlockFieldCallback()`. Needs a dual-antenna mosaic-G5 P6 and two antennas |

## Datalogging

| Example | Message | Description |
| --- | --- | --- |
| DataloggingExample1_NMEA_GGA_Internal | NMEA GGA, logged to the mosaic's own SD card (DSK1) with `logNMEA("GGA", SEPT_INTERVAL_SEC1, true, SEPT_LOG_INTERNAL)` | The data is written to `gga_log.nma` by the receiver itself (`setInternalLogFileNaming()`, `startInternalLogging()`). The DiskStatus block (4059) is polled once per second to show the disk status and usage: `getSBFsubBlockCount()`, `getSBFsubBlockField()`. Press any key to stop logging |
| DataloggingExample2_NMEA_GGA_External | NMEA GGA, logged to an SD card on the microcontroller with `logNMEA("GGA", SEPT_INTERVAL_SEC1)` | Each GGA is copied into the library's file buffer (`setFileBufferSize()`), then written to `NMEA_GGA.txt` in blocks of 512 bytes (`fileBufferAvailable()`, `extractFileBufferData()`, `getMaxFileBufferAvail()`). Uses the microSD socket on the Thing Plus (CS GPIO5). Press any key to stop logging |
| DataloggingExample3_PVTGeodetic_Internal | SBF PVTGeodetic (4007), logged to the mosaic's own SD card (DSK1) with `logSBF("PVTGeodetic", SEPT_INTERVAL_SEC1, true, SEPT_LOG_INTERNAL)` | As DataloggingExample1, for SBF: the data is written to `pvt_log.sbf` (`startInternalLogging(true, false)`). Open the file with Septentrio's RxTools (e.g. SBF Converter) |
| DataloggingExample4_PVTGeodetic_External | SBF PVTGeodetic (4007), logged to an SD card on the microcontroller with `logSBF("PVTGeodetic", SEPT_INTERVAL_SEC1)` | As DataloggingExample2, for SBF: each complete block (header, data and CRC) is copied into the file buffer and written to `PVT_GEO.sbf`. Open the file with Septentrio's RxTools (e.g. SBF Converter) |
| DataloggingExample5_RTCM_for_PPP | RTCM v3 for Precise Point Positioning: MSM4 1074, 1084, 1094, 1104, 1114, 1124, 1134 and ephemerides 1019, 1020, 1042, 1046, every 30 seconds by default, logged to an SD card on the microcontroller: `setRTCMv3Interval("MSM4", 30.0)`, `setRTCMv3Output(nullptr, "RTCM1074+...")`, `setDataInOut(<Cd>, "", "+RTCMv3")`, `logRTCMv3(1074)` ... | As DataloggingExample2, for RTCM v3: each complete frame is copied into the file buffer and written to `PPP_RTCM.rtcm3`. Convert the file to RINEX (e.g. with RTKLIB convbin) for post-processing with NRCan CSRS-PPP. The antenna must be static |
| SundriesExample1_PPS2_EVENT | PPS2: `sendCommand("setPPS2Parameters, sec1, , , , , 100.0")` (1 Hz, 100 ms pulse). ExtEvent (5924), OnChange: `setAutoSBFcallbackPtr("ExtEvent", SEPT_INTERVAL_ONCHANGE, &printEvent)` | `TOW`, `WNc`, `Source` (EventA / EventB), `Polarity` (Rising Edge / Falling Edge) and the event time `TOW/1000 + Offset - RxClkBias` (s, with nanosecond resolution). Needs a mosaic-G5 (P3 or P6), with PPS2 connected to EVENTA or EVENTB |
| SundriesExample2_IM19_IMU | GNSS Flex Module - mosaic-G5 P3 with IM19. NTRIP corrections over WiFi (as NTRIPExample1) for RTK Fix. NMEA GGA, RMC and GST on COM1 every 200 ms (`setAutoNMEAcallbackPtr("GGA", SEPT_INTERVAL_MSEC200, &pushGGA)`, `setAutoNMEA("RMC" / "GST", ...)`, `setNMEATalkerID, GP`, `setNMEAPrecision, 3`) - COM1 TX also feeds the IM19 UART2. PPS1: `setPPSParameters, sec1, , , , , 100.0`. The IM19 is configured with AT commands on Serial2 (GPIO21 TX, GPIO22 RX: Flex Module RXD3 / TXD3) | The IM19 ASCII NAVI `$GPFMI` message: UTC, Lat, Lon, Hgt, Roll, Pitch, Yaw (as delivered) and the STATUS bit names (e.g. `FInitOk+PPSReady+SyncReady+GnssConnect`), with diagnostics. ESP32 only. Needs a Flex Module with IM19 and credentials in `secrets.h` |

## NTRIP

| Example | Description |
| --- | --- |
| NTRIPExample1_NTRIPClient | ESP32 only. Reads the WiFi and NTRIP caster credentials from `secrets.h`. A state machine connects to WiFi and to the caster (e.g. RTK2go), and pushes the RTCM corrections to the mosaic with `pushRawData()`. GGA is sent to the caster every 10 seconds, from a callback (`getNmeaMessageRawCallback()`). The PVTGeodetic `Latitude`, `Longitude`, `Mode` and `HAccuracy` are printed from a callback once per second. Press any key to disconnect from / reconnect to the caster. Take care not to commit your own credentials in `secrets.h` |
