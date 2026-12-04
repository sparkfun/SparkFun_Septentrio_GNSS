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

## Polling

| Example | Block | Fields read |
| --- | --- | --- |
| PollingExample1_PVTGeodetic | SBF PVTGeodetic (4007) | `getPVTGeodetic()`, then the helper methods `getTOW()`, `getWNc()`, `getLatitude()`, `getLongitude()`, `getHeight()`, `getUndulation()` |

## More examples

These examples are being written: PollingExample2_PVTCartesian, PollingExample3_ReceiverTime, PeriodicExample1_PVTGeodetic, PeriodicExample2_PVTCartesian, PeriodicExample3_ReceiverTime, CallbackExample1NMEA_GGA, CallbackExample2_PVTGeodetic, CallbackExample3_RTCM3_1033, DataloggingExample1_NMEA_GGA_Internal, DataloggingExample2_NMEA_GGA_External and NTRIPExample1_NTRIPClient.
