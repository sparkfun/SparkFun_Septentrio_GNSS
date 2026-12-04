# Desktop unit tests

These tests build the library natively (`SFE_SEPTENTRIO_GNSS_NATIVE`) with g++ - no hardware required.

* `test_sbf_blocks` - every SBF block table; field extraction from headers, sub-blocks, nested sub-blocks, strings and arrays
* `test_receiver_sim` - the complete library talking to a simulated mosaic receiver: begin, Cd detection, polling, Stream allocation, periodic data, callbacks, interleaved SBF / NMEA / RTCM / command replies, CRC failures, external and internal logging
* `test_rtcm_xval` + `rtcm_xval.py` - cross-validates the RTCM decoder against pyrtcm, using pyrtcm's own sample data
* `test_fuzz`, `test_fuzz_rtcm` - robustness: random data, built with the address and undefined-behaviour sanitizers

Run them all with `make`.
