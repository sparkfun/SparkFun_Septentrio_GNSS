/**
 * @date 2026
 * @copyright Copyright (c) 2026, SparkFun Electronics Inc. This project is released under the MIT License.
 *
 * SPDX-License-Identifier: MIT
 *
 * Please see LICENSE.md for more details
 *
 * An Arduino and ESP-IDF Library which allows you to communicate with Septentrio mosaic GNSS modules
 * using SBF, NMEA and RTCM.
 *
 * SparkFun sells these at its website: www.sparkfun.com
 * Do you like this library? Help support SparkFun. Buy a board!
 * SparkFun Allband GNSS RTK Breakout - mosaic-G5 P3 (GPS-29208): https://www.sparkfun.com/sparkfun-allband-gnss-rtk-breakout-mosaic-g5-p3.html
 * SparkFun Triband GNSS RTK Breakout - mosaic-X5 (GPS-23088): https://www.sparkfun.com/sparkfun-triband-gnss-rtk-breakout-mosaic-x5.html
 * SparkFun Timing GNSS Breakout - mosaic-T (GPS-28731): https://www.sparkfun.com/sparkfun-timing-gnss-breakout-mosaic-t.html
 *
 * https://github.com/sparkfun/SparkFun_Septentrio_GNSS
 *
 * @file septentrio_config.h
 *
 * Compile-time configuration: exclude groups of message classes to save RAM and program memory.
 *
 * Every SBF block, NMEA sentence and RTCM message has its own class, and one object of each class is created when
 * SFE_SEPTENTRIO_GNSS is constructed (about 20 kB of RAM on ESP32 with everything included). The storage for the
 * message data is only allocated when a message is actually used.
 *
 * Excluded SBF blocks are still received, CRC-checked and echoed to the SBF output port - but they cannot be polled,
 * made periodic, logged, or have their fields read. Excluded RTCM messages are still CRC-checked, logged,
 * buffered and passed to processRTCM - but their fields cannot be read and they cannot have callbacks.
 *
 *   Arduino:   uncomment the lines below (the Arduino IDE cannot pass #defines from a sketch to a library), or add
 *              -DSFE_SEPTENTRIO_GNSS_EXCLUDE_... to the build flags (PlatformIO: build_flags)
 *   ESP-IDF:   idf.py menuconfig -> Component config -> SparkFun Septentrio GNSS
 */

#pragma once

#if defined(ESP_PLATFORM) && !defined(ARDUINO)
#include "sdkconfig.h"
#endif

// SBF measurement blocks (MeasEpoch, MeasExtra, Meas3*, EndOfMeas)
// #define SFE_SEPTENTRIO_GNSS_EXCLUDE_SBF_MEASUREMENT

// SBF navigation page blocks (GPSRawCA, GALRawINAV, ... - the raw navigation bits)
// #define SFE_SEPTENTRIO_GNSS_EXCLUDE_SBF_RAW_NAV

// SBF decoded navigation message blocks (GPSNav, GALNav, ... GEO* - ephemerides, almanacs, ionosphere, UTC)
// #define SFE_SEPTENTRIO_GNSS_EXCLUDE_SBF_DECODED_NAV

// SBF position, velocity and time blocks (PVTGeodetic, PVTCartesian, DOP, ...). The PVT helper methods need these
// #define SFE_SEPTENTRIO_GNSS_EXCLUDE_SBF_PVT

// SBF attitude blocks (AttEuler, AttCovEuler, ...)
// #define SFE_SEPTENTRIO_GNSS_EXCLUDE_SBF_ATTITUDE

// SBF receiver time blocks (ReceiverTime, xPPSOffset). The time helper methods need these
// #define SFE_SEPTENTRIO_GNSS_EXCLUDE_SBF_TIME

// SBF external event blocks (ExtEvent, ExtEventPVTGeodetic, ...)
// #define SFE_SEPTENTRIO_GNSS_EXCLUDE_SBF_EXTERNAL_EVENT

// SBF correction blocks (DiffCorrIn, BaseStation, ...)
// #define SFE_SEPTENTRIO_GNSS_EXCLUDE_SBF_CORRECTION

// SBF L-band demodulator blocks (LBandTrackerStatus, LBandRaw, ...)
// #define SFE_SEPTENTRIO_GNSS_EXCLUDE_SBF_LBAND

// SBF status blocks (ReceiverStatus, ChannelStatus, SatVisibility, ...)
// #define SFE_SEPTENTRIO_GNSS_EXCLUDE_SBF_STATUS

// SBF miscellaneous blocks (ReceiverSetup, RxMessage, Commands, Comment, ...)
// #define SFE_SEPTENTRIO_GNSS_EXCLUDE_SBF_MISC

// SBF blocks supported only by the mosaic-X5 (exclude these if you use the mosaic-G5)
// #define SFE_SEPTENTRIO_GNSS_EXCLUDE_SBF_X5_ONLY

// SBF blocks supported only by the mosaic-G5 (exclude these if you use the mosaic-X5)
// #define SFE_SEPTENTRIO_GNSS_EXCLUDE_SBF_G5_ONLY

// RTCM MSM message classes (1071-1137)
// #define SFE_SEPTENTRIO_GNSS_EXCLUDE_RTCM_MSM

// RTCM SSR message classes (1057-1068, 1240-1264)
// #define SFE_SEPTENTRIO_GNSS_EXCLUDE_RTCM_SSR

// All RTCM message classes. RTCM data is still CRC-checked, logged and passed to processRTCM, but fields cannot be read by name
// #define SFE_SEPTENTRIO_GNSS_EXCLUDE_RTCM_CLASSES

// The RTCM data field text descriptions (e.g. "GPS L1 Pseudorange" for DF011): about 12 kB of program memory.
// getRtcmDataFieldDescription() then returns an empty string
// #define SFE_SEPTENTRIO_GNSS_EXCLUDE_RTCM_DESCRIPTIONS

// ESP-IDF: map the menuconfig (Kconfig) options onto the macros above
#if defined(CONFIG_SFE_SEPTENTRIO_GNSS_EXCLUDE_SBF_MEASUREMENT) && !defined(SFE_SEPTENTRIO_GNSS_EXCLUDE_SBF_MEASUREMENT)
#define SFE_SEPTENTRIO_GNSS_EXCLUDE_SBF_MEASUREMENT
#endif
#if defined(CONFIG_SFE_SEPTENTRIO_GNSS_EXCLUDE_SBF_RAW_NAV) && !defined(SFE_SEPTENTRIO_GNSS_EXCLUDE_SBF_RAW_NAV)
#define SFE_SEPTENTRIO_GNSS_EXCLUDE_SBF_RAW_NAV
#endif
#if defined(CONFIG_SFE_SEPTENTRIO_GNSS_EXCLUDE_SBF_DECODED_NAV) && !defined(SFE_SEPTENTRIO_GNSS_EXCLUDE_SBF_DECODED_NAV)
#define SFE_SEPTENTRIO_GNSS_EXCLUDE_SBF_DECODED_NAV
#endif
#if defined(CONFIG_SFE_SEPTENTRIO_GNSS_EXCLUDE_SBF_PVT) && !defined(SFE_SEPTENTRIO_GNSS_EXCLUDE_SBF_PVT)
#define SFE_SEPTENTRIO_GNSS_EXCLUDE_SBF_PVT
#endif
#if defined(CONFIG_SFE_SEPTENTRIO_GNSS_EXCLUDE_SBF_ATTITUDE) && !defined(SFE_SEPTENTRIO_GNSS_EXCLUDE_SBF_ATTITUDE)
#define SFE_SEPTENTRIO_GNSS_EXCLUDE_SBF_ATTITUDE
#endif
#if defined(CONFIG_SFE_SEPTENTRIO_GNSS_EXCLUDE_SBF_TIME) && !defined(SFE_SEPTENTRIO_GNSS_EXCLUDE_SBF_TIME)
#define SFE_SEPTENTRIO_GNSS_EXCLUDE_SBF_TIME
#endif
#if defined(CONFIG_SFE_SEPTENTRIO_GNSS_EXCLUDE_SBF_EXTERNAL_EVENT) && !defined(SFE_SEPTENTRIO_GNSS_EXCLUDE_SBF_EXTERNAL_EVENT)
#define SFE_SEPTENTRIO_GNSS_EXCLUDE_SBF_EXTERNAL_EVENT
#endif
#if defined(CONFIG_SFE_SEPTENTRIO_GNSS_EXCLUDE_SBF_CORRECTION) && !defined(SFE_SEPTENTRIO_GNSS_EXCLUDE_SBF_CORRECTION)
#define SFE_SEPTENTRIO_GNSS_EXCLUDE_SBF_CORRECTION
#endif
#if defined(CONFIG_SFE_SEPTENTRIO_GNSS_EXCLUDE_SBF_LBAND) && !defined(SFE_SEPTENTRIO_GNSS_EXCLUDE_SBF_LBAND)
#define SFE_SEPTENTRIO_GNSS_EXCLUDE_SBF_LBAND
#endif
#if defined(CONFIG_SFE_SEPTENTRIO_GNSS_EXCLUDE_SBF_STATUS) && !defined(SFE_SEPTENTRIO_GNSS_EXCLUDE_SBF_STATUS)
#define SFE_SEPTENTRIO_GNSS_EXCLUDE_SBF_STATUS
#endif
#if defined(CONFIG_SFE_SEPTENTRIO_GNSS_EXCLUDE_SBF_MISC) && !defined(SFE_SEPTENTRIO_GNSS_EXCLUDE_SBF_MISC)
#define SFE_SEPTENTRIO_GNSS_EXCLUDE_SBF_MISC
#endif
#if defined(CONFIG_SFE_SEPTENTRIO_GNSS_EXCLUDE_SBF_X5_ONLY) && !defined(SFE_SEPTENTRIO_GNSS_EXCLUDE_SBF_X5_ONLY)
#define SFE_SEPTENTRIO_GNSS_EXCLUDE_SBF_X5_ONLY
#endif
#if defined(CONFIG_SFE_SEPTENTRIO_GNSS_EXCLUDE_SBF_G5_ONLY) && !defined(SFE_SEPTENTRIO_GNSS_EXCLUDE_SBF_G5_ONLY)
#define SFE_SEPTENTRIO_GNSS_EXCLUDE_SBF_G5_ONLY
#endif
#if defined(CONFIG_SFE_SEPTENTRIO_GNSS_EXCLUDE_RTCM_MSM) && !defined(SFE_SEPTENTRIO_GNSS_EXCLUDE_RTCM_MSM)
#define SFE_SEPTENTRIO_GNSS_EXCLUDE_RTCM_MSM
#endif
#if defined(CONFIG_SFE_SEPTENTRIO_GNSS_EXCLUDE_RTCM_SSR) && !defined(SFE_SEPTENTRIO_GNSS_EXCLUDE_RTCM_SSR)
#define SFE_SEPTENTRIO_GNSS_EXCLUDE_RTCM_SSR
#endif
#if defined(CONFIG_SFE_SEPTENTRIO_GNSS_EXCLUDE_RTCM_CLASSES) && !defined(SFE_SEPTENTRIO_GNSS_EXCLUDE_RTCM_CLASSES)
#define SFE_SEPTENTRIO_GNSS_EXCLUDE_RTCM_CLASSES
#endif
#if defined(CONFIG_SFE_SEPTENTRIO_GNSS_EXCLUDE_RTCM_DESCRIPTIONS) && !defined(SFE_SEPTENTRIO_GNSS_EXCLUDE_RTCM_DESCRIPTIONS)
#define SFE_SEPTENTRIO_GNSS_EXCLUDE_RTCM_DESCRIPTIONS
#endif
