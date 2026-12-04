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
 * @file nmeaGST.h
 *
 * Definitions for the National Marine Electronics Association standard NMEA 0183
 * GST message: GNSS Pseudo Range Error Statistics
 *
 * The field names follow the National Marine Electronics Association standard NMEA 0183.
 */

#pragma once

#include "../nmeaMessage.h"

namespace SparkFun_Septentrio_GNSS
{

class nmeaGST : public nmeaMessage
{
public:
    const char msgId[4] = "GST"; // The message identifier

    const uint8_t supportedVersions = 1; // Reserved for future use

    const uint8_t numCallbackCopies = 1;

    // NMEA defines a maximum length of 79 characters
    const uint8_t messageLength = NMEA_GST_MAX_LENGTH;

    static const uint8_t numFields = 9;


    const nmeaField nmeaFields[numFields] = {
        {"xxGST", nmeaDataTypeString, 0},
        {"time", nmeaDataTypeTime, 1},
        {"rangeRms", nmeaDataTypeNumeric, 2},
        {"stdMajor", nmeaDataTypeNumeric, 3},
        {"stdMinor", nmeaDataTypeNumeric, 4},
        {"orient", nmeaDataTypeNumeric, 5},
        {"stdLat", nmeaDataTypeNumeric, 6},
        {"stdLon", nmeaDataTypeNumeric, 7},
        {"stdAlt", nmeaDataTypeNumeric, 8},
    };

    /**
     * @brief Construct a new nmeaGST object and register it with the NMEA message registry.
     *
     * NMEA GST: GNSS Pseudo Range Error Statistics. Registers this message's identifier, field table, and callback-copy count with the base nmeaMessage class via addNMEA(), making it
     * discoverable by the generic NMEA dispatch, field-lookup, polling and auto-message
     * machinery in DevSeptentrioGNSS.
     */
    nmeaGST(void)
    {
        addNMEA(msgId, messageLength, numCallbackCopies, numFields,
                (const void *)&nmeaFields);
    }
};

sfeSeptRegisterNMEA(nmeaGST);

} // namespace SparkFun_Septentrio_GNSS
