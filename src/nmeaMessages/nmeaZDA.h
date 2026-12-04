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
 * @file nmeaZDA.h
 *
 * Definitions for the National Marine Electronics Association standard NMEA 0183
 * ZDA message: Time and Date
 *
 * The field names follow the National Marine Electronics Association standard NMEA 0183.
 *
 * day/month are two-digit fields with leading zeros if needed, so they use nmeaDataTypeString.
 */

#pragma once

#include "../nmeaMessage.h"

namespace SparkFun_Septentrio_GNSS
{

class nmeaZDA : public nmeaMessage
{
public:
    const char msgId[4] = "ZDA"; // The message identifier

    const uint8_t supportedVersions = 1; // Reserved for future use

    const uint8_t numCallbackCopies = 1;

    // NMEA defines a maximum length of 79 characters
    const uint8_t messageLength = NMEA_ZDA_MAX_LENGTH;

    static const uint8_t numFields = 7;


    const nmeaField nmeaFields[numFields] = {
        {"xxZDA", nmeaDataTypeString, 0},
        {"time", nmeaDataTypeTime, 1},
        {"day", nmeaDataTypeString, 2}, // Use the String type so we record the leading zero correctly
        {"month", nmeaDataTypeString, 3}, // Use the String type so we record the leading zero correctly
        {"year", nmeaDataTypeNumeric, 4},
        {"ltzh", nmeaDataTypeNumeric, 5},
        {"ltzn", nmeaDataTypeNumeric, 6},
    };

    /**
     * @brief Construct a new nmeaZDA object and register it with the NMEA message registry.
     *
     * NMEA ZDA: Time and Date. Registers this message's identifier, field table, and callback-copy count with the base nmeaMessage class via addNMEA(), making it
     * discoverable by the generic NMEA dispatch, field-lookup, polling and auto-message
     * machinery in DevSeptentrioGNSS.
     */
    nmeaZDA(void)
    {
        addNMEA(msgId, messageLength, numCallbackCopies, numFields,
                (const void *)&nmeaFields);
    }
};

sfeSeptRegisterNMEA(nmeaZDA);

} // namespace SparkFun_Septentrio_GNSS
