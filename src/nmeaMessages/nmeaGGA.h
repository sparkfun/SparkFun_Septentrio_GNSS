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
 * @file nmeaGGA.h
 *
 * Definitions for the National Marine Electronics Association standard NMEA 0183
 * GGA message: Global Positioning System Fix Data
 *
 * The field names follow the National Marine Electronics Association standard NMEA 0183.
 */

#pragma once

#include "../nmeaMessage.h"

namespace SparkFun_Septentrio_GNSS
{

class nmeaGGA : public nmeaMessage
{
public:
    const char msgId[4] = "GGA"; // The message identifier

    const uint8_t supportedVersions = 1; // Reserved for future use

    const uint8_t numCallbackCopies = 1;

    // NMEA defines a maximum length of 79 characters, but GNSS output can include additional decimal places
    const uint8_t messageLength = NMEA_GGA_MAX_LENGTH;

    static const uint8_t numFields = 15;


    const nmeaField nmeaFields[numFields] = {
        {"xxGGA", nmeaDataTypeString, 0},
        {"time", nmeaDataTypeTime, 1},
        {"lat", nmeaDataTypeDDMM, 2},
        {"NS", nmeaDataTypeChar, 3},
        {"lon", nmeaDataTypeDDDMM, 4},
        {"EW", nmeaDataTypeChar, 5},
        {"quality", nmeaDataTypeDigit, 6},
        {"numSV", nmeaDataTypeNumeric, 7},
        {"HDOP", nmeaDataTypeNumeric, 8},
        {"alt", nmeaDataTypeNumeric, 9},
        {"altUnit", nmeaDataTypeChar, 10},
        {"sep", nmeaDataTypeNumeric, 11},
        {"sepUnit", nmeaDataTypeChar, 12},
        {"diffAge", nmeaDataTypeNumeric, 13},
        {"diffStation", nmeaDataTypeNumeric, 14},
};

    /**
     * @brief Construct a new nmeaGGA object and register it with the NMEA message registry.
     *
     * NMEA GGA: Global Positioning System Fix Data. Registers this message's identifier, field table, and callback-copy count with the base nmeaMessage class via addNMEA(), making it
     * discoverable by the generic NMEA dispatch, field-lookup, polling and auto-message
     * machinery in DevSeptentrioGNSS.
     */
    nmeaGGA(void)
    {
        addNMEA(msgId, messageLength, numCallbackCopies, numFields,
                (const void *)&nmeaFields);
    }
};

sfeSeptRegisterNMEA(nmeaGGA);

} // namespace SparkFun_Septentrio_GNSS
