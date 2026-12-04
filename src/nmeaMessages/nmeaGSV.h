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
 * @file nmeaGSV.h
 *
 * Definitions for the National Marine Electronics Association standard NMEA 0183
 * GSV message: GNSS Satellites in View
 *
 * Unlike every other supported NMEA message, GSV is variable length: a header (xxGSV, numMsg,
 * msgNum, numSV) is followed by 1 to 4 repeated blocks (svid, elv, az, cno - one per satellite),
 * followed by a footer (signalId). Up to 9 GSV sentences can be sent per constellation per
 * navigation cycle. This is built on nmeaMessage's _blockFields/_numHeaderFields/_maxNumBlocks and its
 * ring-buffered _callbackStorage.
 *
 * The field names follow the National Marine Electronics Association standard NMEA 0183.
 */

#pragma once

#include "../nmeaMessage.h"

namespace SparkFun_Septentrio_GNSS
{

class nmeaGSV : public nmeaMessage
{
public:
    const char msgId[4] = "GSV"; // The message identifier

    const uint8_t supportedVersions = 1; // Reserved for future use

    // Up to 9 GSV messages can arrive per constellation (GP/GL/GA/GB/GI/GQ) within one
    // navigation cycle - 6 constellations * 9 = 54 - so the callback ring buffer needs 54 slots
    // to avoid dropping any of them before checkCallbacks() drains it.
    const uint8_t numCallbackCopies = 54;

    // NMEA defines a maximum length of 79 characters. A full 4-satellite GSV sentence
    // ("$GPGSV,9,9,99,99,90,359,99,99,90,359,99,99,90,359,99,99,90,359,99,1*hh") is ~80
    // characters - 100 keeps the same headroom convention as nmeaGNS.h/nmeaGST.h/nmeaRMC.h.
    const uint8_t messageLength = NMEA_GSV_MAX_LENGTH;

    // Header: xxGSV, numMsg, msgNum, numSV. Footer: signalId. numFields is interpreted as
    // excluding the repeated blocks - see nmeaMessage::extractFieldFrom().
    static const uint8_t numHeaderFields = 4;
    static const uint8_t numFields = 5; // numHeaderFields (4) + footer (1)

    // One block per satellite: svid, elv, az, cno.
    static const uint8_t numBlockFields = 4;
    static const uint8_t maxNumBlocks = 4; // Up to 4 satellites per GSV sentence


    const nmeaField nmeaFields[numFields] = {
        {"xxGSV", nmeaDataTypeString, 0}, // Header (implied by fieldNumber < numHeaderFields)
        {"numMsg", nmeaDataTypeDigit, 1}, // Header (implied by fieldNumber < numHeaderFields)
        {"msgNum", nmeaDataTypeDigit, 2}, // Header (implied by fieldNumber < numHeaderFields)
        {"numSV", nmeaDataTypeNumeric, 3}, // Header (implied by fieldNumber < numHeaderFields)
        {"signalId", nmeaDataTypeString, 4}, // Footer (implied by fieldNumber >= numHeaderFields). Hexadecimal - kept as String, not Numeric
    };

    const nmeaField nmeaBlockFields[numBlockFields] = {
        {"svid", nmeaDataTypeNumeric, 0},
        {"elv", nmeaDataTypeNumeric, 1},
        {"az", nmeaDataTypeNumeric, 2},
        {"cno", nmeaDataTypeNumeric, 3},
    };

    /**
     * @brief Construct a new nmeaGSV object and register it with the NMEA message registry.
     *
     * NMEA GSV: GNSS Satellites in View. Registers this message's identifier, field table, and callback-copy count with the base nmeaMessage class via addNMEA(), making it
     * discoverable by the generic NMEA dispatch, field-lookup, polling and auto-message
     * machinery in DevSeptentrioGNSS.
     */
    nmeaGSV(void)
    {
        addNMEA(msgId, messageLength, numCallbackCopies, numFields,
                (const void *)&nmeaFields,
                (const void *)&nmeaBlockFields, numBlockFields, numHeaderFields, maxNumBlocks);
    }
};

sfeSeptRegisterNMEA(nmeaGSV);

} // namespace SparkFun_Septentrio_GNSS
