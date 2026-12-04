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
 * @file sfe_debug.h
 */

/*
  debugPrint()/debugPrintln() live in their own small base class, SfeDebugPrint, so that the message
  vectors (sbfMessageVector, nmeaMessageVector, rtcmMessageVector) can print diagnostics from deep
  inside their own methods (e.g. a full callback ring buffer dropping a message) without a pointer
  back into DevSeptentrioGNSS.

  The message vectors are owned BY VALUE as public members of DevSeptentrioGNSS, and each inherits
  SfeDebugPrint independently - so each has its OWN copy of _debugSerial/_printDebug/_printLimitedDebug.
  `static` shared state would wrongly couple debug on/off across every SFE_SEPTENTRIO_GNSS instance in a
  sketch. Instead, copyDebugStateFrom() lets DevSeptentrioGNSS::enableDebugging()/disableDebugging()
  push its own state onto the message vectors right after updating it, so they all stay in sync
  per-instance without any shared/static state.
*/

#pragma once

#include "sfe_platform.h"
#include "sfe_bus.h"

namespace SparkFun_Septentrio_GNSS
{

  class SfeDebugPrint
  {
  public:
    /**
     * @brief Print a debug message (no trailing newline), if debugging is enabled.
     *
     * A no-op unless _printDebug is true; further suppressed if _printLimitedDebug is true and
     * 'important' is false - see enableDebugging()/enableLimitedDebugging() in septentrio_GNSS.cpp.
     *
     * @param message Null-terminated string to print.
     * @param important If true, print even when limited debugging is active. Defaults to false.
     */
    void debugPrint(const char *message, bool important = false);             // Safely print debug statements
    /**
     * @brief Print a debug value in decimal (no trailing newline), if debugging is enabled.
     *
     * @param value The value to print.
     * @param important If true, print even when limited debugging is active. Defaults to false.
     */
    void debugPrint(uint32_t value, bool important = false);                  // Safely print debug values
    /**
     * @brief Print a debug value in a given base (no trailing newline), if debugging is enabled.
     *
     * @param value The value to print.
     * @param printBase Number base to print in (e.g. HEX, DEC).
     * @param important If true, print even when limited debugging is active. Defaults to false.
     */
    void debugPrint(uint32_t value, int printBase, bool important = false);   // Safely print debug values in a given base (e.g. HEX)
    /**
     * @brief Print a debug message followed by a newline, if debugging is enabled.
     *
     * @param message Null-terminated string to print.
     * @param important If true, print even when limited debugging is active. Defaults to false.
     */
    void debugPrintln(const char *message, bool important = false);           // Safely print debug statements
    /**
     * @brief Print a debug value in decimal followed by a newline, if debugging is enabled.
     *
     * @param value The value to print.
     * @param important If true, print even when limited debugging is active. Defaults to false.
     */
    void debugPrintln(uint32_t value, bool important = false);                // Safely print debug values
    /**
     * @brief Print a debug value in a given base followed by a newline, if debugging is enabled.
     *
     * @param value The value to print.
     * @param printBase Number base to print in (e.g. HEX, DEC).
     * @param important If true, print even when limited debugging is active. Defaults to false.
     */
    void debugPrintln(uint32_t value, int printBase, bool important = false); // Safely print debug values in a given base (e.g. HEX)
    /**
     * @brief Print a blank debug line, if debugging is enabled and not in limited-debug mode.
     */
    void debugPrintln(void);                                                  // Safely print a blank debug line

    /**
     * @brief Copy debug state (output stream and enabled flags) from another SfeDebugPrint.
     *
     * Lets DevSeptentrioGNSS::enableDebugging()/disableDebugging() push its own state onto its
     * separately-inherited message vector member objects right after updating it, so
     * all stay in sync per-instance without any shared/static state - see the file-level
     * comment above.
     *
     * @param other The SfeDebugPrint object whose debug state to copy.
     */
    void copyDebugStateFrom(const SfeDebugPrint &other)
    {
      _debugSerial = other._debugSerial;
      _printDebug = other._printDebug;
      _printLimitedDebug = other._printLimitedDebug;
    }

  protected:
    SfePrint _debugSerial;           // The stream to send debug messages to if enabled
    bool _printDebug = false;        // Flag to print the serial commands we are sending to the Serial port for debug
    bool _printLimitedDebug = false; // Flag to print limited debug messages. Useful for high output rates
  };

} // namespace SparkFun_Septentrio_GNSS
