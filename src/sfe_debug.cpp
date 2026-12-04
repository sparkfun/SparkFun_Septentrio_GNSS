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
 * @file sfe_debug.cpp
 *
 * Definitions for SparkFun_Septentrio_GNSS::SfeDebugPrint - see sfe_debug.h for why this class exists
 * and how DevSeptentrioGNSS and the message vectors each come to inherit it.
 *
 * These seven methods are the debugPrint()/debugPrintln() implementations used by every class
 * which inherits SfeDebugPrint.
 */

#include "sfe_debug.h"

using namespace SparkFun_Septentrio_GNSS;

// Safely print messages
void SfeDebugPrint::debugPrint(const char *message, bool important)
{
  if (_printDebug == true) // if _printDebug is true, prepare to print
    // Don't print if _printLimitedDebug is true and this message is not important
    if (!(_printLimitedDebug && !important))
      _debugSerial.print(message);
}
// Safely print messages
void SfeDebugPrint::debugPrintln(const char *message, bool important)
{
  if (_printDebug == true) // if _printDebug is true, prepare to print
    // Don't print if _printLimitedDebug is true and this message is not important
    if (!(_printLimitedDebug && !important))
      _debugSerial.println(message);
}
// Safely print debug values
void SfeDebugPrint::debugPrint(uint32_t value, bool important)
{
  if (_printDebug == true) // if _printDebug is true, prepare to print
    // Don't print if _printLimitedDebug is true and this message is not important
    if (!(_printLimitedDebug && !important))
      _debugSerial.print(value);
}
// Safely print debug values in a given base (e.g. HEX)
void SfeDebugPrint::debugPrint(uint32_t value, int printBase, bool important)
{
  if (_printDebug == true) // if _printDebug is true, prepare to print
    // Don't print if _printLimitedDebug is true and this message is not important
    if (!(_printLimitedDebug && !important))
      _debugSerial.print(value, printBase);
}
// Safely print debug values
void SfeDebugPrint::debugPrintln(uint32_t value, bool important)
{
  if (_printDebug == true) // if _printDebug is true, prepare to print
    // Don't print if _printLimitedDebug is true and this message is not important
    if (!(_printLimitedDebug && !important))
      _debugSerial.println(value);
}
// Safely print debug values in a given base (e.g. HEX)
void SfeDebugPrint::debugPrintln(uint32_t value, int printBase, bool important)
{
  if (_printDebug == true) // if _printDebug is true, prepare to print
    // Don't print if _printLimitedDebug is true and this message is not important
    if (!(_printLimitedDebug && !important))
      _debugSerial.println(value, printBase);
}
// Safely print a blank debug line
void SfeDebugPrint::debugPrintln(void)
{
  if (_printDebug == true) // if _printDebug is true, prepare to print
    // Not important - don't print if doing limited debugging
    if (!_printLimitedDebug)
      _debugSerial.println();
}
