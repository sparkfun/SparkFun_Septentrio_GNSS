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
 * @file sfe_bus.cpp
 *
 * Arduino implementation of the Serial bus class. See sfe_bus_esp_idf.cpp for ESP-IDF.
 */

#include "sfe_platform.h"

#if defined(SFE_SEPTENTRIO_GNSS_ARDUINO) // This file contains the Arduino implementation. See sfe_bus_esp_idf.cpp for ESP-IDF

#include "sfe_bus.h"

namespace SparkFun_Septentrio_GNSS
{
  bool SfeSerial::init(Stream &serialPort)
  {
    _serialPort = &serialPort;

    // Get rid of any stale serial data already in the processor's RX buffer
    while (_serialPort->available())
      _serialPort->read();

    return true;
  }

  uint16_t SfeSerial::available()
  {
    if (!_serialPort)
      return 0;

    int avail = _serialPort->available();
    if (avail <= 0)
      return 0;
    return (avail > 0xFFFF) ? 0xFFFF : (uint16_t)avail;
  }

  uint16_t SfeSerial::writeBytes(const uint8_t *data, uint16_t length)
  {
    if ((!_serialPort) || (length == 0))
      return 0;

    return (uint16_t)_serialPort->write(data, length);
  }

  uint16_t SfeSerial::readBytes(uint8_t *data, uint16_t length)
  {
    if ((!_serialPort) || (length == 0))
      return 0;

#ifdef PARTICLE
    return (uint16_t)_serialPort->readBytes((char *)data, length);
#else
    return (uint16_t)_serialPort->readBytes(data, length);
#endif
  }
} // namespace SparkFun_Septentrio_GNSS

#endif // SFE_SEPTENTRIO_GNSS_ARDUINO
