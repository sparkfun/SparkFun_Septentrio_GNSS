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
 * @file sfe_bus_esp_idf.cpp
 *
 * Native ESP-IDF implementation of the Serial bus class. See sfe_bus_esp_idf.h.
 * The Arduino implementation is in sfe_bus.cpp.
 */

#include "sfe_platform.h"

#if defined(SFE_SEPTENTRIO_GNSS_ESP_IDF) // This file contains the ESP-IDF implementation. See sfe_bus.cpp for Arduino

#include "sfe_bus.h"
#include "esp_log.h"

static const char *TAG = "sfe_septentrio_gnss";

namespace SparkFun_Septentrio_GNSS
{
  SfeStdoutOutput sfeStdout;

  //////////////////////////////////////////////////////////////////////////////////////////////////
  // Serial (UART)

  SfeSerial::SfeSerial(void) : _port{UART_NUM_0}, _initialized{false} // uart_port_t is an enum in ESP-IDF v6 (it was an int in v5)
  {
  }

  bool SfeSerial::init(uart_port_t port)
  {
    if (!uart_is_driver_installed(port))
    {
      ESP_LOGE(TAG, "UART%d: uart_driver_install() has not been called", (int)port);
      return false;
    }

    _port = port;
    _initialized = true;

    // Get rid of any stale serial data already in the processor's RX buffer
    uart_flush_input(_port);

    return true;
  }

  uint16_t SfeSerial::available()
  {
    if (!_initialized)
      return 0;
    size_t len = 0;
    if (uart_get_buffered_data_len(_port, &len) != ESP_OK)
      return 0;
    return (len > 0xFFFF) ? 0xFFFF : (uint16_t)len;
  }

  uint16_t SfeSerial::writeBytes(const uint8_t *data, uint16_t length)
  {
    if ((!_initialized) || (length == 0))
      return 0;
    int written = uart_write_bytes(_port, (const void *)data, length);
    return (written < 0) ? 0 : (uint16_t)written;
  }

  uint16_t SfeSerial::readBytes(uint8_t *data, uint16_t length)
  {
    if ((!_initialized) || (length == 0))
      return 0;
    // The library only reads bytes it knows are available, so don't wait
    int bytesRead = uart_read_bytes(_port, data, length, 0);
    return (bytesRead < 0) ? 0 : (uint16_t)bytesRead;
  }

  //////////////////////////////////////////////////////////////////////////////////////////////////
  // Output ports

  size_t SfeStdoutOutput::write(const uint8_t *buffer, size_t length)
  {
    return fwrite(buffer, 1, length, stdout);
  }

  size_t SfeUartOutput::write(const uint8_t *buffer, size_t length)
  {
    int written = uart_write_bytes(_port, (const void *)buffer, length);
    return (written < 0) ? 0 : (size_t)written;
  }

} // namespace SparkFun_Septentrio_GNSS

#endif // SFE_SEPTENTRIO_GNSS_ESP_IDF
