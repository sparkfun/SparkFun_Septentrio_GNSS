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
 * @file sfe_bus_esp_idf.h
 *
 * Native ESP-IDF implementation of the Serial bus class and of the stdout and UART output ports used for
 * debug messages and message pass-through. Included by sfe_bus.h. The Arduino implementation is in sfe_bus.h / sfe_bus.cpp.
 */

#pragma once

#include "sfe_platform.h"

#if defined(SFE_SEPTENTRIO_GNSS_ESP_IDF)

#include "sdkconfig.h"
#include "driver/uart.h"

namespace SparkFun_Septentrio_GNSS
{
  /**
   * @brief SfeSerial: UART, using the ESP-IDF uart driver.
   */
  class SfeSerial : public GNSSDeviceBus
  {
  public:
    SfeSerial(void);

    /**
     * @brief Initialize this Serial bus. uart_driver_install() and uart_param_config() must already have been called.
     *
     * Any stale data already in the UART RX buffer is discarded.
     *
     * @param port The UART connected to the module.
     * @return true on success, false if the UART driver has not been installed.
     */
    bool init(uart_port_t port);

    uint16_t available();
    uint16_t writeBytes(const uint8_t *data, uint16_t length);
    uint16_t readBytes(uint8_t *data, uint16_t length);

  private:
    uart_port_t _port;
    bool _initialized;
  };

  /** @brief Output to stdout - the ESP-IDF console (UART0 or USB Serial/JTAG) */
  class SfeStdoutOutput : public SfeOutput
  {
  public:
    size_t write(const uint8_t *buffer, size_t length);
  };

  /** @brief Output to a UART. The UART driver must already be installed. */
  class SfeUartOutput : public SfeOutput
  {
  public:
    SfeUartOutput(uart_port_t port) : _port(port) {}
    size_t write(const uint8_t *buffer, size_t length);

  private:
    uart_port_t _port;
  };

  /** @brief The default debug output port */
  extern SfeStdoutOutput sfeStdout;

} // namespace SparkFun_Septentrio_GNSS

#endif // SFE_SEPTENTRIO_GNSS_ESP_IDF
