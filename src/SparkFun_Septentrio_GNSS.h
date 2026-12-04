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
 * @file SparkFun_Septentrio_GNSS.h
 *
 * The main library header. Include this in your sketch / application.
 *
 * Everything in this library is inside namespace SparkFun_Septentrio_GNSS, so it can coexist with other
 * SparkFun libraries. The main class, SFE_SEPTENTRIO_GNSS, and the most commonly used types are also made
 * available outside the namespace - see the end of this file.
 */

#pragma once

#include "sfe_platform.h"

#include "septentrio_GNSS.h"
#include "septentrio_typedefs.h"
#include "sfe_bus.h"

namespace SparkFun_Septentrio_GNSS
{
  /**
   * @brief The Septentrio mosaic GNSS class. The mosaic modules communicate over UART (COM1-COM4) or USB.
   */
  class SFE_SEPTENTRIO_GNSS : public DevSeptentrioGNSS
  {
  public:
    SFE_SEPTENTRIO_GNSS() {}

#if defined(SFE_SEPTENTRIO_GNSS_ARDUINO)

    /**
     * @brief Initialize Serial communication with the GNSS module.
     *
     * The Serial port must already have been begun, at the module's baud rate (default 115200).
     * Must be called before any other method that interacts with the device.
     *
     * begin() sends the escape sequence (SSSSSSSSSS), detects which connection (COM1, COM2...) the module is
     * connected on, and reads the current SBF and NMEA Stream configuration.
     *
     * @param serialPort The Stream (e.g. Serial1) connected to the module.
     * @param maxWait Timeout in milliseconds for the module to reply.
     * @param assumeSuccess If true, skip waiting for "signs of life" and assume the module is present.
     * @return true if the module replied (or assumeSuccess is true), false on startup failure.
     */
    bool begin(Stream &serialPort, uint16_t maxWait = SFE_SEPTENTRIO_GNSS_COMMAND_MAX_WAIT, bool assumeSuccess = false)
    {
      setCommunicationBus(_serialBus);
      _serialBus.init(serialPort);
      return this->DevSeptentrioGNSS::init(maxWait, assumeSuccess);
    }

#elif defined(SFE_SEPTENTRIO_GNSS_ESP_IDF)

    /**
     * @brief Initialize Serial communication with the GNSS module (ESP-IDF).
     *
     * uart_driver_install(), uart_param_config() and uart_set_pin() must already have been called.
     *
     * @param port The UART connected to the module.
     * @param maxWait Timeout in milliseconds for the module to reply.
     * @param assumeSuccess If true, skip waiting for "signs of life" and assume the module is present.
     * @return true if the module replied (or assumeSuccess is true), false on startup failure.
     */
    bool begin(uart_port_t port, uint16_t maxWait = SFE_SEPTENTRIO_GNSS_COMMAND_MAX_WAIT, bool assumeSuccess = false)
    {
      setCommunicationBus(_serialBus);
      if (!_serialBus.init(port))
        return false;
      return this->DevSeptentrioGNSS::init(maxWait, assumeSuccess);
    }

#endif

    /**
     * @brief Initialize communication using a custom physical layer, derived from GNSSDeviceBus.
     * @param bus The bus.
     * @param maxWait Timeout in milliseconds for the module to reply.
     * @param assumeSuccess If true, skip waiting for "signs of life" and assume the module is present.
     * @return true if the module replied (or assumeSuccess is true), false on startup failure.
     */
    bool begin(GNSSDeviceBus &bus, uint16_t maxWait = SFE_SEPTENTRIO_GNSS_COMMAND_MAX_WAIT, bool assumeSuccess = false)
    {
      setCommunicationBus(bus);
      return this->DevSeptentrioGNSS::init(maxWait, assumeSuccess);
    }

  private:
#if defined(SFE_SEPTENTRIO_GNSS_ARDUINO) || defined(SFE_SEPTENTRIO_GNSS_ESP_IDF)
    SfeSerial _serialBus;
#endif
  };

} // namespace SparkFun_Septentrio_GNSS

// Make the main class and the types used in sketches available without the namespace prefix.
// These names are unique to this library. Define SFE_SEPTENTRIO_GNSS_NO_USING to keep everything inside the namespace.
#ifndef SFE_SEPTENTRIO_GNSS_NO_USING
using SparkFun_Septentrio_GNSS::SFE_SEPTENTRIO_GNSS;
using SparkFun_Septentrio_GNSS::sbfAnyType;
using SparkFun_Septentrio_GNSS::sbfCallbackDataCommon_t;
using SparkFun_Septentrio_GNSS::sbfMessage;
using SparkFun_Septentrio_GNSS::rtcmAnyType;
using SparkFun_Septentrio_GNSS::rtcmCallbackDataCommon_t;
using SparkFun_Septentrio_GNSS::rtcmMessage;
using SparkFun_Septentrio_GNSS::sept_interval_e;
using SparkFun_Septentrio_GNSS::sept_log_target_e;
using SparkFun_Septentrio_GNSS::sept_reply_e;
using SparkFun_Septentrio_GNSS::sfe_septentrio_status_e;
// The enumerators used in sketches: the enum types above do not bring their values with them
using SparkFun_Septentrio_GNSS::SEPT_INTERVAL_OFF;
using SparkFun_Septentrio_GNSS::SEPT_INTERVAL_ONCHANGE;
using SparkFun_Septentrio_GNSS::SEPT_INTERVAL_MSEC10;
using SparkFun_Septentrio_GNSS::SEPT_INTERVAL_MSEC20;
using SparkFun_Septentrio_GNSS::SEPT_INTERVAL_MSEC40;
using SparkFun_Septentrio_GNSS::SEPT_INTERVAL_MSEC50;
using SparkFun_Septentrio_GNSS::SEPT_INTERVAL_MSEC100;
using SparkFun_Septentrio_GNSS::SEPT_INTERVAL_MSEC200;
using SparkFun_Septentrio_GNSS::SEPT_INTERVAL_MSEC500;
using SparkFun_Septentrio_GNSS::SEPT_INTERVAL_SEC1;
using SparkFun_Septentrio_GNSS::SEPT_INTERVAL_SEC2;
using SparkFun_Septentrio_GNSS::SEPT_INTERVAL_SEC5;
using SparkFun_Septentrio_GNSS::SEPT_INTERVAL_SEC10;
using SparkFun_Septentrio_GNSS::SEPT_INTERVAL_SEC15;
using SparkFun_Septentrio_GNSS::SEPT_INTERVAL_SEC30;
using SparkFun_Septentrio_GNSS::SEPT_INTERVAL_SEC60;
using SparkFun_Septentrio_GNSS::SEPT_INTERVAL_MIN2;
using SparkFun_Septentrio_GNSS::SEPT_INTERVAL_MIN5;
using SparkFun_Septentrio_GNSS::SEPT_INTERVAL_MIN10;
using SparkFun_Septentrio_GNSS::SEPT_INTERVAL_MIN15;
using SparkFun_Septentrio_GNSS::SEPT_INTERVAL_MIN30;
using SparkFun_Septentrio_GNSS::SEPT_INTERVAL_MIN60;
using SparkFun_Septentrio_GNSS::SEPT_INTERVAL_UNKNOWN;
using SparkFun_Septentrio_GNSS::SEPT_LOG_EXTERNAL;
using SparkFun_Septentrio_GNSS::SEPT_LOG_INTERNAL;
using SparkFun_Septentrio_GNSS::SEPT_REPLY_NONE;
using SparkFun_Septentrio_GNSS::SEPT_REPLY_ACK;
using SparkFun_Septentrio_GNSS::SEPT_REPLY_NACK;
using SparkFun_Septentrio_GNSS::SFE_SEPTENTRIO_STATUS_SUCCESS;
using SparkFun_Septentrio_GNSS::SFE_SEPTENTRIO_STATUS_FAIL;
using SparkFun_Septentrio_GNSS::SFE_SEPTENTRIO_STATUS_CRC_FAIL;
using SparkFun_Septentrio_GNSS::SFE_SEPTENTRIO_STATUS_TIMEOUT;
using SparkFun_Septentrio_GNSS::SFE_SEPTENTRIO_STATUS_COMMAND_NACK;
using SparkFun_Septentrio_GNSS::SFE_SEPTENTRIO_STATUS_OUT_OF_RANGE;
using SparkFun_Septentrio_GNSS::SFE_SEPTENTRIO_STATUS_INVALID_ARG;
using SparkFun_Septentrio_GNSS::SFE_SEPTENTRIO_STATUS_INVALID_OPERATION;
using SparkFun_Septentrio_GNSS::SFE_SEPTENTRIO_STATUS_MEM_ERR;
using SparkFun_Septentrio_GNSS::SFE_SEPTENTRIO_STATUS_HW_ERR;
using SparkFun_Septentrio_GNSS::SFE_SEPTENTRIO_STATUS_DATA_SENT;
using SparkFun_Septentrio_GNSS::SFE_SEPTENTRIO_STATUS_DATA_RECEIVED;
using SparkFun_Septentrio_GNSS::SFE_SEPTENTRIO_STATUS_NO_FREE_STREAM;
using SparkFun_Septentrio_GNSS::SFE_SEPTENTRIO_FILTER_NMEA_ALL;
using SparkFun_Septentrio_GNSS::SFE_SEPTENTRIO_FILTER_NMEA_ALM;
using SparkFun_Septentrio_GNSS::SFE_SEPTENTRIO_FILTER_NMEA_AVR;
using SparkFun_Septentrio_GNSS::SFE_SEPTENTRIO_FILTER_NMEA_DTM;
using SparkFun_Septentrio_GNSS::SFE_SEPTENTRIO_FILTER_NMEA_GBS;
using SparkFun_Septentrio_GNSS::SFE_SEPTENTRIO_FILTER_NMEA_GFA;
using SparkFun_Septentrio_GNSS::SFE_SEPTENTRIO_FILTER_NMEA_GGA;
using SparkFun_Septentrio_GNSS::SFE_SEPTENTRIO_FILTER_NMEA_GGK;
using SparkFun_Septentrio_GNSS::SFE_SEPTENTRIO_FILTER_NMEA_GGQ;
using SparkFun_Septentrio_GNSS::SFE_SEPTENTRIO_FILTER_NMEA_GLL;
using SparkFun_Septentrio_GNSS::SFE_SEPTENTRIO_FILTER_NMEA_GNS;
using SparkFun_Septentrio_GNSS::SFE_SEPTENTRIO_FILTER_NMEA_GRS;
using SparkFun_Septentrio_GNSS::SFE_SEPTENTRIO_FILTER_NMEA_GSA;
using SparkFun_Septentrio_GNSS::SFE_SEPTENTRIO_FILTER_NMEA_GST;
using SparkFun_Septentrio_GNSS::SFE_SEPTENTRIO_FILTER_NMEA_GSV;
using SparkFun_Septentrio_GNSS::SFE_SEPTENTRIO_FILTER_NMEA_HDT;
using SparkFun_Septentrio_GNSS::SFE_SEPTENTRIO_FILTER_NMEA_HRP;
using SparkFun_Septentrio_GNSS::SFE_SEPTENTRIO_FILTER_NMEA_RBD;
using SparkFun_Septentrio_GNSS::SFE_SEPTENTRIO_FILTER_NMEA_RBP;
using SparkFun_Septentrio_GNSS::SFE_SEPTENTRIO_FILTER_NMEA_RBV;
using SparkFun_Septentrio_GNSS::SFE_SEPTENTRIO_FILTER_NMEA_RMC;
using SparkFun_Septentrio_GNSS::SFE_SEPTENTRIO_FILTER_NMEA_ROT;
using SparkFun_Septentrio_GNSS::SFE_SEPTENTRIO_FILTER_NMEA_TFM;
using SparkFun_Septentrio_GNSS::SFE_SEPTENTRIO_FILTER_NMEA_THS;
using SparkFun_Septentrio_GNSS::SFE_SEPTENTRIO_FILTER_NMEA_TXT;
using SparkFun_Septentrio_GNSS::SFE_SEPTENTRIO_FILTER_NMEA_VTG;
using SparkFun_Septentrio_GNSS::SFE_SEPTENTRIO_FILTER_NMEA_ZDA;
#endif
