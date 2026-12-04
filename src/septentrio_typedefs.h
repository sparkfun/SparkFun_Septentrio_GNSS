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
 * @file septentrio_typedefs.h
 *
 * Public types and constants: status codes, output intervals, log targets and NMEA / RTCM filters.
 */

#pragma once

#include "sfe_platform.h"

// The default time, in ms, to wait for a polled block or for fresh periodic data.
// With the default 1Hz PVT rate, this needs to be slightly longer than one second.
// If you increase the output rate, you can use a shorter maxWait.
#ifndef SFE_SEPTENTRIO_GNSS_DEFAULT_MAX_WAIT // Let's allow the user to define their own value if they want to
#define SFE_SEPTENTRIO_GNSS_DEFAULT_MAX_WAIT 1100
#endif

// The default time, in ms, to wait for the reply to an ASCII command
#ifndef SFE_SEPTENTRIO_GNSS_COMMAND_MAX_WAIT
#define SFE_SEPTENTRIO_GNSS_COMMAND_MAX_WAIT 2000
#endif

// Default size of the buffer used to hold ASCII command replies. Adjustable with setCommandReplyBufferSize()
#ifndef SFE_SEPTENTRIO_GNSS_REPLY_BUFFER_SIZE
#define SFE_SEPTENTRIO_GNSS_REPLY_BUFFER_SIZE 1024
#endif

// Default maximum NMEA byte count. The NMEA standard says 82, but proprietary sentences can be longer.
// The user can adjust this by calling setMaxNMEAByteCount
#ifndef SFE_SEPTENTRIO_GNSS_MAX_NMEA_BYTE_COUNT
#define SFE_SEPTENTRIO_GNSS_MAX_NMEA_BYTE_COUNT 128
#endif

// Default size of the buffer used to hold SBF blocks while they are received and CRC-checked.
// Blocks longer than this are skipped (not stored), unless the buffer is increased with setSBFBufferSize()
#ifndef SFE_SEPTENTRIO_GNSS_SBF_BUFFER_SIZE
#define SFE_SEPTENTRIO_GNSS_SBF_BUFFER_SIZE 4096
#endif

// RTCM v3 messages are at most 3 + 1023 + 3 bytes
#define SFE_SEPTENTRIO_GNSS_MAX_RTCM_FRAME 1029

namespace SparkFun_Septentrio_GNSS
{
  /** @brief Global status returns */
  typedef enum
  {
    SFE_SEPTENTRIO_STATUS_SUCCESS,
    SFE_SEPTENTRIO_STATUS_FAIL,
    SFE_SEPTENTRIO_STATUS_CRC_FAIL,
    SFE_SEPTENTRIO_STATUS_TIMEOUT,
    SFE_SEPTENTRIO_STATUS_COMMAND_NACK, // The receiver replied "$R?": the command was invalid or not accepted
    SFE_SEPTENTRIO_STATUS_OUT_OF_RANGE,
    SFE_SEPTENTRIO_STATUS_INVALID_ARG,
    SFE_SEPTENTRIO_STATUS_INVALID_OPERATION,
    SFE_SEPTENTRIO_STATUS_MEM_ERR,
    SFE_SEPTENTRIO_STATUS_HW_ERR,
    SFE_SEPTENTRIO_STATUS_DATA_SENT,     // A 'set' was successful
    SFE_SEPTENTRIO_STATUS_DATA_RECEIVED, // A 'get' (poll) was successful
    SFE_SEPTENTRIO_STATUS_NO_FREE_STREAM // All ten SBF (or NMEA) Streams are in use
  } sfe_septentrio_status_e;

  /**
   * @brief SBF and NMEA output intervals, as used by setSBFOutput and setNMEAOutput.
   *
   * SEPT_INTERVAL_ONCHANGE outputs the block at its default ("OnChange") rate - see section 4.1.8 of the
   * Firmware Reference Guide. Blocks which do not support "Flex Rate" can only be output OnChange.
   */
  typedef enum : uint8_t
  {
    SEPT_INTERVAL_OFF = 0,
    SEPT_INTERVAL_ONCHANGE,
    SEPT_INTERVAL_MSEC10,
    SEPT_INTERVAL_MSEC20,
    SEPT_INTERVAL_MSEC40,
    SEPT_INTERVAL_MSEC50,
    SEPT_INTERVAL_MSEC100,
    SEPT_INTERVAL_MSEC200,
    SEPT_INTERVAL_MSEC500,
    SEPT_INTERVAL_SEC1,
    SEPT_INTERVAL_SEC2,
    SEPT_INTERVAL_SEC5,
    SEPT_INTERVAL_SEC10,
    SEPT_INTERVAL_SEC15,
    SEPT_INTERVAL_SEC30,
    SEPT_INTERVAL_SEC60,
    SEPT_INTERVAL_MIN2,
    SEPT_INTERVAL_MIN5,
    SEPT_INTERVAL_MIN10,
    SEPT_INTERVAL_MIN15,
    SEPT_INTERVAL_MIN30,
    SEPT_INTERVAL_MIN60,
    SEPT_INTERVAL_UNKNOWN // Used when parsing a reply
  } sept_interval_e;

  /** @brief The interval names, as used in the ASCII commands. Indexed by sept_interval_e */
  static const char *const septIntervalNames[] = {
      "off", "OnChange", "msec10", "msec20", "msec40", "msec50", "msec100", "msec200", "msec500",
      "sec1", "sec2", "sec5", "sec10", "sec15", "sec30", "sec60",
      "min2", "min5", "min10", "min15", "min30", "min60"};

  /** @brief The interval in milliseconds. Indexed by sept_interval_e. 0 for off and OnChange */
  static const uint32_t septIntervalMillis[] = {
      0, 0, 10, 20, 40, 50, 100, 200, 500,
      1000, 2000, 5000, 10000, 15000, 30000, 60000,
      120000, 300000, 600000, 900000, 1800000, 3600000};

  /**
   * @brief Where logged data is written.
   *
   * SEPT_LOG_EXTERNAL: the data is copied into the library's file buffer, for the code to write to
   *   (e.g.) an SD card connected to the microcontroller. See fileBufferAvailable / extractFileBufferData.
   * SEPT_LOG_INTERNAL: the data is written by the receiver itself to its internal disk (DSK1).
   */
  typedef enum : uint8_t
  {
    SEPT_LOG_EXTERNAL = 0,
    SEPT_LOG_INTERNAL
  } sept_log_target_e;

  /** @brief The types of data the parser recognizes */
  typedef enum : uint8_t
  {
    SFE_SEPTENTRIO_SENTENCE_TYPE_NONE = 0,
    SFE_SEPTENTRIO_SENTENCE_TYPE_DOLLAR, // A '$' has been received. The next byte decides: '@' SBF; 'R' reply; else NMEA
    SFE_SEPTENTRIO_SENTENCE_TYPE_SBF,
    SFE_SEPTENTRIO_SENTENCE_TYPE_NMEA,
    SFE_SEPTENTRIO_SENTENCE_TYPE_RTCM,
    SFE_SEPTENTRIO_SENTENCE_TYPE_REPLY // An ASCII command reply: "$R:", "$R;" or "$R?" ... terminated by the prompt
  } sfe_septentrio_sentence_types_e;

  /** @brief The outcome of an ASCII command */
  typedef enum : uint8_t
  {
    SEPT_REPLY_NONE = 0, // No reply (yet)
    SEPT_REPLY_ACK,      // "$R:" or "$R;" - the command was accepted
    SEPT_REPLY_NACK      // "$R?" - the command was invalid
  } sept_reply_e;

  /**
   * @brief A struct to allow selective logging / processing of NMEA messages.
   *
   * Set the individual bits to pass the NMEA messages to the file buffer and/or processNMEA.
   * Setting bits.all will pass all messages to the file buffer and processNMEA.
   * The NMEA sentences are those listed in Appendix C of the mosaic Firmware Reference Guide.
   */
  typedef struct
  {
    union
    {
      uint32_t all;
      struct
      {
        uint32_t all : 1;
        uint32_t NMEA_ALM : 1;
        uint32_t NMEA_AVR : 1;
        uint32_t NMEA_DTM : 1;
        uint32_t NMEA_GBS : 1;
        uint32_t NMEA_GFA : 1;
        uint32_t NMEA_GGA : 1;
        uint32_t NMEA_GGK : 1;
        uint32_t NMEA_GGQ : 1;
        uint32_t NMEA_GLL : 1;
        uint32_t NMEA_GNS : 1;
        uint32_t NMEA_GRS : 1;
        uint32_t NMEA_GSA : 1;
        uint32_t NMEA_GST : 1;
        uint32_t NMEA_GSV : 1;
        uint32_t NMEA_HDT : 1;
        uint32_t NMEA_HRP : 1;
        uint32_t NMEA_RBD : 1;
        uint32_t NMEA_RBP : 1;
        uint32_t NMEA_RBV : 1;
        uint32_t NMEA_RMC : 1;
        uint32_t NMEA_ROT : 1;
        uint32_t NMEA_TFM : 1;
        uint32_t NMEA_THS : 1;
        uint32_t NMEA_TXT : 1;
        uint32_t NMEA_VTG : 1;
        uint32_t NMEA_ZDA : 1;
      } bits;
    };
  } sfe_septentrio_nmea_filtering_t;

  /** @brief An enum to make it easy to enable/disable selected NMEA messages for logging / processing */
  typedef enum : uint32_t
  {
    SFE_SEPTENTRIO_FILTER_NMEA_ALL = 0x00000001,
    SFE_SEPTENTRIO_FILTER_NMEA_ALM = 0x00000002,
    SFE_SEPTENTRIO_FILTER_NMEA_AVR = 0x00000004,
    SFE_SEPTENTRIO_FILTER_NMEA_DTM = 0x00000008,
    SFE_SEPTENTRIO_FILTER_NMEA_GBS = 0x00000010,
    SFE_SEPTENTRIO_FILTER_NMEA_GFA = 0x00000020,
    SFE_SEPTENTRIO_FILTER_NMEA_GGA = 0x00000040,
    SFE_SEPTENTRIO_FILTER_NMEA_GGK = 0x00000080,
    SFE_SEPTENTRIO_FILTER_NMEA_GGQ = 0x00000100,
    SFE_SEPTENTRIO_FILTER_NMEA_GLL = 0x00000200,
    SFE_SEPTENTRIO_FILTER_NMEA_GNS = 0x00000400,
    SFE_SEPTENTRIO_FILTER_NMEA_GRS = 0x00000800,
    SFE_SEPTENTRIO_FILTER_NMEA_GSA = 0x00001000,
    SFE_SEPTENTRIO_FILTER_NMEA_GST = 0x00002000,
    SFE_SEPTENTRIO_FILTER_NMEA_GSV = 0x00004000,
    SFE_SEPTENTRIO_FILTER_NMEA_HDT = 0x00008000,
    SFE_SEPTENTRIO_FILTER_NMEA_HRP = 0x00010000,
    SFE_SEPTENTRIO_FILTER_NMEA_RBD = 0x00020000,
    SFE_SEPTENTRIO_FILTER_NMEA_RBP = 0x00040000,
    SFE_SEPTENTRIO_FILTER_NMEA_RBV = 0x00080000,
    SFE_SEPTENTRIO_FILTER_NMEA_RMC = 0x00100000,
    SFE_SEPTENTRIO_FILTER_NMEA_ROT = 0x00200000,
    SFE_SEPTENTRIO_FILTER_NMEA_TFM = 0x00400000,
    SFE_SEPTENTRIO_FILTER_NMEA_THS = 0x00800000,
    SFE_SEPTENTRIO_FILTER_NMEA_TXT = 0x01000000,
    SFE_SEPTENTRIO_FILTER_NMEA_VTG = 0x02000000,
    SFE_SEPTENTRIO_FILTER_NMEA_ZDA = 0x04000000,
  } sfe_septentrio_nmea_filtering_e;

  /** @brief The NMEA sentence identifiers, in sfe_septentrio_nmea_filtering_e bit order (bit 1 onwards) */
  static const char *const septNmeaFilterNames[] = {
      "ALM", "AVR", "DTM", "GBS", "GFA", "GGA", "GGK", "GGQ", "GLL", "GNS", "GRS", "GSA", "GST",
      "GSV", "HDT", "HRP", "RBD", "RBP", "RBV", "RMC", "ROT", "TFM", "THS", "TXT", "VTG", "ZDA"};

} // namespace SparkFun_Septentrio_GNSS
