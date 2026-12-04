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
 * @file sfe_bus.h
 *
 * The physical layer abstraction. The Septentrio mosaic modules communicate over UART (COM1-COM4) or USB.
 * I2C and SPI are not supported by the mosaic modules, so only a Serial bus class is provided here.
 *
 *   GNSSDeviceBus  the abstract interface used by DevSeptentrioGNSS
 *   SfeSerial      Arduino: any Stream (HardwareSerial, SoftwareSerial, USB CDC...)
 *                  ESP-IDF: see sfe_bus_esp_idf.h (uart_port_t)
 *   SfePrint       the library's internal print helper (debug messages and message pass-through)
 */

#pragma once

#include "sfe_platform.h"

namespace SparkFun_Septentrio_GNSS
{
  /**
   * @brief Abstract interface to the physical layer. Derive from this class to support another transport.
   */
  class GNSSDeviceBus
  {
  public:
    virtual ~GNSSDeviceBus() {}

    /**
     * @brief Return the number of bytes waiting to be read from the module.
     * @return The number of bytes available.
     */
    virtual uint16_t available() = 0;

    /**
     * @brief Write bytes to the module.
     * @param data The bytes to write.
     * @param length The number of bytes to write.
     * @return The number of bytes actually written.
     */
    virtual uint16_t writeBytes(const uint8_t *data, uint16_t length) = 0;

    /**
     * @brief Read bytes from the module. Only call this for bytes which are known to be available().
     * @param data The buffer to read into.
     * @param length The number of bytes to read.
     * @return The number of bytes actually read.
     */
    virtual uint16_t readBytes(uint8_t *data, uint16_t length) = 0;
  };

#if defined(SFE_SEPTENTRIO_GNSS_ARDUINO)

  /**
   * @brief The SfeSerial bus class: UART communication via an Arduino Stream.
   */
  class SfeSerial : public GNSSDeviceBus
  {
  public:
    /**
     * @brief Construct an SfeSerial bus object with no port set yet.
     */
    SfeSerial(void) : _serialPort{nullptr} {}

    /**
     * @brief Initialize this Serial bus with a caller-supplied Stream. The Stream must already have been begun.
     *
     * Any stale data already in the processor's RX buffer is discarded.
     *
     * @param serialPort The Stream (e.g. Serial1) connected to the module.
     * @return true.
     */
    bool init(Stream &serialPort);

    uint16_t available();
    uint16_t writeBytes(const uint8_t *data, uint16_t length);
    uint16_t readBytes(uint8_t *data, uint16_t length);

  private:
    Stream *_serialPort;
  };

  /**
   * @brief The SfePrint class: the library's internal print helper, based around the Arduino Print class.
   */
  class SfePrint
  {
  public:
    SfePrint(void) { _outputPort = nullptr; }

    /**
     * @brief Set the Print object to send output to.
     * @param outputPort The Print (e.g. Serial) to use.
     */
    void init(Print &outputPort) { _outputPort = &outputPort; }

    /** @brief Stop sending output anywhere. */
    void end(void) { _outputPort = nullptr; }

    /** @brief true if an output port has been set. */
    bool enabled(void) const { return _outputPort != nullptr; }

    inline bool operator==(SfePrint const &other) const { return _outputPort == other._outputPort; }
    inline bool operator!=(SfePrint const &other) const { return !(*this == other); }

    void write(uint8_t c)
    {
      if (_outputPort != nullptr)
        _outputPort->write(c);
    }
    void write(const uint8_t *buffer, size_t length)
    {
      if (_outputPort != nullptr)
        _outputPort->write(buffer, length);
    }
    void print(const char *c)
    {
      if (_outputPort != nullptr)
        _outputPort->print(c);
    }
    void print(uint32_t value, int base = DEC)
    {
      if (_outputPort != nullptr)
        _outputPort->print(value, base);
    }
    void println()
    {
      if (_outputPort != nullptr)
        _outputPort->println();
    }
    void println(const char *c)
    {
      if (_outputPort != nullptr)
        _outputPort->println(c);
    }
    void println(uint32_t value, int base = DEC)
    {
      if (_outputPort != nullptr)
        _outputPort->println(value, base);
    }

  private:
    Print *_outputPort;
  };

  /** @brief The type used by the public API for debug and message output ports: enableDebugging(), setNMEAOutputPort(), etc. */
  typedef Print sfe_print_t;

#else // ESP-IDF and native (desktop unit test) builds

  /**
   * @brief SfeOutput: the non-Arduino equivalent of the Arduino Print class. It is the destination for debug
   * messages (enableDebugging) and for the NMEA / RTCM / SBF message pass-through
   * (setNMEAOutputPort, setRTCMOutputPort, setSBFOutputPort, setOutputPort).
   * Derive your own class from SfeOutput to send the data anywhere you like (a file, a socket, a queue).
   */
  class SfeOutput
  {
  public:
    virtual ~SfeOutput() {}
    virtual size_t write(const uint8_t *buffer, size_t length) = 0;
  };

  /** @brief Output to a user callback function */
  class SfeCallbackOutput : public SfeOutput
  {
  public:
    typedef void (*callback_t)(const uint8_t *buffer, size_t length, void *userContext);
    SfeCallbackOutput(callback_t callback, void *userContext = nullptr) : _callback(callback), _userContext(userContext) {}
    size_t write(const uint8_t *buffer, size_t length)
    {
      if (_callback != nullptr)
        _callback(buffer, length, _userContext);
      return length;
    }

  private:
    callback_t _callback;
    void *_userContext;
  };

  /**
   * @brief SfePrint: the library's internal print helper. Wraps an SfeOutput and does the formatting.
   */
  class SfePrint
  {
  public:
    SfePrint(void) { _outputPort = nullptr; }
    void init(SfeOutput &outputPort) { _outputPort = &outputPort; }
    void end(void) { _outputPort = nullptr; }
    bool enabled(void) const { return _outputPort != nullptr; }
    inline bool operator==(SfePrint const &other) const { return _outputPort == other._outputPort; }
    inline bool operator!=(SfePrint const &other) const { return !(*this == other); }
    void write(uint8_t c)
    {
      if (_outputPort != nullptr)
        _outputPort->write(&c, 1);
    }
    void write(const uint8_t *buffer, size_t length)
    {
      if (_outputPort != nullptr)
        _outputPort->write(buffer, length);
    }
    void print(const char *c)
    {
      if ((_outputPort != nullptr) && (c != nullptr))
        _outputPort->write((const uint8_t *)c, strlen(c));
    }
    void print(uint32_t value, int base = DEC)
    {
      char buf[12];
      if (base == HEX)
        snprintf(buf, sizeof(buf), "%lX", (unsigned long)value);
      else
        snprintf(buf, sizeof(buf), "%lu", (unsigned long)value);
      print(buf);
    }
    void println() { print("\r\n"); }
    void println(const char *c)
    {
      print(c);
      println();
    }
    void println(uint32_t value, int base = DEC)
    {
      print(value, base);
      println();
    }

  private:
    SfeOutput *_outputPort;
  };

  /** @brief The type used by the public API for debug and message output ports: enableDebugging(), setNMEAOutputPort(), etc. */
  typedef SfeOutput sfe_print_t;

#endif // SFE_SEPTENTRIO_GNSS_ARDUINO

} // namespace SparkFun_Septentrio_GNSS

#if defined(SFE_SEPTENTRIO_GNSS_ESP_IDF)
// ESP-IDF bus class (SfeSerial) and output ports (SfeStdoutOutput, SfeUartOutput)
#include "sfe_bus_esp_idf.h"
#endif
