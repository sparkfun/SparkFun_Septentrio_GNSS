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
 * @file septentrio_GNSS.cpp
 *
 * DevSeptentrioGNSS: initialization, the incoming data parser (SBF, NMEA, RTCM and ASCII command replies),
 * ASCII commands and Stream management. The generic message access, logging and helper methods are in
 * septentrio_GNSS_messages.cpp.
 */

#include "septentrio_GNSS.h"

#include <stdio.h>
#include <stdlib.h>

namespace SparkFun_Septentrio_GNSS
{
  // The SBF CRC: CRC-CCITT (polynomial 0x1021), seed 0, no reflection, no final XOR.
  // Computed over the ID, Length and body - i.e. from byte 4 to the end of the block. See section 4.1.1.
  static uint16_t sbfCRC(const uint8_t *buf, uint16_t len)
  {
    uint16_t crc = 0;
    for (uint16_t i = 0; i < len; i++)
    {
      crc ^= ((uint16_t)buf[i]) << 8;
      for (uint8_t b = 0; b < 8; b++)
      {
        if (crc & 0x8000)
          crc = (uint16_t)((crc << 1) ^ 0x1021);
        else
          crc = (uint16_t)(crc << 1);
      }
    }
    return crc;
  }

  // Case-insensitive string compare (the command interface is case-insensitive)
  static bool sameText(const char *a, const char *b)
  {
    if ((a == nullptr) || (b == nullptr))
      return false;
    while (*a && *b)
    {
      char ca = *a++, cb = *b++;
      if ((ca >= 'a') && (ca <= 'z'))
        ca = (char)(ca - 'a' + 'A');
      if ((cb >= 'a') && (cb <= 'z'))
        cb = (char)(cb - 'a' + 'A');
      if (ca != cb)
        return false;
    }
    return (*a == 0) && (*b == 0);
  }

  // Look up an interval by name. Case-insensitive
  static sept_interval_e intervalFromName(const char *name)
  {
    for (uint8_t i = 0; i < (uint8_t)SEPT_INTERVAL_UNKNOWN; i++)
      if (sameText(name, septIntervalNames[i]))
        return (sept_interval_e)i;
    return SEPT_INTERVAL_UNKNOWN;
  }

  //////////////////////////////////////////////////////////////////////////////////////////////////
  // Construction / destruction

  DevSeptentrioGNSS::DevSeptentrioGNSS(void)
  {
    _logNMEA.all = 0;     // Default to passing no NMEA messages to the file buffer
    _processNMEA.all = 0; // Default to passing no NMEA messages to processNMEA
    _processNMEA.bits.all = 1;
    _ourCd[0] = 0;
    _promptBuf[0] = 0;
    memset(_nmeaAddressField, 0, sizeof(_nmeaAddressField));
    memset(_storedNMEAID, 0, sizeof(_storedNMEAID));
    memset(_nmeaStreamOf, 0, sizeof(_nmeaStreamOf));
    memset(_nmeaInternalStreamOf, 0, sizeof(_nmeaInternalStreamOf));
    for (uint8_t i = 0; i < 10; i++)
    {
      strcpy(_sbfStreams[i].cd, "none");
      _sbfStreams[i].interval = SEPT_INTERVAL_OFF;
      _sbfStreams[i].inUse = false;
      _sbfStreams[i].ours = false;
      _nmeaStreams[i] = _sbfStreams[i];
    }
  }

  DevSeptentrioGNSS::~DevSeptentrioGNSS(void)
  {
    end();
  }

  void DevSeptentrioGNSS::end(void)
  {
    if (_sbfBuffer != nullptr)
    {
      delete[] _sbfBuffer;
      _sbfBuffer = nullptr;
    }
    if (_nmeaWorking != nullptr)
    {
      delete[] _nmeaWorking;
      _nmeaWorking = nullptr;
    }
    if (_rtcmWorking != nullptr)
    {
      delete[] _rtcmWorking;
      _rtcmWorking = nullptr;
    }
    if (_replyBuffer != nullptr)
    {
      delete[] _replyBuffer;
      _replyBuffer = nullptr;
    }
    if (_fileBuffer != nullptr)
    {
      delete[] _fileBuffer;
      _fileBuffer = nullptr;
    }
    if (_rtcmBuffer != nullptr)
    {
      delete[] _rtcmBuffer;
      _rtcmBuffer = nullptr;
    }
    deleteLock();
  }

  //////////////////////////////////////////////////////////////////////////////////////////////////
  // Initialization

  bool DevSeptentrioGNSS::init(uint16_t maxWait, bool assumeSuccess)
  {
    if (!createLock())
    {
      debugPrintln("init: createLock failed!", true); // Important
      return false;
    }

    _signsOfLife = false;
    _currentSentence = SFE_SEPTENTRIO_SENTENCE_TYPE_NONE;
    _atLineStart = true;
    _promptLen = 0;

    // Allocate the working buffers
    if (_sbfBuffer == nullptr)
      _sbfBuffer = new uint8_t[_sbfBufferSize];
    if (_nmeaWorking == nullptr)
      _nmeaWorking = new uint8_t[_maxNMEAByteCount + 1];
    if (_rtcmWorking == nullptr)
      _rtcmWorking = new uint8_t[SFE_SEPTENTRIO_GNSS_MAX_RTCM_FRAME];
    if (_replyBuffer == nullptr)
      _replyBuffer = new char[_replyBufferSize + 1];
    if ((_sbfBuffer == nullptr) || (_nmeaWorking == nullptr) || (_rtcmWorking == nullptr) || (_replyBuffer == nullptr))
    {
      debugPrintln("init: RAM allocation failed!", true); // Important
      return false;
    }
    _replyBuffer[0] = 0;

    createFileBuffer();
    createRTCMBuffer();

    // Send the escape sequence (SSSSSSSSSS), then wait for the prompt.
    // The escape sequence switches a connection from a data input mode back to command input (see setDataInOut).
    // If the connection is already accepting commands, the receiver simply replies with the prompt.
    bool connected = false;
    for (uint8_t attempt = 0; (attempt < 2) && !connected; attempt++)
    {
      _promptSeen = false;
      if (attempt == 0)
        sendCommand("SSSSSSSSSS", maxWait);
      else
        sendCommand("", maxWait); // Just CR LF: the receiver replies with the prompt
      connected = _promptSeen;
    }

    if (connected)
    {
      debugPrint("init: connected on ");
      debugPrintln(_ourCd);
      readStreamConfiguration();
    }
    else
    {
      debugPrintln("init: no prompt received", true); // Important
    }

    return (connected || assumeSuccess);
  }

  bool DevSeptentrioGNSS::isConnected(uint16_t maxWait)
  {
    _promptSeen = false;
    sendCommand("", maxWait);
    return _promptSeen;
  }

  void DevSeptentrioGNSS::setCommunicationBus(GNSSDeviceBus &theBus)
  {
    _sfeBus = &theBus;
  }

  void DevSeptentrioGNSS::setConnectionDescriptor(const char *cd)
  {
    if (cd == nullptr)
      return;
    strncpy(_ourCd, cd, sizeof(_ourCd) - 1);
    _ourCd[sizeof(_ourCd) - 1] = 0;
  }

  uint16_t DevSeptentrioGNSS::available(void)
  {
    return (_sfeBus != nullptr) ? _sfeBus->available() : 0;
  }

  uint16_t DevSeptentrioGNSS::writeBytes(const uint8_t *data, uint16_t length)
  {
    return (_sfeBus != nullptr) ? _sfeBus->writeBytes(data, length) : 0;
  }

  uint16_t DevSeptentrioGNSS::readBytes(uint8_t *data, uint16_t length)
  {
    return (_sfeBus != nullptr) ? _sfeBus->readBytes(data, length) : 0;
  }

  void DevSeptentrioGNSS::setMaxNMEAByteCount(int16_t newMax)
  {
    if (newMax < 16)
      newMax = 16;
    if (newMax > 1024)
      newMax = 1024;
    if (_nmeaWorking != nullptr)
    {
      delete[] _nmeaWorking;
      _nmeaWorking = new uint8_t[newMax + 1];
    }
    _maxNMEAByteCount = newMax;
    _currentSentence = SFE_SEPTENTRIO_SENTENCE_TYPE_NONE;
  }

  int16_t DevSeptentrioGNSS::getMaxNMEAByteCount(void)
  {
    return _maxNMEAByteCount;
  }

  void DevSeptentrioGNSS::setSBFBufferSize(uint16_t bufferSize)
  {
    if (_sbfBuffer != nullptr)
    {
      debugPrintln("setSBFBufferSize: call this before begin", true);
      return;
    }
    if (bufferSize < 64)
      bufferSize = 64;
    _sbfBufferSize = bufferSize;
  }

  void DevSeptentrioGNSS::setCommandReplyBufferSize(uint16_t bufferSize)
  {
    if (_replyBuffer != nullptr)
    {
      debugPrintln("setCommandReplyBufferSize: call this before begin", true);
      return;
    }
    if (bufferSize < 64)
      bufferSize = 64;
    _replyBufferSize = bufferSize;
  }

  //////////////////////////////////////////////////////////////////////////////////////////////////
  // Debug and pass-through ports

  void DevSeptentrioGNSS::enableDebugging(sfe_print_t &debugPort, bool printLimitedDebug)
  {
    _debugSerial.init(debugPort);
    _printDebug = true;
    _printLimitedDebug = printLimitedDebug;
    sbfMessages.copyDebugStateFrom(*this);
    nmeaMessages.copyDebugStateFrom(*this);
    rtcmMessages.copyDebugStateFrom(*this);
  }

  void DevSeptentrioGNSS::disableDebugging(void)
  {
    _printDebug = false;
    _printLimitedDebug = false;
    sbfMessages.copyDebugStateFrom(*this);
    nmeaMessages.copyDebugStateFrom(*this);
    rtcmMessages.copyDebugStateFrom(*this);
  }

  const char *DevSeptentrioGNSS::statusString(sfe_septentrio_status_e stat)
  {
    switch (stat)
    {
    case SFE_SEPTENTRIO_STATUS_SUCCESS:
      return "Success";
    case SFE_SEPTENTRIO_STATUS_FAIL:
      return "General Failure";
    case SFE_SEPTENTRIO_STATUS_CRC_FAIL:
      return "CRC Fail";
    case SFE_SEPTENTRIO_STATUS_TIMEOUT:
      return "Timeout";
    case SFE_SEPTENTRIO_STATUS_COMMAND_NACK:
      return "Command not accepted";
    case SFE_SEPTENTRIO_STATUS_OUT_OF_RANGE:
      return "Out of range";
    case SFE_SEPTENTRIO_STATUS_INVALID_ARG:
      return "Invalid Arg";
    case SFE_SEPTENTRIO_STATUS_INVALID_OPERATION:
      return "Invalid operation";
    case SFE_SEPTENTRIO_STATUS_MEM_ERR:
      return "Memory Error";
    case SFE_SEPTENTRIO_STATUS_HW_ERR:
      return "Hardware Error";
    case SFE_SEPTENTRIO_STATUS_DATA_SENT:
      return "Data Sent";
    case SFE_SEPTENTRIO_STATUS_DATA_RECEIVED:
      return "Data Received";
    case SFE_SEPTENTRIO_STATUS_NO_FREE_STREAM:
      return "No free Stream";
    default:
      return "Unknown Status";
    }
  }

  void DevSeptentrioGNSS::setOutputPort(sfe_print_t &outputPort) { _outputPort.init(outputPort); }
  void DevSeptentrioGNSS::setNMEAOutputPort(sfe_print_t &outputPort) { _nmeaOutputPort.init(outputPort); }
  void DevSeptentrioGNSS::setRTCMOutputPort(sfe_print_t &outputPort) { _rtcmOutputPort.init(outputPort); }
  void DevSeptentrioGNSS::setSBFOutputPort(sfe_print_t &outputPort) { _sbfOutputPort.init(outputPort); }

  //////////////////////////////////////////////////////////////////////////////////////////////////
  // Data processing

  bool DevSeptentrioGNSS::checkSeptentrio(void)
  {
    return checkSeptentrioInternal(true);
  }

  // Read and process the available data. takeLock: lock() / unlock() around each bus access. pushRawData calls this
  // with takeLock false, because it already holds the lock. The lock is released before the data is processed.
  bool DevSeptentrioGNSS::checkSeptentrioInternal(bool takeLock)
  {
    if ((_sfeBus == nullptr) || (_sbfBuffer == nullptr))
      return false;

    if (takeLock && !lock())
      return false;
    uint16_t avail = available();
    if (takeLock)
      unlock();
    if (avail == 0)
      return false;

    uint8_t chunk[64];
    while (avail > 0)
    {
      uint16_t toRead = (avail > sizeof(chunk)) ? (uint16_t)sizeof(chunk) : avail;
      if (takeLock && !lock())
        break;
      uint16_t got = readBytes(chunk, toRead);
      if (takeLock)
        unlock();
      if (got == 0)
        break;
      for (uint16_t i = 0; i < got; i++)
        process(chunk[i]);
      avail -= got;
    }
    return true;
  }

  // Process one incoming byte. Identify the data type from the first byte(s), then hand over to the dedicated processor:
  //   "$@"          SBF block
  //   "$R"          ASCII command reply, terminated by the prompt (e.g. "COM1>")
  //   "$" + other   NMEA sentence
  //   0xD3          RTCM v3 frame
  //   "COM1>" etc.  A prompt on its own (the reply to an empty command)
  void DevSeptentrioGNSS::process(uint8_t incoming)
  {
    _outputPort.write(incoming); // Echo this byte to the output port

    switch (_currentSentence)
    {
    case SFE_SEPTENTRIO_SENTENCE_TYPE_NONE:
      if (incoming == '$')
      {
        _currentSentence = SFE_SEPTENTRIO_SENTENCE_TYPE_DOLLAR;
        _promptLen = 0;
      }
      else if (incoming == 0xD3)
      {
        _currentSentence = SFE_SEPTENTRIO_SENTENCE_TYPE_RTCM;
        _rtcmFrameCounter = 0;
        _promptLen = 0;
        processRTCMbyte(incoming);
      }
      else
      {
        checkPrompt(incoming); // Could be a prompt on its own
      }
      break;

    case SFE_SEPTENTRIO_SENTENCE_TYPE_DOLLAR:
      if (incoming == '@')
      {
        _currentSentence = SFE_SEPTENTRIO_SENTENCE_TYPE_SBF;
        _sbfCounter = 0;
        _sbfSkipping = false;
        processSBFbyte('$');
        processSBFbyte(incoming);
      }
      else if (incoming == 'R')
      {
        _currentSentence = SFE_SEPTENTRIO_SENTENCE_TYPE_REPLY;
        _replyLength = 0;
        _replyType = SEPT_REPLY_NONE;
        _replyComplete = false;
        _atLineStart = false;
        _promptLen = 0;
        processReplyByte('$');
        processReplyByte(incoming);
      }
      else
      {
        _currentSentence = SFE_SEPTENTRIO_SENTENCE_TYPE_NMEA;
        _nmeaByteCounter = 0;
        processNMEAbyte('$');
        if (_currentSentence == SFE_SEPTENTRIO_SENTENCE_TYPE_NMEA)
          processNMEAbyte(incoming);
      }
      break;

    case SFE_SEPTENTRIO_SENTENCE_TYPE_SBF:
      processSBFbyte(incoming);
      break;

    case SFE_SEPTENTRIO_SENTENCE_TYPE_NMEA:
      processNMEAbyte(incoming);
      break;

    case SFE_SEPTENTRIO_SENTENCE_TYPE_RTCM:
      processRTCMbyte(incoming);
      break;

    case SFE_SEPTENTRIO_SENTENCE_TYPE_REPLY:
      processReplyByte(incoming);
      break;
    }
  }

  // Prompt detection. A prompt is three or four upper case letters / digits, followed by '>', at the start of a line:
  // e.g. "COM1>", "USB2>", "IP10>". "STOP>" follows a reset. Returns true when a complete prompt has been seen.
  bool DevSeptentrioGNSS::checkPrompt(uint8_t incoming)
  {
    if ((incoming == '\r') || (incoming == '\n'))
    {
      _atLineStart = true;
      _promptLen = 0;
      return false;
    }
    if (!_atLineStart)
      return false;
    if (incoming == '>')
    {
      bool isPrompt = (_promptLen >= 3) && (_promptLen <= 4);
      if (isPrompt)
      {
        _promptBuf[_promptLen] = 0;
        if (strcmp(_promptBuf, "STOP") != 0)
          setConnectionDescriptor(_promptBuf);
        _promptSeen = true;
        _replyComplete = true;
        _signsOfLife = true;
      }
      _atLineStart = false;
      _promptLen = 0;
      return isPrompt;
    }
    bool alnum = ((incoming >= 'A') && (incoming <= 'Z')) || ((incoming >= '0') && (incoming <= '9'));
    if (alnum && (_promptLen < 4))
    {
      _promptBuf[_promptLen++] = (char)incoming;
      return false;
    }
    _atLineStart = false; // Not a prompt
    _promptLen = 0;
    return false;
  }

  //////////////////////////////////////////////////////////////////////////////////////////////////
  // SBF

  void DevSeptentrioGNSS::processSBFbyte(uint8_t incoming)
  {
    if (_sbfOutputPort != _outputPort)
      _sbfOutputPort.write(incoming);

    if (_sbfCounter < _sbfBufferSize)
      _sbfBuffer[_sbfCounter] = incoming;
    _sbfCounter++;

    if (_sbfCounter == 8) // We have the header: Sync, CRC, ID, Length
    {
      _sbfLength = (uint16_t)_sbfBuffer[6] | ((uint16_t)_sbfBuffer[7] << 8);
      uint16_t blockNumber = ((uint16_t)_sbfBuffer[4] | ((uint16_t)_sbfBuffer[5] << 8)) & 0x1FFF;
      // Length must be a multiple of 4, and at least the header plus the time stamp
      if (((_sbfLength & 0x03) != 0) || (_sbfLength < 16))
      {
        debugPrintln("processSBFbyte: invalid Length. Not an SBF block?");
        _currentSentence = SFE_SEPTENTRIO_SENTENCE_TYPE_NONE;
        _atLineStart = false;
        return;
      }
      if (_sbfLength > _sbfBufferSize)
      {
        // Too long to buffer. If this is a block we know, skip over it. Otherwise this was probably a false sync
        if (sbfMessages.find(blockNumber) != nullptr)
        {
          debugPrint("processSBFbyte: block too long for the SBF buffer. Skipping. Number: ", true);
          debugPrint(blockNumber, true);
          debugPrint(" Length: ", true);
          debugPrintln(_sbfLength, true);
          _sbfSkipping = true;
        }
        else
        {
          _currentSentence = SFE_SEPTENTRIO_SENTENCE_TYPE_NONE;
          _atLineStart = false;
          return;
        }
      }
    }

    if ((_sbfCounter >= 8) && (_sbfCounter == _sbfLength)) // Block complete
    {
      if (!_sbfSkipping)
        processSBFblock();
      _currentSentence = SFE_SEPTENTRIO_SENTENCE_TYPE_NONE;
      _atLineStart = true; // A prompt could follow
      _promptLen = 0;
    }
  }

  void DevSeptentrioGNSS::processSBFblock(void)
  {
    uint16_t crc = (uint16_t)_sbfBuffer[2] | ((uint16_t)_sbfBuffer[3] << 8);
    if (sbfCRC(&_sbfBuffer[4], (uint16_t)(_sbfLength - 4)) != crc)
    {
      debugPrintln("processSBFblock: CRC fail!", true); // Important
      return;
    }

    _signsOfLife = true;

    uint16_t blockNumber = ((uint16_t)_sbfBuffer[4] | ((uint16_t)_sbfBuffer[5] << 8)) & 0x1FFF;
    sbfMessage *msg = sbfMessages.find(blockNumber);

    if (msg != nullptr)
    {
      if (sbfMessages.wanted(msg, _pollBlock))
        sbfMessages.storeBlock(msg, _sbfBuffer, _sbfLength);
      if (msg->_addToFileBuffer)
        storeFileBytes(_sbfBuffer, _sbfLength);
    }
  }

  //////////////////////////////////////////////////////////////////////////////////////////////////
  // NMEA

  void DevSeptentrioGNSS::processNMEAbyte(uint8_t incoming)
  {
    // A corrupt sentence must not swallow what follows it: a '$' (the start of the next sentence, SBF block or
    // reply), or a CR / LF before the "*hh" checksum, ends the sentence
    if (_nmeaByteCounter > 0)
    {
      if (incoming == '$')
      {
        _currentSentence = SFE_SEPTENTRIO_SENTENCE_TYPE_DOLLAR;
        _promptLen = 0;
        return;
      }
      if ((incoming == '\r') || (incoming == '\n'))
      {
        _currentSentence = SFE_SEPTENTRIO_SENTENCE_TYPE_NONE;
        _atLineStart = true;
        _promptLen = 0;
        return;
      }
    }

    if ((_nmeaByteCounter == 0) && (incoming != '$'))
    {
      _currentSentence = SFE_SEPTENTRIO_SENTENCE_TYPE_NONE; // Something went wrong. Reset.
      return;
    }
    if ((_nmeaByteCounter == 1) && (incoming != 'G') && (incoming != 'P') && (incoming != 'B'))
    {
      // Septentrio talker IDs: GP, GL, GA, GB, GQ, GI, GN; BD; and proprietary $P (PSSN, PTNL)
      _currentSentence = SFE_SEPTENTRIO_SENTENCE_TYPE_NONE; // Not NMEA. Reset.
      _atLineStart = false;
      return;
    }

    if ((_nmeaByteCounter >= 0) && (_nmeaByteCounter <= 5))
    {
      _nmeaAddressField[_nmeaByteCounter] = (char)incoming; // Store the start character and NMEA address field
      if (_nmeaByteCounter >= 3)
        _storedNMEAID[_nmeaByteCounter - 3] = (char)incoming; // Store just the ID ("GGA" etc.) for quick reference
    }

    if (_nmeaByteCounter == 5)
    {
      _storedNMEAID[3] = 0;
      _nmeaProprietary = (_nmeaAddressField[1] == 'P');
      if (_nmeaProprietary)
        _storedNMEAID[0] = 0; // Proprietary sentences ($PSSN,HRP) are only logged with the 'all' mask, and passed to processNMEA

      _nmeaWorkingLength = 6;
      memset(_nmeaWorking, 0, _maxNMEAByteCount + 1);
      memcpy(_nmeaWorking, _nmeaAddressField, 6);

      if (processThisNMEA(_storedNMEAID))
      {
        for (uint8_t i = 0; i < 6; i++)
        {
          processNMEA(_nmeaAddressField[i]);
          if (_outputPort != _nmeaOutputPort)
            _nmeaOutputPort.write((uint8_t)_nmeaAddressField[i]);
        }
      }
    }

    if ((_nmeaByteCounter > 5) || (_nmeaByteCounter < 0))
    {
      if (_nmeaWorkingLength < _maxNMEAByteCount)
        _nmeaWorking[_nmeaWorkingLength++] = incoming;
      if (processThisNMEA(_storedNMEAID))
      {
        processNMEA((char)incoming);
        if (_outputPort != _nmeaOutputPort)
          _nmeaOutputPort.write(incoming);
      }
    }

    if (incoming == '*')
      _nmeaByteCounter = -5; // We are expecting * plus two checksum bytes plus CR and LF

    _nmeaByteCounter++;

    if (_nmeaByteCounter == _maxNMEAByteCount) // Check if we have processed too many bytes
    {
      _currentSentence = SFE_SEPTENTRIO_SENTENCE_TYPE_NONE; // Something went wrong. Reset.
      _atLineStart = false;
      return;
    }

    if (_nmeaByteCounter == 0) // Done: "*hh\r\n" received
    {
      _currentSentence = SFE_SEPTENTRIO_SENTENCE_TYPE_NONE;
      _atLineStart = true;
      _promptLen = 0;

      // Check the checksum: the exclusive-OR of all characters between the $ and the *
      uint8_t checksum = 0;
      uint16_t i = 1;
      while ((i < _nmeaWorkingLength) && (_nmeaWorking[i] != '*'))
        checksum ^= _nmeaWorking[i++];
      if ((i + 2) >= _nmeaWorkingLength)
        return; // No '*' found
      const char hex[] = "0123456789ABCDEF";
      if ((_nmeaWorking[i + 1] != hex[checksum >> 4]) || (_nmeaWorking[i + 2] != hex[checksum & 0x0F]))
      {
        debugPrintln("processNMEAbyte: NMEA checksum fail!", true); // Important
        return;
      }

      _signsOfLife = true;
      uint16_t sentenceLength = i + 3; // Up to and including the checksum. Excluding CR LF

      // Store it, if it has storage
      nmeaMessage *msg = _nmeaProprietary ? nullptr : nmeaMessages.find(_storedNMEAID);
      if ((msg != nullptr) && ((msg->_storage != nullptr) || (msg->_callbackPtr != nullptr) || ((_pollNMEA != nullptr) && msg->amI(_pollNMEA))))
      {
        _nmeaWorking[sentenceLength] = 0;
        nmeaMessages.storePayload(_storedNMEAID, _nmeaWorking, sentenceLength);
      }

      // Log it, if required. Log the complete sentence, including CR LF
      if (logThisNMEA(_storedNMEAID) || ((msg != nullptr) && msg->_addToFileBuffer))
      {
        uint8_t crlf[2] = {'\r', '\n'};
        storeFileBytes(_nmeaWorking, sentenceLength);
        storeFileBytes(crlf, 2);
      }
    }
  }

  int8_t DevSeptentrioGNSS::nmeaIndex(const char *msgId)
  {
    if (msgId == nullptr)
      return -1;
    for (uint8_t i = 0; i < sizeof(septNmeaFilterNames) / sizeof(septNmeaFilterNames[0]); i++)
      if (strcmp(msgId, septNmeaFilterNames[i]) == 0)
        return (int8_t)i;
    return -1;
  }

  bool DevSeptentrioGNSS::logThisNMEA(const char *msgId)
  {
    if (_logNMEA.bits.all == 1)
      return true;
    int8_t idx = nmeaIndex(msgId);
    if (idx < 0)
      return false;
    return (_logNMEA.all & (1UL << (idx + 1))) != 0;
  }

  bool DevSeptentrioGNSS::processThisNMEA(const char *msgId)
  {
    if (_processNMEA.bits.all == 1)
      return true;
    int8_t idx = nmeaIndex(msgId);
    if (idx < 0)
      return false;
    return (_processNMEA.all & (1UL << (idx + 1))) != 0;
  }

  bool DevSeptentrioGNSS::doesThisNMEAHaveStorage(const char *msgId)
  {
    nmeaMessage *msg = nmeaMessages.find(msgId);
    return (msg != nullptr) && (msg->_storage != nullptr);
  }

  // The default NMEA processor does nothing. Override it to pipe the characters to (e.g.) TinyGPS or MicroNMEA
  void DevSeptentrioGNSS::processNMEA(char incoming)
  {
    (void)incoming;
  }

  //////////////////////////////////////////////////////////////////////////////////////////////////
  // RTCM v3
  //
  // Byte 0:      0xD3
  // Bytes 1-2:   6 reserved bits, 10-bit message length
  // Bytes 3...:  the message. The first 12 bits are the message number (DF002)
  // Last 3:      CRC-24Q

  void DevSeptentrioGNSS::crc24q(uint8_t incoming, uint32_t *checksum)
  {
    uint32_t crc = *checksum; // Seed is 0

    crc ^= ((uint32_t)incoming) << 16; // XOR-in incoming

    for (uint8_t i = 0; i < 8; i++)
    {
      crc <<= 1;
      if (crc & 0x1000000)
        crc ^= 0x01864CFB; // CRC-24Q
    }

    *checksum = crc & 0xFFFFFF;
  }

  void DevSeptentrioGNSS::processRTCMbyte(uint8_t incoming)
  {
    if (_rtcmFrameCounter == 1)
    {
      if ((incoming & 0xFC) != 0) // The 6 reserved bits must be zero
      {
        _currentSentence = SFE_SEPTENTRIO_SENTENCE_TYPE_NONE;
        _atLineStart = false;
        return;
      }
      _rtcmLength = (uint16_t)(incoming & 0x03) << 8;
    }
    else if (_rtcmFrameCounter == 2)
    {
      _rtcmLength |= incoming;
    }

    if (_rtcmFrameCounter == 0)
      _rtcmCRC = 0;
    if (_rtcmFrameCounter < SFE_SEPTENTRIO_GNSS_MAX_RTCM_FRAME)
      _rtcmWorking[_rtcmFrameCounter] = incoming;
    if ((_rtcmFrameCounter < 3) || (_rtcmFrameCounter < (_rtcmLength + 3)))
      crc24q(incoming, &_rtcmCRC);

    processRTCM(incoming); // Expose this byte to the user
    if (_outputPort != _rtcmOutputPort)
      _rtcmOutputPort.write(incoming);

    _rtcmFrameCounter++;

    if ((_rtcmFrameCounter > 3) && (_rtcmFrameCounter == (_rtcmLength + 6))) // Frame complete
    {
      _currentSentence = SFE_SEPTENTRIO_SENTENCE_TYPE_NONE;
      _atLineStart = true;
      _promptLen = 0;

      uint32_t expected = ((uint32_t)_rtcmWorking[_rtcmLength + 3] << 16) | ((uint32_t)_rtcmWorking[_rtcmLength + 4] << 8) | _rtcmWorking[_rtcmLength + 5];
      if (expected != _rtcmCRC)
      {
        debugPrintln("processRTCMbyte: RTCM CRC fail!", true); // Important
        return;
      }

      _signsOfLife = true;
      uint16_t frameLength = _rtcmLength + 6;
      uint16_t messageNumber = (_rtcmLength >= 2) ? (uint16_t)(((uint16_t)_rtcmWorking[3] << 4) | (_rtcmWorking[4] >> 4)) : 0;

      debugPrint("processRTCMbyte: RTCM message ");
      debugPrintln(messageNumber);

      if (logThisRTCM(messageNumber))
        storeFileBytes(_rtcmWorking, frameLength);

      // If there is space in the RTCM buffer, store the data there too
      if (rtcmBufferSpaceAvailable() >= frameLength)
        storeRTCMBytes(_rtcmWorking, frameLength);

      // Store it for callbacks / getLatestRTCM
      rtcmMessage *msg = rtcmMessages.find(messageNumber);
      if ((msg != nullptr) && ((msg->_storage != nullptr) || (msg->_callbackPtr != nullptr)))
        rtcmMessages.storeFrame(msg, _rtcmWorking, frameLength);
    }
  }

  bool DevSeptentrioGNSS::logThisRTCM(uint16_t messageNumber)
  {
    for (uint8_t i = 0; i < _numLogRTCM; i++)
      if ((_logRTCM[i] == 0) || (_logRTCM[i] == messageNumber))
        return true;
    return false;
  }

  // The default RTCM processor does nothing. Override it to (e.g.) push the bytes to an NTRIP Caster
  void DevSeptentrioGNSS::processRTCM(uint8_t incoming)
  {
    (void)incoming;
  }

  //////////////////////////////////////////////////////////////////////////////////////////////////
  // ASCII command replies

  void DevSeptentrioGNSS::processReplyByte(uint8_t incoming)
  {
    if (_replyLength == 2) // The third character identifies the reply type
    {
      if ((incoming == ':') || (incoming == ';'))
        _replyType = SEPT_REPLY_ACK;
      else if (incoming == '?')
        _replyType = SEPT_REPLY_NACK;
    }

    if (checkPrompt(incoming)) // The prompt ends the reply
    {
      // Remove the prompt characters which were stored before the '>'
      uint8_t promptChars = (uint8_t)strlen(_ourCd);
      if (strcmp(_promptBuf, "STOP") == 0)
        promptChars = 4;
      _replyLength = (_replyLength >= promptChars) ? (uint16_t)(_replyLength - promptChars) : 0;
      while ((_replyLength > 0) && ((_replyBuffer[_replyLength - 1] == '\r') || (_replyBuffer[_replyLength - 1] == '\n')))
        _replyLength--;
      _replyBuffer[_replyLength] = 0;
      _currentSentence = SFE_SEPTENTRIO_SENTENCE_TYPE_NONE;
      return;
    }

    if (_replyLength < _replyBufferSize)
      _replyBuffer[_replyLength++] = (char)incoming;
    _replyBuffer[_replyLength] = 0;
  }

  const char *DevSeptentrioGNSS::getCommandReply(void)
  {
    return (_replyBuffer != nullptr) ? _replyBuffer : "";
  }

  bool DevSeptentrioGNSS::waitForReply(uint16_t maxWait)
  {
    unsigned long start = sfe_millis();
    while ((sfe_millis() - start) < maxWait)
    {
      checkSeptentrio();
      if (_replyComplete)
        return true;
      sfe_delay(1); // Allow an RTOS to get an elbow in
    }
    return false;
  }

  sept_reply_e DevSeptentrioGNSS::sendCommand(const char *command, uint16_t maxWait)
  {
    if (command == nullptr)
      return SEPT_REPLY_NONE;

    // Process anything already waiting, so it cannot be mistaken for the reply
    checkSeptentrio();

    _replyComplete = false;
    _replyType = SEPT_REPLY_NONE;
    _replyLength = 0;
    if (_replyBuffer != nullptr)
      _replyBuffer[0] = 0;

    debugPrint("sendCommand: ");
    debugPrintln(command);

    // Lock the bus while the command is written, so the command and its CR LF cannot be split by another task
    if (!lock())
    {
      debugPrintln("sendCommand: lock failed!", true); // Important
      return SEPT_REPLY_NONE;
    }
    writeBytes((const uint8_t *)command, (uint16_t)strlen(command));
    const uint8_t crlf[2] = {'\r', '\n'};
    writeBytes(crlf, 2);
    unlock();

    if (maxWait == 0)
      return SEPT_REPLY_NONE;

    if (!waitForReply(maxWait))
    {
      debugPrint("sendCommand: no reply to: ", true);
      debugPrintln(command, true);
      return SEPT_REPLY_NONE;
    }

    if (_replyType == SEPT_REPLY_NACK)
    {
      debugPrint("sendCommand: command not accepted: ", true);
      debugPrintln(getCommandReply(), true);
    }

    return _replyType;
  }

  bool DevSeptentrioGNSS::pushRawData(const uint8_t *dataBytes, size_t numDataBytes, bool callProcessBuffer)
  {
    if ((dataBytes == nullptr) || (numDataBytes == 0))
      return false;
    // Hold the lock for the whole push, so the data (e.g. an RTCM frame) cannot be split by another task's command
    if (!lock())
      return false;
    size_t pushed = 0;
    bool success = true;
    while (pushed < numDataBytes)
    {
      size_t chunk = numDataBytes - pushed;
      if (chunk > 64)
        chunk = 64;
      uint16_t written = writeBytes(&dataBytes[pushed], (uint16_t)chunk);
      if (written == 0)
      {
        success = false;
        break;
      }
      pushed += written;
      if (callProcessBuffer)
        checkSeptentrioInternal(false); // Keep the RX buffer from overflowing during a large push. We hold the lock already
    }
    unlock();
    return success;
  }

  //////////////////////////////////////////////////////////////////////////////////////////////////
  // Streams

  bool DevSeptentrioGNSS::setSBFOutput(uint8_t stream, const char *cd, const char *messages, sept_interval_e interval)
  {
    if ((stream < 1) || (stream > 10) || (cd == nullptr) || (messages == nullptr) || (interval >= SEPT_INTERVAL_UNKNOWN))
      return false;
    char cmd[512];
    snprintf(cmd, sizeof(cmd), "setSBFOutput, Stream%d, %s, %s, %s", stream, cd, messages, septIntervalNames[interval]);
    if (sendCommand(cmd) != SEPT_REPLY_ACK)
      return false;
    sept_stream_t *s = &_sbfStreams[stream - 1];
    strncpy(s->cd, cd, sizeof(s->cd) - 1);
    s->cd[sizeof(s->cd) - 1] = 0;
    s->interval = interval;
    s->inUse = !sameText(cd, "none") && !sameText(messages, "none") && (interval != SEPT_INTERVAL_OFF);
    return true;
  }

  bool DevSeptentrioGNSS::setNMEAOutput(uint8_t stream, const char *cd, const char *messages, sept_interval_e interval)
  {
    if ((stream < 1) || (stream > 10) || (cd == nullptr) || (messages == nullptr) || (interval >= SEPT_INTERVAL_UNKNOWN))
      return false;
    char cmd[256];
    snprintf(cmd, sizeof(cmd), "setNMEAOutput, Stream%d, %s, %s, %s", stream, cd, messages, septIntervalNames[interval]);
    if (sendCommand(cmd) != SEPT_REPLY_ACK)
      return false;
    sept_stream_t *s = &_nmeaStreams[stream - 1];
    strncpy(s->cd, cd, sizeof(s->cd) - 1);
    s->cd[sizeof(s->cd) - 1] = 0;
    s->interval = interval;
    s->inUse = !sameText(cd, "none") && !sameText(messages, "none") && (interval != SEPT_INTERVAL_OFF);
    return true;
  }

  // Parse the reply to "getSBFOutput, all" or "getNMEAOutput, all". Each Stream is reported on its own line:
  //   SBFOutput, Stream1, COM1, PVTGeodetic+ReceiverTime, sec1
  //   SBFOutput, Stream2, none, none, off
  bool DevSeptentrioGNSS::parseStreamReply(const char *reply, const char *keyword, sept_stream_t *streams)
  {
    if (reply == nullptr)
      return false;
    uint8_t found = 0;
    const char *line = reply;
    size_t kwLen = strlen(keyword);
    while (*line)
    {
      const char *eol = line;
      while (*eol && (*eol != '\r') && (*eol != '\n'))
        eol++;
      // Skip leading spaces
      const char *p = line;
      while ((p < eol) && (*p == ' '))
        p++;
      if (((size_t)(eol - p) > kwLen) && (strncmp(p, keyword, kwLen) == 0) && (p[kwLen] == ','))
      {
        // Split into comma-separated fields
        char tmp[256];
        size_t n = (size_t)(eol - p);
        if (n >= sizeof(tmp))
          n = sizeof(tmp) - 1;
        memcpy(tmp, p, n);
        tmp[n] = 0;
        char *fields[5] = {nullptr, nullptr, nullptr, nullptr, nullptr};
        uint8_t nf = 0;
        char *f = tmp;
        while ((nf < 5) && (f != nullptr))
        {
          while (*f == ' ')
            f++;
          fields[nf++] = f;
          char *comma = strchr(f, ',');
          if (comma != nullptr)
          {
            *comma = 0;
            char *end = comma - 1;
            while ((end >= f) && (*end == ' '))
              *end-- = 0;
            f = comma + 1;
          }
          else
          {
            char *end = f + strlen(f) - 1;
            while ((end >= f) && (*end == ' '))
              *end-- = 0;
            f = nullptr;
          }
        }
        if ((nf == 5) && ((strncmp(fields[1], "Stream", 6) == 0) || (strncmp(fields[1], "stream", 6) == 0)))
        {
          int sn = atoi(fields[1] + 6);
          if ((sn >= 1) && (sn <= 10))
          {
            sept_stream_t *s = &streams[sn - 1];
            strncpy(s->cd, fields[2], sizeof(s->cd) - 1);
            s->cd[sizeof(s->cd) - 1] = 0;
            s->interval = intervalFromName(fields[4]);
            s->inUse = !sameText(fields[2], "none") && !sameText(fields[3], "none") && (s->interval != SEPT_INTERVAL_OFF);
            s->ours = false;
            found++;
          }
        }
      }
      line = eol;
      while ((*line == '\r') || (*line == '\n'))
        line++;
    }
    return found > 0;
  }

  bool DevSeptentrioGNSS::readStreamConfiguration(void)
  {
    bool ok = true;
    if (sendCommand("getSBFOutput, all") == SEPT_REPLY_ACK)
      ok &= parseStreamReply(getCommandReply(), "SBFOutput", _sbfStreams);
    else
      ok = false;
    if (sendCommand("getNMEAOutput, all") == SEPT_REPLY_ACK)
      ok &= parseStreamReply(getCommandReply(), "NMEAOutput", _nmeaStreams);
    else
      ok = false;
    _streamsKnown = ok;

    // Any SBF blocks we had allocated are no longer known to be in a Stream
    for (auto msg : sbfMessages.sbfMessageVectors)
      msg->_stream = 0;
    memset(_nmeaStreamOf, 0, sizeof(_nmeaStreamOf));

    if (!ok)
      debugPrintln("readStreamConfiguration: failed. Assuming all Streams are free", true);
    return ok;
  }

  const sept_stream_t *DevSeptentrioGNSS::getSBFStream(uint8_t stream)
  {
    if ((stream < 1) || (stream > 10))
      return nullptr;
    return &_sbfStreams[stream - 1];
  }

  const sept_stream_t *DevSeptentrioGNSS::getNMEAStream(uint8_t stream)
  {
    if ((stream < 1) || (stream > 10))
      return nullptr;
    return &_nmeaStreams[stream - 1];
  }

  // Find a Stream for (cd, interval): an existing library Stream with the same Cd and interval, or a free Stream.
  // Returns the Stream index (0-9), or -1 if none is available
  int8_t DevSeptentrioGNSS::allocateStream(bool sbf, const char *cd, sept_interval_e interval)
  {
    sept_stream_t *streams = sbf ? _sbfStreams : _nmeaStreams;
    for (uint8_t i = 0; i < 10; i++)
      if (streams[i].ours && streams[i].inUse && sameText(streams[i].cd, cd) && (streams[i].interval == interval))
        return (int8_t)i;
    for (uint8_t i = 0; i < 10; i++)
      if (!streams[i].inUse)
        return (int8_t)i;
    return -1;
  }

  // Send the complete message list for one of our Streams. If the list is empty, the Stream is freed
  bool DevSeptentrioGNSS::sendStream(bool sbf, uint8_t streamIndex)
  {
    sept_stream_t *s = sbf ? &_sbfStreams[streamIndex] : &_nmeaStreams[streamIndex];
    char list[400];
    list[0] = 0;
    size_t len = 0;
    uint8_t streamNumber = (uint8_t)(streamIndex + 1);
    bool internal = sameText(s->cd, "DSK1");

    if (sbf)
    {
      if (internal)
      {
        for (uint8_t i = 0; i < _numInternalSBF; i++)
          if (_internalSBF[i].stream == streamNumber)
          {
            sbfMessage *msg = sbfMessages.find(_internalSBF[i].blockNumber);
            if (msg == nullptr)
              continue;
            len += (size_t)snprintf(&list[len], sizeof(list) - len, "%s%s", len ? "+" : "", msg->_blockName);
          }
      }
      else
      {
        for (auto msg : sbfMessages.sbfMessageVectors)
          if (msg->_stream == streamNumber)
            len += (size_t)snprintf(&list[len], sizeof(list) - len, "%s%s", len ? "+" : "", msg->_blockName);
      }
    }
    else
    {
      const uint8_t *table = internal ? _nmeaInternalStreamOf : _nmeaStreamOf;
      for (uint8_t i = 0; i < sizeof(septNmeaFilterNames) / sizeof(septNmeaFilterNames[0]); i++)
        if (table[i] == streamNumber)
          len += (size_t)snprintf(&list[len], sizeof(list) - len, "%s%s", len ? "+" : "", septNmeaFilterNames[i]);
    }

    if (len >= sizeof(list))
    {
      debugPrintln("sendStream: too many messages in one Stream", true);
      return false;
    }

    bool ok;
    if (len == 0) // Free the Stream
    {
      ok = sbf ? setSBFOutput(streamNumber, "none", "none", SEPT_INTERVAL_OFF) : setNMEAOutput(streamNumber, "none", "none", SEPT_INTERVAL_OFF);
      s->ours = false;
    }
    else
    {
      char cd[8];
      strcpy(cd, s->cd);
      sept_interval_e interval = s->interval;
      ok = sbf ? setSBFOutput(streamNumber, cd, list, interval) : setNMEAOutput(streamNumber, cd, list, interval);
      if (ok)
        s->ours = true;
    }
    return ok;
  }

  bool DevSeptentrioGNSS::exeSBFOnce(const char *cd, const char *blocks)
  {
    if (blocks == nullptr)
      return false;
    char cmd[256];
    snprintf(cmd, sizeof(cmd), "exeSBFOnce, %s, %s", (cd != nullptr) ? cd : _ourCd, blocks);
    return sendCommand(cmd) == SEPT_REPLY_ACK;
  }

  bool DevSeptentrioGNSS::exeNMEAOnce(const char *cd, const char *messages)
  {
    if (messages == nullptr)
      return false;
    char cmd[128];
    snprintf(cmd, sizeof(cmd), "exeNMEAOnce, %s, %s", (cd != nullptr) ? cd : _ourCd, messages);
    return sendCommand(cmd) == SEPT_REPLY_ACK;
  }

  bool DevSeptentrioGNSS::setDataInOut(const char *cd, const char *input, const char *output)
  {
    if (cd == nullptr)
      return false;
    char cmd[128];
    snprintf(cmd, sizeof(cmd), "setDataInOut, %s, %s, %s", cd, (input != nullptr) ? input : "", (output != nullptr) ? output : "");
    return sendCommand(cmd) == SEPT_REPLY_ACK;
  }

  bool DevSeptentrioGNSS::setRTCMv3Output(const char *cd, const char *messages)
  {
    if (messages == nullptr)
      return false;
    char cmd[256];
    snprintf(cmd, sizeof(cmd), "setRTCMv3Output, %s, %s", (cd != nullptr) ? cd : _ourCd, messages);
    return sendCommand(cmd) == SEPT_REPLY_ACK;
  }

  bool DevSeptentrioGNSS::setRTCMv3Interval(const char *messages, float seconds)
  {
    if ((messages == nullptr) || (seconds < 0.1f) || (seconds > 600.0f))
      return false;
    char cmd[128];
    // Format the interval with one decimal place, without relying on printf float support (not available on all platforms)
    unsigned long tenths = (unsigned long)((seconds * 10.0f) + 0.5f);
    snprintf(cmd, sizeof(cmd), "setRTCMv3Interval, %s, %lu.%lu", messages, tenths / 10, tenths % 10);
    return sendCommand(cmd) == SEPT_REPLY_ACK;
  }

  // Add a message to (or remove it from) a Stream on the given Cd. sbf: true for SBF blocks; false for NMEA sentences
  bool DevSeptentrioGNSS::setAuto(bool sbf, const char *name, const char *cd, sept_interval_e interval, bool implicitUpdate)
  {
    if ((name == nullptr) || (cd == nullptr) || (cd[0] == 0) || (interval >= SEPT_INTERVAL_UNKNOWN))
      return false;

    bool internal = sameText(cd, "DSK1");
    sbfMessage *sbfMsg = nullptr;
    int8_t nIdx = -1;
    uint8_t current = 0; // The Stream (1-10) this message is currently in, or 0

    if (sbf)
    {
      sbfMsg = sbfMessages.find(name);
      if (sbfMsg == nullptr)
      {
        debugPrint("setAuto: unknown SBF block ", true);
        debugPrintln(name, true);
        return false;
      }
      if (!sbfMsg->_flexRate && (interval != SEPT_INTERVAL_OFF) && (interval != SEPT_INTERVAL_ONCHANGE))
      {
        debugPrint("setAuto: block does not support Flex Rate. Using OnChange: ", true);
        debugPrintln(name, true);
        interval = SEPT_INTERVAL_ONCHANGE;
      }
      if (internal)
      {
        for (uint8_t i = 0; i < _numInternalSBF; i++)
          if (_internalSBF[i].blockNumber == sbfMsg->_blockNumber)
            current = _internalSBF[i].stream;
      }
      else
        current = sbfMsg->_stream;
    }
    else
    {
      nIdx = nmeaIndex(name);
      if (nIdx < 0)
      {
        debugPrint("setAuto: unknown NMEA sentence ", true);
        debugPrintln(name, true);
        return false;
      }
      current = internal ? _nmeaInternalStreamOf[nIdx] : _nmeaStreamOf[nIdx];
    }

    sept_stream_t *streams = sbf ? _sbfStreams : _nmeaStreams;

    // Already in the right Stream?
    if ((current != 0) && (interval != SEPT_INTERVAL_OFF) && (streams[current - 1].interval == interval) && sameText(streams[current - 1].cd, cd))
    {
      if (sbf && !internal)
      {
        sbfMsg->_automatic = true;
        sbfMsg->_implicitUpdate = implicitUpdate;
      }
      return true;
    }

    // Remove it from its current Stream
    if (current != 0)
    {
      if (sbf)
      {
        if (internal)
        {
          for (uint8_t i = 0; i < _numInternalSBF; i++)
            if (_internalSBF[i].blockNumber == sbfMsg->_blockNumber)
            {
              _internalSBF[i] = _internalSBF[_numInternalSBF - 1];
              _numInternalSBF--;
              break;
            }
        }
        else
          sbfMsg->_stream = 0;
      }
      else
      {
        if (internal)
          _nmeaInternalStreamOf[nIdx] = 0;
        else
          _nmeaStreamOf[nIdx] = 0;
      }
      sendStream(sbf, (uint8_t)(current - 1)); // Frees the Stream if it is now empty
    }

    if (interval == SEPT_INTERVAL_OFF)
    {
      if (sbf && !internal)
      {
        sbfMsg->_automatic = false;
        sbfMsg->_moduleQueried = false;
      }
      return true;
    }

    // Add it to a Stream
    int8_t idx = allocateStream(sbf, cd, interval);
    if (idx < 0)
    {
      debugPrintln("setAuto: no free Stream!", true);
      return false;
    }
    sept_stream_t *s = &streams[idx];
    if (!s->inUse) // A new Stream
    {
      strncpy(s->cd, cd, sizeof(s->cd) - 1);
      s->cd[sizeof(s->cd) - 1] = 0;
      s->interval = interval;
    }
    uint8_t streamNumber = (uint8_t)(idx + 1);
    if (sbf)
    {
      if (internal)
      {
        if (_numInternalSBF >= _maxInternalSBF)
          return false;
        _internalSBF[_numInternalSBF].blockNumber = sbfMsg->_blockNumber;
        _internalSBF[_numInternalSBF].stream = streamNumber;
        _numInternalSBF++;
      }
      else
        sbfMsg->_stream = streamNumber;
    }
    else
    {
      if (internal)
        _nmeaInternalStreamOf[nIdx] = streamNumber;
      else
        _nmeaStreamOf[nIdx] = streamNumber;
    }

    bool ok = sendStream(sbf, (uint8_t)idx);
    if (!ok) // Undo
    {
      if (sbf)
      {
        if (internal)
          _numInternalSBF--;
        else
          sbfMsg->_stream = 0;
      }
      else
      {
        if (internal)
          _nmeaInternalStreamOf[nIdx] = 0;
        else
          _nmeaStreamOf[nIdx] = 0;
      }
      if (!s->ours)
        s->inUse = false;
      return false;
    }

    if (sbf && !internal)
    {
      sbfMsg->_automatic = true;
      sbfMsg->_implicitUpdate = implicitUpdate;
      sbfMsg->_moduleQueried = false;
    }
    return true;
  }

  bool DevSeptentrioGNSS::clearStreams(const char *cd)
  {
    if ((cd == nullptr) || (cd[0] == 0))
      cd = _ourCd;
    if (cd[0] == 0)
      return false;
    if (!_streamsKnown)
      readStreamConfiguration();

    bool internal = sameText(cd, "DSK1");
    bool ok = true;

    for (uint8_t sbf = 0; sbf < 2; sbf++)
    {
      sept_stream_t *streams = sbf ? _sbfStreams : _nmeaStreams;
      for (uint8_t i = 0; i < 10; i++)
      {
        if (!streams[i].inUse || !sameText(streams[i].cd, cd))
          continue;
        uint8_t streamNumber = (uint8_t)(i + 1);
        bool sent = sbf ? setSBFOutput(streamNumber, "none", "none", SEPT_INTERVAL_OFF)
                        : setNMEAOutput(streamNumber, "none", "none", SEPT_INTERVAL_OFF);
        if (!sent)
        {
          ok = false;
          continue;
        }
        streams[i].ours = false;

        // Forget any messages the library had allocated to this Stream
        if (sbf)
        {
          if (internal)
          {
            for (uint8_t j = 0; j < _numInternalSBF;)
            {
              if (_internalSBF[j].stream == streamNumber)
                _internalSBF[j] = _internalSBF[--_numInternalSBF];
              else
                j++;
            }
          }
          else
          {
            for (auto msg : sbfMessages.sbfMessageVectors)
              if (msg->_stream == streamNumber)
              {
                msg->_stream = 0;
                msg->_automatic = false;
                msg->_moduleQueried = false;
              }
          }
        }
        else
        {
          uint8_t *table = internal ? _nmeaInternalStreamOf : _nmeaStreamOf;
          for (uint8_t j = 0; j < sizeof(septNmeaFilterNames) / sizeof(septNmeaFilterNames[0]); j++)
            if (table[j] == streamNumber)
              table[j] = 0;
        }
      }
    }
    return ok;
  }

} // namespace SparkFun_Septentrio_GNSS
