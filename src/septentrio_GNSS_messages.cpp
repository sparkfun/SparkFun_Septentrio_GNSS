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
 * @file septentrio_GNSS_messages.cpp
 *
 * DevSeptentrioGNSS: generic SBF / NMEA / RTCM message access, callbacks, datalogging, receiver control
 * and the helper methods.
 */

#include "septentrio_GNSS.h"

#include <stdio.h>
#include <math.h>

namespace SparkFun_Septentrio_GNSS
{
  static const double SEPT_RAD_TO_DEG = 57.29577951308232;

  //////////////////////////////////////////////////////////////////////////////////////////////////
  // Callbacks

  void DevSeptentrioGNSS::checkCallbacks(void)
  {
    if (_checkCallbacksReentrant) // Check for reentry (i.e. checkCallbacks has been called from inside a callback)
      return;

    _checkCallbacksReentrant = true;

    // Drain every buffered slot for each block, oldest first (FIFO)
    for (auto msg : sbfMessages.sbfMessageVectors)
    {
      while ((msg->_callbackPtr != nullptr) && (msg->_callbackCount > 0))
      {
        msg->_callbackReadIndex = msg->_callbackTail; // Tell the getters which slot this firing reads
        sbfCallbackDataCommon_t commonData;
        commonData.blockNumber = msg->_blockNumber;
        uint8_t *slot = msg->_callbackStorage + ((uint32_t)msg->_callbackTail * msg->_maxLength);
        commonData.blockRevision = (uint8_t)(slot[5] >> 5);
        commonData.messagePtr = msg;
        msg->_callbackPtr(&commonData);
        msg->_callbackTail = (uint8_t)((msg->_callbackTail + 1) % msg->_numCallbackCopies);
        msg->_callbackCount--;
      }
    }

    for (auto msg : nmeaMessages.nmeaMessageVectors)
    {
      while ((msg->_callbackPtr != nullptr) && (msg->_callbackCount > 0))
      {
        msg->_callbackReadIndex = msg->_callbackTail;
        nmeaCallbackDataCommon_t commonData;
        memcpy(commonData.msgId, msg->_msgId, 4); // Copy the three char ID plus the NULL
        commonData.messagePtr = msg;
        msg->_callbackPtr(&commonData);
        msg->_callbackTail = (uint8_t)((msg->_callbackTail + 1) % msg->_numCallbackCopies);
        msg->_callbackCount--;
      }
    }

    for (auto msg : rtcmMessages.rtcmMessageVectors)
    {
      while ((msg->_callbackPtr != nullptr) && (msg->_callbackCount > 0))
      {
        msg->_callbackReadIndex = msg->_callbackTail;
        rtcmCallbackDataCommon_t commonData;
        commonData.messageNumber = msg->_messageNumber;
        commonData.messagePtr = msg;
        msg->_callbackPtr(&commonData);
        msg->_callbackTail = (uint8_t)((msg->_callbackTail + 1) % msg->_numCallbackCopies);
        msg->_callbackCount--;
      }
    }

    _checkCallbacksReentrant = false;
  }

  //////////////////////////////////////////////////////////////////////////////////////////////////
  // Generic SBF access

  bool DevSeptentrioGNSS::getSBF(uint16_t blockNumber, uint16_t maxWait)
  {
    sbfMessage *msg = sbfMessages.find(blockNumber);
    if (msg == nullptr)
      return false;
    return getSBF(msg->_blockName, maxWait);
  }

  bool DevSeptentrioGNSS::getSBF(const char *blockName, uint16_t maxWait)
  {
    sbfMessage *msg = sbfMessages.find(blockName);
    if (msg == nullptr)
    {
      debugPrint("getSBF: unknown block ", true);
      debugPrintln(blockName, true);
      return false;
    }
    if (!msg->initStorage())
      return false;

    if (msg->_automatic && msg->_implicitUpdate)
    {
      // The receiver is outputting this block periodically; just check whether we got unread data
      checkSeptentrio();
      bool queried = msg->_moduleQueried;
      if (queried) // Fresh data arrived - report it, then mark it read ("one-shot")
        msg->_moduleQueried = false;
      return queried;
    }
    else if (msg->_automatic && !msg->_implicitUpdate)
    {
      // Someone else has to call checkSeptentrio for us...
      bool queried = msg->_moduleQueried;
      if (queried)
        msg->_moduleQueried = false;
      return queried;
    }

    // Not automatic - poll it with exeSBFOnce
    if (!msg->_esoc)
    {
      debugPrint("getSBF: this block cannot be polled. Use setAutoSBF: ", true);
      debugPrintln(blockName, true);
      return false;
    }
    if (_ourCd[0] == 0)
    {
      debugPrintln("getSBF: connection descriptor unknown. Use setConnectionDescriptor", true);
      return false;
    }

    msg->_moduleQueried = false;
    _pollBlock = msg->_blockNumber;
    unsigned long start = sfe_millis();
    bool ok = false;
    if (exeSBFOnce(_ourCd, blockName))
    {
      // The block follows the command reply
      while ((sfe_millis() - start) < maxWait)
      {
        checkSeptentrio();
        if (msg->_moduleQueried)
        {
          ok = true;
          break;
        }
        sfe_delay(1);
      }
    }
    _pollBlock = 0xFFFF;
    msg->_moduleQueried = false; // Treat this as a one-shot
    if (!ok)
    {
      debugPrint("getSBF: no response for ", true);
      debugPrintln(blockName, true);
    }
    return ok;
  }

  bool DevSeptentrioGNSS::getSBFfield(const char *blockName, const char *fieldName, sbfAnyType *value, uint16_t index)
  {
    sbfMessage *msg = sbfMessages.find(blockName);
    if ((msg == nullptr) || (value == nullptr))
      return false;
    return msg->extractHeaderField(msg->_storage, msg->_actualLength, fieldName, value, index);
  }

  bool DevSeptentrioGNSS::getSBFfield(uint16_t blockNumber, const char *fieldName, sbfAnyType *value, uint16_t index)
  {
    sbfMessage *msg = sbfMessages.find(blockNumber);
    if ((msg == nullptr) || (value == nullptr))
      return false;
    return msg->extractHeaderField(msg->_storage, msg->_actualLength, fieldName, value, index);
  }

  bool DevSeptentrioGNSS::getSBFstring(const char *blockName, const char *fieldName, char *dest, size_t destSize)
  {
    sbfMessage *msg = sbfMessages.find(blockName);
    if (msg == nullptr)
      return false;
    return msg->extractString(msg->_storage, msg->_actualLength, fieldName, dest, destSize) >= 0;
  }

  uint16_t DevSeptentrioGNSS::getSBFsubBlockCount(const char *blockName)
  {
    sbfMessage *msg = sbfMessages.find(blockName);
    if (msg == nullptr)
      return 0;
    return msg->getSubBlockCount(msg->_storage, msg->_actualLength);
  }

  bool DevSeptentrioGNSS::getSBFsubBlockField(const char *blockName, uint16_t subBlock, const char *fieldName, sbfAnyType *value, uint16_t index)
  {
    sbfMessage *msg = sbfMessages.find(blockName);
    if ((msg == nullptr) || (value == nullptr))
      return false;
    return msg->extractSubBlockField(msg->_storage, msg->_actualLength, subBlock, fieldName, value, index);
  }

  uint16_t DevSeptentrioGNSS::getSBFnestedSubBlockCount(const char *blockName, uint16_t subBlock)
  {
    sbfMessage *msg = sbfMessages.find(blockName);
    if (msg == nullptr)
      return 0;
    return msg->getNestedSubBlockCount(msg->_storage, msg->_actualLength, subBlock);
  }

  bool DevSeptentrioGNSS::getSBFnestedSubBlockField(const char *blockName, uint16_t subBlock, uint16_t nested, const char *fieldName, sbfAnyType *value, uint16_t index)
  {
    sbfMessage *msg = sbfMessages.find(blockName);
    if ((msg == nullptr) || (value == nullptr))
      return false;
    return msg->extractNestedSubBlockField(msg->_storage, msg->_actualLength, subBlock, nested, fieldName, value, index);
  }

  bool DevSeptentrioGNSS::setAutoSBF(const char *blockName, sept_interval_e interval, bool implicitUpdate)
  {
    sbfMessage *msg = sbfMessages.find(blockName);
    if ((msg == nullptr) || !msg->initStorage())
      return false;
    return setAuto(true, blockName, _ourCd, interval, implicitUpdate);
  }

  bool DevSeptentrioGNSS::setAutoSBF(uint16_t blockNumber, sept_interval_e interval, bool implicitUpdate)
  {
    sbfMessage *msg = sbfMessages.find(blockNumber);
    if (msg == nullptr)
      return false;
    return setAutoSBF(msg->_blockName, interval, implicitUpdate);
  }

  bool DevSeptentrioGNSS::setAutoSBFcallbackPtr(const char *blockName, sept_interval_e interval, void (*callbackPtr)(sbfCallbackDataCommon_t *))
  {
    if (!setSBFcallbackPtr(blockName, callbackPtr))
      return false;
    return setAutoSBF(blockName, interval, false); // The callback is called from checkCallbacks, so no implicit update
  }

  bool DevSeptentrioGNSS::assumeAutoSBF(const char *blockName, bool enabled, bool implicitUpdate)
  {
    sbfMessage *msg = sbfMessages.find(blockName);
    if ((msg == nullptr) || !msg->initStorage())
      return false;
    bool changes = (msg->_automatic != enabled) || (msg->_implicitUpdate != implicitUpdate);
    msg->_automatic = enabled;
    msg->_implicitUpdate = implicitUpdate;
    return changes;
  }

  void DevSeptentrioGNSS::flushSBF(const char *blockName)
  {
    sbfMessage *msg = sbfMessages.find(blockName);
    if (msg != nullptr)
      msg->_moduleQueried = false;
  }

  bool DevSeptentrioGNSS::setSBFcallbackPtr(const char *blockName, void (*callbackPtr)(sbfCallbackDataCommon_t *))
  {
    sbfMessage *msg = sbfMessages.find(blockName);
    if (msg == nullptr)
      return false;
    if (callbackPtr != nullptr)
    {
      if (!msg->initStorage() || !msg->initCallbackStorage())
        return false;
    }
    msg->_callbackPtr = callbackPtr;
    msg->_callbackCount = 0;
    msg->_callbackHead = 0;
    msg->_callbackTail = 0;
    return true;
  }

  bool DevSeptentrioGNSS::setSBFMaxLength(const char *blockName, uint16_t maxLength)
  {
    sbfMessage *msg = sbfMessages.find(blockName);
    if (msg == nullptr)
      return false;
    bool hadCallback = (msg->_callbackPtr != nullptr);
    msg->setMaxLength(maxLength);
    if (!msg->initStorage())
      return false;
    if (hadCallback && !msg->initCallbackStorage())
      return false;
    return true;
  }

  sbfMessage *DevSeptentrioGNSS::getSbfMessagePtr(sbfCallbackDataCommon_t *theData)
  {
    return (theData != nullptr) ? theData->messagePtr : nullptr;
  }

  // Inside a callback: the slot which is currently being delivered
  static inline const uint8_t *callbackSlot(sbfMessage *m)
  {
    if ((m == nullptr) || (m->_callbackStorage == nullptr))
      return nullptr;
    return m->_callbackStorage + ((uint32_t)m->_callbackReadIndex * m->_maxLength);
  }

  static inline uint16_t callbackLength(sbfMessage *m)
  {
    if ((m == nullptr) || (m->_callbackActualLength == nullptr))
      return 0;
    return m->_callbackActualLength[m->_callbackReadIndex];
  }

  sbfAnyType DevSeptentrioGNSS::getSbfMessageFieldCallback(sbfMessage *theMessage, const char *fieldName, uint16_t index)
  {
    sbfAnyType value;
    value.sbfDataType = SBF_TYPE_NONE;
    value.U8 = 0;
    if (theMessage != nullptr)
      theMessage->extractHeaderField(callbackSlot(theMessage), callbackLength(theMessage), fieldName, &value, index);
    return value;
  }

  sbfAnyType DevSeptentrioGNSS::getSbfMessageField(sbfMessage *theMessage, const char *fieldName, uint16_t index)
  {
    sbfAnyType value;
    value.sbfDataType = SBF_TYPE_NONE;
    value.U8 = 0;
    if (theMessage != nullptr)
      theMessage->extractHeaderField(theMessage->_storage, theMessage->_actualLength, fieldName, &value, index);
    return value;
  }

  bool DevSeptentrioGNSS::getSbfMessageStringCallback(sbfMessage *theMessage, const char *fieldName, char *dest, size_t destSize)
  {
    if (theMessage == nullptr)
      return false;
    return theMessage->extractString(callbackSlot(theMessage), callbackLength(theMessage), fieldName, dest, destSize) >= 0;
  }

  uint16_t DevSeptentrioGNSS::getSbfMessageSubBlockCountCallback(sbfMessage *theMessage)
  {
    if (theMessage == nullptr)
      return 0;
    return theMessage->getSubBlockCount(callbackSlot(theMessage), callbackLength(theMessage));
  }

  sbfAnyType DevSeptentrioGNSS::getSbfMessageSubBlockFieldCallback(sbfMessage *theMessage, uint16_t subBlock, const char *fieldName, uint16_t index)
  {
    sbfAnyType value;
    value.sbfDataType = SBF_TYPE_NONE;
    value.U8 = 0;
    if (theMessage != nullptr)
      theMessage->extractSubBlockField(callbackSlot(theMessage), callbackLength(theMessage), subBlock, fieldName, &value, index);
    return value;
  }

  uint16_t DevSeptentrioGNSS::getSbfMessageNestedSubBlockCountCallback(sbfMessage *theMessage, uint16_t subBlock)
  {
    if (theMessage == nullptr)
      return 0;
    return theMessage->getNestedSubBlockCount(callbackSlot(theMessage), callbackLength(theMessage), subBlock);
  }

  sbfAnyType DevSeptentrioGNSS::getSbfMessageNestedSubBlockFieldCallback(sbfMessage *theMessage, uint16_t subBlock, uint16_t nested, const char *fieldName, uint16_t index)
  {
    sbfAnyType value;
    value.sbfDataType = SBF_TYPE_NONE;
    value.U8 = 0;
    if (theMessage != nullptr)
      theMessage->extractNestedSubBlockField(callbackSlot(theMessage), callbackLength(theMessage), subBlock, nested, fieldName, &value, index);
    return value;
  }

  uint16_t DevSeptentrioGNSS::getSbfMessageRawLengthCallback(sbfMessage *theMessage)
  {
    return callbackLength(theMessage);
  }

  const uint8_t *DevSeptentrioGNSS::getSbfMessageRawPtrCallback(sbfMessage *theMessage)
  {
    return callbackSlot(theMessage);
  }

  //////////////////////////////////////////////////////////////////////////////////////////////////
  // Generic NMEA access

  bool DevSeptentrioGNSS::getNMEA(const char *msgId, uint16_t maxWait)
  {
    nmeaMessage *msg = nmeaMessages.find(msgId);
    if ((msg == nullptr) || !msg->initStorage())
      return false;

    if (msg->_automatic)
    {
      if (msg->_implicitUpdate)
        checkSeptentrio();
      bool queried = msg->_moduleQueried;
      if (queried)
        msg->_moduleQueried = false;
      return queried;
    }

    // Poll it with exeNMEAOnce
    if (_ourCd[0] == 0)
      return false;
    msg->_moduleQueried = false;
    _pollNMEA = msg->_msgId;
    unsigned long start = sfe_millis();
    bool ok = false;
    if (exeNMEAOnce(_ourCd, msgId))
    {
      while ((sfe_millis() - start) < maxWait)
      {
        checkSeptentrio();
        if (msg->_moduleQueried)
        {
          ok = true;
          break;
        }
        sfe_delay(1);
      }
    }
    _pollNMEA = nullptr;
    msg->_moduleQueried = false;
    return ok;
  }

  bool DevSeptentrioGNSS::getNMEAfield(const char *msgId, const char *field, sfe_string_t &value)
  {
    if (nmeaMessages.initStorage(msgId) != SFE_SEPTENTRIO_STATUS_SUCCESS)
      return false;
    return (nmeaMessages.extractValue(msgId, field, value) == SFE_SEPTENTRIO_STATUS_SUCCESS);
  }

  bool DevSeptentrioGNSS::setAutoNMEA(const char *msgId, sept_interval_e interval, bool implicitUpdate)
  {
    nmeaMessage *msg = nmeaMessages.find(msgId);
    if (msg != nullptr) // Sentences without a class can still be output (and logged / passed to processNMEA)
    {
      if (!msg->initStorage())
        return false;
    }
    if (!setAuto(false, msgId, _ourCd, interval, implicitUpdate))
      return false;
    if (msg != nullptr)
    {
      msg->_automatic = (interval != SEPT_INTERVAL_OFF);
      msg->_implicitUpdate = implicitUpdate;
      msg->_moduleQueried = false;
    }
    return true;
  }

  bool DevSeptentrioGNSS::setAutoNMEAcallbackPtr(const char *msgId, sept_interval_e interval, void (*callbackPtr)(nmeaCallbackDataCommon_t *))
  {
    if (!setNmeaCallbackPtr(msgId, callbackPtr))
      return false;
    return setAutoNMEA(msgId, interval, false);
  }

  bool DevSeptentrioGNSS::assumeAutoNMEA(const char *msgId, bool enabled, bool implicitUpdate)
  {
    nmeaMessage *msg = nmeaMessages.find(msgId);
    if ((msg == nullptr) || !msg->initStorage())
      return false;
    bool changes = (msg->_automatic != enabled) || (msg->_implicitUpdate != implicitUpdate);
    msg->_automatic = enabled;
    msg->_implicitUpdate = implicitUpdate;
    return changes;
  }

  void DevSeptentrioGNSS::flushNMEA(const char *msgId)
  {
    nmeaMessages.setModuleQueried(msgId, false);
  }

  bool DevSeptentrioGNSS::setNmeaCallbackPtr(const char *msgId, void (*callbackPtr)(nmeaCallbackDataCommon_t *))
  {
    nmeaMessage *msg = nmeaMessages.find(msgId);
    if (msg == nullptr)
      return false;
    if (callbackPtr != nullptr)
    {
      if (!msg->initStorage() || !msg->initCallbackStorage())
        return false;
    }
    msg->_callbackPtr = callbackPtr;
    msg->_callbackCount = 0;
    msg->_callbackHead = 0;
    msg->_callbackTail = 0;
    return true;
  }

  nmeaMessage *DevSeptentrioGNSS::getNmeaMessagePtr(nmeaCallbackDataCommon_t *theData)
  {
    return (theData != nullptr) ? theData->messagePtr : nullptr;
  }

  static inline const uint8_t *nmeaCallbackSlot(nmeaMessage *m)
  {
    if ((m == nullptr) || (m->_callbackStorage == nullptr))
      return nullptr;
    return m->_callbackStorage + ((uint32_t)m->_callbackReadIndex * m->_messageLength);
  }

  sfe_string_t DevSeptentrioGNSS::getNmeaMessageFieldCallback(nmeaMessage *theMessage, const char *fieldName)
  {
    sfe_string_t value;
    if (theMessage != nullptr)
      theMessage->extractFieldFrom(nmeaCallbackSlot(theMessage), fieldName, value);
    return value;
  }

  sfe_string_t DevSeptentrioGNSS::getNmeaMessageField(nmeaMessage *theMessage, const char *fieldName)
  {
    sfe_string_t value;
    if (theMessage != nullptr)
      theMessage->extractFieldFrom(theMessage->_storage, fieldName, value);
    return value;
  }

  sfe_string_t DevSeptentrioGNSS::getNmeaMessageBlockFieldCallback(nmeaMessage *theMessage, uint16_t blockIndex, const char *fieldName)
  {
    sfe_string_t value;
    if ((theMessage != nullptr) && (theMessage->_blockFields != nullptr))
      theMessage->extractFieldFrom(nmeaCallbackSlot(theMessage), fieldName, value, theMessage->_blockFields, theMessage->_numBlockFields, blockIndex);
    return value;
  }

  sfe_string_t DevSeptentrioGNSS::getNmeaMessageBlockField(nmeaMessage *theMessage, uint16_t blockIndex, const char *fieldName)
  {
    sfe_string_t value;
    if ((theMessage != nullptr) && (theMessage->_blockFields != nullptr))
      theMessage->extractFieldFrom(theMessage->_storage, fieldName, value, theMessage->_blockFields, theMessage->_numBlockFields, blockIndex);
    return value;
  }

  const char *DevSeptentrioGNSS::getNmeaMessageRawCallback(nmeaMessage *theMessage)
  {
    const uint8_t *slot = nmeaCallbackSlot(theMessage);
    return (slot != nullptr) ? (const char *)slot : "";
  }

  void DevSeptentrioGNSS::setNMEALoggingMask(uint32_t messages)
  {
    _logNMEA.all = messages;
  }

  uint32_t DevSeptentrioGNSS::getNMEALoggingMask(void)
  {
    return _logNMEA.all;
  }

  void DevSeptentrioGNSS::setProcessNMEAMask(uint32_t messages)
  {
    _processNMEA.all = messages;
  }

  uint32_t DevSeptentrioGNSS::getProcessNMEAMask(void)
  {
    return _processNMEA.all;
  }

  //////////////////////////////////////////////////////////////////////////////////////////////////
  // Generic RTCM access

  bool DevSeptentrioGNSS::setRTCMcallbackPtr(uint16_t messageNumber, void (*callbackPtr)(rtcmCallbackDataCommon_t *))
  {
    rtcmMessage *msg = rtcmMessages.find(messageNumber);
    if (msg == nullptr)
      return false;
    if (callbackPtr != nullptr)
    {
      if (!msg->initStorage() || !msg->initCallbackStorage())
        return false;
    }
    msg->_callbackPtr = callbackPtr;
    msg->_callbackCount = 0;
    msg->_callbackHead = 0;
    msg->_callbackTail = 0;
    return true;
  }

  rtcmMessage *DevSeptentrioGNSS::getRtcmMessagePtr(rtcmCallbackDataCommon_t *theData)
  {
    return (theData != nullptr) ? theData->messagePtr : nullptr;
  }

  rtcmAnyType DevSeptentrioGNSS::getRtcmMessageFieldCallback(rtcmMessage *theMessage, const char *fieldName, uint16_t index)
  {
    rtcmAnyType value;
    if (theMessage != nullptr)
      theMessage->extractField(theMessage->callbackSlot(), theMessage->callbackLength(), fieldName, &value, index);
    return value;
  }

  const char *DevSeptentrioGNSS::getRtcmDataFieldDescription(const char *fieldName)
  {
    return rtcmDataFieldDescription(rtcmFindDataField(fieldName));
  }

  uint16_t DevSeptentrioGNSS::getRtcmMessageStringCallback(rtcmMessage *theMessage, const char *fieldName, char *dest, size_t destSize)
  {
    if ((dest != nullptr) && (destSize > 0))
      dest[0] = 0;
    if (theMessage == nullptr)
      return 0;
    return theMessage->extractString(theMessage->callbackSlot(), theMessage->callbackLength(), fieldName, dest, destSize);
  }

  rtcmAnyType DevSeptentrioGNSS::getRtcmMessageField(rtcmMessage *theMessage, const char *fieldName, uint16_t index)
  {
    rtcmAnyType value;
    if (theMessage != nullptr)
      theMessage->extractField(theMessage->_storage, theMessage->_actualLength, fieldName, &value, index);
    return value;
  }

  bool DevSeptentrioGNSS::getLatestRTCM(uint16_t messageNumber)
  {
    rtcmMessage *msg = rtcmMessages.find(messageNumber);
    if ((msg == nullptr) || !msg->initStorage())
      return false;
    checkSeptentrio();
    bool fresh = msg->_moduleQueried;
    msg->_moduleQueried = false;
    return fresh;
  }

  rtcmAnyType DevSeptentrioGNSS::getRTCMfield(uint16_t messageNumber, const char *fieldName, uint16_t index)
  {
    return getRtcmMessageField(rtcmMessages.find(messageNumber), fieldName, index);
  }

  uint16_t DevSeptentrioGNSS::getRtcmMessageRawLengthCallback(rtcmMessage *theMessage)
  {
    return (theMessage != nullptr) ? theMessage->callbackLength() : 0;
  }

  const uint8_t *DevSeptentrioGNSS::getRtcmMessageRawPtrCallback(rtcmMessage *theMessage)
  {
    return (theMessage != nullptr) ? theMessage->callbackSlot() : nullptr;
  }

  //////////////////////////////////////////////////////////////////////////////////////////////////
  // Datalogging

  bool DevSeptentrioGNSS::logSBF(const char *blockName, sept_interval_e interval, bool enabled, sept_log_target_e target)
  {
    sbfMessage *msg = sbfMessages.find(blockName);
    if (msg == nullptr)
      return false;
    if (!enabled)
      interval = SEPT_INTERVAL_OFF;

    if (target == SEPT_LOG_INTERNAL)
      return setAuto(true, blockName, "DSK1", interval, true);

    // External
    if (interval == SEPT_INTERVAL_OFF)
    {
      msg->_addToFileBuffer = false;
      return setAutoSBF(blockName, SEPT_INTERVAL_OFF);
    }
    if (!setAutoSBF(blockName, interval, false))
      return false;
    msg->_addToFileBuffer = true;
    return true;
  }

  void DevSeptentrioGNSS::logSBF(const char *blockName, bool enabled)
  {
    sbfMessage *msg = sbfMessages.find(blockName);
    if (msg != nullptr)
      msg->_addToFileBuffer = enabled;
  }

  bool DevSeptentrioGNSS::logNMEA(const char *msgId, sept_interval_e interval, bool enabled, sept_log_target_e target)
  {
    int8_t idx = nmeaIndex(msgId);
    if (idx < 0)
      return false;
    if (!enabled)
      interval = SEPT_INTERVAL_OFF;

    if (target == SEPT_LOG_INTERNAL)
      return setAuto(false, msgId, "DSK1", interval, true);

    // External: output the sentence on our connection, and add it to the file buffer
    if (!setAuto(false, msgId, _ourCd, interval, true))
      return false;
    if (interval == SEPT_INTERVAL_OFF)
      _logNMEA.all &= ~(1UL << (idx + 1));
    else
      _logNMEA.all |= (1UL << (idx + 1));
    return true;
  }

  void DevSeptentrioGNSS::logNMEA(const char *msgId, bool enabled)
  {
    int8_t idx = nmeaIndex(msgId);
    if (idx < 0)
      return;
    if (enabled)
      _logNMEA.all |= (1UL << (idx + 1));
    else
      _logNMEA.all &= ~(1UL << (idx + 1));
  }

  bool DevSeptentrioGNSS::logRTCMv3(uint16_t messageNumber, bool enabled, sept_log_target_e target)
  {
    if (target != SEPT_LOG_EXTERNAL)
    {
      debugPrintln("logRTCMv3: RTCM v3 output to DSK1 is not supported by the mosaic receivers", true);
      return false;
    }
    // Remove any existing entry
    for (uint8_t i = 0; i < _numLogRTCM; i++)
      if (_logRTCM[i] == messageNumber)
      {
        _logRTCM[i] = _logRTCM[_numLogRTCM - 1];
        _numLogRTCM--;
        break;
      }
    if (!enabled)
    {
      if (messageNumber == 0) // Stop logging everything
        _numLogRTCM = 0;
      return true;
    }
    if (_numLogRTCM >= _maxRTCMLog)
      return false;
    _logRTCM[_numLogRTCM++] = messageNumber;
    return true;
  }

  void DevSeptentrioGNSS::setRTCMLoggingMask(const uint16_t *messageNumbers, uint8_t numMessages)
  {
    _numLogRTCM = 0;
    if (messageNumbers == nullptr)
      return;
    for (uint8_t i = 0; (i < numMessages) && (_numLogRTCM < _maxRTCMLog); i++)
      _logRTCM[_numLogRTCM++] = messageNumbers[i];
  }

  bool DevSeptentrioGNSS::setInternalLogFileNaming(const char *namingType, const char *fileName)
  {
    if (namingType == nullptr)
      return false;
    char cmd[96];
    if ((fileName != nullptr) && (fileName[0] != 0))
      snprintf(cmd, sizeof(cmd), "setFileNaming, DSK1, %s, %s", namingType, fileName);
    else
      snprintf(cmd, sizeof(cmd), "setFileNaming, DSK1, %s", namingType);
    return sendCommand(cmd) == SEPT_REPLY_ACK;
  }

  bool DevSeptentrioGNSS::startInternalLogging(bool sbf, bool nmea)
  {
    if (!sbf && !nmea)
      return false;
    const char *output = (sbf && nmea) ? "+SBF+NMEA" : (sbf ? "+SBF" : "+NMEA");
    return setDataInOut("DSK1", "", output);
  }

  bool DevSeptentrioGNSS::stopInternalLogging(void)
  {
    return setDataInOut("DSK1", "", "-SBF-NMEA");
  }

  //////////////////////////////////////////////////////////////////////////////////////////////////
  // The file buffer

  void DevSeptentrioGNSS::setFileBufferSize(uint16_t bufferSize)
  {
    _fileBufferSize = bufferSize;
  }

  uint16_t DevSeptentrioGNSS::getFileBufferSize(void)
  {
    return _fileBufferSize;
  }

  uint16_t DevSeptentrioGNSS::extractFileBufferData(uint8_t *destination, uint16_t numBytes)
  {
    if ((_fileBuffer == nullptr) || (destination == nullptr))
      return 0;

    uint16_t bytesAvailable = fileBufferSpaceUsed();
    if (numBytes > bytesAvailable) // Limit numBytes if required
      numBytes = bytesAvailable;

    // Start copying at _fileBufferTail. Wrap-around if required.
    uint16_t bytesBeforeWrapAround = _fileBufferSize - _fileBufferTail; // How much space is available 'above' Tail?
    if (bytesBeforeWrapAround > numBytes)
      bytesBeforeWrapAround = numBytes;
    memcpy(destination, &_fileBuffer[_fileBufferTail], bytesBeforeWrapAround);

    uint16_t bytesLeftToCopy = numBytes - bytesBeforeWrapAround;
    if (bytesLeftToCopy > 0) // Copy the remaining data from the 'bottom' of the buffer
    {
      memcpy(&destination[bytesBeforeWrapAround], &_fileBuffer[0], bytesLeftToCopy);
      _fileBufferTail = bytesLeftToCopy;
    }
    else
    {
      _fileBufferTail += numBytes;
      if (_fileBufferTail == _fileBufferSize)
        _fileBufferTail = 0;
    }
    return numBytes;
  }

  uint16_t DevSeptentrioGNSS::fileBufferAvailable(void)
  {
    return fileBufferSpaceUsed();
  }

  uint16_t DevSeptentrioGNSS::getMaxFileBufferAvail(void)
  {
    return _fileBufferMaxAvail;
  }

  void DevSeptentrioGNSS::clearFileBuffer(void)
  {
    if (_fileBufferSize == 0)
      return;
    _fileBufferTail = _fileBufferHead;
  }

  void DevSeptentrioGNSS::clearMaxFileBufferAvail(void)
  {
    _fileBufferMaxAvail = 0;
  }

  bool DevSeptentrioGNSS::createFileBuffer(void)
  {
    if (_fileBufferSize == 0) // Bail if the user has not called setFileBufferSize
    {
      debugPrintln("createFileBuffer: Warning. fileBufferSize is zero. Data logging is not possible.");
      return false;
    }
    if (_fileBuffer != nullptr) // Bail if RAM has already been allocated for the file buffer
      return false;
    _fileBuffer = new uint8_t[_fileBufferSize];
    if (_fileBuffer == nullptr)
    {
      debugPrintln("createFileBuffer: RAM alloc failed!", true);
      _fileBufferSize = 0;
      return false;
    }
    _fileBufferHead = 0;
    _fileBufferTail = 0;
    return true;
  }

  uint16_t DevSeptentrioGNSS::fileBufferSpaceAvailable(void)
  {
    // Keep one byte free, so that a full buffer can be distinguished from an empty one
    uint16_t used = fileBufferSpaceUsed();
    return (_fileBufferSize > used) ? (uint16_t)(_fileBufferSize - used - 1) : 0;
  }

  uint16_t DevSeptentrioGNSS::fileBufferSpaceUsed(void)
  {
    if (_fileBufferHead >= _fileBufferTail)
      return (_fileBufferHead - _fileBufferTail);
    return (uint16_t)(((uint32_t)_fileBufferHead + (uint32_t)_fileBufferSize) - (uint32_t)_fileBufferTail);
  }

  bool DevSeptentrioGNSS::storeFileBytes(const uint8_t *theBytes, uint16_t numBytes)
  {
    if ((_fileBuffer == nullptr) || (_fileBufferSize == 0))
    {
      debugPrintln("storeFileBytes: file buffer not available!");
      return false;
    }
    if (numBytes > fileBufferSpaceAvailable())
    {
      debugPrintln("storeFileBytes: insufficient space available! Data will be lost!", true); // Important
      return false;
    }
    writeToFileBuffer(theBytes, numBytes);
    return true;
  }

  void DevSeptentrioGNSS::writeToFileBuffer(const uint8_t *theBytes, uint16_t numBytes)
  {
    uint16_t bytesBeforeWrapAround = _fileBufferSize - _fileBufferHead; // How much space is available 'above' Head?
    if (bytesBeforeWrapAround > numBytes)
      bytesBeforeWrapAround = numBytes;
    memcpy(&_fileBuffer[_fileBufferHead], theBytes, bytesBeforeWrapAround);

    uint16_t bytesLeftToCopy = numBytes - bytesBeforeWrapAround;
    if (bytesLeftToCopy > 0)
    {
      memcpy(&_fileBuffer[0], &theBytes[bytesBeforeWrapAround], bytesLeftToCopy);
      _fileBufferHead = bytesLeftToCopy;
    }
    else
    {
      _fileBufferHead += numBytes;
      if (_fileBufferHead == _fileBufferSize)
        _fileBufferHead = 0;
    }

    uint16_t bytesInBuffer = fileBufferSpaceUsed();
    if (bytesInBuffer > _fileBufferMaxAvail)
      _fileBufferMaxAvail = bytesInBuffer;
  }

  //////////////////////////////////////////////////////////////////////////////////////////////////
  // The RTCM buffer

  void DevSeptentrioGNSS::setRTCMBufferSize(uint16_t bufferSize)
  {
    _rtcmBufferSize = bufferSize;
  }

  uint16_t DevSeptentrioGNSS::getRTCMBufferSize(void)
  {
    return _rtcmBufferSize;
  }

  uint16_t DevSeptentrioGNSS::extractRTCMBufferData(uint8_t *destination, uint16_t numBytes)
  {
    if ((_rtcmBuffer == nullptr) || (destination == nullptr))
      return 0;
    uint16_t bytesAvailable = rtcmBufferSpaceUsed();
    if (numBytes > bytesAvailable)
      numBytes = bytesAvailable;
    uint16_t bytesBeforeWrapAround = _rtcmBufferSize - _rtcmBufferTail;
    if (bytesBeforeWrapAround > numBytes)
      bytesBeforeWrapAround = numBytes;
    memcpy(destination, &_rtcmBuffer[_rtcmBufferTail], bytesBeforeWrapAround);
    uint16_t bytesLeftToCopy = numBytes - bytesBeforeWrapAround;
    if (bytesLeftToCopy > 0)
    {
      memcpy(&destination[bytesBeforeWrapAround], &_rtcmBuffer[0], bytesLeftToCopy);
      _rtcmBufferTail = bytesLeftToCopy;
    }
    else
    {
      _rtcmBufferTail += numBytes;
      if (_rtcmBufferTail == _rtcmBufferSize)
        _rtcmBufferTail = 0;
    }
    return numBytes;
  }

  uint16_t DevSeptentrioGNSS::rtcmBufferAvailable(void)
  {
    return rtcmBufferSpaceUsed();
  }

  void DevSeptentrioGNSS::clearRTCMBuffer(void)
  {
    if (_rtcmBufferSize == 0)
      return;
    _rtcmBufferTail = _rtcmBufferHead;
  }

  bool DevSeptentrioGNSS::createRTCMBuffer(void)
  {
    if ((_rtcmBufferSize == 0) || (_rtcmBuffer != nullptr))
      return false;
    _rtcmBuffer = new uint8_t[_rtcmBufferSize];
    if (_rtcmBuffer == nullptr)
    {
      debugPrintln("createRTCMBuffer: RAM alloc failed!", true);
      _rtcmBufferSize = 0;
      return false;
    }
    _rtcmBufferHead = 0;
    _rtcmBufferTail = 0;
    return true;
  }

  uint16_t DevSeptentrioGNSS::rtcmBufferSpaceAvailable(void)
  {
    uint16_t used = rtcmBufferSpaceUsed();
    return (_rtcmBufferSize > used) ? (uint16_t)(_rtcmBufferSize - used - 1) : 0;
  }

  uint16_t DevSeptentrioGNSS::rtcmBufferSpaceUsed(void)
  {
    if (_rtcmBufferHead >= _rtcmBufferTail)
      return (_rtcmBufferHead - _rtcmBufferTail);
    return (uint16_t)(((uint32_t)_rtcmBufferHead + (uint32_t)_rtcmBufferSize) - (uint32_t)_rtcmBufferTail);
  }

  bool DevSeptentrioGNSS::storeRTCMBytes(const uint8_t *theBytes, uint16_t numBytes)
  {
    if ((_rtcmBuffer == nullptr) || (_rtcmBufferSize == 0))
      return false;
    if (numBytes > rtcmBufferSpaceAvailable())
      return false;
    writeToRTCMBuffer(theBytes, numBytes);
    return true;
  }

  void DevSeptentrioGNSS::writeToRTCMBuffer(const uint8_t *theBytes, uint16_t numBytes)
  {
    uint16_t bytesBeforeWrapAround = _rtcmBufferSize - _rtcmBufferHead;
    if (bytesBeforeWrapAround > numBytes)
      bytesBeforeWrapAround = numBytes;
    memcpy(&_rtcmBuffer[_rtcmBufferHead], theBytes, bytesBeforeWrapAround);
    uint16_t bytesLeftToCopy = numBytes - bytesBeforeWrapAround;
    if (bytesLeftToCopy > 0)
    {
      memcpy(&_rtcmBuffer[0], &theBytes[bytesBeforeWrapAround], bytesLeftToCopy);
      _rtcmBufferHead = bytesLeftToCopy;
    }
    else
    {
      _rtcmBufferHead += numBytes;
      if (_rtcmBufferHead == _rtcmBufferSize)
        _rtcmBufferHead = 0;
    }
  }

  //////////////////////////////////////////////////////////////////////////////////////////////////
  // Receiver control

  bool DevSeptentrioGNSS::softwareReset(void)
  {
    return sendCommand("exeResetReceiver, Soft, none") == SEPT_REPLY_ACK;
  }

  bool DevSeptentrioGNSS::hardReset(void)
  {
    return sendCommand("exeResetReceiver, Hard, none") == SEPT_REPLY_ACK;
  }

  bool DevSeptentrioGNSS::factoryReset(void)
  {
    return sendCommand("exeResetReceiver, Hard, Config") == SEPT_REPLY_ACK;
  }

  bool DevSeptentrioGNSS::saveConfiguration(void)
  {
    return sendCommand("exeCopyConfigFile, Current, Boot") == SEPT_REPLY_ACK;
  }

  bool DevSeptentrioGNSS::setSerialRate(const char *cd, uint32_t baudRate)
  {
    char cmd[64];
    snprintf(cmd, sizeof(cmd), "setCOMSettings, %s, baud%lu", (cd != nullptr) ? cd : _ourCd, (unsigned long)baudRate);
    // If this is our own port, the reply is sent at the new baud rate - so don't wait for it
    bool ours = (cd == nullptr) || (strcmp(cd, _ourCd) == 0);
    sept_reply_e reply = sendCommand(cmd, ours ? 0 : SFE_SEPTENTRIO_GNSS_COMMAND_MAX_WAIT);
    return ours || (reply == SEPT_REPLY_ACK);
  }

  bool DevSeptentrioGNSS::setPVTMode(const char *mode, const char *roverMode)
  {
    if (mode == nullptr)
      return false;
    char cmd[128];
    snprintf(cmd, sizeof(cmd), "setPVTMode, %s, %s", mode, (roverMode != nullptr) ? roverMode : "all");
    return sendCommand(cmd) == SEPT_REPLY_ACK;
  }

  // Format a double with a fixed number of decimal places, without relying on printf float support
  static void formatFixed(char *buf, size_t size, double value, uint8_t dps)
  {
    if (dps > 12)
      dps = 12;
    bool negative = value < 0;
    if (negative)
      value = -value;
    double scale = 1.0;
    for (uint8_t i = 0; i < dps; i++)
      scale *= 10.0;
    unsigned long long scaled = (unsigned long long)((value * scale) + 0.5);
    unsigned long long whole = scaled / (unsigned long long)scale;
    unsigned long long frac = scaled % (unsigned long long)scale;
    char fracStr[16];
    snprintf(fracStr, sizeof(fracStr), "%0*llu", (int)dps, frac % 1000000000000ULL);
    snprintf(buf, size, "%s%llu.%s", negative ? "-" : "", whole, fracStr);
  }

  bool DevSeptentrioGNSS::setStaticPositionGeodetic(double latitude, double longitude, double altitude, uint8_t positionNumber)
  {
    char lat[24], lon[24], alt[24], cmd[128];
    formatFixed(lat, sizeof(lat), latitude, 9);
    formatFixed(lon, sizeof(lon), longitude, 9);
    formatFixed(alt, sizeof(alt), altitude, 4);
    snprintf(cmd, sizeof(cmd), "setStaticPosGeodetic, Geodetic%d, %s, %s, %s", positionNumber, lat, lon, alt);
    return sendCommand(cmd) == SEPT_REPLY_ACK;
  }

  bool DevSeptentrioGNSS::setStaticPositionCartesian(double x, double y, double z, uint8_t positionNumber)
  {
    char xs[24], ys[24], zs[24], cmd[128];
    formatFixed(xs, sizeof(xs), x, 4);
    formatFixed(ys, sizeof(ys), y, 4);
    formatFixed(zs, sizeof(zs), z, 4);
    snprintf(cmd, sizeof(cmd), "setStaticPosCartesian, Cartesian%d, %s, %s, %s", positionNumber, xs, ys, zs);
    return sendCommand(cmd) == SEPT_REPLY_ACK;
  }

  bool DevSeptentrioGNSS::setElevationMask(int8_t degrees)
  {
    char cmd[48];
    snprintf(cmd, sizeof(cmd), "setElevationMask, PVT, %d", degrees);
    return sendCommand(cmd) == SEPT_REPLY_ACK;
  }

  //////////////////////////////////////////////////////////////////////////////////////////////////
  // Helpers

  double DevSeptentrioGNSS::sbfHelper(const char *blockName, const char *fieldName, double defaultValue)
  {
    sbfAnyType value;
    if (!getSBFfield(blockName, fieldName, &value))
      return defaultValue;
    return (double)value;
  }

  // PVTGeodetic
  bool DevSeptentrioGNSS::getPVTGeodetic(uint16_t maxWait) { return getSBF("PVTGeodetic", maxWait); }
  uint32_t DevSeptentrioGNSS::getTOW(void) { return (uint32_t)sbfHelper("PVTGeodetic", "TOW", 4294967295.0); }
  uint16_t DevSeptentrioGNSS::getWNc(void) { return (uint16_t)sbfHelper("PVTGeodetic", "WNc", 65535); }
  uint8_t DevSeptentrioGNSS::getPVTMode(void) { return ((uint8_t)sbfHelper("PVTGeodetic", "Mode")) & 0x0F; }
  bool DevSeptentrioGNSS::getPVT2D(void) { return (((uint8_t)sbfHelper("PVTGeodetic", "Mode")) & 0x80) != 0; }
  uint8_t DevSeptentrioGNSS::getPVTError(void) { return (uint8_t)sbfHelper("PVTGeodetic", "Error", 255); }
  bool DevSeptentrioGNSS::getPVTValid(void) { return (getPVTMode() != 0) && (getPVTError() == 0); }
  double DevSeptentrioGNSS::getLatitude(void) { return sbfHelper("PVTGeodetic", "Latitude") * SEPT_RAD_TO_DEG; }
  double DevSeptentrioGNSS::getLongitude(void) { return sbfHelper("PVTGeodetic", "Longitude") * SEPT_RAD_TO_DEG; }
  double DevSeptentrioGNSS::getHeight(void) { return sbfHelper("PVTGeodetic", "Height"); }
  double DevSeptentrioGNSS::getAltitude(void) { return getHeight(); }
  double DevSeptentrioGNSS::getAltitudeMSL(void) { return getHeight() - (double)getUndulation(); }
  float DevSeptentrioGNSS::getUndulation(void) { return (float)sbfHelper("PVTGeodetic", "Undulation"); }
  float DevSeptentrioGNSS::getVelocityNorth(void) { return (float)sbfHelper("PVTGeodetic", "Vn"); }
  float DevSeptentrioGNSS::getVelocityEast(void) { return (float)sbfHelper("PVTGeodetic", "Ve"); }
  float DevSeptentrioGNSS::getVelocityUp(void) { return (float)sbfHelper("PVTGeodetic", "Vu"); }
  float DevSeptentrioGNSS::getGroundSpeed(void)
  {
    double vn = sbfHelper("PVTGeodetic", "Vn");
    double ve = sbfHelper("PVTGeodetic", "Ve");
    if ((vn < -1e9) || (ve < -1e9)) // Do-Not-Use
      return 0.0f;
    return (float)sqrt((vn * vn) + (ve * ve));
  }
  float DevSeptentrioGNSS::getCOG(void) { return (float)sbfHelper("PVTGeodetic", "COG"); }
  double DevSeptentrioGNSS::getRxClkBias(void) { return sbfHelper("PVTGeodetic", "RxClkBias"); }
  float DevSeptentrioGNSS::getRxClkDrift(void) { return (float)sbfHelper("PVTGeodetic", "RxClkDrift"); }
  uint8_t DevSeptentrioGNSS::getTimeSystem(void) { return (uint8_t)sbfHelper("PVTGeodetic", "TimeSystem", 255); }
  uint8_t DevSeptentrioGNSS::getDatum(void) { return (uint8_t)sbfHelper("PVTGeodetic", "Datum", 255); }
  uint8_t DevSeptentrioGNSS::getSIV(void)
  {
    uint8_t n = (uint8_t)sbfHelper("PVTGeodetic", "NrSV", 255);
    return (n == 255) ? 0 : n;
  }
  uint8_t DevSeptentrioGNSS::getWACorrInfo(void) { return (uint8_t)sbfHelper("PVTGeodetic", "WACorrInfo"); }
  uint16_t DevSeptentrioGNSS::getReferenceID(void) { return (uint16_t)sbfHelper("PVTGeodetic", "ReferenceID", 65535); }
  float DevSeptentrioGNSS::getMeanCorrAge(void) { return (float)(sbfHelper("PVTGeodetic", "MeanCorrAge", 65535) * 0.01); }
  uint32_t DevSeptentrioGNSS::getSignalInfo(void) { return (uint32_t)sbfHelper("PVTGeodetic", "SignalInfo"); }
  uint8_t DevSeptentrioGNSS::getAlertFlag(void) { return (uint8_t)sbfHelper("PVTGeodetic", "AlertFlag"); }
  uint8_t DevSeptentrioGNSS::getNrBases(void) { return (uint8_t)sbfHelper("PVTGeodetic", "NrBases"); }
  float DevSeptentrioGNSS::getLatency(void) { return (float)(sbfHelper("PVTGeodetic", "Latency", 65535) * 0.0001); }
  float DevSeptentrioGNSS::getHorizontalAccuracy(void) { return (float)(sbfHelper("PVTGeodetic", "HAccuracy", 65535) * 0.01); }
  float DevSeptentrioGNSS::getVerticalAccuracy(void) { return (float)(sbfHelper("PVTGeodetic", "VAccuracy", 65535) * 0.01); }

  // PVTCartesian
  bool DevSeptentrioGNSS::getPVTCartesian(uint16_t maxWait) { return getSBF("PVTCartesian", maxWait); }
  uint32_t DevSeptentrioGNSS::getTOWFromPVTCartesian(void) { return (uint32_t)sbfHelper("PVTCartesian", "TOW", 4294967295.0); }
  uint16_t DevSeptentrioGNSS::getWNcFromPVTCartesian(void) { return (uint16_t)sbfHelper("PVTCartesian", "WNc", 65535); }
  double DevSeptentrioGNSS::getECEFX(void) { return sbfHelper("PVTCartesian", "X"); }
  double DevSeptentrioGNSS::getECEFY(void) { return sbfHelper("PVTCartesian", "Y"); }
  double DevSeptentrioGNSS::getECEFZ(void) { return sbfHelper("PVTCartesian", "Z"); }
  float DevSeptentrioGNSS::getECEFVx(void) { return (float)sbfHelper("PVTCartesian", "Vx"); }
  float DevSeptentrioGNSS::getECEFVy(void) { return (float)sbfHelper("PVTCartesian", "Vy"); }
  float DevSeptentrioGNSS::getECEFVz(void) { return (float)sbfHelper("PVTCartesian", "Vz"); }
  float DevSeptentrioGNSS::getUndulationFromPVTCartesian(void) { return (float)sbfHelper("PVTCartesian", "Undulation"); }

  // ReceiverTime. The UTC fields are i1, with Do-Not-Use value -128
  bool DevSeptentrioGNSS::getReceiverTime(uint16_t maxWait) { return getSBF("ReceiverTime", maxWait); }
  uint32_t DevSeptentrioGNSS::getTOWFromReceiverTime(void) { return (uint32_t)sbfHelper("ReceiverTime", "TOW", 4294967295.0); }
  uint16_t DevSeptentrioGNSS::getWNcFromReceiverTime(void) { return (uint16_t)sbfHelper("ReceiverTime", "WNc", 65535); }
  uint16_t DevSeptentrioGNSS::getYear(void)
  {
    int y = (int)sbfHelper("ReceiverTime", "UTCYear", -128);
    return (y < 0) ? 0 : (uint16_t)(2000 + y);
  }
  uint8_t DevSeptentrioGNSS::getMonth(void)
  {
    int v = (int)sbfHelper("ReceiverTime", "UTCMonth", -128);
    return (v < 0) ? 0 : (uint8_t)v;
  }
  uint8_t DevSeptentrioGNSS::getDay(void)
  {
    int v = (int)sbfHelper("ReceiverTime", "UTCDay", -128);
    return (v < 0) ? 0 : (uint8_t)v;
  }
  uint8_t DevSeptentrioGNSS::getHour(void)
  {
    int v = (int)sbfHelper("ReceiverTime", "UTCHour", -128);
    return (v < 0) ? 0 : (uint8_t)v;
  }
  uint8_t DevSeptentrioGNSS::getMinute(void)
  {
    int v = (int)sbfHelper("ReceiverTime", "UTCMin", -128);
    return (v < 0) ? 0 : (uint8_t)v;
  }
  uint8_t DevSeptentrioGNSS::getSecond(void)
  {
    int v = (int)sbfHelper("ReceiverTime", "UTCSec", -128);
    return (v < 0) ? 0 : (uint8_t)v;
  }
  int8_t DevSeptentrioGNSS::getLeapSeconds(void) { return (int8_t)sbfHelper("ReceiverTime", "DeltaLS", -128); }
  uint8_t DevSeptentrioGNSS::getSyncLevel(void) { return (uint8_t)sbfHelper("ReceiverTime", "SyncLevel"); }
  bool DevSeptentrioGNSS::getDateValid(void)
  {
    return ((int)sbfHelper("ReceiverTime", "UTCYear", -128) >= 0) && ((int)sbfHelper("ReceiverTime", "UTCMonth", -128) > 0) && ((int)sbfHelper("ReceiverTime", "UTCDay", -128) > 0);
  }
  bool DevSeptentrioGNSS::getTimeValid(void)
  {
    return ((int)sbfHelper("ReceiverTime", "UTCHour", -128) >= 0) && ((int)sbfHelper("ReceiverTime", "UTCMin", -128) >= 0) && ((int)sbfHelper("ReceiverTime", "UTCSec", -128) >= 0);
  }
  uint32_t DevSeptentrioGNSS::getUnixEpoch(void)
  {
    if (!getDateValid() || !getTimeValid())
      return 0;
    // Days since 1970-01-01, from the civil date (Howard Hinnant's algorithm)
    int y = getYear();
    unsigned m = getMonth();
    unsigned d = getDay();
    y -= (m <= 2) ? 1 : 0;
    int era = (y >= 0 ? y : y - 399) / 400;
    unsigned yoe = (unsigned)(y - era * 400);
    unsigned doy = (153 * (m + (m > 2 ? -3 : 9)) + 2) / 5 + d - 1;
    unsigned doe = yoe * 365 + yoe / 4 - yoe / 100 + doy;
    long days = (long)era * 146097 + (long)doe - 719468;
    return (uint32_t)(days * 86400L + getHour() * 3600L + getMinute() * 60L + getSecond());
  }

  // DOP. PDOP etc. are u2 with scale 0.01
  bool DevSeptentrioGNSS::getDOP(uint16_t maxWait) { return getSBF("DOP", maxWait); }
  float DevSeptentrioGNSS::getPDOP(void) { return (float)(sbfHelper("DOP", "PDOP") * 0.01); }
  float DevSeptentrioGNSS::getTDOP(void) { return (float)(sbfHelper("DOP", "TDOP") * 0.01); }
  float DevSeptentrioGNSS::getHDOP(void) { return (float)(sbfHelper("DOP", "HDOP") * 0.01); }
  float DevSeptentrioGNSS::getVDOP(void) { return (float)(sbfHelper("DOP", "VDOP") * 0.01); }
  float DevSeptentrioGNSS::getHPL(void) { return (float)sbfHelper("DOP", "HPL"); }
  float DevSeptentrioGNSS::getVPL(void) { return (float)sbfHelper("DOP", "VPL"); }

  // AttEuler
  bool DevSeptentrioGNSS::getAttEuler(uint16_t maxWait) { return getSBF("AttEuler", maxWait); }
  float DevSeptentrioGNSS::getHeading(void) { return (float)sbfHelper("AttEuler", "Heading"); }
  float DevSeptentrioGNSS::getPitch(void) { return (float)sbfHelper("AttEuler", "Pitch"); }
  float DevSeptentrioGNSS::getRoll(void) { return (float)sbfHelper("AttEuler", "Roll"); }

  // ReceiverStatus
  bool DevSeptentrioGNSS::getReceiverStatus(uint16_t maxWait) { return getSBF("ReceiverStatus", maxWait); }
  uint8_t DevSeptentrioGNSS::getCPULoad(void) { return (uint8_t)sbfHelper("ReceiverStatus", "CPULoad"); }
  uint32_t DevSeptentrioGNSS::getUpTime(void) { return (uint32_t)sbfHelper("ReceiverStatus", "UpTime"); }
  uint32_t DevSeptentrioGNSS::getRxState(void) { return (uint32_t)sbfHelper("ReceiverStatus", "RxState"); }
  uint32_t DevSeptentrioGNSS::getRxError(void) { return (uint32_t)sbfHelper("ReceiverStatus", "RxError"); }
  int16_t DevSeptentrioGNSS::getTemperature(void)
  {
    // Temperature is u1, offset by 100: degrees C = Temperature - 100. Do-Not-Use 0
    int t = (int)sbfHelper("ReceiverStatus", "Temperature");
    return (int16_t)(t - 100);
  }

  // ReceiverSetup
  bool DevSeptentrioGNSS::getReceiverSetup(uint16_t maxWait) { return getSBF("ReceiverSetup", maxWait); }
  bool DevSeptentrioGNSS::getFirmwareVersion(char *dest, size_t destSize) { return getSBFstring("ReceiverSetup", "RxVersion", dest, destSize); }
  bool DevSeptentrioGNSS::getProductName(char *dest, size_t destSize) { return getSBFstring("ReceiverSetup", "ProductName", dest, destSize); }
  bool DevSeptentrioGNSS::getSerialNumber(char *dest, size_t destSize) { return getSBFstring("ReceiverSetup", "RxSerialNumber", dest, destSize); }

} // namespace SparkFun_Septentrio_GNSS
