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
 * @file rtcmMessageVector.h
 *
 * The registry that owns every compiled-in RTCM message object and provides generic dispatch by message number.
 *
 * Every message header in rtcmMessages/ is included via rtcmMessageIncludes.inc. To save memory, you can delete
 * message headers you do not need and remove them from rtcmMessageIncludes.inc. Messages which are not compiled in
 * are still CRC-checked, passed to processRTCM, the RTCM buffer and the file buffer - but cannot be read field by field.
 */

#pragma once

#include <vector>
#include <string.h>

#include "rtcmMessage.h"

#include "rtcmMessageIncludes.inc" // Every RTCM message defined by pyrtcm (standard and MSM)

#include "septentrio_typedefs.h"
#include "sfe_debug.h"

namespace SparkFun_Septentrio_GNSS
{
  class rtcmMessageVector : public SfeDebugPrint
  {
  public:
    std::vector<rtcmMessage *> rtcmMessageVectors;

    rtcmMessageVector(void)
    {
      rtcmMessageRegistry::get().buildAll(rtcmMessageVectors);
    }

    ~rtcmMessageVector(void)
    {
      for (auto msg : rtcmMessageVectors)
        delete msg;
    }

    rtcmMessage *find(uint16_t messageNumber)
    {
      for (auto msg : rtcmMessageVectors)
        if (msg->amI(messageNumber))
          return msg;
      return nullptr;
    }

    /**
     * @brief Store a complete, CRC-checked frame, and copy it for the callback if required.
     */
    sfe_septentrio_status_e storeFrame(rtcmMessage *msg, const uint8_t *frame, uint16_t len)
    {
      if (msg == nullptr)
        return SFE_SEPTENTRIO_STATUS_INVALID_ARG;
      if (!msg->initStorage())
        return SFE_SEPTENTRIO_STATUS_MEM_ERR;
      if (len > msg->_maxLength)
      {
        debugPrint("RTCM storeFrame: frame too long. Message ", true);
        debugPrint(msg->_messageNumber, true);
        debugPrintln(" discarded", true);
        return SFE_SEPTENTRIO_STATUS_OUT_OF_RANGE;
      }
      memcpy(msg->_storage, frame, len);
      msg->_actualLength = len;
      msg->_moduleQueried = true;

      if ((msg->_callbackPtr != nullptr) && msg->initCallbackStorage())
      {
        if (msg->_numCallbackCopies <= 1)
        {
          memcpy(msg->_callbackStorage, frame, len);
          msg->_callbackActualLength[0] = len;
          msg->_callbackCount = 1;
        }
        else if (msg->_callbackCount < msg->_numCallbackCopies)
        {
          uint8_t *slot = msg->_callbackStorage + ((uint32_t)msg->_callbackHead * msg->_maxLength);
          memcpy(slot, frame, len);
          msg->_callbackActualLength[msg->_callbackHead] = len;
          msg->_callbackHead = (uint8_t)((msg->_callbackHead + 1) % msg->_numCallbackCopies);
          msg->_callbackCount++;
        }
        else
        {
          debugPrint("RTCM storeFrame: callback ring buffer full. Message ", true);
          debugPrint(msg->_messageNumber, true);
          debugPrintln(" lost", true);
        }
      }
      return SFE_SEPTENTRIO_STATUS_SUCCESS;
    }
  };

} // namespace SparkFun_Septentrio_GNSS
