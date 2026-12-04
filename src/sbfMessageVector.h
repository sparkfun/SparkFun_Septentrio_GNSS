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
 * @file sbfMessageVector.h
 *
 * The registry that owns every compiled-in SBF block object and provides generic dispatch by block
 * number or block name.
 *
 * Every block header in sbfBlocks/ is included via sbfBlockIncludes.inc. To save memory, you can
 * delete block headers you do not need and remove them from sbfBlockIncludes.inc. Blocks which are
 * not compiled in are still parsed (their CRC is checked) and can still be logged - but their fields
 * cannot be read.
 */

#pragma once

#include <vector>
#include <string.h>

#include "sbfMessage.h"

#include "sbfBlockIncludes.inc" // Every SBF block supported by the mosaic-G5

#include "septentrio_typedefs.h" // sfe_septentrio_status_e
#include "sfe_debug.h"

namespace SparkFun_Septentrio_GNSS
{
  class sbfMessageVector : public SfeDebugPrint
  {
  public:
    std::vector<sbfMessage *> sbfMessageVectors;

    /** @brief Build one instance of every registered block. */
    sbfMessageVector(void)
    {
      sbfMessageRegistry::get().buildAll(sbfMessageVectors);
    }

    ~sbfMessageVector(void)
    {
      for (auto msg : sbfMessageVectors)
        delete msg;
    }

    /**
     * @brief Find a block by number.
     * @param blockNumber The block number (bits 0-12 of the ID).
     * @return The block, or nullptr if it is not compiled in.
     */
    sbfMessage *find(uint16_t blockNumber)
    {
      for (auto msg : sbfMessageVectors)
        if (msg->amI(blockNumber))
          return msg;
      return nullptr;
    }

    /**
     * @brief Find a block by name.
     * @param blockName The block name, e.g. "PVTGeodetic". Case-sensitive.
     * @return The block, or nullptr if it is not compiled in.
     */
    sbfMessage *find(const char *blockName)
    {
      for (auto msg : sbfMessageVectors)
        if (msg->amI(blockName))
          return msg;
      return nullptr;
    }

    /**
     * @brief Does this block need to be stored? true if: it is automatic (in a Stream); it has a callback;
     * it is being logged; or it is the block currently being polled.
     */
    bool wanted(sbfMessage *msg, uint16_t polledBlock) const
    {
      if (msg == nullptr)
        return false;
      return msg->_automatic || (msg->_callbackPtr != nullptr) || (msg->_blockNumber == polledBlock);
    }

    /**
     * @brief Store a complete, CRC-checked block.
     *
     * The block is copied into _storage (for getSBF / getSBFfield) and, if a callback is registered,
     * into the next free slot of the callback ring buffer.
     *
     * @param msg The block object.
     * @param block The complete block, starting with the "$@" sync bytes.
     * @param len The block length (the Length field).
     * @return SFE_SEPTENTRIO_STATUS_SUCCESS, or an error.
     */
    sfe_septentrio_status_e storeBlock(sbfMessage *msg, const uint8_t *block, uint16_t len)
    {
      if (msg == nullptr)
        return SFE_SEPTENTRIO_STATUS_INVALID_ARG;

      if (!msg->initStorage())
        return SFE_SEPTENTRIO_STATUS_MEM_ERR;

      if (len > msg->_maxLength)
      {
        debugPrint("SBF storeBlock: ", true); // Important
        debugPrint(msg->_blockName, true);
        debugPrint(" is too long (", true);
        debugPrint(len, true);
        debugPrint(" > ", true);
        debugPrint(msg->_maxLength, true);
        debugPrintln("). Truncated. Use setSBFMaxLength to increase the storage.", true);
        len = msg->_maxLength;
      }

      memcpy(msg->_storage, block, len);
      msg->_actualLength = len;
      msg->_revision = (uint8_t)(block[5] >> 5);
      msg->_moduleQueried = true;

      if ((msg->_callbackPtr != nullptr) && msg->initCallbackStorage())
      {
        if (msg->_numCallbackCopies <= 1)
        {
          memcpy(msg->_callbackStorage, block, len);
          msg->_callbackActualLength[0] = len;
          msg->_callbackCount = 1; // A degenerate 1-slot ring. The newest data always wins
        }
        else if (msg->_callbackCount < msg->_numCallbackCopies) // Ring has a free slot
        {
          uint8_t *slot = msg->_callbackStorage + ((uint32_t)msg->_callbackHead * msg->_maxLength);
          memcpy(slot, block, len);
          msg->_callbackActualLength[msg->_callbackHead] = len;
          msg->_callbackHead = (uint8_t)((msg->_callbackHead + 1) % msg->_numCallbackCopies);
          msg->_callbackCount++;
        }
        else
        {
          debugPrint("SBF storeBlock: ", true); // Important
          debugPrint(msg->_blockName, true);
          debugPrintln(" callback ring buffer full. Block lost.", true);
        }
      }
      return SFE_SEPTENTRIO_STATUS_SUCCESS;
    }
  };

} // namespace SparkFun_Septentrio_GNSS
