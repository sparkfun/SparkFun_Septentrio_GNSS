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
 * @file rtcmMessage.h
 *
 * The per-message base class for RTCM v3 messages, following the same approach as nmeaMessage and sbfMessage:
 * each message type (e.g. 1033) has its own small header in rtcmMessages/ containing a layout table, and
 * everything else is generic.
 *
 * The data field definitions (rtcmDataFields.h) and the message layouts (rtcmMessages/rtcmNNNN.h) are generated
 * from the pyrtcm Python library by semuadmin (Steve Smith), BSD 3-Clause License:
 * https://github.com/semuconsulting/pyrtcm. Please see rtcmDataFields.h for the pyrtcm license.
 *
 * Layout tables
 * -------------
 * An RTCM message is a sequence of bit fields, some of which repeat in (nested) groups. The layout is described
 * by a small program of rtcmItem entries, interpreted by walk():
 *
 *   RTCM_OP_FIELD    a data field (an index into rtcmDataFields[])
 *   RTCM_OP_GROUP    repeat the items up to the matching RTCM_OP_END. The repeat count is: a constant; the value
 *                    of an earlier field (e.g. DF029); the number of satellites / signals / cells in an MSM
 *                    message (the number of bits set in DF394 / DF395 / DF396); or the number of spherical
 *                    harmonic coefficients (message 1264)
 *   RTCM_OP_END      the end of a group
 *   RTCM_OP_ALT      the items up to the matching RTCM_OP_ALT_END are present only if an earlier field has a given value
 *   RTCM_OP_ALT_END  the end of an optional block
 *
 * Fields are identified by name, e.g. "DF003". A field which is repeated (in a group) is read by occurrence: index 0 is
 * the first occurrence, index 1 the second, and so on. getFieldCount() returns the number of occurrences. Character
 * fields (e.g. DF030, the antenna descriptor) can be read as a complete string with extractString().
 *
 * Fields are counted from the start of the message (byte 3 of the frame), DF002 (the message number) is the first field.
 */

#pragma once

#include "sfe_platform.h"
#include <string.h>

namespace SparkFun_Septentrio_GNSS
{
  /** @brief RTCM data field types (from pyrtcm) */
  typedef enum : uint8_t
  {
    RTCM_TYPE_NONE = 0, // "Field not found" sentinel
    RTCM_TYPE_BIT,      // Bit field (unsigned)
    RTCM_TYPE_UINT,     // Unsigned integer
    RTCM_TYPE_INT,      // Two's complement integer
    RTCM_TYPE_SNT,      // Sign-magnitude integer
    RTCM_TYPE_CHA,      // Character (ISO 8859-1)
    RTCM_TYPE_STR,      // Character, part of a concatenated UTF-8 string
    RTCM_TYPE_PRN,      // Derived: the PRN of MSM satellite N - from the satellite mask DF394 (SBAS +119, QZSS +192)
    RTCM_TYPE_CPR,      // Derived: the PRN of MSM cell N - from the cell mask DF396
    RTCM_TYPE_CSG,      // Derived: the signal ID of MSM cell N - from the cell mask DF396
  } rtcm_data_type_e;

  /**
   * @brief One RTCM data field definition: name, type, size in bits, description and resolution (scale factor, 0 = none).
   *
   * description is the offset of the field's description in rtcmDataFieldDescriptions. It sits in what would otherwise be
   * padding (resolution is 8-byte aligned), so the descriptions cost no extra space in this table.
   * Use rtcmDataFieldDescription() to read it.
   */
  typedef struct
  {
    const char *name;
    uint8_t type;
    uint8_t bits;
    uint16_t description;
    double resolution;
  } rtcmDataField;

  /**
   * @brief The generic typed-value carrier for RTCM fields.
   *
   * raw holds the raw (unscaled) integer value; value holds the scaled value (raw * resolution, or raw if the
   * field has no resolution). Converts implicitly to double (the scaled value).
   */
  typedef struct rtcmAnyType
  {
    uint8_t rtcmDataType = RTCM_TYPE_NONE; // An rtcm_data_type_e. RTCM_TYPE_NONE if not found
    int64_t raw = 0;                       // Raw value. For BIT / UINT fields, read rawUnsigned() for values > 2^63
    double value = 0.0;                    // Scaled value

    operator double() const { return value; }
    bool valid(void) const { return rtcmDataType != RTCM_TYPE_NONE; }
    uint64_t rawUnsigned(void) const { return (uint64_t)raw; }
    char character(void) const { return (char)raw; }
  } rtcmAnyType;

  class rtcmMessage; // Forward declaration - see rtcmCallbackDataCommon_t below

  /** @brief What is passed into the user's RTCM callback function */
  typedef struct
  {
    uint16_t messageNumber;  // Convenience - which message this is (DF002)
    rtcmMessage *messagePtr; // Opaque - do not dereference directly
  } rtcmCallbackDataCommon_t;

  /** @brief The layout program operations */
  typedef enum : uint8_t
  {
    RTCM_OP_FIELD = 0,
    RTCM_OP_GROUP,
    RTCM_OP_END,
    RTCM_OP_ALT,
    RTCM_OP_ALT_END
  } rtcm_op_e;

  /** @brief Group repeat count sources */
  typedef enum : uint8_t
  {
    RTCM_COUNT_FIXED = 0, // A constant: 'value'
    RTCM_COUNT_FIELD,     // The value of an earlier field: 'field'
    RTCM_COUNT_NSAT,      // The number of bits set in DF394
    RTCM_COUNT_NSIG,      // The number of bits set in DF395
    RTCM_COUNT_NCELL,     // The number of bits set in DF396
    RTCM_COUNT_NHARMC,    // The number of cosine harmonic coefficients (from DF474 and DF475)
    RTCM_COUNT_NHARMS     // The number of sine harmonic coefficients
  } rtcm_count_e;

  /** @brief One layout program item */
  typedef struct
  {
    uint8_t op;         // An rtcm_op_e
    uint8_t countKind;  // RTCM_OP_GROUP: an rtcm_count_e
    uint16_t field;     // RTCM_OP_FIELD: the field. RTCM_OP_GROUP (COUNT_FIELD) / RTCM_OP_ALT: the field whose value is used
    uint16_t value;     // RTCM_OP_GROUP (COUNT_FIXED): the count. RTCM_OP_ALT: the value the field must have
  } rtcmItem;

  // Defined in rtcmDataFields.h (generated)
  extern const rtcmDataField rtcmDataFields[];
  extern const uint16_t rtcmNumDataFields;
  extern const char rtcmDataFieldDescriptions[];
  extern const uint16_t rtcmDataFieldDescriptionsSize;
  extern const uint16_t rtcmDF394, rtcmDF395, rtcmDF396, rtcmDF474, rtcmDF475;

  /**
   * @brief Find a data field by name.
   * @param name e.g. "DF003".
   * @return The index into rtcmDataFields[], or 0xFFFF if not found.
   */
  uint16_t rtcmFindDataField(const char *name);

  /**
   * @brief The text description of a data field, from pyrtcm. E.g. "GPS L1 Pseudorange" for DF011.
   * @param field The index into rtcmDataFields[], from rtcmFindDataField().
   * @return The description. An empty string if the field is unknown, or if the descriptions are excluded
   * (SFE_SEPTENTRIO_GNSS_EXCLUDE_RTCM_DESCRIPTIONS).
   */
  const char *rtcmDataFieldDescription(uint16_t field);

  class rtcmMessage
  {
  public:
    rtcmMessage(void) {}

    virtual ~rtcmMessage(void)
    {
      if (_storage != nullptr)
        delete[] _storage;
      if (_callbackStorage != nullptr)
        delete[] _callbackStorage;
      if (_callbackActualLength != nullptr)
        delete[] _callbackActualLength;
    }

    bool amI(uint16_t messageNumber) const { return messageNumber == _messageNumber; }

    bool initStorage(void)
    {
      if (_storage == nullptr)
      {
        _storage = new uint8_t[_maxLength];
        if (_storage != nullptr)
          memset(_storage, 0, _maxLength);
      }
      return (_storage != nullptr);
    }

    bool initCallbackStorage(void)
    {
      if (_callbackStorage == nullptr)
      {
        _callbackStorage = new uint8_t[(uint32_t)_maxLength * _numCallbackCopies];
        if (_callbackStorage != nullptr)
          memset(_callbackStorage, 0, (uint32_t)_maxLength * _numCallbackCopies);
      }
      if ((_callbackStorage != nullptr) && (_callbackActualLength == nullptr))
      {
        _callbackActualLength = new uint16_t[_numCallbackCopies];
        if (_callbackActualLength != nullptr)
          memset(_callbackActualLength, 0, sizeof(uint16_t) * _numCallbackCopies);
      }
      return (_callbackStorage != nullptr) && (_callbackActualLength != nullptr);
    }

    /** @brief The callback slot currently being delivered: the complete frame (0xD3 ... CRC) */
    const uint8_t *callbackSlot(void) const
    {
      if (_callbackStorage == nullptr)
        return nullptr;
      return _callbackStorage + ((uint32_t)_callbackReadIndex * _maxLength);
    }

    /** @brief The length of the frame in the callback slot currently being delivered */
    uint16_t callbackLength(void) const
    {
      if (_callbackActualLength == nullptr)
        return 0;
      return _callbackActualLength[_callbackReadIndex];
    }

    /**
     * @brief Read 'bits' bits (MSB first) starting at bit 'offset' of the message.
     * @param msg The message (frame byte 3 onwards).
     * @param offset The bit offset.
     * @param bits The number of bits (<= 64).
     */
    static uint64_t getBits(const uint8_t *msg, uint32_t offset, uint8_t bits)
    {
      uint64_t val = 0;
      for (uint8_t i = 0; i < bits; i++)
      {
        uint32_t bit = offset + i;
        val = (val << 1) | ((msg[bit >> 3] >> (7 - (bit & 7))) & 1);
      }
      return val;
    }

    /** @brief Return the bit position (1-based) of the n-th (0-based) set bit in mask, counting from the MSB of a 'width'-bit mask. 0 if none */
    static uint16_t nthSetBit(uint64_t mask, uint8_t width, uint16_t n)
    {
      for (uint8_t i = 0; i < width; i++)
      {
        if ((mask >> (width - 1 - i)) & 1)
        {
          if (n == 0)
            return (uint16_t)(i + 1);
          n--;
        }
      }
      return 0;
    }

    static uint8_t popCount(uint64_t v)
    {
      uint8_t c = 0;
      while (v)
      {
        c += (uint8_t)(v & 1);
        v >>= 1;
      }
      return c;
    }

    /**
     * @brief Walk the message layout, visiting each field occurrence in turn.
     *
     * For each occurrence of 'targetField', 'visit' is called with the occurrence number. Walking stops if
     * 'visit' returns false, or at the end of the message.
     *
     * @param frame The complete frame (0xD3, length, message, CRC).
     * @param frameLength The frame length.
     * @param targetField The field to visit (index into rtcmDataFields[]).
     * @param visit The visitor. Arguments: context, occurrence, decoded value.
     * @param context Passed to the visitor.
     * @return The number of occurrences of targetField found.
     */
    uint16_t walk(const uint8_t *frame, uint16_t frameLength, uint16_t targetField,
                  bool (*visit)(void *context, uint16_t occurrence, const rtcmAnyType &value), void *context) const
    {
      if ((frame == nullptr) || (frameLength < 6) || (_items == nullptr))
        return 0;
      uint16_t msgLength = (uint16_t)(((frame[1] & 0x03) << 8) | frame[2]);
      if ((uint32_t)msgLength + 6 > frameLength)
        return 0;
      const uint8_t *msg = frame + 3;
      const uint32_t totalBits = (uint32_t)msgLength * 8;

      // Captured values (for group counts and conditions)
      const uint8_t maxCaptures = 8;
      uint16_t capField[maxCaptures];
      uint64_t capValue[maxCaptures];
      uint8_t numCaptures = 0;

      uint64_t satMask = 0, sigMask = 0, cellMask = 0;
      uint8_t nSat = 0, nSig = 0, nCell = 0;
      uint8_t cellBits = 0;

      struct
      {
        uint16_t start;
        uint16_t count;
        uint16_t iteration;
      } stack[6];
      int8_t depth = -1;

      uint32_t bitOffset = 0;
      uint16_t occurrences = 0;
      uint16_t pos = 0;

      while (pos < _numItems)
      {
        const rtcmItem &item = _items[pos];
        switch (item.op)
        {
        case RTCM_OP_FIELD:
        {
          const rtcmDataField &df = rtcmDataFields[item.field];
          uint8_t bits = df.bits;
          if (item.field == rtcmDF396)
          {
            uint16_t cb = (uint16_t)nSat * (uint16_t)nSig;
            if (cb > 64) // The standard limits NSat * NSig to 64. Anything else is an invalid message
              return occurrences;
            bits = (uint8_t)cb;
            cellBits = bits;
          }
          rtcmAnyType v;
          v.rtcmDataType = df.type;
          uint16_t groupIndex = (depth >= 0) ? stack[0].iteration : 0;
          if (df.type == RTCM_TYPE_PRN)
          {
            v.raw = nthSetBit(satMask, 64, groupIndex);
            if (v.raw)
              v.raw += _prnOffset;
          }
          else if (df.type == RTCM_TYPE_CPR)
          {
            uint16_t cell = nthSetBit(cellMask, cellBits, groupIndex); // 1-based cell position
            v.raw = (cell && nSig) ? nthSetBit(satMask, 64, (uint16_t)((cell - 1) / nSig)) : 0;
            if (v.raw)
              v.raw += _prnOffset;
          }
          else if (df.type == RTCM_TYPE_CSG)
          {
            uint16_t cell = nthSetBit(cellMask, cellBits, groupIndex);
            v.raw = (cell && nSig) ? nthSetBit(sigMask, 32, (uint16_t)((cell - 1) % nSig)) : 0;
          }
          else
          {
            if (bitOffset + bits > totalBits)
              return occurrences; // Truncated message
            uint64_t raw = getBits(msg, bitOffset, bits);
            bitOffset += bits;
            if ((df.type == RTCM_TYPE_INT) && (bits > 0) && (bits < 64) && (raw & (1ULL << (bits - 1))))
              v.raw = (int64_t)raw - (int64_t)(1ULL << bits);
            else if ((df.type == RTCM_TYPE_SNT) && (bits > 0) && (bits <= 64))
            {
              uint64_t msb = 1ULL << (bits - 1);
              v.raw = (int64_t)(raw & (msb - 1));
              if (raw & msb)
                v.raw = -v.raw;
            }
            else
              v.raw = (int64_t)raw;

            if (item.field == rtcmDF394)
            {
              satMask = raw;
              nSat = popCount(raw);
            }
            else if (item.field == rtcmDF395)
            {
              sigMask = raw;
              nSig = popCount(raw);
            }
            else if (item.field == rtcmDF396)
            {
              cellMask = raw;
              nCell = popCount(raw);
            }
          }
          v.value = ((df.resolution != 0.0) && (df.resolution != 1.0)) ? ((double)v.raw * df.resolution) : (double)v.raw;
          if ((df.type == RTCM_TYPE_BIT) || (df.type == RTCM_TYPE_UINT))
            v.value = ((df.resolution != 0.0) && (df.resolution != 1.0)) ? ((double)(uint64_t)v.raw * df.resolution) : (double)(uint64_t)v.raw;

          // Capture it, if it is used later as a count or condition
          for (uint8_t c = 0; c < _numCaptureFields; c++)
            if (_captureFields[c] == item.field)
            {
              uint8_t slot = numCaptures;
              for (uint8_t k = 0; k < numCaptures; k++)
                if (capField[k] == item.field)
                  slot = k;
              if (slot < maxCaptures)
              {
                capField[slot] = item.field;
                capValue[slot] = (uint64_t)v.raw;
                if (slot == numCaptures)
                  numCaptures++;
              }
            }

          if (item.field == targetField)
          {
            if (visit != nullptr)
              if (!visit(context, occurrences, v))
                return (uint16_t)(occurrences + 1);
            occurrences++;
          }
          pos++;
          break;
        }

        case RTCM_OP_GROUP:
        {
          uint32_t count = 0;
          switch (item.countKind)
          {
          case RTCM_COUNT_FIXED:
            count = item.value;
            break;
          case RTCM_COUNT_FIELD:
            for (uint8_t k = 0; k < numCaptures; k++)
              if (capField[k] == item.field)
                count = (uint32_t)capValue[k];
            break;
          case RTCM_COUNT_NSAT:
            count = nSat;
            break;
          case RTCM_COUNT_NSIG:
            count = nSig;
            break;
          case RTCM_COUNT_NCELL:
            count = nCell;
            break;
          case RTCM_COUNT_NHARMC:
          case RTCM_COUNT_NHARMS:
          {
            uint32_t n = 0, m = 0;
            for (uint8_t k = 0; k < numCaptures; k++)
            {
              if (capField[k] == rtcmDF474)
                n = (uint32_t)capValue[k] + 1;
              if (capField[k] == rtcmDF475)
                m = (uint32_t)capValue[k] + 1;
            }
            uint32_t nc = ((n + 1) * (n + 2) / 2) - ((n >= m) ? ((n - m) * (n - m + 1) / 2) : 0);
            count = (item.countKind == RTCM_COUNT_NHARMC) ? nc : ((nc > n + 1) ? nc - (n + 1) : 0);
            break;
          }
          default:
            break;
          }
          if ((count == 0) || (depth >= 5))
          {
            pos = skipTo(pos, RTCM_OP_GROUP, RTCM_OP_END); // Skip the whole group
            pos++;
          }
          else
          {
            depth++;
            stack[depth].start = (uint16_t)(pos + 1);
            stack[depth].count = (uint16_t)count;
            stack[depth].iteration = 0;
            pos++;
          }
          break;
        }

        case RTCM_OP_END:
          if (depth < 0)
            return occurrences; // Malformed layout
          stack[depth].iteration++;
          if (stack[depth].iteration < stack[depth].count)
            pos = stack[depth].start;
          else
          {
            depth--;
            pos++;
          }
          break;

        case RTCM_OP_ALT:
        {
          bool present = false;
          for (uint8_t k = 0; k < numCaptures; k++)
            if ((capField[k] == item.field) && (capValue[k] == item.value))
              present = true;
          if (present)
            pos++;
          else
          {
            pos = skipTo(pos, RTCM_OP_ALT, RTCM_OP_ALT_END);
            pos++;
          }
          break;
        }

        default: // RTCM_OP_ALT_END
          pos++;
          break;
        }
      }
      return occurrences;
    }

    /**
     * @brief Extract occurrence 'index' of a field.
     * @param frame The complete frame.
     * @param frameLength The frame length.
     * @param fieldName e.g. "DF003".
     * @param value Out: the value.
     * @param index The occurrence (0 for the first).
     * @return true if found.
     */
    bool extractField(const uint8_t *frame, uint16_t frameLength, const char *fieldName, rtcmAnyType *value, uint16_t index = 0) const
    {
      if (value == nullptr)
        return false;
      *value = rtcmAnyType();
      uint16_t field = rtcmFindDataField(fieldName);
      if (field == 0xFFFF)
        return false;
      struct ctx_t
      {
        uint16_t index;
        rtcmAnyType *value;
        bool found;
      } ctx = {index, value, false};
      walk(frame, frameLength, field, [](void *c, uint16_t occurrence, const rtcmAnyType &v) -> bool
           {
             ctx_t *x = (ctx_t *)c;
             if (occurrence == x->index)
             {
               *x->value = v;
               x->found = true;
               return false; // Stop
             }
             return true; },
           &ctx);
      return ctx.found;
    }

    /** @brief The number of occurrences of a field in a frame. */
    uint16_t getFieldCount(const uint8_t *frame, uint16_t frameLength, const char *fieldName) const
    {
      uint16_t field = rtcmFindDataField(fieldName);
      if (field == 0xFFFF)
        return 0;
      return walk(frame, frameLength, field, nullptr, nullptr);
    }

    /**
     * @brief Concatenate every occurrence of a character field (e.g. DF030) into a string. Always null-terminates.
     * @return The number of characters.
     */
    uint16_t extractString(const uint8_t *frame, uint16_t frameLength, const char *fieldName, char *dest, size_t destSize) const
    {
      if ((dest == nullptr) || (destSize == 0))
        return 0;
      dest[0] = 0;
      uint16_t field = rtcmFindDataField(fieldName);
      if (field == 0xFFFF)
        return 0;
      struct ctx_t
      {
        char *dest;
        size_t size;
        size_t n;
      } ctx = {dest, destSize, 0};
      walk(frame, frameLength, field, [](void *c, uint16_t, const rtcmAnyType &v) -> bool
           {
             ctx_t *x = (ctx_t *)c;
             if (x->n < (x->size - 1))
               x->dest[x->n++] = (char)v.raw;
             x->dest[x->n] = 0;
             return true; },
           &ctx);
      return (uint16_t)ctx.n;
    }

    /** @brief Register this message's layout. Called once, from the subclass constructor. */
    void addMessage(uint16_t messageNumber, uint16_t maxLength, uint8_t numCallbackCopies,
                    const rtcmItem *items, uint16_t numItems, const uint16_t *captureFields, uint8_t numCaptureFields)
    {
      _messageNumber = messageNumber;
      // MSM satellite IDs are mapped to PRNs: SBAS satellite 1 is PRN 120; QZSS satellite 1 is PRN 193
      if ((messageNumber >= 1101) && (messageNumber <= 1107))
        _prnOffset = 119;
      else if ((messageNumber >= 1111) && (messageNumber <= 1117))
        _prnOffset = 192;
      else
        _prnOffset = 0;
      _maxLength = maxLength;
      _numCallbackCopies = (numCallbackCopies == 0) ? 1 : numCallbackCopies;
      _items = items;
      _numItems = numItems;
      _captureFields = captureFields;
      _numCaptureFields = numCaptureFields;
    }

    uint16_t _messageNumber = 0;
    uint8_t _prnOffset = 0;  // MSM: added to the satellite ID to give the PRN (SBAS 119, QZSS 192)
    uint16_t _maxLength = 0; // Complete frame, including the 3-byte header and 3-byte CRC
    uint8_t _numCallbackCopies = 1;
    const rtcmItem *_items = nullptr;
    uint16_t _numItems = 0;
    const uint16_t *_captureFields = nullptr;
    uint8_t _numCaptureFields = 0;

    uint8_t *_storage = nullptr; // The most recent complete frame
    uint16_t _actualLength = 0;
    bool _moduleQueried = false;
    uint8_t *_callbackStorage = nullptr;
    uint16_t *_callbackActualLength = nullptr;
    uint8_t _callbackHead = 0;
    uint8_t _callbackTail = 0;
    uint8_t _callbackCount = 0;
    uint8_t _callbackReadIndex = 0;
    void (*_callbackPtr)(rtcmCallbackDataCommon_t *) = nullptr;

  private:
    // Find the item which closes the block opened at 'pos'
    uint16_t skipTo(uint16_t pos, uint8_t openOp, uint8_t closeOp) const
    {
      uint16_t level = 0;
      for (uint16_t p = pos; p < _numItems; p++)
      {
        if (_items[p].op == openOp)
          level++;
        else if (_items[p].op == closeOp)
        {
          level--;
          if (level == 0)
            return p;
        }
      }
      return _numItems;
    }
  };

} // namespace SparkFun_Septentrio_GNSS

#include "rtcmMessageRegistry.h" // Message self-registration
