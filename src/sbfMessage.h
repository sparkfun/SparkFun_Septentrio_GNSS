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
 * @file sbfMessage.h
 *
 * The per-block base class for Septentrio Binary Format (SBF) blocks, plus the small set of shared
 * types it needs (sbfAnyType, sbfCallbackDataCommon_t).
 *
 * Each SBF block (e.g. PVTGeodetic, block number 4007) is described by its own small header in
 * sbfBlocks/ (e.g. sbfBlocks/sbfPVTGeodetic.h). That header defines a class derived from sbfMessage
 * which contains nothing but a const field table and a call to addBlock(). Everything else - storage,
 * field extraction, sub-block walking, callbacks, logging - is generic and lives here and in
 * sbfMessageVector.h.
 *
 * Storage layout
 * --------------
 * sbfMessage stores the COMPLETE SBF block, from the "$@"
 * sync bytes through to the last padding byte. So:
 *   - field offsets are the offsets given (implicitly) by the Firmware Reference Guide tables:
 *     Sync1 is at offset 0, TOW at offset 8, WNc at offset 12, the first block-specific field at offset 14
 *   - the raw block can be logged or relayed verbatim straight from storage, with no re-framing
 *
 * Sub-blocks
 * ----------
 * Many blocks contain a variable number of sub-blocks (e.g. SatVisibility contains N SatInfo
 * sub-blocks), and two levels of nesting are used by MeasEpoch, ChannelStatus and OutputLink.
 * The SBF rules (Reference Guide section 4.1.12) say the decoder must use the Length and SBLength
 * fields encoded in the block - never hard-coded lengths - and that is what getSubBlockCount() /
 * subBlockOffset() do here:
 *   - sub-block count:   the header field named by _sb1CountField (e.g. "N")
 *   - sub-block length:  the header field named by _sb1LengthField (e.g. "SBLength")
 *   - nested count:      a field within each sub-block, named by _sb2CountField (e.g. "N2")
 *   - nested length:     the header field named by _sb2LengthField (e.g. "SB2Length")
 * Each Type-1 sub-block is immediately followed by its own nested Type-2 sub-blocks.
 *
 * Field availability
 * ------------------
 * New fields are only ever added in padding or reserved bytes, with an incremented block revision
 * (section 4.1.6). A field is only reported as available if it lies entirely within the received Length.
 */

#pragma once

#include "sfe_platform.h"
#include <string.h>

namespace SparkFun_Septentrio_GNSS
{
  /** @brief SBF field data types, from section 4.1 of the mosaic Firmware Reference Guide. */
  typedef enum : uint8_t
  {
    SBF_TYPE_NONE = 0, // "Field not found" sentinel
    SBF_TYPE_U1,
    SBF_TYPE_U2,
    SBF_TYPE_U4,
    SBF_TYPE_U8,
    SBF_TYPE_I1,
    SBF_TYPE_I2,
    SBF_TYPE_I4,
    SBF_TYPE_I8,
    SBF_TYPE_F4,
    SBF_TYPE_F8,
    SBF_TYPE_C1, // ASCII character(s). A c1[X] string is a C1 field with count X
  } sbf_data_type_e;

  /**
   * @brief The size in bytes of one element of an SBF data type.
   * @param type The data type.
   * @return The element size in bytes, or 0 for SBF_TYPE_NONE.
   */
  static inline uint8_t sbfTypeSize(uint8_t type)
  {
    switch (type)
    {
    case SBF_TYPE_U1:
    case SBF_TYPE_I1:
    case SBF_TYPE_C1:
      return 1;
    case SBF_TYPE_U2:
    case SBF_TYPE_I2:
      return 2;
    case SBF_TYPE_U4:
    case SBF_TYPE_I4:
    case SBF_TYPE_F4:
      return 4;
    case SBF_TYPE_U8:
    case SBF_TYPE_I8:
    case SBF_TYPE_F8:
      return 8;
    default:
      return 0;
    }
  }

  /**
   * @brief The generic typed-value carrier used to move a single field's value across the
   * block-name / field-name generic boundary (see DevSeptentrioGNSS::getSBFfield()).
   */
  typedef struct sbfAnyType
  {
    uint8_t sbfDataType; // Which union member is valid: an sbf_data_type_e
    union
    {
      uint8_t U1;
      uint16_t U2;
      uint32_t U4;
      uint64_t U8;
      int8_t I1;
      int16_t I2;
      int32_t I4;
      int64_t I8;
      float F4;
      double F8;
      char C1;
    };

    /**
     * @brief Convert this tagged union to a double, based on which member sbfDataType selects.
     *
     * A single, unambiguous implicit numeric conversion, so that `Serial.print(value)` or
     * `value * 0.001` work regardless of which union member is valid. double exactly represents
     * every integer type up to 32 bits, and up to 2^53 for the 64-bit types.
     *
     * @return The stored value converted to double, or 0.0 for SBF_TYPE_NONE ("field not found").
     */
    operator double() const
    {
      switch (sbfDataType)
      {
      case SBF_TYPE_U1:
        return U1;
      case SBF_TYPE_U2:
        return U2;
      case SBF_TYPE_U4:
        return U4;
      case SBF_TYPE_U8:
        return (double)U8;
      case SBF_TYPE_I1:
        return I1;
      case SBF_TYPE_I2:
        return I2;
      case SBF_TYPE_I4:
        return I4;
      case SBF_TYPE_I8:
        return (double)I8;
      case SBF_TYPE_F4:
        return F4;
      case SBF_TYPE_F8:
        return F8;
      case SBF_TYPE_C1:
        return (uint8_t)C1;
      default:
        return 0.0;
      }
    }

    /** @brief true if this value holds data (the field was found and is present in the block). */
    bool valid(void) const { return sbfDataType != SBF_TYPE_NONE; }
  } sbfAnyType;

  class sbfMessage; // Forward declaration - see sbfCallbackDataCommon_t below

  /**
   * @brief What is passed into the user's SBF callback function.
   *
   * messagePtr is an opaque handle: pass it to getSbfMessageFieldCallback() etc. to read the fields
   * of the block which caused the callback.
   */
  typedef struct
  {
    uint16_t blockNumber;    // Convenience - which block this is, without needing to dereference messagePtr
    uint8_t blockRevision;   // The revision of the block which caused this callback (bits 13-15 of the ID)
    sbfMessage *messagePtr;  // Opaque - do not dereference directly
  } sbfCallbackDataCommon_t;

  /**
   * @brief The per-block base class for SBF blocks. See the file-level comment.
   */
  class sbfMessage
  {
  public:
    /** @brief One entry per field. Offsets are from the start of the block (header fields) or the start of the sub-block. */
    typedef struct
    {
      const char *fieldName; // The parameter name, exactly as given in the Firmware Reference Guide
      uint8_t sbfDataType;   // An sbf_data_type_e
      uint16_t offset;       // Byte offset from the start of the block (or sub-block)
      uint16_t count;        // Number of elements: 1 for a scalar; X for c1[X] or u4[X]; 0 for a variable-length array (u1[N]) which runs to the end of the block
    } sbfField;

    sbfMessage(void) {}

    virtual ~sbfMessage(void)
    {
      if (_storage != nullptr)
        delete[] _storage;
      if (_callbackStorage != nullptr)
        delete[] _callbackStorage;
      if (_callbackActualLength != nullptr)
        delete[] _callbackActualLength;
    }

    /**
     * @brief Check whether this message object represents the given SBF block number.
     * @param blockNumber The block number (bits 0-12 of the ID field).
     * @return true if this object represents blockNumber.
     */
    bool amI(uint16_t blockNumber) const { return blockNumber == _blockNumber; }

    /**
     * @brief Check whether this message object represents the given SBF block name.
     * @param blockName The block name, e.g. "PVTGeodetic". Case-sensitive.
     * @return true if this object represents blockName.
     */
    bool amI(const char *blockName) const { return (blockName != nullptr) && (strcmp(blockName, _blockName) == 0); }

    /**
     * @brief Lazily allocate this block's storage, if not already done.
     * @return true if _storage is allocated.
     */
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

    /**
     * @brief Lazily allocate this block's callback ring-buffer storage, if not already done.
     * @return true if both _callbackStorage and _callbackActualLength are allocated.
     */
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

    /**
     * @brief Change the maximum block length this message can store. Frees any existing storage.
     *
     * The default maximum is set by each block header. Increase it for a variable-length block
     * (e.g. MeasEpoch) if you are tracking many satellites and see "block too long" debug messages.
     *
     * @param maxLength The new maximum length in bytes (including the 8-byte header). Rounded up to a multiple of 4.
     */
    void setMaxLength(uint16_t maxLength)
    {
      if (maxLength < 16)
        maxLength = 16;
      maxLength = (uint16_t)((maxLength + 3) & 0xFFFC);
      if (_storage != nullptr)
      {
        delete[] _storage;
        _storage = nullptr;
      }
      if (_callbackStorage != nullptr)
      {
        delete[] _callbackStorage;
        _callbackStorage = nullptr;
      }
      if (_callbackActualLength != nullptr)
      {
        delete[] _callbackActualLength;
        _callbackActualLength = nullptr;
      }
      _actualLength = 0;
      _callbackHead = _callbackTail = _callbackCount = 0;
      _maxLength = maxLength;
    }

    /** @brief Extract a little-endian unsigned integer of 1, 2, 4 or 8 bytes from a buffer. */
    static uint64_t extractUnsignedBytes(const uint8_t *storage, uint32_t offset, uint8_t width)
    {
      uint64_t val = 0;
      for (uint8_t i = 0; i < width; i++)
        val |= ((uint64_t)storage[offset + i]) << (8 * i);
      return val;
    }

    /**
     * @brief Decode one element of the given type from a buffer.
     * @param buffer The buffer.
     * @param offset Byte offset of the element.
     * @param type The sbf_data_type_e.
     * @param value Out: the decoded, tagged value.
     * @return true if the type is known.
     */
    static bool decodeElement(const uint8_t *buffer, uint32_t offset, uint8_t type, sbfAnyType *value)
    {
      value->sbfDataType = type;
      switch (type)
      {
      case SBF_TYPE_U1:
        value->U1 = buffer[offset];
        return true;
      case SBF_TYPE_I1:
        value->I1 = (int8_t)buffer[offset];
        return true;
      case SBF_TYPE_C1:
        value->C1 = (char)buffer[offset];
        return true;
      case SBF_TYPE_U2:
        value->U2 = (uint16_t)extractUnsignedBytes(buffer, offset, 2);
        return true;
      case SBF_TYPE_I2:
        value->I2 = (int16_t)extractUnsignedBytes(buffer, offset, 2);
        return true;
      case SBF_TYPE_U4:
        value->U4 = (uint32_t)extractUnsignedBytes(buffer, offset, 4);
        return true;
      case SBF_TYPE_I4:
        value->I4 = (int32_t)extractUnsignedBytes(buffer, offset, 4);
        return true;
      case SBF_TYPE_F4:
      {
        uint32_t bits = (uint32_t)extractUnsignedBytes(buffer, offset, 4);
        memcpy(&value->F4, &bits, sizeof(float));
        return true;
      }
      case SBF_TYPE_U8:
        value->U8 = extractUnsignedBytes(buffer, offset, 8);
        return true;
      case SBF_TYPE_I8:
        value->I8 = (int64_t)extractUnsignedBytes(buffer, offset, 8);
        return true;
      case SBF_TYPE_F8:
      {
        uint64_t bits = extractUnsignedBytes(buffer, offset, 8);
        memcpy(&value->F8, &bits, sizeof(double));
        return true;
      }
      default:
        value->sbfDataType = SBF_TYPE_NONE;
        return false;
      }
    }

    /**
     * @brief Find a field by name in a field table.
     * @param fields The table.
     * @param numFields The number of entries.
     * @param fieldName The name to find.
     * @return Pointer to the field, or nullptr.
     */
    static const sbfField *findField(const sbfField *fields, uint8_t numFields, const char *fieldName)
    {
      if ((fields == nullptr) || (fieldName == nullptr))
        return nullptr;
      for (uint8_t i = 0; i < numFields; i++)
        if (strcmp(fields[i].fieldName, fieldName) == 0)
          return &fields[i];
      return nullptr;
    }

    /**
     * @brief Extract a field (or one element of an array field) from a region of a buffer.
     *
     * @param buffer The block storage.
     * @param regionStart Byte offset of the region (0 for header fields, else the sub-block start).
     * @param regionEnd One past the last valid byte of the region (normally the received block Length,
     *                  or the end of the sub-block).
     * @param fields The field table to search.
     * @param numFields The number of entries in the table.
     * @param fieldName The field to find.
     * @param value Out: the tagged value. Set to SBF_TYPE_NONE if not found / not present.
     * @param index Array element index. 0 for scalars.
     * @return true if the field was found and lies within the region.
     */
    static bool extractFieldFrom(const uint8_t *buffer, uint32_t regionStart, uint32_t regionEnd,
                                 const sbfField *fields, uint8_t numFields, const char *fieldName,
                                 sbfAnyType *value, uint16_t index = 0)
    {
      value->sbfDataType = SBF_TYPE_NONE;
      value->U8 = 0;
      if (buffer == nullptr)
        return false;
      const sbfField *f = findField(fields, numFields, fieldName);
      if (f == nullptr)
        return false;
      if ((f->count != 0) && (index >= f->count))
        return false;
      uint8_t size = sbfTypeSize(f->sbfDataType);
      uint32_t offset = regionStart + f->offset + ((uint32_t)index * size);
      if ((offset + size) > regionEnd)
        return false; // Not present in this block (older revision, or beyond the end of a variable-length array)
      return decodeElement(buffer, offset, f->sbfDataType, value);
    }

    /**
     * @brief Extract a header field from a stored block.
     * @param buffer The block storage (_storage, or a _callbackStorage slot).
     * @param actualLength The received length of the block.
     * @param fieldName The field name.
     * @param value Out: the tagged value.
     * @param index Array element index. 0 for scalars.
     * @return true if the field was found and present.
     */
    bool extractHeaderField(const uint8_t *buffer, uint16_t actualLength, const char *fieldName, sbfAnyType *value, uint16_t index = 0) const
    {
      return extractFieldFrom(buffer, 0, actualLength, _fields, _numFields, fieldName, value, index);
    }

    /**
     * @brief Copy a c1[X] string field into a C string. Always null-terminates.
     * @param buffer The block storage.
     * @param actualLength The received length of the block.
     * @param fieldName The field name.
     * @param dest The destination.
     * @param destSize The size of dest, including the null terminator.
     * @return The number of characters copied (excluding the null), or -1 if the field was not found.
     */
    int extractString(const uint8_t *buffer, uint16_t actualLength, const char *fieldName, char *dest, size_t destSize) const
    {
      if ((dest == nullptr) || (destSize == 0))
        return -1;
      dest[0] = 0;
      if (buffer == nullptr)
        return -1;
      const sbfField *f = findField(_fields, _numFields, fieldName);
      if ((f == nullptr) || (sbfTypeSize(f->sbfDataType) != 1))
        return -1;
      uint32_t maxChars = f->count;
      if (maxChars == 0) // Variable-length: runs to the end of the block
        maxChars = (actualLength > f->offset) ? (actualLength - f->offset) : 0;
      if ((uint32_t)f->offset + maxChars > actualLength)
        maxChars = (actualLength > f->offset) ? (actualLength - f->offset) : 0;
      size_t n = 0;
      while ((n < maxChars) && (n < (destSize - 1)) && (buffer[f->offset + n] != 0))
      {
        dest[n] = (char)buffer[f->offset + n];
        n++;
      }
      dest[n] = 0;
      return (int)n;
    }

    /**
     * @brief Read a header field as an unsigned integer. Used internally for N / SBLength.
     */
    uint32_t headerValue(const uint8_t *buffer, uint16_t actualLength, const char *fieldName) const
    {
      sbfAnyType v;
      if (!extractHeaderField(buffer, actualLength, fieldName, &v))
        return 0;
      return (uint32_t)(double)v;
    }

    /** @brief true if this block contains (Type-1) sub-blocks. */
    bool hasSubBlocks(void) const { return _sb1Fields != nullptr; }

    /** @brief true if this block's sub-blocks contain nested (Type-2) sub-blocks. */
    bool hasNestedSubBlocks(void) const { return _sb2Fields != nullptr; }

    /**
     * @brief The number of Type-1 sub-blocks actually present in a stored block.
     *
     * The header count (e.g. N) is cross-checked against the received Length, so a corrupt or truncated
     * block cannot cause a read beyond the end of storage.
     *
     * @param buffer The block storage.
     * @param actualLength The received length of the block.
     * @return The number of complete sub-blocks.
     */
    uint16_t getSubBlockCount(const uint8_t *buffer, uint16_t actualLength) const
    {
      if ((_sb1Fields == nullptr) || (buffer == nullptr))
        return 0;
      uint32_t count = headerValue(buffer, actualLength, _sb1CountField);
      uint16_t n = 0;
      uint32_t off;
      while ((n < count) && subBlockOffset(buffer, actualLength, n, &off))
        n++;
      return n;
    }

    /**
     * @brief Find the start of Type-1 sub-block 'index', walking over any nested Type-2 sub-blocks.
     * @param buffer The block storage.
     * @param actualLength The received length of the block.
     * @param index The sub-block index (0-based).
     * @param offset Out: the byte offset of the sub-block.
     * @return true if the complete sub-block lies within actualLength.
     */
    bool subBlockOffset(const uint8_t *buffer, uint16_t actualLength, uint16_t index, uint32_t *offset) const
    {
      if ((_sb1Fields == nullptr) || (buffer == nullptr))
        return false;
      uint32_t sb1Len = headerValue(buffer, actualLength, _sb1LengthField);
      if (sb1Len == 0)
        return false;
      uint32_t sb2Len = 0;
      if (_sb2Fields != nullptr)
      {
        sb2Len = headerValue(buffer, actualLength, _sb2LengthField);
        if (sb2Len == 0)
          return false;
      }
      uint32_t off = _sb1Start;
      for (uint16_t i = 0; i < index; i++)
      {
        if (off + sb1Len > actualLength)
          return false;
        uint32_t n2 = 0;
        if (_sb2Fields != nullptr)
        {
          sbfAnyType v;
          if (extractFieldFrom(buffer, off, off + sb1Len, _sb1Fields, _numSb1Fields, _sb2CountField, &v))
            n2 = (uint32_t)(double)v;
        }
        off += sb1Len + (n2 * sb2Len);
      }
      if (off + sb1Len > actualLength)
        return false;
      *offset = off;
      return true;
    }

    /**
     * @brief Extract a field from Type-1 sub-block 'index'.
     */
    bool extractSubBlockField(const uint8_t *buffer, uint16_t actualLength, uint16_t index, const char *fieldName, sbfAnyType *value, uint16_t element = 0) const
    {
      value->sbfDataType = SBF_TYPE_NONE;
      uint32_t off;
      if (!subBlockOffset(buffer, actualLength, index, &off))
        return false;
      uint32_t sb1Len = headerValue(buffer, actualLength, _sb1LengthField);
      return extractFieldFrom(buffer, off, off + sb1Len, _sb1Fields, _numSb1Fields, fieldName, value, element);
    }

    /**
     * @brief The number of nested Type-2 sub-blocks within Type-1 sub-block 'index'.
     */
    uint16_t getNestedSubBlockCount(const uint8_t *buffer, uint16_t actualLength, uint16_t index) const
    {
      if (_sb2Fields == nullptr)
        return 0;
      uint32_t off;
      if (!subBlockOffset(buffer, actualLength, index, &off))
        return 0;
      uint32_t sb1Len = headerValue(buffer, actualLength, _sb1LengthField);
      uint32_t sb2Len = headerValue(buffer, actualLength, _sb2LengthField);
      sbfAnyType v;
      if (!extractFieldFrom(buffer, off, off + sb1Len, _sb1Fields, _numSb1Fields, _sb2CountField, &v))
        return 0;
      uint32_t n2 = (uint32_t)(double)v;
      // Cross-check against the received length
      uint32_t start = off + sb1Len;
      uint16_t n = 0;
      while ((n < n2) && ((start + ((uint32_t)(n + 1) * sb2Len)) <= actualLength))
        n++;
      return n;
    }

    /**
     * @brief Extract a field from nested Type-2 sub-block 'index2' within Type-1 sub-block 'index'.
     */
    bool extractNestedSubBlockField(const uint8_t *buffer, uint16_t actualLength, uint16_t index, uint16_t index2, const char *fieldName, sbfAnyType *value, uint16_t element = 0) const
    {
      value->sbfDataType = SBF_TYPE_NONE;
      if (index2 >= getNestedSubBlockCount(buffer, actualLength, index))
        return false;
      uint32_t off;
      if (!subBlockOffset(buffer, actualLength, index, &off))
        return false;
      uint32_t sb1Len = headerValue(buffer, actualLength, _sb1LengthField);
      uint32_t sb2Len = headerValue(buffer, actualLength, _sb2LengthField);
      uint32_t start = off + sb1Len + ((uint32_t)index2 * sb2Len);
      return extractFieldFrom(buffer, start, start + sb2Len, _sb2Fields, _numSb2Fields, fieldName, value, element);
    }

    /**
     * @brief Register this block's identity, field tables and metadata. Called once, from the subclass constructor.
     *
     * @param blockNumber The SBF block number, e.g. 4007.
     * @param blockName The SBF block name, e.g. "PVTGeodetic".
     * @param maxLength Default maximum block length in bytes (including the header). Adjustable with setMaxLength().
     * @param numCallbackCopies Number of callback ring-buffer slots.
     * @param flexRate true if the block supports a user-defined output interval ("Flex Rate" in Appendix B).
     * @param esoc true if the block can be polled with exeSBFOnce ("esoc" in Appendix B).
     * @param numFields Number of header fields.
     * @param fields The header field table.
     * @param sb1Fields Type-1 sub-block field table, or nullptr.
     * @param numSb1Fields Number of Type-1 sub-block fields.
     * @param sb1Start Byte offset of the first Type-1 sub-block.
     * @param sb1CountField Header field holding the number of Type-1 sub-blocks.
     * @param sb1LengthField Header field holding the length of a Type-1 sub-block.
     * @param sb2Fields Nested Type-2 sub-block field table, or nullptr.
     * @param numSb2Fields Number of Type-2 sub-block fields.
     * @param sb2CountField Type-1 sub-block field holding the number of nested Type-2 sub-blocks.
     * @param sb2LengthField Header field holding the length of a Type-2 sub-block.
     */
    void addBlock(uint16_t blockNumber, const char *blockName, uint16_t maxLength, uint8_t numCallbackCopies,
                  bool flexRate, bool esoc, uint8_t numFields, const sbfField *fields,
                  const sbfField *sb1Fields = nullptr, uint8_t numSb1Fields = 0, uint16_t sb1Start = 0,
                  const char *sb1CountField = nullptr, const char *sb1LengthField = nullptr,
                  const sbfField *sb2Fields = nullptr, uint8_t numSb2Fields = 0,
                  const char *sb2CountField = nullptr, const char *sb2LengthField = nullptr)
    {
      _blockNumber = blockNumber;
      _blockName = blockName;
      _maxLength = (uint16_t)((maxLength + 3) & 0xFFFC);
      _numCallbackCopies = (numCallbackCopies == 0) ? 1 : numCallbackCopies;
      _flexRate = flexRate;
      _esoc = esoc;
      _numFields = numFields;
      _fields = fields;
      _sb1Fields = sb1Fields;
      _numSb1Fields = numSb1Fields;
      _sb1Start = sb1Start;
      _sb1CountField = sb1CountField;
      _sb1LengthField = sb1LengthField;
      _sb2Fields = sb2Fields;
      _numSb2Fields = numSb2Fields;
      _sb2CountField = sb2CountField;
      _sb2LengthField = sb2LengthField;
    }

    // Identity and layout - set once by addBlock()
    uint16_t _blockNumber = 0;
    const char *_blockName = "";
    uint16_t _maxLength = 0;        // Allocated storage size in bytes (complete block, including the header)
    uint8_t _numCallbackCopies = 1; // Number of callback ring-buffer slots
    bool _flexRate = false;         // Can be output at a user-defined interval
    bool _esoc = false;             // Can be polled with exeSBFOnce
    uint8_t _numFields = 0;
    const sbfField *_fields = nullptr;
    const sbfField *_sb1Fields = nullptr;
    uint8_t _numSb1Fields = 0;
    uint16_t _sb1Start = 0;
    const char *_sb1CountField = nullptr;
    const char *_sb1LengthField = nullptr;
    const sbfField *_sb2Fields = nullptr;
    uint8_t _numSb2Fields = 0;
    const char *_sb2CountField = nullptr;
    const char *_sb2LengthField = nullptr;

    // Storage - allocated only when needed
    uint8_t *_storage = nullptr;    // The most recent complete block
    uint16_t _actualLength = 0;     // Its received length (the Length field, clamped to _maxLength)
    uint8_t _revision = 0;          // Its revision (bits 13-15 of the ID)
    bool _moduleQueried = false;    // Has fresh data arrived since the last time it was read?
    uint8_t *_callbackStorage = nullptr;       // Ring buffer of _numCallbackCopies slots, each _maxLength bytes
    uint16_t *_callbackActualLength = nullptr; // Per-slot received length

    // Callback ring-buffer bookkeeping. sbfMessageVector::storeBlock() writes at _callbackHead;
    // DevSeptentrioGNSS::checkCallbacks() reads at _callbackTail, oldest first.
    uint8_t _callbackHead = 0;
    uint8_t _callbackTail = 0;
    uint8_t _callbackCount = 0;
    uint8_t _callbackReadIndex = 0; // The slot the current callback is reading from
    void (*_callbackPtr)(sbfCallbackDataCommon_t *) = nullptr;

    // Output configuration
    bool _automatic = false;       // Is this block in a Stream on our connection? (Periodic)
    bool _implicitUpdate = true;   // true: getSBF() itself calls checkSeptentrio(); false: the user must call checkSeptentrio()
    bool _addToFileBuffer = false; // Copy this block into the file buffer? (External logging: logSBF)
    uint8_t _stream = 0;           // The SBF Stream (1-10) this block has been allocated to by setAutoSBF, 0 if none
  };

} // namespace SparkFun_Septentrio_GNSS

#include "sbfMessageRegistry.h" // Block self-registration
