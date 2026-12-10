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
 * @file septentrio_GNSS.h
 *
 * DevSeptentrioGNSS: the transport-independent core of the library.
 *
 * Message delivery: Polling vs Periodic
 * -------------------------------------
 * Septentrio receivers output SBF blocks and NMEA sentences in Streams. Each of the ten SBF Streams
 * (and each of the ten NMEA Streams) has one connection descriptor (Cd, e.g. COM1), one interval
 * (e.g. sec1) and a list of blocks. A block can also be output once, using exeSBFOnce.
 *
 *   Polling   (blocking):     getSBF("PVTGeodetic") sends "exeSBFOnce, <Cd>, PVTGeodetic" and waits for the
 *                             block to arrive. (Only blocks marked "esoc" in the Reference Guide can be polled.)
 *   Periodic  (non-blocking): setAutoSBF("PVTGeodetic", SEPT_INTERVAL_SEC1) adds the block to a Stream on our
 *                             connection. getSBF("PVTGeodetic") then returns true when fresh data has arrived.
 *
 * Streams are allocated automatically: a block joins an existing Stream with the same Cd and interval, or
 * takes a free Stream. At begin(), the library reads the current Stream configuration (getSBFOutput, all and
 * getNMEAOutput, all) so that it never overwrites a Stream set up by the user - e.g. for internal (DSK1)
 * logging. The raw setSBFOutput() and setNMEAOutput() methods remain available for complete control.
 *
 * Our connection descriptor (COM1, COM2, USB1 ...) is detected automatically from the command prompt
 * at begin(). It can be overridden with setConnectionDescriptor().
 */

#pragma once

#include "sfe_platform.h"
#include "sfe_bus.h"
#include "sfe_debug.h"
#include "septentrio_typedefs.h"
#include "sbfMessageVector.h"
#include "nmeaMessageVector.h"
#include "rtcmMessageVector.h"

namespace SparkFun_Septentrio_GNSS
{
  /** @brief The library's view of one SBF or NMEA Stream */
  typedef struct
  {
    char cd[8];               // The connection descriptor, e.g. "COM1", or "none"
    sept_interval_e interval; // The interval
    bool inUse;               // true if the Stream has a Cd and at least one message
    bool ours;                // true if this library allocated the Stream
  } sept_stream_t;

  class DevSeptentrioGNSS : public SfeDebugPrint
  {
  public:
    DevSeptentrioGNSS(void);
    virtual ~DevSeptentrioGNSS(void);

    // ---------------------------------------------------------------------------------------------
    // Initialization
    // ---------------------------------------------------------------------------------------------

    /**
     * @brief Connect to the receiver. Called by begin().
     *
     * Sends the escape sequence (SSSSSSSSSS), detects our connection descriptor from the prompt and reads the
     * current SBF and NMEA Stream configuration.
     *
     * @param maxWait Time to wait for the prompt, in ms.
     * @param assumeSuccess If true, return true even if the receiver did not reply.
     * @return true if the receiver replied (or assumeSuccess is true).
     */
    bool init(uint16_t maxWait = SFE_SEPTENTRIO_GNSS_COMMAND_MAX_WAIT, bool assumeSuccess = false);

    /** @brief Free all memory and call deleteLock(). Call begin() again to restart. */
    void end(void);

    // ---------------------------------------------------------------------------------------------
    // Bus locking
    // ---------------------------------------------------------------------------------------------

    // These lock / unlock functions can be used if you have multiple tasks writing to the bus.
    // The idea is that in a RTOS you override this class and the functions in which you take and give a mutex.
    // The library calls lock() before each access to the bus (each read in checkSeptentrio, each command written by
    // sendCommand, each pushRawData) and unlock() when finished. The lock is never taken twice by the same call, so a
    // non-recursive mutex can be used. createLock() is called by init() (begin()); deleteLock() by end().
    // Note: the destructor calls end(), but a virtual call from a base class destructor does not reach the subclass.
    // A subclass which creates a mutex should also delete it in its own destructor. createLock() and deleteLock() may
    // be called more than once (e.g. begin() called twice, or end() then the destructor): guard against that.
    /** @brief Hook for an RTOS-aware subclass to create a mutex. Called by init(). Default is a no-op returning true. @return true on success. init() fails if this returns false. */
    virtual bool createLock(void) { return true; }
    /** @brief Hook for an RTOS-aware subclass to acquire the mutex created by createLock(). Default is a no-op returning true. @return true on success. The bus access is skipped if this returns false. */
    virtual bool lock(void) { return true; }
    /** @brief Hook for an RTOS-aware subclass to release the mutex acquired by lock(). Default is a no-op. */
    virtual void unlock(void) {}
    /** @brief Hook for an RTOS-aware subclass to destroy the mutex created by createLock(). Called by end(). Default is a no-op. */
    virtual void deleteLock(void) {}

    /**
     * @brief Check the receiver is connected, by sending an empty command and waiting for the prompt.
     * @param maxWait Time to wait, in ms.
     * @return true if the prompt was received.
     */
    bool isConnected(uint16_t maxWait = SFE_SEPTENTRIO_GNSS_COMMAND_MAX_WAIT);

    /** @brief Set the physical layer. Called by begin(). */
    void setCommunicationBus(GNSSDeviceBus &theBus);

    /**
     * @brief Get our connection descriptor, as detected from the prompt (or set by setConnectionDescriptor).
     * @return e.g. "COM1". An empty string if unknown.
     */
    const char *getConnectionDescriptor(void) { return _ourCd; }

    /**
     * @brief Set our connection descriptor manually. Only needed if automatic detection fails.
     * @param cd e.g. "COM2" or "USB1".
     */
    void setConnectionDescriptor(const char *cd);

    // ---------------------------------------------------------------------------------------------
    // Debug and message pass-through
    // ---------------------------------------------------------------------------------------------

    void enableDebugging(sfe_print_t &debugPort, bool printLimitedDebug = false); // Given a port to print to, enable debug messages. Default to all, not limited
    void disableDebugging(void);                                                // Turn off debug statements
    const char *statusString(sfe_septentrio_status_e stat);                       // Pretty print the return value

    void setOutputPort(sfe_print_t &outputPort);     // Echo every incoming byte to outputPort
    void setNMEAOutputPort(sfe_print_t &outputPort); // Echo incoming NMEA to outputPort
    void setRTCMOutputPort(sfe_print_t &outputPort); // Echo incoming RTCM to outputPort
    void setSBFOutputPort(sfe_print_t &outputPort);  // Echo incoming SBF to outputPort

    // ---------------------------------------------------------------------------------------------
    // Data processing
    // ---------------------------------------------------------------------------------------------

    /**
     * @brief Read and process all available data from the receiver. Call this regularly when using periodic
     * (automatic) messages, callbacks or logging.
     * @return true if any data was processed.
     */
    bool checkSeptentrio(void);

    /** @brief Call any callbacks which have fresh data waiting. Call this regularly, after checkSeptentrio(). */
    void checkCallbacks(void);

    /**
     * @brief Process one incoming byte. Can be called directly if you are reading the data yourself.
     * @param incoming The byte.
     */
    void process(uint8_t incoming);

    /** @brief Override this to receive each NMEA character (e.g. to pass them to TinyGPS or MicroNMEA). */
    virtual void processNMEA(char incoming);

    /** @brief Override this to receive each RTCM byte (e.g. to forward corrections to an NTRIP caster). */
    virtual void processRTCM(uint8_t incoming);

    /** @brief Set the maximum NMEA sentence length the library will process: 16 to 1024 bytes. Default: 128 (SFE_SEPTENTRIO_GNSS_MAX_NMEA_BYTE_COUNT). */
    void setMaxNMEAByteCount(int16_t newMax);
    int16_t getMaxNMEAByteCount(void);

    /** @brief Set the size of the buffer used to receive and CRC-check SBF blocks. Must be called before begin(). */
    void setSBFBufferSize(uint16_t bufferSize);

    /** @brief Set the size of the ASCII command reply buffer. Must be called before begin(). */
    void setCommandReplyBufferSize(uint16_t bufferSize);

    // ---------------------------------------------------------------------------------------------
    // ASCII commands
    // ---------------------------------------------------------------------------------------------

    /**
     * @brief Send an ASCII command and wait for the reply.
     *
     * CR LF is added automatically. The complete reply - from "$R" up to (but not including) the prompt -
     * can be read with getCommandReply().
     *
     * @param command The command, e.g. "setPVTMode, Rover, all".
     * @param maxWait Time to wait for the reply, in ms. 0 to send and not wait.
     * @return SEPT_REPLY_ACK, SEPT_REPLY_NACK, or SEPT_REPLY_NONE (timeout).
     */
    sept_reply_e sendCommand(const char *command, uint16_t maxWait = SFE_SEPTENTRIO_GNSS_COMMAND_MAX_WAIT);

    /** @brief The text of the most recent command reply, null-terminated. */
    const char *getCommandReply(void);

    /** @brief The length of the most recent command reply. */
    uint16_t getCommandReplyLength(void) { return _replyLength; }

    /**
     * @brief Push raw data - e.g. RTCM corrections - directly to the receiver.
     *
     * Warning: this function does not check that the data is valid. It is the user's responsibility to ensure
     * the data is valid before pushing. The connection must be configured to accept the data: by default
     * mosaic connections accept commands and corrections ("auto" input mode).
     *
     * @param dataBytes The data.
     * @param numDataBytes The number of bytes.
     * @param callProcessBuffer If true, incoming data is processed between chunks, to prevent RX buffer overflow.
     * @return true if all the bytes were pushed.
     */
    bool pushRawData(const uint8_t *dataBytes, size_t numDataBytes, bool callProcessBuffer = true);

    // ---------------------------------------------------------------------------------------------
    // Streams
    // ---------------------------------------------------------------------------------------------

    /**
     * @brief Raw setSBFOutput: set the connection, block list and interval of an SBF Stream.
     *
     * The library's view of the Stream is updated. Blocks which were made automatic with setAutoSBF are not updated:
     * if you use this method on a Stream allocated by the library, call readStreamConfiguration() afterwards.
     *
     * @param stream The Stream number (1-10).
     * @param cd The connection descriptor, e.g. "COM1" or "DSK1".
     * @param messages The block list, e.g. "PVTGeodetic+ReceiverTime", or "none".
     * @param interval The interval.
     * @return true if the command was accepted.
     */
    bool setSBFOutput(uint8_t stream, const char *cd, const char *messages, sept_interval_e interval);

    /** @brief Raw setNMEAOutput: as setSBFOutput, for the NMEA Streams. */
    bool setNMEAOutput(uint8_t stream, const char *cd, const char *messages, sept_interval_e interval);

    /**
     * @brief Read the current SBF and NMEA Stream configuration from the receiver. Called by begin().
     * @return true if both replies were received and parsed.
     */
    bool readStreamConfiguration(void);

    /**
     * @brief Remove every SBF and NMEA Stream on a connection: each one is set to "none, none, off".
     *
     * The library never changes a Stream it did not allocate itself. But Streams are kept by the receiver when the
     * microcontroller restarts, so a Stream the library allocated before a restart looks like a user Stream
     * afterwards. Call this straight after begin() - before setAutoSBF, setAutoNMEA, logSBF or logNMEA - to start
     * from a clean slate. All of the library examples do this.
     *
     * @param cd The connection descriptor, e.g. "COM1" or "DSK1". nullptr (default) for ours.
     * @return true if every Stream on the connection was cleared.
     */
    bool clearStreams(const char *cd = nullptr);

    /** @brief The library's view of SBF Stream 1-10. */
    const sept_stream_t *getSBFStream(uint8_t stream);

    /** @brief The library's view of NMEA Stream 1-10. */
    const sept_stream_t *getNMEAStream(uint8_t stream);

    /**
     * @brief Output a set of SBF blocks once.
     * @param cd The connection descriptor, or nullptr for ours.
     * @param blocks The block list, e.g. "ReceiverSetup+ReceiverStatus".
     * @return true if the command was accepted.
     */
    bool exeSBFOnce(const char *cd, const char *blocks);

    /** @brief Output a set of NMEA sentences once. As exeSBFOnce. */
    bool exeNMEAOnce(const char *cd, const char *messages);

    /**
     * @brief setDataInOut: set the type of data accepted / output on a connection.
     * @param cd The connection descriptor, e.g. "COM1", "DSK1".
     * @param input The input mode, e.g. "auto", "CMD", "RTCMv3". nullptr or "" to leave unchanged.
     * @param output The output types, e.g. "SBF+NMEA" or "+SBF" or "-NMEA". nullptr or "" to leave unchanged.
     * @return true if the command was accepted.
     */
    bool setDataInOut(const char *cd, const char *input, const char *output);

    /**
     * @brief setRTCMv3Output: select the RTCM v3 messages output on a connection.
     * @param cd The connection descriptor, or nullptr for ours.
     * @param messages e.g. "RTCM1005+RTCM1074+RTCM1084", "+RTCM1033", or "none".
     * @return true if the command was accepted.
     */
    bool setRTCMv3Output(const char *cd, const char *messages);

    /**
     * @brief setRTCMv3Interval: set the interval of an RTCM v3 message (or message group). This applies to every
     * connection the message is output on.
     * @param messages e.g. "RTCM1033" or "MSM4".
     * @param seconds The interval in seconds, 0.1 to 600.
     * @return true if the command was accepted.
     */
    bool setRTCMv3Interval(const char *messages, float seconds);

    // ---------------------------------------------------------------------------------------------
    // Generic SBF access
    // ---------------------------------------------------------------------------------------------

    /**
     * @brief Get fresh data for an SBF block.
     *
     * Polling: if the block is not periodic, it is polled with exeSBFOnce and the call blocks until it arrives
     * (or maxWait expires). Periodic: if the block is automatic, this returns true if fresh data has arrived since
     * the last call. In both cases the data is then read with getSBFfield() or the helper methods.
     *
     * @param blockName The block name, e.g. "PVTGeodetic".
     * @param maxWait Time to wait for a polled block, in ms.
     * @return true if fresh data is available.
     */
    bool getSBF(const char *blockName, uint16_t maxWait = SFE_SEPTENTRIO_GNSS_DEFAULT_MAX_WAIT);
    bool getSBF(uint16_t blockNumber, uint16_t maxWait = SFE_SEPTENTRIO_GNSS_DEFAULT_MAX_WAIT);

    /**
     * @brief Read a field from the most recent copy of an SBF block.
     * @param blockName The block name, e.g. "PVTGeodetic".
     * @param fieldName The field name, e.g. "Latitude", exactly as in the Reference Guide.
     * @param value Out: the tagged value. Converts implicitly to double.
     * @param index For array fields (e.g. NAVBits), the element index.
     * @return true if the field was found and present.
     */
    bool getSBFfield(const char *blockName, const char *fieldName, sbfAnyType *value, uint16_t index = 0);
    bool getSBFfield(uint16_t blockNumber, const char *fieldName, sbfAnyType *value, uint16_t index = 0);

    /**
     * @brief Read a c1[X] string field (e.g. ReceiverSetup RxVersion). Always null-terminates.
     * @return true if the field was found.
     */
    bool getSBFstring(const char *blockName, const char *fieldName, char *dest, size_t destSize);

    /** @brief The number of sub-blocks in the most recent copy of an SBF block (e.g. the number of SatInfo sub-blocks in SatVisibility). */
    uint16_t getSBFsubBlockCount(const char *blockName);

    /** @brief Read a field from sub-block 'subBlock' of the most recent copy of an SBF block. */
    bool getSBFsubBlockField(const char *blockName, uint16_t subBlock, const char *fieldName, sbfAnyType *value, uint16_t index = 0);

    /** @brief The number of nested sub-blocks within sub-block 'subBlock' (MeasEpoch, ChannelStatus, OutputLink). */
    uint16_t getSBFnestedSubBlockCount(const char *blockName, uint16_t subBlock);

    /** @brief Read a field from nested sub-block 'nested' within sub-block 'subBlock'. */
    bool getSBFnestedSubBlockField(const char *blockName, uint16_t subBlock, uint16_t nested, const char *fieldName, sbfAnyType *value, uint16_t index = 0);

    /**
     * @brief Make an SBF block periodic: add it to a Stream on our connection, at the given interval.
     *
     * The block joins an existing library Stream with the same interval, or takes a free Stream.
     * SEPT_INTERVAL_OFF removes the block from its Stream (and frees the Stream if it is then empty).
     *
     * @param blockName The block name.
     * @param interval The output interval. Blocks without "Flex Rate" only support SEPT_INTERVAL_ONCHANGE.
     * @param implicitUpdate true: getSBF() calls checkSeptentrio() itself. false: you must call checkSeptentrio().
     * @return true on success.
     */
    bool setAutoSBF(const char *blockName, sept_interval_e interval, bool implicitUpdate = true);
    bool setAutoSBF(uint16_t blockNumber, sept_interval_e interval, bool implicitUpdate = true);

    /**
     * @brief Make an SBF block periodic, and register a callback for it.
     */
    bool setAutoSBFcallbackPtr(const char *blockName, sept_interval_e interval, void (*callbackPtr)(sbfCallbackDataCommon_t *));

    /**
     * @brief Tell the library a block is already being output periodically on our connection (e.g. by a saved configuration).
     * @return true if the setting changed.
     */
    bool assumeAutoSBF(const char *blockName, bool enabled, bool implicitUpdate = true);

    /** @brief Mark the data for this block as stale. */
    void flushSBF(const char *blockName);

    /**
     * @brief Register a callback for an SBF block. The callback is called from checkCallbacks() each time the block arrives.
     * Use setAutoSBF (or setAutoSBFcallbackPtr) to make the block periodic.
     */
    bool setSBFcallbackPtr(const char *blockName, void (*callbackPtr)(sbfCallbackDataCommon_t *));

    /**
     * @brief Change the maximum length of block the library will store for this block. Only needed for long,
     * variable-length blocks like MeasEpoch with many satellites. See also setSBFBufferSize.
     */
    bool setSBFMaxLength(const char *blockName, uint16_t maxLength);

    // Callback accessors: pass the sbfCallbackDataCommon_t* from your callback
    sbfMessage *getSbfMessagePtr(sbfCallbackDataCommon_t *theData);
    sbfAnyType getSbfMessageFieldCallback(sbfMessage *theMessage, const char *fieldName, uint16_t index = 0);
    sbfAnyType getSbfMessageField(sbfMessage *theMessage, const char *fieldName, uint16_t index = 0);
    bool getSbfMessageStringCallback(sbfMessage *theMessage, const char *fieldName, char *dest, size_t destSize);
    uint16_t getSbfMessageSubBlockCountCallback(sbfMessage *theMessage);
    sbfAnyType getSbfMessageSubBlockFieldCallback(sbfMessage *theMessage, uint16_t subBlock, const char *fieldName, uint16_t index = 0);
    uint16_t getSbfMessageNestedSubBlockCountCallback(sbfMessage *theMessage, uint16_t subBlock);
    sbfAnyType getSbfMessageNestedSubBlockFieldCallback(sbfMessage *theMessage, uint16_t subBlock, uint16_t nested, const char *fieldName, uint16_t index = 0);
    uint16_t getSbfMessageRawLengthCallback(sbfMessage *theMessage); // The complete raw block - to relay or log it verbatim
    const uint8_t *getSbfMessageRawPtrCallback(sbfMessage *theMessage);

    // ---------------------------------------------------------------------------------------------
    // Generic NMEA access
    // ---------------------------------------------------------------------------------------------

    bool getNMEA(const char *msgId, uint16_t maxWait = SFE_SEPTENTRIO_GNSS_DEFAULT_MAX_WAIT); // Polling (exeNMEAOnce) or Periodic
    bool getNMEAfield(const char *msgId, const char *field, sfe_string_t &value);
    bool setAutoNMEA(const char *msgId, sept_interval_e interval, bool implicitUpdate = true);
    bool setAutoNMEAcallbackPtr(const char *msgId, sept_interval_e interval, void (*callbackPtr)(nmeaCallbackDataCommon_t *));
    bool assumeAutoNMEA(const char *msgId, bool enabled, bool implicitUpdate = true);
    void flushNMEA(const char *msgId);
    bool setNmeaCallbackPtr(const char *msgId, void (*callbackPtr)(nmeaCallbackDataCommon_t *));
    nmeaMessage *getNmeaMessagePtr(nmeaCallbackDataCommon_t *theData);
    sfe_string_t getNmeaMessageFieldCallback(nmeaMessage *theMessage, const char *fieldName);
    sfe_string_t getNmeaMessageField(nmeaMessage *theMessage, const char *fieldName);
    sfe_string_t getNmeaMessageBlockFieldCallback(nmeaMessage *theMessage, uint16_t blockIndex, const char *fieldName);
    sfe_string_t getNmeaMessageBlockField(nmeaMessage *theMessage, uint16_t blockIndex, const char *fieldName);
    const char *getNmeaMessageRawCallback(nmeaMessage *theMessage); // The complete sentence, null-terminated (no CR LF)

    void setNMEALoggingMask(uint32_t messages = SFE_SEPTENTRIO_FILTER_NMEA_ALL); // Add selected NMEA messages to file buffer - if enabled. Default to adding ALL messages to the file buffer
    uint32_t getNMEALoggingMask(void);
    void setProcessNMEAMask(uint32_t messages = SFE_SEPTENTRIO_FILTER_NMEA_ALL); // Pass selected NMEA messages to processNMEA
    uint32_t getProcessNMEAMask(void);

    // ---------------------------------------------------------------------------------------------
    // Generic RTCM access (RTCM STANDARD 10403.3 messages, with field definitions from pyrtcm)
    // ---------------------------------------------------------------------------------------------

    bool setRTCMcallbackPtr(uint16_t messageNumber, void (*callbackPtr)(rtcmCallbackDataCommon_t *));
    rtcmMessage *getRtcmMessagePtr(rtcmCallbackDataCommon_t *theData);
    rtcmAnyType getRtcmMessageFieldCallback(rtcmMessage *theMessage, const char *fieldName, uint16_t index = 0);
    rtcmAnyType getRtcmMessageField(rtcmMessage *theMessage, const char *fieldName, uint16_t index = 0);
    /**
     * @brief Read a character field (e.g. RTCM 1033 DF030, the antenna descriptor) from the message which caused the
     * callback, as a complete string. Always null-terminates.
     * @return The number of characters.
     */
    uint16_t getRtcmMessageStringCallback(rtcmMessage *theMessage, const char *fieldName, char *dest, size_t destSize);
    bool getLatestRTCM(uint16_t messageNumber); // true if a fresh copy of this message has arrived since the last call
    /**
     * @brief The text description of an RTCM data field, from pyrtcm. E.g. "GPS L1 Pseudorange" for "DF011".
     * @param fieldName The data field name, e.g. "DF011".
     * @return The description. An empty string if the field is unknown, or if the descriptions are excluded
     * (SFE_SEPTENTRIO_GNSS_EXCLUDE_RTCM_DESCRIPTIONS).
     */
    const char *getRtcmDataFieldDescription(const char *fieldName);
    rtcmAnyType getRTCMfield(uint16_t messageNumber, const char *fieldName, uint16_t index = 0);
    uint16_t getRtcmMessageRawLengthCallback(rtcmMessage *theMessage);
    const uint8_t *getRtcmMessageRawPtrCallback(rtcmMessage *theMessage);

    // ---------------------------------------------------------------------------------------------
    // Datalogging
    // ---------------------------------------------------------------------------------------------
    //
    // External logging: data is copied into the library's file buffer, for the code to write to (e.g.)
    // an SD card connected to the microcontroller. Call setFileBufferSize() before begin().
    // Internal logging: the receiver writes the data to its own disk (DSK1).
    //
    // The same methods do both: logSBF / logNMEA take a sept_log_target_e.

    /**
     * @brief Log an SBF block.
     *
     * SEPT_LOG_EXTERNAL: the block is made periodic on our connection at 'interval' (see setAutoSBF) and each copy is
     *   added to the file buffer.
     * SEPT_LOG_INTERNAL: the block is added to a DSK1 Stream at 'interval'. Use startInternalLogging() to start logging.
     *
     * @param blockName The block name.
     * @param interval The interval. SEPT_INTERVAL_OFF to stop logging this block.
     * @param enabled false to stop logging this block.
     * @param target SEPT_LOG_EXTERNAL or SEPT_LOG_INTERNAL.
     * @return true on success.
     */
    bool logSBF(const char *blockName, sept_interval_e interval, bool enabled = true, sept_log_target_e target = SEPT_LOG_EXTERNAL);

    /** @brief Add (or stop adding) a block to the file buffer. Does not change the Streams: use setAutoSBF too. */
    void logSBF(const char *blockName, bool enabled = true);

    /** @brief Log an NMEA sentence. As logSBF. */
    bool logNMEA(const char *msgId, sept_interval_e interval, bool enabled = true, sept_log_target_e target = SEPT_LOG_EXTERNAL);

    /** @brief Add (or stop adding) an NMEA sentence to the file buffer. Does not change the Streams: use setAutoNMEA too. */
    void logNMEA(const char *msgId, bool enabled = true);

    /**
     * @brief Add (or stop adding) an RTCM v3 message to the file buffer.
     *
     * RTCM output is configured separately, with setRTCMv3Output and setRTCMv3Interval. The mosaic receivers do not
     * support RTCM output to DSK1, so only SEPT_LOG_EXTERNAL is supported: SEPT_LOG_INTERNAL returns false.
     *
     * @param messageNumber The RTCM message number, e.g. 1005. 0 for all messages.
     * @param enabled true to log.
     * @param target SEPT_LOG_EXTERNAL.
     * @return true on success.
     */
    bool logRTCMv3(uint16_t messageNumber, bool enabled = true, sept_log_target_e target = SEPT_LOG_EXTERNAL);

    /** @brief Set the RTCM logging list directly: an array of message numbers. 0 means all. */
    void setRTCMLoggingMask(const uint16_t *messageNumbers, uint8_t numMessages);

    /**
     * @brief Internal logging: set the DSK1 file naming.
     * @param namingType "FileName", "IGS15M", "IGS1H", "IGS6H", "IGS24H" or "Incremental".
     * @param fileName The file name (without extension) for FileName and Incremental naming. Max 20 characters.
     * @return true if the command was accepted.
     */
    bool setInternalLogFileNaming(const char *namingType, const char *fileName = nullptr);

    /** @brief Internal logging: start writing SBF and/or NMEA to DSK1 (setDataInOut, DSK1, , +SBF+NMEA). */
    bool startInternalLogging(bool sbf = true, bool nmea = true);

    /** @brief Internal logging: stop writing SBF and NMEA to DSK1 (setDataInOut, DSK1, , -SBF-NMEA). */
    bool stopInternalLogging(void);

    // The file buffer (external logging)
    void setFileBufferSize(uint16_t bufferSize);                               // Set the size of the file buffer. This must be called _before_ .begin
    uint16_t getFileBufferSize(void);                                        // Return the size of the file buffer
    uint16_t extractFileBufferData(uint8_t *destination, uint16_t numBytes);   // Extract numBytes of data from the file buffer. Copy it to destination. It is the user's responsibility to ensure destination is large enough.
    uint16_t fileBufferAvailable(void);                                      // Returns the number of bytes available in file buffer which are waiting to be read
    uint16_t getMaxFileBufferAvail(void);                                    // Returns the maximum number of bytes which the file buffer has contained. Handy for checking the buffer is large enough to handle all the incoming data.
    void clearFileBuffer(void);                                              // Empty the file buffer - discard all contents
    void clearMaxFileBufferAvail(void);                                      // Reset fileBufferMaxAvail

    // A dedicated buffer for RTCM data - separate to the logging buffer
    void setRTCMBufferSize(uint16_t bufferSize);                               // Set the size of the RTCM buffer. This must be called _before_ .begin
    uint16_t getRTCMBufferSize(void);                                        // Return the size of the RTCM buffer
    uint16_t extractRTCMBufferData(uint8_t *destination, uint16_t numBytes);   // Extract numBytes of data from the RTCM buffer. Copy it to destination. It is the user's responsibility to ensure destination is large enough.
    uint16_t rtcmBufferAvailable(void);                                      // Returns the number of bytes available in RTCM buffer which are waiting to be read
    void clearRTCMBuffer(void);                                              // Empty the RTCM buffer - discard all contents

    // ---------------------------------------------------------------------------------------------
    // Receiver control
    // ---------------------------------------------------------------------------------------------

    bool softwareReset(void);                                         // exeResetReceiver, Soft, none
    bool hardReset(void);                                             // exeResetReceiver, Hard, none
    bool factoryReset(void);                                          // exeResetReceiver, Hard, Config: the Boot and Current configurations are reset to factory defaults
    bool saveConfiguration(void);                                     // exeCopyConfigFile, Current, Boot
    bool setSerialRate(const char *cd, uint32_t baudRate);              // setCOMSettings, <cd>, baud<baudRate>
    bool setPVTMode(const char *mode, const char *roverMode = "all");   // setPVTMode, <mode>, <roverMode> - e.g. "Rover", "StandAlone+SBAS+DGPS+RTKFloat+RTKFixed"
    bool setStaticPositionGeodetic(double latitude, double longitude, double altitude, uint8_t positionNumber = 1); // setStaticPosGeodetic, Geodetic<positionNumber>, ... Use with setPVTMode("Static", ...)
    bool setStaticPositionCartesian(double x, double y, double z, uint8_t positionNumber = 1);                      // setStaticPosCartesian, Cartesian<positionNumber>, ...
    bool setElevationMask(int8_t degrees);                              // setElevationMask, PVT, <degrees>

    // ---------------------------------------------------------------------------------------------
    // Helper methods
    // ---------------------------------------------------------------------------------------------
    //
    // Call the block method (e.g. getPVTGeodetic()) first - it polls the block, or checks
    // for fresh periodic data - then read the fields with the helpers. The helpers do not poll; they return the
    // value from the most recent copy of the block (or 0 / the Do-Not-Use value if no block has been received).

    // ---------------------------------------------------------------------------------------------
    // Helper methods: PVTGeodetic (block 4007)
    // ---------------------------------------------------------------------------------------------

    bool getPVTGeodetic(uint16_t maxWait = SFE_SEPTENTRIO_GNSS_DEFAULT_MAX_WAIT);
    uint32_t getTOW(void);          // Time of week: ms
    uint16_t getWNc(void);          // Continuous week number
    uint8_t getPVTMode(void);       // Bits 0-3 of Mode: 0 no PVT; 1 stand-alone; 2 DGNSS; 3 fixed; 4 RTK fixed; 5 RTK float; 6 SBAS; 7 moving-base RTK fixed; 8 moving-base RTK float; 10 PPP
    bool getPVT2D(void);            // Bit 7 of Mode: true in 2D mode
    uint8_t getPVTError(void);      // 0 = no error
    bool getPVTValid(void);         // true if a PVT solution is available
    double getLatitude(void);       // degrees
    double getLongitude(void);      // degrees
    double getHeight(void);         // Ellipsoidal height: m
    double getAltitude(void);       // Same as getHeight
    double getAltitudeMSL(void);    // Height - Undulation: m
    float getUndulation(void);      // Geoid undulation: m
    float getVelocityNorth(void);   // m/s
    float getVelocityEast(void);    // m/s
    float getVelocityUp(void);      // m/s
    float getGroundSpeed(void);     // Horizontal speed: m/s
    float getCOG(void);             // Course over ground: degrees
    double getRxClkBias(void);      // ms
    float getRxClkDrift(void);      // ppm
    uint8_t getTimeSystem(void);
    uint8_t getDatum(void);
    uint8_t getSIV(void);           // NrSV: satellites used in the PVT
    uint8_t getWACorrInfo(void);
    uint16_t getReferenceID(void);
    float getMeanCorrAge(void);     // s
    uint32_t getSignalInfo(void);
    uint8_t getAlertFlag(void);
    uint8_t getNrBases(void);
    float getLatency(void);         // s
    float getHorizontalAccuracy(void); // 2DRMS: m
    float getVerticalAccuracy(void);   // 2-sigma: m

    // ---------------------------------------------------------------------------------------------
    // Helper methods: PVTCartesian (block 4006)
    // ---------------------------------------------------------------------------------------------

    bool getPVTCartesian(uint16_t maxWait = SFE_SEPTENTRIO_GNSS_DEFAULT_MAX_WAIT);
    uint32_t getTOWFromPVTCartesian(void);
    uint16_t getWNcFromPVTCartesian(void);
    double getECEFX(void);          // m
    double getECEFY(void);          // m
    double getECEFZ(void);          // m
    float getECEFVx(void);          // m/s
    float getECEFVy(void);          // m/s
    float getECEFVz(void);          // m/s
    float getUndulationFromPVTCartesian(void);

    // ---------------------------------------------------------------------------------------------
    // Helper methods: ReceiverTime (block 5914)
    // ---------------------------------------------------------------------------------------------

    bool getReceiverTime(uint16_t maxWait = SFE_SEPTENTRIO_GNSS_DEFAULT_MAX_WAIT);
    uint32_t getTOWFromReceiverTime(void);
    uint16_t getWNcFromReceiverTime(void);
    uint16_t getYear(void);         // UTC year, e.g. 2026
    uint8_t getMonth(void);         // UTC
    uint8_t getDay(void);           // UTC
    uint8_t getHour(void);          // UTC
    uint8_t getMinute(void);        // UTC
    uint8_t getSecond(void);        // UTC
    int8_t getLeapSeconds(void);    // DeltaLS: GPS - UTC
    uint8_t getSyncLevel(void);
    bool getDateValid(void);        // true if the UTC date fields are valid
    bool getTimeValid(void);        // true if the UTC time fields are valid
    uint32_t getUnixEpoch(void);    // Seconds since 1970-01-01 00:00:00 UTC, from ReceiverTime. 0 if invalid

    // ---------------------------------------------------------------------------------------------
    // Helper methods: DOP (block 4001)
    // ---------------------------------------------------------------------------------------------

    bool getDOP(uint16_t maxWait = SFE_SEPTENTRIO_GNSS_DEFAULT_MAX_WAIT);
    float getPDOP(void);
    float getTDOP(void);
    float getHDOP(void);
    float getVDOP(void);
    float getHPL(void);             // Horizontal protection level: m
    float getVPL(void);             // Vertical protection level: m

    // ---------------------------------------------------------------------------------------------
    // Helper methods: AttEuler (block 5938)
    // ---------------------------------------------------------------------------------------------

    bool getAttEuler(uint16_t maxWait = SFE_SEPTENTRIO_GNSS_DEFAULT_MAX_WAIT);
    float getHeading(void);         // degrees
    float getPitch(void);           // degrees
    float getRoll(void);            // degrees

    // ---------------------------------------------------------------------------------------------
    // Helper methods: ReceiverStatus (block 4014) and ReceiverSetup (block 5902)
    // ---------------------------------------------------------------------------------------------

    bool getReceiverStatus(uint16_t maxWait = SFE_SEPTENTRIO_GNSS_DEFAULT_MAX_WAIT);
    uint8_t getCPULoad(void);       // %
    uint32_t getUpTime(void);       // s
    uint32_t getRxState(void);
    uint32_t getRxError(void);
    int16_t getTemperature(void);   // Receiver temperature: degrees C

    bool getReceiverSetup(uint16_t maxWait = SFE_SEPTENTRIO_GNSS_DEFAULT_MAX_WAIT);
    bool getFirmwareVersion(char *dest, size_t destSize); // RxVersion
    bool getProductName(char *dest, size_t destSize);     // ProductName
    bool getSerialNumber(char *dest, size_t destSize);    // RxSerialNumber

    // Public message vectors - generic access to every compiled-in SBF block, NMEA sentence and RTCM message
    sbfMessageVector sbfMessages;
    nmeaMessageVector nmeaMessages;
    rtcmMessageVector rtcmMessages;

  protected:
    // The physical layer
    GNSSDeviceBus *_sfeBus = nullptr;
    // available(), writeBytes() and readBytes() access the bus directly: call lock() first and unlock() afterwards
    bool checkSeptentrioInternal(bool takeLock); // checkSeptentrio, with or without taking the lock
    uint16_t available(void);
    uint16_t writeBytes(const uint8_t *data, uint16_t length);
    uint16_t readBytes(uint8_t *data, uint16_t length);

    // Pass-through ports
    SfePrint _outputPort;
    SfePrint _nmeaOutputPort;
    SfePrint _rtcmOutputPort;
    SfePrint _sbfOutputPort;

    // Parser state
    sfe_septentrio_sentence_types_e _currentSentence = SFE_SEPTENTRIO_SENTENCE_TYPE_NONE;
    bool _atLineStart = true;     // true after CR, LF or the end of a frame: a prompt may follow
    char _promptBuf[8];           // Candidate prompt characters, e.g. "COM1"
    uint8_t _promptLen = 0;

    // SBF
    uint8_t *_sbfBuffer = nullptr; // The block being received
    uint16_t _sbfBufferSize = SFE_SEPTENTRIO_GNSS_SBF_BUFFER_SIZE;
    uint16_t _sbfCounter = 0;      // Bytes received so far, including "$@"
    uint16_t _sbfLength = 0;       // The Length field
    bool _sbfSkipping = false;     // true if the block is too long for the buffer and is being skipped
    void processSBFbyte(uint8_t incoming);
    void processSBFblock(void);
    uint16_t _pollBlock = 0xFFFF;  // The block number currently being polled

    // NMEA
    int16_t _nmeaByteCounter = 0;
    int16_t _maxNMEAByteCount = SFE_SEPTENTRIO_GNSS_MAX_NMEA_BYTE_COUNT;
    char _nmeaAddressField[6];
    char _storedNMEAID[4];
    uint8_t *_nmeaWorking = nullptr; // Working copy of the sentence being received
    uint16_t _nmeaWorkingLength = 0;
    bool _nmeaProprietary = false;
    void processNMEAbyte(uint8_t incoming);
    bool logThisNMEA(const char *msgId);
    bool processThisNMEA(const char *msgId);
    bool doesThisNMEAHaveStorage(const char *msgId);
    sfe_septentrio_nmea_filtering_t _logNMEA;     // Flags to indicate which NMEA messages should be added to the file buffer for logging
    sfe_septentrio_nmea_filtering_t _processNMEA; // Flags to indicate which NMEA messages should be passed to processNMEA
    const char *_pollNMEA = nullptr;             // The NMEA sentence currently being polled

    // RTCM
    uint16_t _rtcmFrameCounter = 0;
    uint16_t _rtcmLength = 0;      // The 10-bit message length
    uint32_t _rtcmCRC = 0;
    uint8_t *_rtcmWorking = nullptr; // Working copy of the frame being received
    void processRTCMbyte(uint8_t incoming);
    static void crc24q(uint8_t incoming, uint32_t *checksum);
    bool logThisRTCM(uint16_t messageNumber);
    static const uint8_t _maxRTCMLog = 32;
    uint16_t _logRTCM[_maxRTCMLog]; // RTCM message numbers to log. 0 = all
    uint8_t _numLogRTCM = 0;

    // Command replies
    char *_replyBuffer = nullptr;
    uint16_t _replyBufferSize = SFE_SEPTENTRIO_GNSS_REPLY_BUFFER_SIZE;
    uint16_t _replyLength = 0;
    volatile bool _replyComplete = false; // true when the prompt has been received
    sept_reply_e _replyType = SEPT_REPLY_NONE;
    void processReplyByte(uint8_t incoming);
    bool checkPrompt(uint8_t incoming);
    char _ourCd[8];
    bool _promptSeen = false;
    bool waitForReply(uint16_t maxWait);

    // Streams
    sept_stream_t _sbfStreams[10];
    sept_stream_t _nmeaStreams[10];
    bool parseStreamReply(const char *reply, const char *keyword, sept_stream_t *streams);
    bool sendStream(bool sbf, uint8_t streamIndex);
    int8_t allocateStream(bool sbf, const char *cd, sept_interval_e interval);
    bool removeFromStream(bool sbf, uint8_t streamIndex);
    bool setAuto(bool sbf, const char *name, const char *cd, sept_interval_e interval, bool implicitUpdate);
    // Which Stream (1-10, or 0) each NMEA sentence has been allocated to, indexed in septNmeaFilterNames order
    uint8_t _nmeaStreamOf[sizeof(septNmeaFilterNames) / sizeof(septNmeaFilterNames[0])];
    uint8_t _nmeaInternalStreamOf[sizeof(septNmeaFilterNames) / sizeof(septNmeaFilterNames[0])];
    int8_t nmeaIndex(const char *msgId);
    bool _streamsKnown = false;

    // SBF blocks allocated to DSK1 Streams (internal logging)
    static const uint8_t _maxInternalSBF = 32;
    struct
    {
      uint16_t blockNumber;
      uint8_t stream;
    } _internalSBF[_maxInternalSBF];
    uint8_t _numInternalSBF = 0;

    // File buffer
    uint8_t *_fileBuffer = nullptr;
    uint16_t _fileBufferSize = 0;
    uint16_t _fileBufferHead = 0;
    uint16_t _fileBufferTail = 0;
    uint16_t _fileBufferMaxAvail = 0;
    bool createFileBuffer(void);
    uint16_t fileBufferSpaceAvailable(void);
    uint16_t fileBufferSpaceUsed(void);
    bool storeFileBytes(const uint8_t *theBytes, uint16_t numBytes);
    void writeToFileBuffer(const uint8_t *theBytes, uint16_t numBytes);

    // RTCM buffer
    uint8_t *_rtcmBuffer = nullptr;
    uint16_t _rtcmBufferSize = 0;
    uint16_t _rtcmBufferHead = 0;
    uint16_t _rtcmBufferTail = 0;
    bool createRTCMBuffer(void);
    uint16_t rtcmBufferSpaceAvailable(void);
    uint16_t rtcmBufferSpaceUsed(void);
    bool storeRTCMBytes(const uint8_t *theBytes, uint16_t numBytes);
    void writeToRTCMBuffer(const uint8_t *theBytes, uint16_t numBytes);

    bool _checkCallbacksReentrant = false;
    bool _signsOfLife = false;

    // Helpers
    double sbfHelper(const char *blockName, const char *fieldName, double defaultValue = 0.0);
  };

} // namespace SparkFun_Septentrio_GNSS
