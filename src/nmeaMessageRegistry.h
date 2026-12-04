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
 * @file nmeaMessageRegistry.h
 */

#pragma once

#include <vector>

namespace SparkFun_Septentrio_GNSS
{

class nmeaMessageRegistry
{
public:
    typedef nmeaMessage *(*nmeaMessageFactoryFn)(void);

    /**
     * @brief Get the single, lazily-constructed nmeaMessageRegistry instance.
     *
     * @return Reference to the process-wide registry singleton.
     */
    static nmeaMessageRegistry &get(void)
    {
        static nmeaMessageRegistry instance;
        return instance;
    }

    /**
     * @brief Register one NMEA message class's factory function, if not already registered.
     *
     * Called by each nmeaMessageBuilder<MessageType> at static-initialization time.
     * De-duplicates by function-pointer value, mirroring sbfMessageRegistry::registerMessage()
     * - see sbfMessageRegistry.h's file-level comment for why this is needed.
     *
     * @param factory Function that constructs one instance of the message class being registered.
     */
    void registerMessage(nmeaMessageFactoryFn factory)
    {
        for (auto existing : _factories)
            if (existing == factory)
                return; // Already registered (e.g. from another translation unit) - skip
        _factories.push_back(factory);
    }

    /**
     * @brief Construct one instance of every currently-registered NMEA message class.
     *
     * @param messages Vector to append each newly-constructed nmeaMessage* into (ownership
     * passes to the caller - see nmeaMessageVector's constructor/destructor).
     */
    void buildAll(std::vector<nmeaMessage *> &messages) const
    {
        for (auto factory : _factories)
            messages.push_back(factory());
    }

private:
    /**
     * @brief Construct the registry. Private - use get() to access the singleton instance.
     */
    nmeaMessageRegistry(void) {}
    std::vector<nmeaMessageFactoryFn> _factories;
};

template <typename MessageType>
class nmeaMessageBuilder
{
public:
    /**
     * @brief Construct a builder and register its MessageType's factory with the registry.
     *
     * Runs at static-initialization time as a side effect of a file-scope
     * nmeaMessageBuilder<MessageType> object being declared by the sfeSeptRegisterNMEA() macro.
     */
    nmeaMessageBuilder(void)
    {
        nmeaMessageRegistry::get().registerMessage(&create);
    }

    /**
     * @brief Factory function: construct a new MessageType instance.
     *
     * @return A newly-allocated MessageType, returned as its base nmeaMessage* (ownership
     * passes to the caller).
     */
    static nmeaMessage *create(void)
    {
        return new MessageType();
    }
};

/**
 * @def sfeSeptRegisterNMEA(kMessage)
 * @brief Declare a file-scope static builder that self-registers an NMEA message class.
 *
 * Placed at the bottom of each per-message header (e.g. nmeaGGA.h). Mirrors
 * sfeSeptRegisterSBF() - see sbfMessageRegistry.h.
 */

} // namespace SparkFun_Septentrio_GNSS

#define sfeSeptRegisterNMEA(kMessage) static nmeaMessageBuilder<kMessage> global_##kMessage##Builder;
