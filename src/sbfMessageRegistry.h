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
 * @file sbfMessageRegistry.h
 *
 * SBF block self-registration. Each per-block header (e.g. sbfBlocks/sbfPVTGeodetic.h) ends with
 * sfeSeptRegisterSBF(sbfPVTGeodetic), which declares a file-scope static builder object. Its
 * constructor runs at static-initialization time (before setup()) purely because the header was
 * included somewhere - there is no central list to edit. sbfMessageVector's constructor then asks
 * this registry to build one instance of every registered block.
 *
 * A header included from more than one translation unit gets its own copy of the file-scope static
 * builder per TU, so its constructor runs once per TU. Each run calls registerMessage() with the
 * SAME create() function pointer though - class-template member functions have "vague linkage" and
 * the linker collapses every TU's copy to one address - so registerMessage() de-duplicates by
 * function-pointer value to end up with exactly one registration.
 */

#pragma once

#include <vector>

namespace SparkFun_Septentrio_GNSS
{
  class sbfMessageRegistry
  {
  public:
    typedef sbfMessage *(*sbfMessageFactoryFn)(void);

    /** @brief Get the single, lazily-constructed registry instance. */
    static sbfMessageRegistry &get(void)
    {
      static sbfMessageRegistry instance;
      return instance;
    }

    /**
     * @brief Register one block class's factory function, if not already registered.
     * @param factory Function that constructs one instance of the block class.
     */
    void registerMessage(sbfMessageFactoryFn factory)
    {
      for (auto existing : _factories)
        if (existing == factory)
          return; // Already registered (e.g. from another translation unit)
      _factories.push_back(factory);
    }

    /**
     * @brief Construct one instance of every registered block class.
     * @param messages Vector to append each newly-constructed sbfMessage* into (ownership passes to the caller).
     */
    void buildAll(std::vector<sbfMessage *> &messages) const
    {
      for (auto factory : _factories)
        messages.push_back(factory());
    }

  private:
    sbfMessageRegistry(void) {}
    std::vector<sbfMessageFactoryFn> _factories;
  };

  template <typename MessageType>
  class sbfMessageBuilder
  {
  public:
    sbfMessageBuilder(void) { sbfMessageRegistry::get().registerMessage(&create); }
    static sbfMessage *create(void) { return new MessageType(); }
  };

} // namespace SparkFun_Septentrio_GNSS

/**
 * @def sfeSeptRegisterSBF(kMessage)
 * @brief Declare a file-scope static builder that self-registers an SBF block class.
 *
 * Use inside namespace SparkFun_Septentrio_GNSS, at the bottom of each per-block header.
 */
#define sfeSeptRegisterSBF(kMessage) static sbfMessageBuilder<kMessage> global_##kMessage##Builder;
