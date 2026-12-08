/*
 * @date 2026
 * @copyright Copyright (c) 2026, SparkFun Electronics Inc. This project is released under the MIT License.
 *
 * SPDX-License-Identifier: MIT
 *
 * Reading NMEA GGA using a callback
 * SparkFun Electronics
 *
 * ESP-IDF version of the Arduino example CallbackExample1_NMEA_GGA.ino
 *
 * This example shows how to add the NMEA GGA sentence to an NMEA Stream, so the receiver outputs it automatically
 * once per second, and read its time, lat, NS, lon, EW and alt fields in a callback.
 *
 * setAutoNMEAcallbackPtr("GGA", SEPT_INTERVAL_SEC1, &printGGA) adds GGA to an NMEA Stream on our connection, and
 * tells the library to call printGGA() each time a GGA sentence arrives. Call checkSeptentrio() and
 * checkCallbacks() regularly.
 *
 * Feel like supporting open source hardware?
 * Buy a board from SparkFun!
 * SparkFun Allband GNSS RTK Breakout - mosaic-G5 P3 (GPS-29208): https://www.sparkfun.com/sparkfun-allband-gnss-rtk-breakout-mosaic-g5-p3.html
 * SparkFun Triband GNSS RTK Breakout - mosaic-X5 (GPS-23088): https://www.sparkfun.com/sparkfun-triband-gnss-rtk-breakout-mosaic-x5.html
 * SparkFun Timing GNSS Breakout - mosaic-T (GPS-28731): https://www.sparkfun.com/sparkfun-timing-gnss-breakout-mosaic-t.html
 *
 * Hardware Connections:
 * Connect a mosaic COM port to an ESP32 UART: GNSS TX to ESP32 RX; GNSS RX to ESP32 TX; GND to GND
 * The defaults suit the SparkFun Thing Plus - ESP32 WROOM (USB-C) (WRL-20168): UART1, RX GPIO16, TX GPIO17
 * Set the UART and GPIO pins with: idf.py menuconfig -> "Example Configuration"
 * Build, flash and monitor with: idf.py -p PORT flash monitor
 */

#include <stdio.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_err.h"
#include "driver/uart.h"
#include <stdlib.h>
#include <string>

#include "SparkFun_Septentrio_GNSS.h"

static SFE_SEPTENTRIO_GNSS myGNSS;

// Callback: printGGA will be called when a new NMEA GGA sentence arrives.
// The NMEA types are inside the SparkFun_Septentrio_GNSS namespace. (The SparkFun u-blox GNSS v4 library uses the
// same names. The namespace allows both libraries to be used in the same application.)
static void printGGA(SparkFun_Septentrio_GNSS::nmeaCallbackDataCommon_t *nmeaData)
{
    SparkFun_Septentrio_GNSS::nmeaMessage *msg = myGNSS.getNmeaMessagePtr(nmeaData);

    // getNmeaMessageFieldCallback returns each field as a std::string. Use .c_str() to print it.
    // Use atoi(), atof() or strtod() to convert to numeric types as needed
    std::string time = myGNSS.getNmeaMessageFieldCallback(msg, "time"); // hhmmss.ss
    std::string lat = myGNSS.getNmeaMessageFieldCallback(msg, "lat");   // Latitude, converted to degrees
    std::string ns = myGNSS.getNmeaMessageFieldCallback(msg, "NS");     // N or S
    double longitude = atof(myGNSS.getNmeaMessageFieldCallback(msg, "lon").c_str()); // Longitude, converted to degrees
    std::string ew = myGNSS.getNmeaMessageFieldCallback(msg, "EW");     // E or W
    std::string alt = myGNSS.getNmeaMessageFieldCallback(msg, "alt");   // Altitude above mean sea level: m

    printf("UTC time: %s Lat: %s %s Long: %.7f %s Alt: %s\r\n",
           time.c_str(), lat.c_str(), ns.c_str(), longitude, ew.c_str(), alt.c_str());
}

extern "C" void app_main(void)
{
    // Give the native USB serial port time to (re)connect, so the console does not miss the first messages
    vTaskDelay(pdMS_TO_TICKS(1000));

    printf("SparkFun Septentrio GNSS Example\r\n");

    // Configure the UART. The mosaic COM ports default to 115200 baud. Change this in menuconfig if required
    const uart_port_t gnssUart = (uart_port_t)CONFIG_EXAMPLE_UART_PORT_NUM;
    uart_config_t uartConfig = {};
    uartConfig.baud_rate = CONFIG_EXAMPLE_UART_BAUD_RATE;
    uartConfig.data_bits = UART_DATA_8_BITS;
    uartConfig.parity = UART_PARITY_DISABLE;
    uartConfig.stop_bits = UART_STOP_BITS_1;
    uartConfig.flow_ctrl = UART_HW_FLOWCTRL_DISABLE;
    uartConfig.source_clk = UART_SCLK_DEFAULT;
    ESP_ERROR_CHECK(uart_driver_install(gnssUart, 4096, 0, 0, NULL, 0)); // 4096 byte RX buffer, no TX buffer
    ESP_ERROR_CHECK(uart_param_config(gnssUart, &uartConfig));
    ESP_ERROR_CHECK(uart_set_pin(gnssUart, CONFIG_EXAMPLE_UART_TX_GPIO, CONFIG_EXAMPLE_UART_RX_GPIO, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE));

    // myGNSS.enableDebugging(SparkFun_Septentrio_GNSS::sfeStdout); // Uncomment this line to enable helpful debug messages on the console

    while (myGNSS.begin(gnssUart) == false) // Connect to the mosaic module using the UART
    {
        printf("Septentrio GNSS not detected. Retrying...\r\n");
        vTaskDelay(pdMS_TO_TICKS(1000));
    }

    printf("Connected on %s\r\n", myGNSS.getConnectionDescriptor());

    // The receiver keeps its SBF and NMEA Stream settings when the ESP32 restarts. Remove any Streams left on this
    // connection by a previous example, so we start from a clean slate.
    // Comment this line out if you have set up Streams on this connection which you want to keep.
    myGNSS.clearStreams();

    // Add GGA to an NMEA Stream on our connection, at an interval of one second.
    // Call printGGA() each time a GGA sentence arrives
    if (myGNSS.setAutoNMEAcallbackPtr("GGA", SEPT_INTERVAL_SEC1, &printGGA) == false)
    {
        printf("setAutoNMEAcallbackPtr failed! Freezing...\r\n");
        while (true)
            vTaskDelay(pdMS_TO_TICKS(1000));
    }

    while (true)
    {
        myGNSS.checkSeptentrio(); // Check for the arrival of new data and process it.
        myGNSS.checkCallbacks();  // Check if any callbacks are waiting to be processed.

        // Give the other tasks (and the task watchdog) a chance to run. The UART driver buffers the incoming data while we wait
        vTaskDelay(pdMS_TO_TICKS(10));
    }
}
