/*
 * @date 2026
 * @copyright Copyright (c) 2026, SparkFun Electronics Inc. This project is released under the MIT License.
 *
 * SPDX-License-Identifier: MIT
 *
 * Reading the PVTCartesian SBF block periodically
 * SparkFun Electronics
 *
 * ESP-IDF version of the Arduino example PeriodicExample2_PVTCartesian.ino
 *
 * This example shows how to add the Septentrio mosaic PVTCartesian block (block number 4006) to a Stream, so the
 * receiver outputs it automatically once per second, and read its TOW, WNc, X, Y, Z and Undulation parameters.
 *
 * setAutoSBF("PVTCartesian", SEPT_INTERVAL_SEC1) adds the block to an SBF Stream on our connection. The library
 * allocates the Stream automatically: the block joins an existing library Stream with the same interval, or takes a
 * free Stream. Streams set up by the user (e.g. for internal logging) are never changed.
 *
 * getPVTCartesian() is non-blocking: it processes any data which has arrived, and returns true when a fresh copy of the
 * block is available.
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

#include "SparkFun_Septentrio_GNSS.h"

static SFE_SEPTENTRIO_GNSS myGNSS;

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

    // Add PVTCartesian to a Stream on our connection, at an interval of one second
    if (myGNSS.setAutoSBF("PVTCartesian", SEPT_INTERVAL_SEC1) == false)
    {
        printf("setAutoSBF failed! Freezing...\r\n");
        while (true)
            vTaskDelay(pdMS_TO_TICKS(1000));
    }

    while (true)
    {
        // getPVTCartesian() returns true when a fresh PVTCartesian block has arrived. It returns immediately if not.
        if (myGNSS.getPVTCartesian() == true)
        {
            uint32_t tow = myGNSS.getTOWFromPVTCartesian(); // Time of week: milliseconds
            uint16_t wnc = myGNSS.getWNcFromPVTCartesian(); // Continuous week number
            printf("TOW: %lu WNc: %u", (unsigned long)tow, wnc);

            // There are no helper methods for the PVTCartesian Mode and Error fields. Read them by name using getSBFfield()
            sbfAnyType mode;
            sbfAnyType error;
            myGNSS.getSBFfield("PVTCartesian", "Mode", &mode);   // Bits 0-3 are the PVT mode. 0 = no PVT available
            myGNSS.getSBFfield("PVTCartesian", "Error", &error); // 0 = no error

            if (((mode.U1 & 0x0F) != 0) && (error.U1 == 0)) // Check that a position solution is available
            {
                printf(" X: %.3f Y: %.3f Z: %.3f Undulation: %.3f",
                       myGNSS.getECEFX(),                               // ECEF X: m
                       myGNSS.getECEFY(),                               // ECEF Y: m
                       myGNSS.getECEFZ(),                               // ECEF Z: m
                       (double)myGNSS.getUndulationFromPVTCartesian()); // Geoid undulation: m
            }
            else
            {
                printf(" No PVT solution. Error code: %u", error.U1);
            }
            printf("\r\n");
        }

        // getPVTCartesian() does not block, so give the other tasks (and the task watchdog) a chance to run.
        // The UART driver buffers the incoming data while we wait
        vTaskDelay(pdMS_TO_TICKS(10));
    }
}
