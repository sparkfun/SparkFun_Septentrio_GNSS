/*
 * @date 2026
 * @copyright Copyright (c) 2026, SparkFun Electronics Inc. This project is released under the MIT License.
 *
 * SPDX-License-Identifier: MIT
 *
 * Reading RTCM3 message 1033 using a callback
 * SparkFun Electronics
 *
 * ESP-IDF version of the Arduino example CallbackExample3_RTCM3_1033.ino
 *
 * This example shows how to enable RTCM3 message 1033 (Receiver and Antenna Descriptors) on our connection, at an
 * interval of five seconds, and read its DF003, DF030, DF033, DF230 and DF232 data fields in a callback:
 *   DF003: Reference Station ID
 *   DF030: Antenna Descriptor
 *   DF033: Antenna Serial Number
 *   DF230: Receiver Firmware Version
 *   DF232: Receiver Serial Number
 *
 * setRTCMv3Interval("RTCM1033", 5.0) sets the interval. setRTCMv3Output(nullptr, "RTCM1033") selects the RTCM3
 * messages output on our connection. setDataInOut(<Cd>, "", "+RTCMv3") allows RTCM3 output on our connection.
 * setRTCMcallbackPtr(1033, &printRTCM1033) tells the library to call printRTCM1033() each time a 1033 arrives.
 * The callback labels each field with its text description, from getRtcmDataFieldDescription().
 *
 * The mosaic outputs RTCM in Rover mode (the default). If no 1033 messages arrive, set useStaticMode (below) to
 * true: the receiver is then put into Static (base) mode, with its reference position computed automatically.
 *
 * The RTCM field definitions are derived from pyrtcm (https://github.com/semuconsulting/pyrtcm).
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

// Set this to true to put the receiver into Static (base) mode. false: Rover mode (the receiver default)
static const bool useStaticMode = false;

// Callback: printRTCM1033 will be called when a new RTCM 1033 message arrives
static void printRTCM1033(rtcmCallbackDataCommon_t *rtcmData)
{
    rtcmMessage *msg = myGNSS.getRtcmMessagePtr(rtcmData);

    printf("RTCM 1033:\r\n");

    // getRtcmDataFieldDescription returns the text description of a data field, e.g. "Reference Station ID" for DF003.
    // (The descriptions come from pyrtcm. They are empty strings if SFE_SEPTENTRIO_GNSS_EXCLUDE_RTCM_DESCRIPTIONS is defined)

    // getRtcmMessageFieldCallback returns an rtcmAnyType. .raw is the raw (unscaled) value
    uint16_t stationID = (uint16_t)myGNSS.getRtcmMessageFieldCallback(msg, "DF003").raw;
    printf("  %s (DF003): %u\r\n", myGNSS.getRtcmDataFieldDescription("DF003"), stationID);

    // The descriptor, version and serial number fields are strings: one character per data field.
    // getRtcmMessageStringCallback reads all of the characters as a null-terminated string
    const char *stringFields[] = {"DF030", "DF033", "DF230", "DF232"};
    char str[40];

    for (const char *field : stringFields)
    {
        myGNSS.getRtcmMessageStringCallback(msg, field, str, sizeof(str));
        printf("  %s (%s): %s\r\n", myGNSS.getRtcmDataFieldDescription(field), field, str);
    }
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

    // Set the PVT mode. The mode is kept by the receiver, so set it explicitly
    if (useStaticMode)
        myGNSS.sendCommand("setPVTMode, Static, , auto"); // Static (base) mode. The reference position is computed by the receiver
    else
        myGNSS.sendCommand("setPVTMode, Rover, all, auto"); // Rover mode: the receiver default

    // Output RTCM3 message 1033 every five seconds
    bool success = myGNSS.setRTCMv3Interval("RTCM1033", 5.0);

    // Select the RTCM3 messages to be output on our connection: only 1033
    success &= myGNSS.setRTCMv3Output(nullptr, "RTCM1033");

    // Allow RTCM3 output on our connection. "+RTCMv3" adds RTCM3 to the existing output types (SBF, NMEA)
    success &= myGNSS.setDataInOut(myGNSS.getConnectionDescriptor(), "", "+RTCMv3");

    // Call printRTCM1033() each time a 1033 message arrives
    success &= myGNSS.setRTCMcallbackPtr(1033, &printRTCM1033);

    if (success == false)
    {
        printf("RTCM configuration failed! Freezing...\r\n");
        while (true)
            vTaskDelay(pdMS_TO_TICKS(1000));
    }

    printf("Waiting for RTCM 1033...\r\n");

    while (true)
    {
        myGNSS.checkSeptentrio(); // Check for the arrival of new data and process it.
        myGNSS.checkCallbacks();  // Check if any callbacks are waiting to be processed.

        // Give the other tasks (and the task watchdog) a chance to run. The UART driver buffers the incoming data while we wait
        vTaskDelay(pdMS_TO_TICKS(10));
    }
}
