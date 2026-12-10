/*
 * @date 2026
 * @copyright Copyright (c) 2026, SparkFun Electronics Inc. This project is released under the MIT License.
 *
 * SPDX-License-Identifier: MIT
 *
 * Generating a pulse on PPS2, and timing it with the ExtEvent SBF block
 * SparkFun Electronics
 * ESP-IDF version of the Arduino example SundriesExample1_PPS2_EVENT.ino
 *
 * This example shows how to configure the second pulse-per-second output (PPS2) of a Septentrio mosaic-G5 P3 or P6,
 * and how to time an external event with the ExtEvent block (block number 5924), read in a callback.
 *
 * PPS2 is configured with: setPPS2Parameters, sec1, , , , , 100.0
 * That is: one pulse per second, with a 100 ms pulse width. The empty arguments (Polarity, Delay, TimeScale and
 * MaxHoldover) are left unchanged. (The defaults are Low2High, 0 ns, GPS and 60 s.)
 *
 * setAutoSBFcallbackPtr("ExtEvent", SEPT_INTERVAL_ONCHANGE, &printEvent) adds ExtEvent to an SBF Stream on our
 * connection, and tells the library to call printEvent() each time the block arrives. ExtEvent is output "OnChange":
 * each time an event is detected on the EventA or EventB input. Call checkSeptentrio() and checkCallbacks() regularly.
 *
 * The callback prints the TOW, WNc, Source (EventA or EventB) and Polarity (Rising Edge or Falling Edge) of the event.
 * It also prints the time of week of the event in the GNSS time scale, in seconds, with nanosecond resolution:
 *   TOW / 1000 + Offset - RxClkBias
 * (TOW is in milliseconds; Offset and RxClkBias are in seconds. See the ExtEvent block in the Firmware Reference Guide.)
 * RxClkBias is set to its Do-Not-Use value if the receiver has not computed a PVT solution in the last 10 minutes.
 *
 * By default, the event inputs react to a rising edge (setEventParameters: Low2High). PPS2 is aligned to the second
 * on its rising edge (Polarity Low2High). So, with PPS2 connected to EventA or EventB, the event times are whole seconds.
 *
 * Hardware:
 * This example needs a mosaic-G5 P3 or P6: the mosaic-X5 does not have a PPS2 output.
 * Connect the PPS2 output to the EVENTA or EVENTB input. Check the breakout's schematic for the pins. (Some breakouts have
 * links or jumpers for these signals.)
 *
 * Feel like supporting open source hardware?
 * Buy a board from SparkFun!
 * SparkFun Allband GNSS RTK Breakout - mosaic-G5 P3 (GPS-29208): https://www.sparkfun.com/sparkfun-allband-gnss-rtk-breakout-mosaic-g5-p3.html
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

// Callback: printEvent will be called when a new ExtEvent block arrives
static void printEvent(sbfCallbackDataCommon_t *sbfData)
{
    sbfMessage *msg = myGNSS.getSbfMessagePtr(sbfData);

    // getSbfMessageFieldCallback returns an sbfAnyType. This converts automatically to double,
    // or can be read as its true type: .U1, .U2, .U4, .I4, .F4, .F8 etc.

    uint32_t tow = myGNSS.getSbfMessageFieldCallback(msg, "TOW").U4;          // Time of week of the event: milliseconds
    uint16_t wnc = myGNSS.getSbfMessageFieldCallback(msg, "WNc").U2;          // Continuous week number
    uint8_t source = myGNSS.getSbfMessageFieldCallback(msg, "Source").U1;     // 1 = EventA, 2 = EventB
    uint8_t polarity = myGNSS.getSbfMessageFieldCallback(msg, "Polarity").U1; // 0 = rising edge, 1 = falling edge

    printf("TOW: %lu WNc: %u Source: %s Polarity: %s", (unsigned long)tow, wnc,
           (source == 1) ? "EventA" : ((source == 2) ? "EventB" : "Unknown"),
           (polarity == 0) ? "Rising Edge" : ((polarity == 1) ? "Falling Edge" : "Unknown"));

    float offset = myGNSS.getSbfMessageFieldCallback(msg, "Offset").F4;        // Event time offset with respect to TOW: s
    double rxClkBias = myGNSS.getSbfMessageFieldCallback(msg, "RxClkBias").F8; // Receiver clock bias: s

    // The time of week of the event in the GNSS time scale: TOW / 1000 + Offset - RxClkBias (seconds)
    if (rxClkBias < -1.0E10) // Do-Not-Use (-2E10): no PVT solution in the last 10 minutes
        printf(" Event time: N/A\r\n");
    else
        printf(" Event time: %.9f s\r\n", ((double)tow / 1000.0) + (double)offset - rxClkBias);
}

// Freeze, with a message
static void freeze(const char *message)
{
    printf("%s Freezing...\r\n", message);
    while (true)
        vTaskDelay(pdMS_TO_TICKS(1000));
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

    // Configure PPS2: one pulse per second, 100 ms pulse width. The empty arguments are left unchanged
    if (myGNSS.sendCommand("setPPS2Parameters, sec1, , , , , 100.0") != SEPT_REPLY_ACK)
        freeze("setPPS2Parameters failed! (PPS2 is only supported by the mosaic-G5)");

    // Add ExtEvent to an SBF Stream on our connection, "OnChange": each time an event is detected.
    // Call printEvent() each time an ExtEvent block arrives
    if (myGNSS.setAutoSBFcallbackPtr("ExtEvent", SEPT_INTERVAL_ONCHANGE, &printEvent) == false)
        freeze("setAutoSBFcallbackPtr failed!");

    printf("Waiting for events. Connect PPS2 to EVENTA or EVENTB\r\n");

    while (true)
    {
        myGNSS.checkSeptentrio(); // Check for the arrival of new data and process it.
        myGNSS.checkCallbacks();  // Check if any callbacks are waiting to be processed.

        // Give the other tasks (and the task watchdog) a chance to run. The UART driver buffers the incoming data while we wait
        vTaskDelay(pdMS_TO_TICKS(10));
    }
}
