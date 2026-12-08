/*
 * @date 2026
 * @copyright Copyright (c) 2026, SparkFun Electronics Inc. This project is released under the MIT License.
 *
 * SPDX-License-Identifier: MIT
 *
 * Reading the AttEuler SBF block (dual-antenna attitude) using a callback
 * SparkFun Electronics
 * ESP-IDF version of the Arduino example CallbackExample4_DualAntenna.ino
 *
 * This example shows how to configure a dual-antenna Septentrio mosaic-G5 P6 for GNSS attitude (heading, pitch and
 * roll) and read the AttEuler block (block number 5938) in a callback.
 *
 * The receiver is configured with:
 *   setFrontendMode, DualAnt               Use both antenna inputs (Main and Aux1)
 *   setAttitudeOffset, 0.0, 0.0            Set the heading and pitch offsets to zero
 *   setGNSSAttitude, MultiAntenna, Fixed   Compute the attitude from the Main-Aux1 baseline, using fixed ambiguities
 *
 * The frontend mode only takes effect after a reset, and only if it is stored in the boot configuration. So, if the
 * receiver is not already in DualAnt mode, the example sets it, copies the current configuration to the boot
 * configuration (exeCopyConfigFile, Current, Boot) and resets the receiver. This happens once: the receiver then
 * boots in DualAnt mode. Note: the whole current configuration is copied to the boot configuration, not just the
 * frontend mode. Set changeFrontendMode to false if you do not want this.
 *
 * setAutoSBFcallbackPtr("AttEuler", attitudeInterval, &printAttitude) adds AttEuler to an SBF Stream on our
 * connection, and tells the library to call printAttitude() each time the block arrives. Call checkSeptentrio() and
 * checkCallbacks() regularly. attitudeInterval defaults to one second. AttEuler supports "Flex Rate", so any interval
 * can be used. Note: SEPT_INTERVAL_ONCHANGE outputs AttEuler at the receiver's default PVT rate, which depends on its
 * permissions - 100 Hz on the mosaic-G5 P6. That is too fast to print at 115200 baud.
 *
 * The callback prints the TOW, WNc, Mode, Info, Heading, Pitch and Roll. Roll is only available with three antennas:
 * it is zero in Modes 1 and 2.
 *
 * The Heading is the bearing of the Aux1 antenna from the Main antenna (clockwise from North); the Pitch is positive
 * when Aux1 is higher than Main (minus the attitude offsets). See Appendix A of the Firmware Reference Guide.
 *
 * The example also adds the AuxAntPositions block (block number 5942), at the same interval. A second callback,
 * printBaseline(), prints the position of Aux1 relative to Main - DeltaEast, DeltaNorth and DeltaUp, in metres - and
 * the baseline length: sqrt(DeltaEast^2 + DeltaNorth^2 + DeltaUp^2). AuxAntPositions contains one sub-block per
 * auxiliary antenna: the fields are read with getSbfMessageSubBlockFieldCallback().
 *
 * Antenna setup (see "How To..." in the Firmware Reference Guide): by default, the Main and Aux1 antennas are
 * aligned with the longitudinal axis of the vehicle, with Main behind Aux1. Use cables of approximately the same
 * length and keep the antennas at the same height. If the baseline is perpendicular to the vehicle, change the
 * heading offset to 90 (Aux1 on the right of Main) or -90 (Aux1 on the left).
 *
 * Hardware:
 * This example needs a dual-antenna Septentrio mosaic-G5 P6, and two GNSS antennas
 *
 * Hardware Connections:
 * Connect a mosaic COM port to an ESP32 UART: GNSS TX to ESP32 RX; GNSS RX to ESP32 TX; GND to GND
 * The defaults suit the SparkFun Thing Plus - ESP32 WROOM (USB-C) (WRL-20168): UART1, RX GPIO16, TX GPIO17
 * Set the UART and GPIO pins with: idf.py menuconfig -> "Example Configuration"
 * Build, flash and monitor with: idf.py -p PORT flash monitor
 */

#include <stdio.h>
#include <string.h>
#include <math.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_err.h"
#include "driver/uart.h"

#include "SparkFun_Septentrio_GNSS.h"

static SFE_SEPTENTRIO_GNSS myGNSS;

// The AttEuler output interval. Change this if required (e.g. SEPT_INTERVAL_MSEC100 for 10 Hz).
// SEPT_INTERVAL_ONCHANGE would output AttEuler at the receiver's default PVT rate: 100 Hz on the mosaic-G5 P6
static const sept_interval_e attitudeInterval = SEPT_INTERVAL_SEC1;

// Set this to false if you do not want the example to change the frontend mode, save the configuration to the boot
// configuration and reset the receiver
static const bool changeFrontendMode = true;

// The AttEuler Mode, as text
static const char *attitudeModeText(uint16_t mode)
{
    switch (mode)
    {
    case 0:
        return "No attitude";
    case 1:
        return "Heading and pitch (Float)";
    case 2:
        return "Heading, Pitch (Fixed)";
    case 3:
        return "Heading, Pitch, Roll (Float)";
    case 4:
        return "Heading, Pitch, Roll (Fixed)";
    default:
        return "Unknown";
    }
}

// Print an angle, or "N/A" if it is the Do-Not-Use value (-2E10)
static void printAngle(const char *name, float angle)
{
    if (angle < -1.0E10f)
        printf("%sN/A", name);
    else
        printf("%s%.2f", name, (double)angle);
}

// Callback: printBaseline will be called when a new AuxAntPositions block arrives
static void printBaseline(sbfCallbackDataCommon_t *sbfData)
{
    sbfMessage *msg = myGNSS.getSbfMessagePtr(sbfData);

    // AuxAntPositions contains one sub-block for each auxiliary antenna. The mosaic-G5 P6 has one: Aux1
    for (uint16_t i = 0; i < myGNSS.getSbfMessageSubBlockCountCallback(msg); i++)
    {
        uint8_t auxAntID = myGNSS.getSbfMessageSubBlockFieldCallback(msg, i, "AuxAntID").U1; // 1 = Aux1

        // If Error is not 0, the positions are all set to their Do-Not-Use value
        uint8_t error = myGNSS.getSbfMessageSubBlockFieldCallback(msg, i, "Error").U1; // 0 = no error; 1 = not enough measurements
        if (error != 0)
        {
            printf("Aux%u baseline: N/A. Error code: %u\r\n", auxAntID, error);
            continue;
        }

        double east = myGNSS.getSbfMessageSubBlockFieldCallback(msg, i, "DeltaEast");   // Position relative to Main: m
        double north = myGNSS.getSbfMessageSubBlockFieldCallback(msg, i, "DeltaNorth"); // m
        double up = myGNSS.getSbfMessageSubBlockFieldCallback(msg, i, "DeltaUp");       // m
        double length = sqrt((east * east) + (north * north) + (up * up));              // Baseline length: m

        uint8_t ambiguity = myGNSS.getSbfMessageSubBlockFieldCallback(msg, i, "AmbiguityType").U1; // 0 = Fixed; 1 = Float
        printf("Aux%u baseline: %.3f m  DeltaEast: %.3f DeltaNorth: %.3f DeltaUp: %.3f (%s)\r\n",
               auxAntID, length, east, north, up, (ambiguity == 0) ? "Fixed" : "Float");
    }
}

// Callback: printAttitude will be called when a new AttEuler block arrives
static void printAttitude(sbfCallbackDataCommon_t *sbfData)
{
    sbfMessage *msg = myGNSS.getSbfMessagePtr(sbfData);

    // getSbfMessageFieldCallback returns an sbfAnyType. This converts automatically to double,
    // or can be read as its true type: .U1, .U2, .U4, .I4, .F4, .F8 etc.

    uint32_t tow = myGNSS.getSbfMessageFieldCallback(msg, "TOW").U4;  // Time of week: milliseconds
    uint16_t wnc = myGNSS.getSbfMessageFieldCallback(msg, "WNc").U2;  // Continuous week number
    uint16_t mode = myGNSS.getSbfMessageFieldCallback(msg, "Mode").U2; // Attitude mode: 0 to 4
    uint8_t info = myGNSS.getSbfMessageFieldCallback(msg, "Info").U1;  // Bits 0-1: attitude source. 1 = multiple antennas
    printf("TOW: %lu WNc: %u Mode: %u (%s) Info: %u", (unsigned long)tow, wnc, mode, attitudeModeText(mode), info);

    printAngle(" Heading: ", myGNSS.getSbfMessageFieldCallback(msg, "Heading").F4); // Degrees
    printAngle(" Pitch: ", myGNSS.getSbfMessageFieldCallback(msg, "Pitch").F4);     // Degrees
    printAngle(" Roll: ", myGNSS.getSbfMessageFieldCallback(msg, "Roll").F4);       // Degrees
    printf("\r\n");
}

// Freeze, with a message
static void freeze(const char *message)
{
    printf("%s Freezing...\r\n", message);
    while (true)
        vTaskDelay(pdMS_TO_TICKS(1000));
}

// Connect to the mosaic module using the UART
static void connectGNSS(uart_port_t gnssUart)
{
    while (myGNSS.begin(gnssUart) == false)
    {
        printf("Septentrio GNSS not detected. Retrying...\r\n");
        vTaskDelay(pdMS_TO_TICKS(1000));
    }

    printf("Connected on %s\r\n", myGNSS.getConnectionDescriptor());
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

    connectGNSS(gnssUart);

    // The receiver keeps its SBF and NMEA Stream settings when the ESP32 restarts. Remove any Streams left on this
    // connection by a previous example, so we start from a clean slate.
    // Comment this line out if you have set up Streams on this connection which you want to keep.
    myGNSS.clearStreams();

    // Check the frontend mode. getFrontendMode replies with e.g. "FrontendMode, DualAnt"
    if ((myGNSS.sendCommand("getFrontendMode") == SEPT_REPLY_ACK) && (strstr(myGNSS.getCommandReply(), "DualAnt") == nullptr))
    {
        if (changeFrontendMode == false)
            freeze("The receiver is not in DualAnt frontend mode. Set changeFrontendMode to true.");

        // Select DualAnt mode. This only takes effect after a reset, and only if it is in the boot configuration
        if (myGNSS.sendCommand("setFrontendMode, DualAnt") != SEPT_REPLY_ACK)
            freeze("setFrontendMode failed! Does this receiver support two antennas?");

        printf("Saving the configuration to the boot configuration, and resetting the receiver...\r\n");
        myGNSS.sendCommand("exeCopyConfigFile, Current, Boot"); // Copy the current configuration to the boot configuration
        myGNSS.sendCommand("exeResetReceiver, Hard, none");      // Hard reset: the receiver restarts with the boot configuration
        vTaskDelay(pdMS_TO_TICKS(10000));                        // Give the receiver time to restart
        connectGNSS(gnssUart);
    }

    // Set the attitude offsets (heading, pitch) to zero
    bool success = (myGNSS.sendCommand("setAttitudeOffset, 0.0, 0.0") == SEPT_REPLY_ACK);

    // Compute the attitude from the Main-Aux1 baseline, using fixed ambiguities
    success &= (myGNSS.sendCommand("setGNSSAttitude, MultiAntenna, Fixed") == SEPT_REPLY_ACK);

    if (success == false)
        freeze("Attitude configuration failed! Does this receiver support two antennas?");

    // Add AttEuler to an SBF Stream on our connection, at attitudeInterval (default: once per second).
    // Call printAttitude() each time an AttEuler block arrives
    success = myGNSS.setAutoSBFcallbackPtr("AttEuler", attitudeInterval, &printAttitude);

    // Add AuxAntPositions at the same interval. Call printBaseline() each time an AuxAntPositions block arrives
    success &= myGNSS.setAutoSBFcallbackPtr("AuxAntPositions", attitudeInterval, &printBaseline);

    if (success == false)
        freeze("setAutoSBFcallbackPtr failed!");

    while (true)
    {
        myGNSS.checkSeptentrio(); // Check for the arrival of new data and process it.
        myGNSS.checkCallbacks();  // Check if any callbacks are waiting to be processed.

        // Give the other tasks (and the task watchdog) a chance to run. The UART driver buffers the incoming data while we wait
        vTaskDelay(pdMS_TO_TICKS(10));
    }
}
