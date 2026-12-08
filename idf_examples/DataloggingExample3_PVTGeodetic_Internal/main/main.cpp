/*
 * @date 2026
 * @copyright Copyright (c) 2026, SparkFun Electronics Inc. This project is released under the MIT License.
 *
 * SPDX-License-Identifier: MIT
 *
 * Logging the PVTGeodetic SBF block to the mosaic's own SD card (internal logging)
 * SparkFun Electronics
 *
 * ESP-IDF version of the Arduino example DataloggingExample3_PVTGeodetic_Internal.ino
 *
 * This example shows how to log the Septentrio mosaic PVTGeodetic block (block number 4007) to the SD card
 * connected to the mosaic module itself: the "internal" disk, DSK1. The data does not pass through the
 * microcontroller.
 *
 * logSBF("PVTGeodetic", SEPT_INTERVAL_SEC1, true, SEPT_LOG_INTERNAL) adds PVTGeodetic to an SBF Stream whose
 * connection descriptor (Cd) is DSK1. setInternalLogFileNaming("FileName", "pvt_log") sets the log file name: the
 * SBF blocks are written to pvt_log.sbf. startInternalLogging() enables SBF output to DSK1.
 *
 * pvt_log.sbf can be opened with Septentrio's RxTools (e.g. SBF Converter or SBF Analyzer).
 *
 * While logging, the example polls the DiskStatus block (block number 4059) once per second and prints the disk
 * status and usage. "writing" (the DISK_ACTIVITY bit) shows that data is being written to the disk once per second.
 * Press any key to stop logging.
 *
 * The SparkFun mosaic-X5 and mosaic-T breakouts have a microSD socket. The SparkFun mosaic-G5 P3 breakout has an SD
 * socket. The card must be formatted FAT32.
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
 * Insert a FAT32-formatted SD card into the SD socket on the mosaic breakout
 * Build, flash and monitor with: idf.py -p PORT flash monitor
 */

#include <stdio.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_err.h"
#include "driver/uart.h"

#include "SparkFun_Septentrio_GNSS.h"

static SFE_SEPTENTRIO_GNSS myGNSS;

// Return true if a key has been pressed on the console. (The console stdin is non-blocking: fgetc returns EOF if no key is waiting)
static bool keyPressed(void)
{
    int c = fgetc(stdin);
    if (c == EOF)
    {
        clearerr(stdin);
        return false;
    }
    vTaskDelay(pdMS_TO_TICKS(100)); // Wait for any more keystrokes to arrive
    while (fgetc(stdin) != EOF) // Empty the buffer
        ;
    clearerr(stdin);
    return true;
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

    // The receiver keeps its DSK1 Streams too. Remove any left by a previous run of this example.
    // Comment this line out if you have set up internal logging Streams which you want to keep.
    myGNSS.clearStreams("DSK1");

    // Make sure the disk is mounted. (It is mounted automatically when the receiver starts, if a card is present)
    myGNSS.sendCommand("exeManageDisk, DSK1, Mount");

    // Log to a file called pvt_log.sbf. Other options: "Incremental" naming, or IGS naming - see the Reference Guide
    bool success = myGNSS.setInternalLogFileNaming("FileName", "pvt_log");

    // Add PVTGeodetic to a DSK1 SBF Stream, at an interval of one second
    success &= myGNSS.logSBF("PVTGeodetic", SEPT_INTERVAL_SEC1, true, SEPT_LOG_INTERNAL);

    // Start logging: enable SBF output to DSK1
    success &= myGNSS.startInternalLogging(true, false); // sbf = true, nmea = false

    if (success == false)
    {
        printf("Internal logging configuration failed! Freezing...\r\n");
        while (true)
            vTaskDelay(pdMS_TO_TICKS(1000));
    }

    printf("Logging PVTGeodetic to DSK1. Press any key to stop logging.\r\n");

    while (true)
    {
        // Poll the DiskStatus block. The receiver replies at its next PVT epoch, so this prints once per second
        if (myGNSS.getSBF("DiskStatus") == true)
        {
            // DiskStatus contains one DiskData sub-block for each disk
            uint16_t numDisks = myGNSS.getSBFsubBlockCount("DiskStatus");
            if (numDisks == 0)
                printf("No disk detected! Is the card inserted?\r\n");

            for (uint16_t disk = 0; disk < numDisks; disk++)
            {
                sbfAnyType status, usageMSB, usageLSB, size, error;
                myGNSS.getSBFsubBlockField("DiskStatus", disk, "Status", &status);
                myGNSS.getSBFsubBlockField("DiskStatus", disk, "DiskUsageMSB", &usageMSB);
                myGNSS.getSBFsubBlockField("DiskStatus", disk, "DiskUsageLSB", &usageLSB);
                myGNSS.getSBFsubBlockField("DiskStatus", disk, "DiskSize", &size);
                myGNSS.getSBFsubBlockField("DiskStatus", disk, "Error", &error);

                printf("DSK%u: %s%s%s%s", disk + 1,
                       (status.U1 & 0x01) ? "mounted" : "not mounted", // Bit 0: DISK_MOUNTED
                       (status.U1 & 0x04) ? ", writing" : "",          // Bit 2: DISK_ACTIVITY - set for one second each time data is written to the disk
                       (status.U1 & 0x08) ? ", file open" : "",        // Bit 3: LOGGING_ENABLED - set while a file is open. (The file may be closed between writes)
                       (status.U1 & 0x02) ? ", FULL" : "");            // Bit 1: DISK_FULL

                if (!((usageMSB.U2 == 65535) && (usageLSB.U4 == 4294967295UL))) // Check the usage is valid
                {
                    double usage = ((double)usageMSB.U2 * 4294967296.0) + (double)usageLSB.U4; // Bytes
                    printf(". Used: %.3f of %lu MB", usage / 1048576.0, (unsigned long)size.U4);    // Print in megabytes
                }

                if (error.U1 != 0)
                    printf(". Error: %u", error.U1);

                printf("\r\n");
            }
        }

        if (keyPressed()) // Check if the user wants to stop logging
        {
            myGNSS.stopInternalLogging(); // Stop logging: disable SBF and NMEA output to DSK1
            myGNSS.logSBF("PVTGeodetic", SEPT_INTERVAL_OFF, false, SEPT_LOG_INTERNAL); // Remove PVTGeodetic from the DSK1 Stream
            printf("Logging stopped. Freezing...\r\n");
            while (true)
                vTaskDelay(pdMS_TO_TICKS(1000));
        }
    }
}
