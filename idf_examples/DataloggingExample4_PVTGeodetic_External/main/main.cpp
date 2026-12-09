/*
 * @date 2026
 * @copyright Copyright (c) 2026, SparkFun Electronics Inc. This project is released under the MIT License.
 *
 * SPDX-License-Identifier: MIT
 *
 * Logging the PVTGeodetic SBF block to an SD card connected to the microcontroller (external logging)
 * SparkFun Electronics
 *
 * ESP-IDF version of the Arduino example DataloggingExample4_PVTGeodetic_External.ino
 *
 * This example shows how to log the Septentrio mosaic PVTGeodetic block (block number 4007) to an SD card connected
 * to the microcontroller: "external" logging.
 *
 * logSBF("PVTGeodetic", SEPT_INTERVAL_SEC1) adds PVTGeodetic to an SBF Stream on our connection, and tells the
 * library to copy each complete PVTGeodetic block - header, data and CRC - into its file buffer (a ring buffer).
 * setFileBufferSize() sets the size of the file buffer: it must be called before begin(). The application extracts
 * the data from the file buffer with extractFileBufferData() and writes it to the SD card in blocks of 512 bytes.
 * The file is called PVT_GEO.SBF. It can be opened with Septentrio's RxTools (e.g. SBF Converter or SBF Analyzer).
 *
 * Before logging starts, the application polls the ReceiverTime block (getReceiverTime) until the UTC date and time are valid
 * and the receiver time is fully synchronized (SyncLevel bits 0-2 set). It then sets the ESP32 clock to UTC, so the log
 * file gets the correct (UTC) creation and modification times. The log file is only created after the clock is set.
 *
 * The log file is flushed to the SD card once a minute (see flushInterval), so a reset or power loss loses at most the
 * last minute of data - and the file size and modification time on the card stay up to date.
 *
 * Press any key to stop logging. Any data left in the file buffer is written to the card, and the file is closed.
 * Note: opening the serial monitor resets the ESP32. The application then starts again and overwrites the log file. So press a
 * key in the same serial monitor session to stop logging, before removing the SD card.
 *
 * Feel like supporting open source hardware?
 * Buy a board from SparkFun!
 * SparkFun Allband GNSS RTK Breakout - mosaic-G5 P3 (GPS-29208): https://www.sparkfun.com/sparkfun-allband-gnss-rtk-breakout-mosaic-g5-p3.html
 * SparkFun Triband GNSS RTK Breakout - mosaic-X5 (GPS-23088): https://www.sparkfun.com/sparkfun-triband-gnss-rtk-breakout-mosaic-x5.html
 * SparkFun Timing GNSS Breakout - mosaic-T (GPS-28731): https://www.sparkfun.com/sparkfun-timing-gnss-breakout-mosaic-t.html
 *
 * Hardware Connections: Connect a mosaic COM port to an ESP32 UART: GNSS TX to ESP32 RX; GNSS RX to ESP32 TX; GND
 * to GND The defaults suit the SparkFun Thing Plus - ESP32 WROOM (USB-C) (WRL-20168): UART1, RX GPIO16, TX GPIO17
 * Set the UART and GPIO pins with: idf.py menuconfig -> "Example Configuration" Connect a microSD card socket to
 * the ESP32 SPI pins. The defaults suit the microSD socket on the Thing Plus: MOSI GPIO23, MISO GPIO19, SCK GPIO18,
 * CS GPIO5. Set the SD card pins with: idf.py menuconfig -> "Example Configuration" Insert a FAT32-formatted
 * microSD card Build, flash and monitor with: idf.py -p PORT flash monitor
 */

#include <stdio.h>
#include <stdlib.h>   // setenv
#include <time.h>     // tzset
#include <unistd.h>   // fsync
#include <sys/time.h> // settimeofday
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_err.h"
#include "driver/uart.h"
#include "esp_timer.h"
#include "esp_vfs_fat.h"
#include "sdmmc_cmd.h"
#include "driver/sdspi_host.h"
#include "driver/spi_common.h"

#include "SparkFun_Septentrio_GNSS.h"

static SFE_SEPTENTRIO_GNSS myGNSS;

static const char *mountPoint = "/sdcard";
static const char *fileName = "/sdcard/PVT_GEO.SBF"; // FAT 8.3 file name

#define sdWriteSize 512      // Write data to the SD card in blocks of 512 bytes
#define flushInterval 60000000LL // Flush the log file to the SD card once per minute (microseconds)
#define fileBufferSize 16384 // Allocate 16KBytes of RAM for the library's file buffer
static uint8_t myBuffer[sdWriteSize]; // Use myBuffer to hold the data while we write it to SD card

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

    // Mount the SD card, using SPI
    printf("Initializing SD card...\r\n");

    esp_vfs_fat_sdmmc_mount_config_t mountConfig = {};
    mountConfig.format_if_mount_failed = false;
    mountConfig.max_files = 2;
    mountConfig.allocation_unit_size = 16 * 1024;

    sdmmc_host_t host = SDSPI_HOST_DEFAULT();

    spi_bus_config_t busConfig = {};
    busConfig.mosi_io_num = CONFIG_EXAMPLE_SD_MOSI_GPIO;
    busConfig.miso_io_num = CONFIG_EXAMPLE_SD_MISO_GPIO;
    busConfig.sclk_io_num = CONFIG_EXAMPLE_SD_SCK_GPIO;
    busConfig.quadwp_io_num = -1;
    busConfig.quadhd_io_num = -1;
    busConfig.max_transfer_sz = 4000;
    ESP_ERROR_CHECK(spi_bus_initialize((spi_host_device_t)host.slot, &busConfig, SDSPI_DEFAULT_DMA));

    sdspi_device_config_t slotConfig = SDSPI_DEVICE_CONFIG_DEFAULT();
    slotConfig.gpio_cs = (gpio_num_t)CONFIG_EXAMPLE_SD_CS_GPIO;
    slotConfig.host_id = (spi_host_device_t)host.slot;

    sdmmc_card_t *card;
    if (esp_vfs_fat_sdspi_mount(mountPoint, &host, &slotConfig, &mountConfig, &card) != ESP_OK)
    {
        printf("Card failed, or not present. Freezing...\r\n");
        while (true)
            vTaskDelay(pdMS_TO_TICKS(1000));
    }
    printf("SD card initialized.\r\n");

    myGNSS.setFileBufferSize(fileBufferSize); // setFileBufferSize must be called _before_ .begin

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

    // Poll the ReceiverTime block until the UTC date and time are valid, and the receiver time is fully synchronized.
    // getReceiverTime() returns true when the block arrives - at the receiver's next PVT epoch: up to one second
    printf("Waiting for valid UTC time from the GNSS...\r\n");
    while (true)
    {
        if ((myGNSS.getReceiverTime() == true) && myGNSS.getDateValid() && myGNSS.getTimeValid() &&
            ((myGNSS.getSyncLevel() & 0x07) == 0x07)) // SyncLevel bits 0-2 (WNSET, TOWSET, FINETIME): full synchronization
            break;
        printf("UTC time not yet valid. Retrying...\r\n");
        vTaskDelay(pdMS_TO_TICKS(1000));
    }

    printf("GNSS UTC time: %04d-%02d-%02d %02d:%02d:%02d\r\n", myGNSS.getYear(), myGNSS.getMonth(), myGNSS.getDay(),
           myGNSS.getHour(), myGNSS.getMinute(), myGNSS.getSecond());

    // Set the ESP32 clock to UTC, so the log file gets the correct creation and modification times.
    // The FAT file times are local time: setting TZ to UTC0 makes local time = UTC
    setenv("TZ", "UTC0", 1);
    tzset();
    struct timeval now = {(time_t)myGNSS.getUnixEpoch(), 0}; // Seconds since 1970-01-01 00:00:00 UTC
    settimeofday(&now, NULL);
    printf("ESP32 clock set to UTC\r\n");

    FILE *myFile = fopen(fileName, "w"); // Create the log file. An existing file is overwritten
    if (myFile == NULL)
    {
        printf("Failed to create the log file! Freezing...\r\n");
        while (true)
            vTaskDelay(pdMS_TO_TICKS(1000));
    }

    // Add PVTGeodetic to an SBF Stream on our connection, at an interval of one second.
    // Copy each PVTGeodetic block into the file buffer
    if (myGNSS.logSBF("PVTGeodetic", SEPT_INTERVAL_SEC1) == false)
    {
        printf("logSBF failed! Freezing...\r\n");
        while (true)
            vTaskDelay(pdMS_TO_TICKS(1000));
    }

    printf("Logging PVTGeodetic to the SD card (%s). Press any key to stop logging.\r\n", fileName);

    int64_t lastPrint = esp_timer_get_time(); // Record when the last print took place (microseconds)
    int64_t lastFlush = esp_timer_get_time(); // Record when the log file was last flushed (microseconds)
    unsigned long bytesWritten = 0;           // Count the bytes written to the SD card

    while (true)
    {
        myGNSS.checkSeptentrio(); // Check for the arrival of new data and process it.

        while (myGNSS.fileBufferAvailable() >= sdWriteSize) // Check to see if we have at least sdWriteSize waiting in the buffer
        {
            myGNSS.extractFileBufferData(myBuffer, sdWriteSize); // Extract exactly sdWriteSize bytes from the file buffer and put them into myBuffer

            fwrite(myBuffer, 1, sdWriteSize, myFile); // Write exactly sdWriteSize bytes from myBuffer to the log file on the SD card
            bytesWritten += sdWriteSize;

            myGNSS.checkSeptentrio(); // Check for the arrival of new data and process it.
        }

        if ((esp_timer_get_time() - lastFlush) >= flushInterval) // Flush the log file once per minute
        {
            fflush(myFile);         // Write the stdio buffer to the file system
            fsync(fileno(myFile)); // Write any cached data to the card, and update the file size and modification time
            printf("Log file flushed to the SD card\r\n");
            lastFlush = esp_timer_get_time(); // Update lastFlush
        }

        if ((esp_timer_get_time() - lastPrint) > 1000000) // Print the progress once per second
        {
            printf("Bytes written to SD: %lu Waiting in the file buffer: %u\r\n", bytesWritten, myGNSS.fileBufferAvailable());

            uint16_t maxBufferBytes = myGNSS.getMaxFileBufferAvail(); // Get how full the file buffer has been (not how full it is now)

            if (maxBufferBytes > ((fileBufferSize / 5) * 4)) // Warn the user if fileBufferSize was more than 80% full
                printf("Warning: the file buffer has been over 80%% full. Some data may have been lost.\r\n");

            lastPrint = esp_timer_get_time(); // Update lastPrint
        }

        if (keyPressed()) // Check if the user wants to stop logging
        {
            uint16_t remainingBytes = myGNSS.fileBufferAvailable(); // Check if there are any bytes remaining in the file buffer

            while (remainingBytes > 0) // While there is still data in the file buffer
            {
                uint16_t bytesToWrite = remainingBytes; // Write the remaining bytes to SD card sdWriteSize bytes at a time
                if (bytesToWrite > sdWriteSize)
                    bytesToWrite = sdWriteSize;

                myGNSS.extractFileBufferData(myBuffer, bytesToWrite); // Extract bytesToWrite bytes from the file buffer and put them into myBuffer

                fwrite(myBuffer, 1, bytesToWrite, myFile); // Write bytesToWrite bytes from myBuffer to the log file on the SD card
                bytesWritten += bytesToWrite;

                remainingBytes -= bytesToWrite; // Decrement remainingBytes
            }

            fclose(myFile); // Close the log file
            esp_vfs_fat_sdcard_unmount(mountPoint, card); // Unmount the card. It is now safe to remove it

            myGNSS.logSBF("PVTGeodetic", SEPT_INTERVAL_OFF, false); // Stop the PVTGeodetic output and logging

            printf("Logging stopped. %lu bytes written to %s. Freezing...\r\n", bytesWritten, fileName);
            while (true)
                vTaskDelay(pdMS_TO_TICKS(1000));
        }

        // Give the other tasks (and the task watchdog) a chance to run. The UART driver buffers the incoming data while we wait
        vTaskDelay(pdMS_TO_TICKS(10));
    }
}
