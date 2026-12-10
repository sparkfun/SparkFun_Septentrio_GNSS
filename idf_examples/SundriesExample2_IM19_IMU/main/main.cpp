/*
 * @date 2026
 * @copyright Copyright (c) 2026, SparkFun Electronics Inc. This project is released under the MIT License.
 *
 * SPDX-License-Identifier: MIT
 *
 * Tilt compensation with the IM19 IMU on the SparkFun GNSS Flex Module - mosaic-G5 P3 with IM19
 * SparkFun Electronics
 *
 * ESP-IDF version of the Arduino example SundriesExample2_IM19_IMU.ino
 *
 * This example shows how to configure the IM19 IMU on a GNSS Flex Module (mosaic-G5 P3 with IM19), and print the
 * tilt-compensated position and attitude from the IM19's ASCII NAVI ($GPFMI) messages.
 *
 * It is based on NTRIPExample1_NTRIPClient: the IM19 needs RTK Fix, so the ESP32 gets RTCM corrections from an NTRIP
 * caster over WiFi and pushes them to the mosaic-G5. Enter your WiFi and caster credentials in main/secrets.h.
 *
 * The mosaic-G5 is configured to:
 *   Output NMEA GGA, RMC and GST on COM1 every 200 milliseconds (5Hz). On the Flex Module, COM1 TX also feeds the
 *   IM19 UART2 (GNSS input) - through the TXD.1 jumper, closed by default. The IM19 needs GGA, RMC and GST at 5Hz or
 *   more, with the "GP" talker ID: setNMEATalkerID, GP. Every 10 seconds, the GGA is also pushed to the caster.
 *   Use three extra digits in the NMEA latitude, longitude and altitude (millimeter-level RTK precision):
 *     setNMEAPrecision, 3
 *   Output a 1Hz PPS on PPS1 (connected to the IM19 1PPS), rising edge, 100ms wide:
 *     setPPSParameters, sec1, , , , , 100.0
 *   (The mosaic-G5 command for the first PPS output is setPPSParameters. setPPS2Parameters configures PPS2.)
 *
 * The IM19 UART1 is connected to the ESP32 UART2 (GPIO21 TX, GPIO22 RX) via the Flex Module TXD3 and RXD3 pins.
 * The IM19 is configured with AT commands at 115200 baud. Its replies ("OK" or "Error") are printed. Then its ASCII
 * NAVI message is enabled on UART1:
 *   $GPFMI,UTC,LAT,LON,HGT,ROLL,PITCH,YAW,HRMS,NSAT,AGE,NAVMOD,STATUS*CHECKSUM
 * checkIM19() reads the IM19 data and assembles it into lines. parseGPFMI() checks the checksum, prints UTC, LAT, LON,
 * HGT, ROLL, PITCH and YAW as delivered, and converts the hexadecimal STATUS into the NAVI status names
 * (e.g. "FInitOk+PPSReady+SyncReady+GnssConnect"). Set printIM19Diagnostics to false to hide the diagnostic messages.
 *
 * HEALTH WARNING: do not send AT+SYSTEM_RESET to the IM19 on the Flex Module. The IM19 ~RESET pin is connected to
 * the mosaic-G5 ~RESET: restarting the IM19 resets the mosaic too, which then loses its unsaved settings (including
 * the GGA, RMC and GST Stream the IM19 needs). See the comments where the IM19 is configured.
 *
 * The IM19 defaults (AT+LOAD_DEFAULT, read back with AT+READ_PARA=SYSTEM) are "Gnss Port: Physical Uart2" and
 * "Gnss Card: Oem" - what the Flex Module needs. AT+GNSS_PORT and AT+GNSS_CARD are sent anyway, to show the settings.
 * (The FMI IMU Software Integration Guide says AT+GNSS_PORT takes effect after a save and a restart. That only matters
 * if a different GNSS port has been saved previously: then power-cycle the board after this example has saved the
 * settings.) The default PPS edge is falling: AT+SET_PPS_EDGE=RISING matches the mosaic-G5 PPS1 (Low2High).
 * The settings are saved (AT+SAVE_ALL) by default. Set saveIM19Settings to false to skip the save.
 *
 * The IM19 needs RTK Fix, and time synchronization with the PPS (SyncReady), before it can initialize (FInitOk).
 * In the tilt survey work modes, rock the RTK pole back and forth to initialize - see the IM19 documentation.
 *
 * SparkFun GNSS Flex System documentation: https://docs.sparkfun.com/SparkFun_GNSS_Flex_System/
 *
 * Hardware Connections:
 * Connect the mosaic-G5 COM1 to an ESP32 UART: GNSS TX1 to ESP32 RX; GNSS RX1 to ESP32 TX; GND to GND
 * Connect the Flex Module TXD3 (IM19 UART1 TX) and RXD3 (IM19 UART1 RX) to a second ESP32 UART
 * The defaults suit the SparkFun Thing Plus - ESP32 WROOM (USB-C) (WRL-20168): GNSS on UART1, RX GPIO16, TX GPIO17;
 * IM19 on UART2, RX GPIO22 (to TXD3), TX GPIO21 (to RXD3). (GPIO21 and 22 are normally the Qwiic I2C pins)
 * Set the UARTs and GPIO pins with: idf.py menuconfig -> "Example Configuration"
 * Connect a GNSS antenna to the mosaic breakout and place it outdoors, with a clear view of the sky
 * Build, flash and monitor with: idf.py -p PORT flash monitor
 */

#include <stdio.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_err.h"
#include "driver/uart.h"
#include <string.h>
#include <errno.h>
#include "freertos/event_groups.h"
#include "esp_timer.h"
#include "esp_wifi.h"
#include "esp_event.h"
#include "esp_netif.h"
#include "nvs_flash.h"
#include "lwip/sockets.h"
#include "lwip/netdb.h"
#include "mbedtls/base64.h"

#include "SparkFun_Septentrio_GNSS.h"

#include "secrets.h"

static SFE_SEPTENTRIO_GNSS myGNSS;

//=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=

// Global variables

static int64_t lastReceivedRTCM_ms = 0;                   // 5 RTCM messages take approximately ~300ms to arrive at 115200bps
static const int64_t maxTimeBeforeHangup_ms = 10000; // If we fail to get a complete RTCM frame after 10s, then disconnect from caster

static bool transmitLocation = true; // By default we will transmit the unit's location via GGA sentence.

static int ntripSocket = -1;          // The socket connected to the NTRIP caster. -1 if not connected. This is global so pushGGA can see if we are connected.
static bool casterConnected = false; // true once the caster has replied '200 OK'. NTRIP Rev1: only send GGA after the caster has replied

static EventGroupHandle_t wifiEventGroup; // WiFi connection status
#define WIFI_CONNECTED_BIT BIT0

static int64_t millis(void) { return esp_timer_get_time() / 1000; } // Milliseconds since boot

static const uart_port_t im19Uart = (uart_port_t)CONFIG_EXAMPLE_IM19_UART_PORT_NUM; // The UART connected to the IM19 UART1

static const bool printIM19Diagnostics = true; // Set to false to hide the IM19 diagnostic messages
static const bool saveIM19Settings = true;     // Save the IM19 settings (AT+SAVE_ALL), so it keeps them after a power cycle

// The NAVI STATUS bits. See "Detailed of STATUS in NAVI message" in the FMI IMU Software Integration Guide
struct im19StatusBit
{
    uint32_t bit;
    const char *name;
};
static const im19StatusBit im19StatusBits[] = {
    {0x00000001, "Finit"},        // Filter uninitialized flag
    {0x00000002, "Ready"},        // Filter convergence completion flag
    {0x00000004, "Inaccurate"},   // Filter convergence is in process
    {0x00000008, "TiltReject"},   // Tilt angle over threshold
    {0x00000010, "GnssReject"},   // RTK data poor quality
    {0x00000020, "FReset"},       // Filter reset flag
    {0x00000040, "FixRlsStage1"}, // Installation angle estimation stage 1
    {0x00000080, "FixRlsStage2"}, // Installation angle estimation stage 2
    {0x00000100, "FixRlsStage3"}, // Installation angle estimation stage 3
    {0x00000200, "FixRlsStage4"}, // Installation angle estimation stage 4
    {0x00000400, "FixRlsOK"},     // Installation angle estimation complete
    {0x00002000, "Direction1"},   // Shake RTK pole to initialize direction 1
    {0x00004000, "Direction2"},   // Shake RTK pole to initialize direction 2
    {0x00010000, "GnssLost"},     // Invalid RTK data or RTK data missing
    {0x00020000, "FInitOk"},      // Filter initialization completed
    {0x00040000, "PPSReady"},     // PPS signal detected
    {0x00080000, "SyncReady"},    // Module time synchronized with PPS
    {0x00100000, "GnssConnect"},  // Serial connection with RTK established
};

#define im19LineLength 160                // The longest line we expect from the IM19. ($GPFMI is about 110 characters)
static char im19Line[im19LineLength + 1]; // The IM19 line being assembled
static size_t im19LineLen = 0;            // The length of the line in im19Line
static bool im19Discarding = false;       // true while discarding the rest of a line which was too long
static bool im19OKReceived = false; // Set by checkIM19 when the IM19 replies "OK"

static void checkIM19(void);

//=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=

// Callback: pushGGA will be called when a new NMEA GGA sentence arrives.
// The NMEA types are inside the SparkFun_Septentrio_GNSS namespace. (The SparkFun u-blox GNSS v4 library uses the
// same names. The namespace allows both libraries to be used in the same application.)
// GGA arrives every 200ms (for the IM19). Only print it, and push it to the caster, every 10 seconds
static void pushGGA(SparkFun_Septentrio_GNSS::nmeaCallbackDataCommon_t *nmeaData)
{
    static int64_t lastGGA_ms = 0;
    if ((lastGGA_ms != 0) && ((millis() - lastGGA_ms) < 10000))
        return;
    lastGGA_ms = millis();

    SparkFun_Septentrio_GNSS::nmeaMessage *msg = myGNSS.getNmeaMessagePtr(nmeaData);
    const char *gga = myGNSS.getNmeaMessageRawCallback(msg); // The complete sentence, null-terminated, without CR LF

    // Provide the caster with our current position as needed. GGA field 6 is the fix quality: 4 = RTK Fixed, 5 = RTK Float
    if ((ntripSocket >= 0) && (casterConnected == true) && (transmitLocation == true))
    {
        printf("Pushing GGA to server: %s\r\n", gga);

        // Push our current GGA sentence to caster
        send(ntripSocket, gga, strlen(gga), 0);
        send(ntripSocket, "\r\n", 2, 0);
    }
    else
        printf("GNSS GGA: %s\r\n", gga);
}

//=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=

//=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=

// Process the GNSS data, the GNSS callbacks and the IM19 data for ms milliseconds
static void gnssDelay(int64_t ms)
{
    int64_t start = millis();
    while ((millis() - start) < ms)
    {
        myGNSS.checkSeptentrio();
        myGNSS.checkCallbacks();
        checkIM19();
        vTaskDelay(pdMS_TO_TICKS(10));
    }
}

//=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=

// Parse an ASCII NAVI sentence. The sentence is modified: the commas and the '*' are replaced with null characters
// $GPFMI,UTC,LAT,LON,HGT,ROLL,PITCH,YAW,HRMS,NSAT,AGE,NAVMOD,STATUS*CHECKSUM
static void parseGPFMI(char *sentence)
{
    // Check the checksum: the exclusive-OR of the characters between the '$' and the '*'
    char *star = strchr(sentence, '*');
    if ((star == NULL) || (strlen(star) < 3))
    {
        if (printIM19Diagnostics)
            printf("IM19 diagnostic: no checksum: %s\r\n", sentence);
        return;
    }
    uint8_t checksum = 0;
    for (char *p = sentence + 1; p < star; p++)
        checksum ^= (uint8_t)*p;
    uint8_t expected = (uint8_t)strtoul(star + 1, NULL, 16);
    if (checksum != expected)
    {
        if (printIM19Diagnostics)
            printf("IM19 diagnostic: checksum error (calculated 0x%02X, received 0x%02X): %s\r\n", checksum, expected, sentence);
        return;
    }
    *star = 0; // Remove the checksum

    // Split the sentence into its fields
    const int numFields = 13; // $GPFMI plus 12 fields
    char *fields[numFields];
    int fieldCount = 0;
    char *p = sentence;
    while (fieldCount < numFields)
    {
        fields[fieldCount++] = p;
        p = strchr(p, ',');
        if (p == NULL)
            break;
        *p++ = 0; // Replace the comma with a null
    }
    if ((fieldCount != numFields) || (p != NULL))
    {
        if (printIM19Diagnostics)
            printf("IM19 diagnostic: expected %d fields, received %d\r\n", numFields,
                   (p == NULL) ? fieldCount : numFields + 1); // (numFields + 1 means "more than numFields")
        return;
    }

    // Print UTC, LAT, LON, HGT, ROLL, PITCH and YAW - as delivered
    printf("UTC: %s Lat: %s Lon: %s Hgt: %s Roll: %s Pitch: %s Yaw: %s", fields[1], fields[2], fields[3], fields[4],
           fields[5], fields[6], fields[7]);

    // Convert the STATUS from hexadecimal into the NAVI status names
    char *end;
    uint32_t status = strtoul(fields[12], &end, 16);
    printf(" Status: %s", fields[12]);
    if ((end == fields[12]) || (*end != 0))
    {
        printf(" (not hexadecimal!)\r\n");
        return;
    }
    printf(" (");
    bool first = true;
    uint32_t known = 0;
    for (const im19StatusBit &statusBit : im19StatusBits)
    {
        known |= statusBit.bit;
        if (status & statusBit.bit)
        {
            printf("%s%s", first ? "" : "+", statusBit.name);
            first = false;
        }
    }
    if (first)
        printf("None");
    if ((status & ~known) && printIM19Diagnostics) // Bits which are not in the Integration Guide table
        printf(" - unknown bits 0x%lX", (unsigned long)(status & ~known));
    printf(")\r\n");
}

//=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=

// Read the IM19 data and assemble it into lines. Lines end with CR and / or LF.
// $GPFMI lines are passed to parseGPFMI. Other lines (e.g. the "OK" or "Error" command replies) are printed
static void checkIM19(void)
{
    uint8_t chunk[64];
    int got;
    while ((got = uart_read_bytes(im19Uart, chunk, sizeof(chunk), 0)) > 0)
    {
        for (int i = 0; i < got; i++)
        {
            char c = (char)chunk[i];

            if ((c == '\r') || (c == '\n')) // End of line?
            {
                im19Discarding = false;
                if (im19LineLen > 0)
                {
                    im19Line[im19LineLen] = 0; // Null-terminate the line
                    if (strncmp(im19Line, "$GPFMI,", 7) == 0)
                        parseGPFMI(im19Line);
                    else
                    {
                        if (strcmp(im19Line, "OK") == 0)
                            im19OKReceived = true; // Used by sendIM19CommandUntilOK
                        printf("IM19: %s\r\n", im19Line);
                    }
                }
                im19LineLen = 0; // Start a new line
            }
            else if (c == '$') // A '$' always starts a new sentence
            {
                im19Discarding = false;
                if ((im19LineLen > 0) && printIM19Diagnostics)
                {
                    im19Line[im19LineLen] = 0;
                    printf("IM19 diagnostic: discarding a partial line: %s\r\n", im19Line);
                }
                im19Line[0] = c;
                im19LineLen = 1;
            }
            else if ((c >= ' ') && (c <= '~')) // Printable ASCII
            {
                if (im19Discarding)
                    continue; // Discard the rest of a line which was too long
                if (im19LineLen < im19LineLength)
                    im19Line[im19LineLen++] = c;
                else
                {
                    if (printIM19Diagnostics)
                        printf("IM19 diagnostic: line too long. Discarding it\r\n");
                    im19LineLen = 0;
                    im19Discarding = true;
                }
            }
            else if (printIM19Diagnostics) // Non-printable: e.g. a binary message, or noise on the line
                printf("IM19 diagnostic: ignoring non-printable byte 0x%02X\r\n", (uint8_t)c);
        }
    }
}

//=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=

// Send a command to the IM19, adding CR LF. Process the replies for waitMs milliseconds (printing them), then flush the
// UART buffer: discard any partial line and any bytes still waiting
static void sendIM19Command(const char *command, int64_t waitMs)
{
    printf("IM19 command: %s\r\n", command);
    uart_write_bytes(im19Uart, command, strlen(command));
    uart_write_bytes(im19Uart, "\r\n", 2);

    gnssDelay(waitMs); // Process (and print) the IM19 replies - and the GNSS data - while we wait

    // Flush the UART buffer
    size_t waiting = 0;
    uart_get_buffered_data_len(im19Uart, &waiting);
    size_t flushed = im19LineLen + waiting;
    im19LineLen = 0;
    uart_flush_input(im19Uart);
    if (printIM19Diagnostics && (flushed > 0))
        printf("IM19 diagnostic: flushed %u bytes\r\n", (unsigned)flushed);
}

// Send a command to the IM19, repeating it (up to attempts times) until the IM19 replies "OK"
static bool sendIM19CommandUntilOK(const char *command, int64_t waitMs, int attempts)
{
    for (int i = 0; i < attempts; i++)
    {
        im19OKReceived = false;
        sendIM19Command(command, waitMs);
        if (im19OKReceived)
            return true;
    }
    return false;
}

//=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=

// WiFi event handler: reconnect if the connection drops, and set WIFI_CONNECTED_BIT when we have an IP address
static void wifiEventHandler(void *arg, esp_event_base_t eventBase, int32_t eventId, void *eventData)
{
    if ((eventBase == WIFI_EVENT) && (eventId == WIFI_EVENT_STA_START))
    {
        esp_wifi_connect();
    }
    else if ((eventBase == WIFI_EVENT) && (eventId == WIFI_EVENT_STA_DISCONNECTED))
    {
        xEventGroupClearBits(wifiEventGroup, WIFI_CONNECTED_BIT);
        esp_wifi_connect(); // Keep trying
    }
    else if ((eventBase == IP_EVENT) && (eventId == IP_EVENT_STA_GOT_IP))
    {
        ip_event_got_ip_t *event = (ip_event_got_ip_t *)eventData;
        printf("WiFi connected with IP: " IPSTR "\r\n", IP2STR(&event->ip_info.ip));
        xEventGroupSetBits(wifiEventGroup, WIFI_CONNECTED_BIT);
    }
}

// Start the WiFi in station mode, using the credentials from secrets.h
static void wifiBegin(void)
{
    esp_err_t ret = nvs_flash_init(); // WiFi needs NVS
    if ((ret == ESP_ERR_NVS_NO_FREE_PAGES) || (ret == ESP_ERR_NVS_NEW_VERSION_FOUND))
    {
        ESP_ERROR_CHECK(nvs_flash_erase());
        ret = nvs_flash_init();
    }
    ESP_ERROR_CHECK(ret);

    wifiEventGroup = xEventGroupCreate();

    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());
    esp_netif_create_default_wifi_sta();

    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&cfg));

    ESP_ERROR_CHECK(esp_event_handler_instance_register(WIFI_EVENT, ESP_EVENT_ANY_ID, &wifiEventHandler, NULL, NULL));
    ESP_ERROR_CHECK(esp_event_handler_instance_register(IP_EVENT, IP_EVENT_STA_GOT_IP, &wifiEventHandler, NULL, NULL));

    wifi_config_t wifiConfig = {};
    // wifiConfig is zeroed. Copy the SSID (up to 32 characters) and the password (up to 64 characters)
    size_t len = strlen(ssid);
    if (len > sizeof(wifiConfig.sta.ssid))
        len = sizeof(wifiConfig.sta.ssid);
    memcpy(wifiConfig.sta.ssid, ssid, len);
    len = strlen(password);
    if (len > sizeof(wifiConfig.sta.password))
        len = sizeof(wifiConfig.sta.password);
    memcpy(wifiConfig.sta.password, password, len);
    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA));
    ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_STA, &wifiConfig));
    ESP_ERROR_CHECK(esp_wifi_start());
}

//=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=

static void closeConnection(void)
{
    casterConnected = false;
    if (ntripSocket >= 0)
    {
        close(ntripSocket);
        ntripSocket = -1;
    }
    printf("Disconnected!\r\n");
}

// Connect to the NTRIP caster. Return true if the connection is successful.
static bool beginClient(void)
{
    printf("Opening socket to %s\r\n", casterHost);

    // Look up the caster's address
    struct addrinfo hints = {};
    hints.ai_family = AF_INET;
    hints.ai_socktype = SOCK_STREAM;
    struct addrinfo *res = NULL;
    char portStr[8];
    snprintf(portStr, sizeof(portStr), "%u", casterPort);
    if ((getaddrinfo(casterHost, portStr, &hints, &res) != 0) || (res == NULL))
    {
        printf("Connection to caster failed: DNS lookup failed\r\n");
        return false;
    }

    ntripSocket = socket(res->ai_family, res->ai_socktype, 0);
    if (ntripSocket < 0)
    {
        printf("Connection to caster failed: could not create socket\r\n");
        freeaddrinfo(res);
        return false;
    }

    if (connect(ntripSocket, res->ai_addr, res->ai_addrlen) != 0) // Attempt connection
    {
        printf("Connection to caster failed\r\n");
        freeaddrinfo(res);
        closeConnection();
        return false;
    }
    freeaddrinfo(res);

    printf("Connected to %s : %u\r\n", casterHost, casterPort);

    printf("Requesting NTRIP Data from mount point %s\r\n", mountPoint);

    // Set up the credentials
    char credentials[256];
    if (strlen(casterUser) == 0)
    {
        snprintf(credentials, sizeof(credentials), "Accept: */*\r\nConnection: close\r\n");
    }
    else
    {
        // Pass base64 encoded user:pw
        char userCredentials[sizeof(casterUser) + sizeof(casterUserPW) + 1]; // The ':' takes up a spot
        snprintf(userCredentials, sizeof(userCredentials), "%s:%s", casterUser, casterUserPW);

        // Encode with mbedTLS
        unsigned char encodedCredentials[((sizeof(userCredentials) + 2) / 3) * 4 + 1];
        size_t encodedLength = 0;
        mbedtls_base64_encode(encodedCredentials, sizeof(encodedCredentials), &encodedLength,
                              (const unsigned char *)userCredentials, strlen(userCredentials));
        encodedCredentials[encodedLength] = 0;

        snprintf(credentials, sizeof(credentials), "Authorization: Basic %s\r\n", (const char *)encodedCredentials);
    }

    // Set up the server request (GET), including the credentials
    char serverRequest[512];
    snprintf(serverRequest, sizeof(serverRequest),
             "GET /%s HTTP/1.0\r\nUser-Agent: NTRIP SparkFun Septentrio Client v1.0\r\n%s\r\n",
             mountPoint, credentials);

    // Send the server request
    printf("Sending server request\r\n");
    send(ntripSocket, serverRequest, strlen(serverRequest), 0);

    // Wait up to 5 seconds for response
    int connectionResult = 0;
    char response[512];
    size_t responseSpot = 0;
    response[0] = '\0';
    int64_t startTime = millis();
    while ((millis() - startTime) < 5000)
    {
        int n = recv(ntripSocket, &response[responseSpot], sizeof(response) - 1 - responseSpot, MSG_DONTWAIT); // Read bytes from the caster and store them
        if (n > 0)
        {
            responseSpot += n;
            response[responseSpot] = '\0'; // NULL-terminate the response
            if (strstr(response, "\r\n") != NULL) // Wait for the complete status line
                break;
            if (responseSpot == sizeof(response) - 1) // Exit the loop if we get too much data
                break;
        }
        else if ((n == 0) || ((errno != EAGAIN) && (errno != EWOULDBLOCK))) // Connection closed, or an error
            break;
        else
        {
            myGNSS.checkSeptentrio(); // Keep processing the GNSS and IM19 data while we wait
            myGNSS.checkCallbacks();
            checkIM19();
            vTaskDelay(pdMS_TO_TICKS(10));
        }
    }

    if (responseSpot == 0)
    {
        printf("Caster timed out!\r\n");
        closeConnection();
        return false;
    }

    // Check reply
    // If the mount point is not available, the caster replies with its source table: "SOURCETABLE 200 OK"
    if (strncmp(response, "SOURCETABLE", 11) == 0)
    {
        printf("The caster sent its source table. Mount point %s is not available! Check the mount point name, and that its base is online.\r\n",
               mountPoint);
        connectionResult = 404;
    }
    else if (strstr(response, " 200 OK") != NULL) // Look for 'ICY 200 OK' (NTRIP Rev1) or 'HTTP/1.x 200 OK' (Rev2)
        connectionResult = 200;
    else if (strstr(response, "401") != NULL) // Look for '401 Unauthorized'
    {
        printf("Hey - your credentials look bad! Check your caster username and password.\r\n");
        connectionResult = 401;
    }

    // printf("Caster responded with: %s\r\n", response); // Uncomment this line to see the full response

    if (connectionResult != 200)
    {
        printf("Failed to connect to %s\r\n", casterHost);
        closeConnection();
        return false;
    }

    printf("Connected to: %s\r\n", casterHost);
    lastReceivedRTCM_ms = millis(); // Reset timeout
    casterConnected = true;

    return true;
} // /beginClient

//=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=

// Check for the arrival of any correction data. Push it to the GNSS.
// Return false if: the connection has dropped, or if we receive no data for maxTimeBeforeHangup_ms
static bool processConnection(void)
{
    static uint8_t rtcmData[512 * 4]; // Most incoming data is around 500 bytes but may be larger

    // Collect any available RTCM data
    int rtcmCount = recv(ntripSocket, rtcmData, sizeof(rtcmData), MSG_DONTWAIT);

    if (rtcmCount > 0)
    {
        lastReceivedRTCM_ms = millis();

        // Push RTCM to the GNSS module over the UART
        if (myGNSS.pushRawData(rtcmData, rtcmCount))
            printf("Pushed %d RTCM bytes to the mosaic\r\n", rtcmCount);
        else
            printf("FAILED to push %d RTCM bytes to the mosaic\r\n", rtcmCount);
    }
    else if ((rtcmCount == 0) || ((errno != EAGAIN) && (errno != EWOULDBLOCK)))
    {
        printf("Connection dropped!\r\n");
        return false; // Connection has dropped - return false
    }

    // Timeout if we don't have new data for maxTimeBeforeHangup_ms
    if ((millis() - lastReceivedRTCM_ms) > maxTimeBeforeHangup_ms)
    {
        printf("RTCM timeout!\r\n");
        return false; // Connection has timed out - return false
    }

    return true;
} // /processConnection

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

//=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=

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
    ESP_ERROR_CHECK(uart_driver_install(gnssUart, 4096, 4096, 0, NULL, 0)); // 4096 byte RX and TX buffers: the TX buffer holds the RTCM corrections
    ESP_ERROR_CHECK(uart_param_config(gnssUart, &uartConfig));
    ESP_ERROR_CHECK(uart_set_pin(gnssUart, CONFIG_EXAMPLE_UART_TX_GPIO, CONFIG_EXAMPLE_UART_RX_GPIO, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE));

    // Configure the IM19 UART. The IM19 UART1 defaults to 115200 baud
    uart_config_t im19Config = {};
    im19Config.baud_rate = 115200;
    im19Config.data_bits = UART_DATA_8_BITS;
    im19Config.parity = UART_PARITY_DISABLE;
    im19Config.stop_bits = UART_STOP_BITS_1;
    im19Config.flow_ctrl = UART_HW_FLOWCTRL_DISABLE;
    im19Config.source_clk = UART_SCLK_DEFAULT;
    ESP_ERROR_CHECK(uart_driver_install(im19Uart, 2048, 0, 0, NULL, 0)); // 2048 byte RX buffer, no TX buffer
    ESP_ERROR_CHECK(uart_param_config(im19Uart, &im19Config));
    ESP_ERROR_CHECK(uart_set_pin(im19Uart, CONFIG_EXAMPLE_IM19_UART_TX_GPIO, CONFIG_EXAMPLE_IM19_UART_RX_GPIO, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE));

    // Configure the IM19. sendIM19Command() sends each command, prints the IM19's reply, then flushes the UART buffer
    //
    // !!! HEALTH WARNING: DO NOT SEND AT+SYSTEM_RESET TO THE IM19 ON THE FLEX MODULE !!!
    // The IM19 ~RESET pin is connected to the mosaic-G5 ~RESET. When the IM19 restarts, it drives ~RESET low (for ~400us,
    // ~100ms after replying "OK" to AT+SYSTEM_RESET) and RESETS THE MOSAIC-G5 TOO. The mosaic then loses every setting
    // which was not saved to its boot configuration - including the GGA, RMC and GST Stream the IM19 needs - and the
    // IM19 stops receiving GNSS data. (Confirmed with a logic analyzer.) Any other IM19 restart - e.g. a watchdog reset -
    // will do the same.
    //
    // The IM19 does not need a restart here. AT+LOAD_DEFAULT gives "Gnss Port: Physical Uart2" and "Gnss Card: Oem"
    // (confirmed with AT+READ_PARA=SYSTEM) - what the Flex Module needs - and the other settings below take effect
    // immediately. (The Integration Guide says AT+GNSS_PORT needs a save and a restart. That only matters if a different
    // GNSS port has been saved previously: then power-cycle the board once, after AT+SAVE_ALL.)
    printf("Configuring the IM19...\r\n");
    // The IM19 takes ~2.5 seconds to start after power-on: repeat the first command until the IM19 replies "OK"
    if (sendIM19CommandUntilOK("AT+LOAD_DEFAULT", 500, 20) == false) // Load the default settings
        printf("The IM19 did not reply OK to AT+LOAD_DEFAULT. Please check the IM19 connections\r\n");
    sendIM19Command("AT+NAVI_OUTPUT=UART1,OFF", 100);    // Disable the binary NAVI message
    sendIM19Command("AT+MEMS_OUTPUT=UART1,OFF", 100);    // Disable the binary MEMS message
    sendIM19Command("AT+GNSS_PORT=PHYSICAL_UART2", 100); // The GNSS data arrives on UART2 (from mosaic-G5 COM1). (The default)
    sendIM19Command("AT+INSTALL_ANGLE=0,0,0", 100);     // The IMU installation angle. (Set this before the lever arm)
    sendIM19Command("AT+LEVER_ARM2=0,0,0", 100);        // The antenna phase center in the IMU frame (m)
    sendIM19Command("AT+CLUB_VECTOR=0,0,0", 100);       // The club vector: the pole length (m)
    sendIM19Command("AT+GNSS_CARD=OEM", 100);           // OEM GNSS: GPGGA, GPRMC and GPGST. (The default)
    sendIM19Command("AT+WORK_MODE=408", 100);           // Tilt mode 2: initialize by shaking the pole or by walking
    sendIM19Command("AT+HIGH_RATE=DISABLE", 100);       // NAVI output at the GNSS rate (5Hz)
    sendIM19Command("AT+SET_PPS_EDGE=RISING", 100);     // The mosaic-G5 PPS1 is Low2High: rising edge. (The default is falling)
    sendIM19Command("AT+AHRS=ENABLE", 100);             // Use the magnetic field to speed up the initialization
    sendIM19Command("AT+MAG_AUTO_SAVE=ENABLE", 100);    // Save the magnetic field parameters automatically
    if (saveIM19Settings)
        sendIM19Command("AT+SAVE_ALL", 1000);          // Save the settings to flash, so the IM19 keeps them after a power cycle
    // Enable the ASCII NAVI ($GPFMI) message on UART1. Repeat the command until the IM19 replies "OK"
    if (sendIM19CommandUntilOK("AT+NASC_OUTPUT=UART1,ON", 500, 20) == false)
        printf("The IM19 did not reply OK to AT+NASC_OUTPUT. Please check the IM19 connections\r\n");
    printf("IM19 configured\r\n");

    //=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=

    // myGNSS.enableDebugging(SparkFun_Septentrio_GNSS::sfeStdout); // Uncomment this line to enable helpful debug messages on the console

    while (myGNSS.begin(gnssUart) == false) // Connect to the mosaic module using the UART
    {
        printf("Septentrio GNSS not detected. Retrying...\r\n");
        vTaskDelay(pdMS_TO_TICKS(1000));
    }

    printf("Connected on %s\r\n", myGNSS.getConnectionDescriptor());
    if (strcmp(myGNSS.getConnectionDescriptor(), "COM1") != 0)
        printf("Warning: the IM19 gets its GNSS data from COM1. Please connect the ESP32 to COM1\r\n");

    // The receiver keeps its SBF and NMEA Stream settings when the ESP32 restarts. Remove any Streams left on this
    // connection by a previous example, so we start from a clean slate.
    // Comment this line out if you have set up Streams on this connection which you want to keep.
    myGNSS.clearStreams();

    // Make sure the receiver is in Rover mode, and can use RTK corrections. (This is the receiver default)
    myGNSS.setPVTMode("Rover", "all");

    // Use the GP1 and GP2 LEDs as status indicators. GP1 (PVTLED) lights when a position (PVT) is available.
    // GP2 (RTKLED) is off when not in RTK mode, blinks in RTK Float and is solid in RTK Fixed.
    // "p" means the LED lights when the pin is high.
    // Note: setGPIO1Mode and setGPIO2Mode are mosaic-G5 commands. The mosaic-X5 does not support them: its GPLED and
    // GPLED2 pins can be set with setLEDMode instead - e.g. "setLEDMode, PVTLED, RTKLED".
    if ((myGNSS.sendCommand("setGPIO1Mode, GPO, pPVTLED") != SEPT_REPLY_ACK) ||
        (myGNSS.sendCommand("setGPIO2Mode, GPO, pRTKLED") != SEPT_REPLY_ACK))
        printf("Could not set the GP1 / GP2 LED modes. (These commands are only supported by the mosaic-G5)\r\n");

    // The IM19 needs GPGGA, GPRMC and GPGST: use the "GP" talker ID, not "GN" (the "auto" talker uses GN for multi-GNSS)
    bool success = (myGNSS.sendCommand("setNMEATalkerID, GP") == SEPT_REPLY_ACK);

    // Increase the NMEA precision: NrExtraDigits = 3 extra digits in the latitude, longitude and altitude
    // (The default - 0 - gives centimeter-level resolution. The longer sentences can exceed the NMEA limit of 82 characters)
    success &= (myGNSS.sendCommand("setNMEAPrecision, 3") == SEPT_REPLY_ACK);

    // Add GGA, RMC and GST to an NMEA Stream on our connection (COM1), every 200ms (5Hz). COM1 TX also feeds the IM19.
    // Call pushGGA() each time a GGA arrives
    success &= myGNSS.setAutoNMEAcallbackPtr("GGA", SEPT_INTERVAL_MSEC200, &pushGGA);
    success &= myGNSS.setAutoNMEA("RMC", SEPT_INTERVAL_MSEC200);
    success &= myGNSS.setAutoNMEA("GST", SEPT_INTERVAL_MSEC200);

    // Configure PPS1 (connected to the IM19 1PPS): one pulse per second, 100ms wide. The empty arguments are left
    // unchanged: the default polarity is Low2High - a rising edge, matching AT+SET_PPS_EDGE=RISING below
    success &= (myGNSS.sendCommand("setPPSParameters, sec1, , , , , 100.0") == SEPT_REPLY_ACK);

    if (success == false)
    {
        printf("GNSS configuration failed! Freezing...\r\n");
        while (true)
            vTaskDelay(pdMS_TO_TICKS(1000));
    }


    //=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=

    printf("Connecting to local WiFi\r\n");
    wifiBegin();
    while ((xEventGroupGetBits(wifiEventGroup) & WIFI_CONNECTED_BIT) == 0) // Wait for the connection, processing the GNSS data while we wait
        gnssDelay(100);

    //=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=

    while (keyPressed()) // Empty the console buffer
        ;

    enum states // Use a 'state machine' to open and close the connection
    {
        open_connection,
        push_data_and_wait_for_keypress,
        close_connection,
        waiting_for_keypress
    };
    states state = open_connection;

    while (true)
    {
        myGNSS.checkSeptentrio(); // Check for the arrival of new GNSS data and process it.
        myGNSS.checkCallbacks();  // Check if any GNSS callbacks are waiting to be processed.
        checkIM19();              // Check for the arrival of new IM19 data and process it.

        //=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=

        switch (state)
        {
        case open_connection:
            printf("Connecting to the NTRIP caster...\r\n");
            if (beginClient()) // Try to open the connection to the caster
            {
                printf("Connected to the NTRIP caster! Press any key to disconnect...\r\n");
                state = push_data_and_wait_for_keypress; // Move on
            }
            else
            {
                printf("Could not connect to the caster. Trying again in 5 seconds.\r\n");
                gnssDelay(5000); // Keep processing the GNSS and IM19 data while we wait
            }
            break;

            //=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=

        case push_data_and_wait_for_keypress:
            // If the connection has dropped or timed out, or if the user has pressed a key
            if ((processConnection() == false) || (keyPressed()))
            {
                state = close_connection; // Move on
            }
            break;

            //=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=

        case close_connection:
            printf("Closing the connection to the NTRIP caster...\r\n");
            closeConnection();
            printf("Press any key to reconnect...\r\n");
            state = waiting_for_keypress; // Move on
            break;

            //=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=

        case waiting_for_keypress:
            // If the user has pressed a key
            if (keyPressed())
                state = open_connection; // Move on
            break;
        }

        // Give the other tasks (and the task watchdog) a chance to run. The UART driver buffers the incoming data while we wait
        vTaskDelay(pdMS_TO_TICKS(10));
    }
}
