/*
 * @date 2026
 * @copyright Copyright (c) 2026, SparkFun Electronics Inc. This project is released under the MIT License.
 *
 * SPDX-License-Identifier: MIT
 *
 * NTRIP Client: get RTCM corrections from an NTRIP caster over WiFi, and push GGA using a callback
 * SparkFun Electronics
 *
 * ESP-IDF version of the Arduino example NTRIPExample1_NTRIPClient.ino
 *
 * This example shows how to obtain RTCM correction data from an NTRIP caster over WiFi, and push it to a Septentrio
 * mosaic module. It's confusing, but the ESP32 is acting as a 'client' to a 'caster'. In this case we will use
 * RTK2go. Enter your WiFi and caster credentials in main/secrets.h.
 *
 * The rover's location is sent to the caster every 10 seconds as an NMEA GGA sentence, from a callback. Some casters
 * (e.g. those providing Virtual Reference Station corrections) need the rover's location. RTK2go doesn't, but the
 * GGA does no harm.
 *
 * The PVTGeodetic Latitude, Longitude, Mode and HAccuracy are printed once per second, from a callback. Watch the
 * Mode go to RTK Float and then RTK Fixed as the corrections arrive. It's a fun thing to disconnect from the caster
 * and watch the accuracy degrade. Then connect again and watch it recover!
 *
 * The corrections are pushed to the same mosaic COM port, using pushRawData(). The COM ports' default input mode
 * ("auto") detects RTCM corrections automatically. Note: once corrections have been detected, the connection no
 * longer accepts commands - until the escape sequence (SSSSSSSSSS) is received. So we configure everything first,
 * and then connect to the caster. begin() sends the escape sequence, so the connection is restored when the code
 * restarts.
 *
 * For more information about NTRIP Clients and the differences between Rev1 and Rev2 of the protocol
 * please see: https://www.use-snip.com/kb/knowledge-base/ntrip-rev1-versus-rev2-formats/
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

//=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=

// Callback: pushGGA will be called when a new NMEA GGA sentence arrives.
// The NMEA types are inside the SparkFun_Septentrio_GNSS namespace. (The SparkFun u-blox GNSS v4 library uses the
// same names. The namespace allows both libraries to be used in the same application.)
static void pushGGA(SparkFun_Septentrio_GNSS::nmeaCallbackDataCommon_t *nmeaData)
{
    // Provide the caster with our current position as needed
    if ((ntripSocket >= 0) && (casterConnected == true) && (transmitLocation == true))
    {
        SparkFun_Septentrio_GNSS::nmeaMessage *msg = myGNSS.getNmeaMessagePtr(nmeaData);
        const char *gga = myGNSS.getNmeaMessageRawCallback(msg); // The complete sentence, null-terminated, without CR LF

        printf("Pushing GGA to server: %s\r\n", gga);

        // Push our current GGA sentence to caster
        send(ntripSocket, gga, strlen(gga), 0);
        send(ntripSocket, "\r\n", 2, 0);
    }
}

//=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=

static const double radToDeg = 57.29577951308232; // Convert radians to degrees

// Callback: printPVT will be called when a new PVTGeodetic block arrives
static void printPVT(sbfCallbackDataCommon_t *sbfData)
{
    sbfMessage *msg = myGNSS.getSbfMessagePtr(sbfData);

    uint8_t mode = myGNSS.getSbfMessageFieldCallback(msg, "Mode").U1;   // Bits 0-3 are the PVT mode
    uint8_t error = myGNSS.getSbfMessageFieldCallback(msg, "Error").U1; // 0 = no error

    if (((mode & 0x0F) != 0) && (error == 0)) // Check that a position solution is available
    {
        double latitude = myGNSS.getSbfMessageFieldCallback(msg, "Latitude");   // Radians
        double longitude = myGNSS.getSbfMessageFieldCallback(msg, "Longitude"); // Radians
        printf("Lat: %.7f  Long: %.7f", latitude * radToDeg, longitude * radToDeg); // Print in degrees
    }
    else
    {
        printf("No PVT solution. Error code: %u", error);
    }

    const char *modeName;
    switch (mode & 0x0F)
    {
    case 0:
        modeName = "No PVT";
        break;
    case 1:
        modeName = "Stand-Alone";
        break;
    case 2:
        modeName = "Differential";
        break;
    case 3:
        modeName = "Fixed location";
        break;
    case 4:
        modeName = "RTK Fixed";
        break;
    case 5:
        modeName = "RTK Float";
        break;
    case 6:
        modeName = "SBAS";
        break;
    case 7:
        modeName = "Moving-base RTK Fixed";
        break;
    case 8:
        modeName = "Moving-base RTK Float";
        break;
    case 10:
        modeName = "PPP";
        break;
    default:
        modeName = "UNKNOWN";
        break;
    }
    printf("  Mode: %u (%s)", mode & 0x0F, modeName); // Print the PVT mode

    uint16_t hAccuracy = myGNSS.getSbfMessageFieldCallback(msg, "HAccuracy").U2; // Horizontal accuracy (2DRMS): 0.01m
    if (hAccuracy == 65535) // Do-Not-Use value
        printf("  Horizontal Accuracy: unknown\r\n");
    else
        printf("  Horizontal Accuracy: %.2f (m)\r\n", (double)hAccuracy / 100.0);
}

//=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=

// Process the GNSS data and callbacks for ms milliseconds
static void gnssDelay(int64_t ms)
{
    int64_t start = millis();
    while ((millis() - start) < ms)
    {
        myGNSS.checkSeptentrio();
        myGNSS.checkCallbacks();
        vTaskDelay(pdMS_TO_TICKS(10));
    }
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
            myGNSS.checkSeptentrio(); // Keep processing the GNSS data while we wait
            myGNSS.checkCallbacks();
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

    // Add GGA to an NMEA Stream on our connection, every 10 seconds. Call pushGGA() each time one arrives
    bool success = myGNSS.setAutoNMEAcallbackPtr("GGA", SEPT_INTERVAL_SEC10, &pushGGA);

    // Add PVTGeodetic to an SBF Stream on our connection, every second. Call printPVT() each time one arrives
    success &= myGNSS.setAutoSBFcallbackPtr("PVTGeodetic", SEPT_INTERVAL_SEC1, &printPVT);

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
                gnssDelay(5000); // Keep processing the GNSS data while we wait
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
