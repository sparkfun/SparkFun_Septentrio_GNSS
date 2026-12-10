/*
 * @date 2026
 * @copyright Copyright (c) 2026, SparkFun Electronics Inc. This project is released under the MIT License.
 *
 * SPDX-License-Identifier: MIT
 *
 * Tilt compensation with the IM19 IMU on the SparkFun GNSS Flex Module - mosaic-G5 P3 with IM19
 * SparkFun Electronics
 *
 * This example shows how to configure the IM19 IMU on a GNSS Flex Module (mosaic-G5 P3 with IM19), and print the
 * tilt-compensated position and attitude from the IM19's ASCII NAVI ($GPFMI) messages.
 *
 * It is based on NTRIPExample1_NTRIPClient: the IM19 needs RTK Fix, so the ESP32 gets RTCM corrections from an NTRIP
 * caster over WiFi and pushes them to the mosaic-G5. Enter your WiFi and caster credentials in secrets.h.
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
 * The IM19 UART1 is connected to the ESP32 Serial2 (GPIO21 TX, GPIO22 RX) via the Flex Module TXD3 and RXD3 pins.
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
 * This example needs an ESP32 with three UARTs (e.g. ESP32, ESP32-S3): it uses the ESP32 WiFi and base64 libraries,
 * Serial1 for the GNSS and Serial2 for the IM19.
 *
 * SparkFun GNSS Flex System documentation: https://docs.sparkfun.com/SparkFun_GNSS_Flex_System/
 *
 * Hardware Connections:
 * This example is written for the SparkFun Thing Plus - ESP32 WROOM (USB-C) (WRL-20168):
 * https://www.sparkfun.com/sparkfun-thing-plus-esp32-wroom-usb-c.html
 * Connect the mosaic-G5 COM1 to the Thing Plus UART: GNSS TX1 to Thing Plus RX (GPIO16); GNSS RX1 to Thing Plus TX (GPIO17)
 * Connect the Flex Module TXD3 (IM19 UART1 TX) to Thing Plus GPIO22 (Serial2 RX); RXD3 (IM19 UART1 RX) to GPIO21 (Serial2 TX)
 * Connect GND to GND
 * If you are using a different board, change the pin definitions below
 * The mosaic COM ports default to 115200 baud
 * Connect a GNSS antenna to the mosaic breakout and place it outdoors, with a clear view of the sky
 * Open the serial monitor at 115200 baud to see the output
 */

#if !defined(ARDUINO_ARCH_ESP32)
#error "This example needs an ESP32: it uses the ESP32 WiFi and base64 libraries"
#endif

#include <WiFi.h>
#include "base64.h" // Built-in ESP32 library
#include "secrets.h"

#include <SparkFun_Septentrio_GNSS.h> //http://librarymanager/All#SparkFun_Septentrio_GNSS

SFE_SEPTENTRIO_GNSS myGNSS;

#define mySerial Serial1 // Use Serial1 to connect to the GNSS module. Change this if required

// Thing Plus - ESP32 WROOM (USB-C) UART pins. Change these if required
const int serialRX = 16; // Connect to GNSS TX
const int serialTX = 17; // Connect to GNSS RX

// Use Serial2 to connect to the IM19 UART1. Serial2 needs an ESP32 with three UARTs (e.g. ESP32, ESP32-S3)
#include "soc/soc_caps.h"
#if SOC_UART_NUM > 2
#define im19Serial Serial2
#else
#error "This example needs an ESP32 with three UARTs (e.g. ESP32, ESP32-S3): Serial1 for the GNSS, Serial2 for the IM19"
#endif

// The IM19 UART pins. (On the Thing Plus, these are normally the Wire / Qwiic I2C pins.) Change these if required
const int im19RX = 22; // Connect to Flex Module TXD3 (IM19 UART1 TX)
const int im19TX = 21; // Connect to Flex Module RXD3 (IM19 UART1 RX)

const bool printIM19Diagnostics = true; // Set to false to hide the IM19 diagnostic messages
const bool saveIM19Settings = true;     // Save the IM19 settings (AT+SAVE_ALL), so it keeps them after a power cycle

//=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=

// The NAVI STATUS bits. See "Detailed of STATUS in NAVI message" in the FMI IMU Software Integration Guide
struct im19StatusBit
{
  uint32_t bit;
  const char *name;
};
const im19StatusBit im19StatusBits[] = {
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

#define im19LineLength 160      // The longest line we expect from the IM19. ($GPFMI is about 110 characters)
char im19Line[im19LineLength + 1]; // The IM19 line being assembled
size_t im19LineLen = 0;            // The length of the line in im19Line
bool im19Discarding = false;       // true while discarding the rest of a line which was too long
bool im19OKReceived = false; // Set by checkIM19 when the IM19 replies "OK"

//=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=

// Global variables

unsigned long lastReceivedRTCM_ms = 0;                // 5 RTCM messages take approximately ~300ms to arrive at 115200bps
const unsigned long maxTimeBeforeHangup_ms = 10000UL; // If we fail to get a complete RTCM frame after 10s, then disconnect from caster

bool transmitLocation = true; // By default we will transmit the unit's location via GGA sentence.

WiFiClient ntripClient; // The WiFi connection to the NTRIP server. This is global so pushGGA can see if we are connected.

// Function prototypes. (The Arduino IDE adds these automatically, but other build systems may not)
bool beginClient();
bool processConnection();
void closeConnection();
bool keyPressed();
void checkIM19();
void parseGPFMI(char *sentence);
void sendIM19Command(const char *command, unsigned long waitMs);
bool sendIM19CommandUntilOK(const char *command, unsigned long waitMs, int attempts);
void processData(unsigned long ms);

//=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=

// Callback: pushGGA will be called when a new NMEA GGA sentence arrives.
// The NMEA types are inside the SparkFun_Septentrio_GNSS namespace. (The SparkFun u-blox GNSS v4 library uses the
// same names. The namespace allows both libraries to be used in the same sketch.)
// GGA arrives every 200ms (for the IM19). Only print it, and push it to the caster, every 10 seconds
void pushGGA(SparkFun_Septentrio_GNSS::nmeaCallbackDataCommon_t *nmeaData)
{
  static unsigned long lastGGA_ms = 0;
  if ((lastGGA_ms != 0) && ((millis() - lastGGA_ms) < 10000))
    return;
  lastGGA_ms = millis();

  SparkFun_Septentrio_GNSS::nmeaMessage *msg = myGNSS.getNmeaMessagePtr(nmeaData);
  const char *gga = myGNSS.getNmeaMessageRawCallback(msg); // The complete sentence, null-terminated, without CR LF

  // Provide the caster with our current position as needed
  if ((ntripClient.connected() == true) && (transmitLocation == true))
  {
    Serial.print("Pushing GGA to server: "); // GGA field 6 is the fix quality: 4 = RTK Fixed, 5 = RTK Float
    Serial.println(gga);

    // Push our current GGA sentence to caster
    ntripClient.print(gga);
    ntripClient.print("\r\n");
  }
  else
  {
    Serial.print("GNSS GGA: "); // GGA field 6 is the fix quality: 4 = RTK Fixed, 5 = RTK Float
    Serial.println(gga);
  }
}

//=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=

// Process the GNSS data, the GNSS callbacks and the IM19 data for ms milliseconds
void processData(unsigned long ms)
{
  unsigned long start = millis();
  do
  {
    myGNSS.checkSeptentrio();
    myGNSS.checkCallbacks();
    checkIM19();
  } while ((millis() - start) < ms);
}

//=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=

void setup()
{
  Serial.begin(115200);
  delay(1000);
  Serial.println("SparkFun Septentrio GNSS Example");

  // The mosaic COM ports default to 115200 baud. Change this if required
  mySerial.setRxBufferSize(2048); // Increase the RX buffer size. This must be called before begin
  mySerial.begin(115200, SERIAL_8N1, serialRX, serialTX); // ESP32: Serial1 needs its pins

  // The IM19 UART1 defaults to 115200 baud
  im19Serial.setRxBufferSize(2048); // Increase the RX buffer size. This must be called before begin
  im19Serial.begin(115200, SERIAL_8N1, im19RX, im19TX);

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
  Serial.println("Configuring the IM19...");
  // The IM19 takes ~2.5 seconds to start after power-on: repeat the first command until the IM19 replies "OK"
  if (sendIM19CommandUntilOK("AT+LOAD_DEFAULT", 500, 20) == false) // Load the default settings
    Serial.println("The IM19 did not reply OK to AT+LOAD_DEFAULT. Please check the IM19 connections");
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
    sendIM19Command("AT+SAVE_ALL", 1000);            // Save the settings to flash, so the IM19 keeps them after a power cycle
  // Enable the ASCII NAVI ($GPFMI) message on UART1. Repeat the command until the IM19 replies "OK"
  if (sendIM19CommandUntilOK("AT+NASC_OUTPUT=UART1,ON", 500, 20) == false)
    Serial.println("The IM19 did not reply OK to AT+NASC_OUTPUT. Please check the IM19 connections");
  Serial.println("IM19 configured");

  //=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=

  //myGNSS.enableDebugging(Serial); // Uncomment this line to enable helpful debug messages on Serial

  while (myGNSS.begin(mySerial) == false) // Connect to the mosaic module using mySerial (defined above)
  {
    Serial.println("Septentrio GNSS not detected. Retrying...");
    delay(1000);
  }

  Serial.print("Connected on ");
  Serial.println(myGNSS.getConnectionDescriptor());
  if (strcmp(myGNSS.getConnectionDescriptor(), "COM1") != 0)
    Serial.println("Warning: the IM19 gets its GNSS data from COM1. Please connect the ESP32 to COM1");

  // The receiver keeps its SBF and NMEA Stream settings when the microcontroller restarts. Remove any Streams left
  // on this connection by a previous example, so we start from a clean slate.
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
    Serial.println("Could not set the GP1 / GP2 LED modes. (These commands are only supported by the mosaic-G5)");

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
    Serial.println("GNSS configuration failed! Freezing...");
    while (1)
      ;
  }


  //=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=

  bool keepTrying = true;
  while (keepTrying)
  {
    Serial.print("Connecting to local WiFi");

    unsigned long startTime = millis();
    WiFi.begin(ssid, password);
    while ((WiFi.status() != WL_CONNECTED) && ((millis() - startTime) < 10000)) // Timeout after 10 seconds
    {
      processData(500); // Keep processing the GNSS and IM19 data while we wait
      Serial.print(".");
    }
    Serial.println();

    if (WiFi.status() == WL_CONNECTED)
      keepTrying = false; // Connected!
    else
    {
      WiFi.disconnect(true);
      WiFi.mode(WIFI_OFF);
    }
  }

  Serial.print("WiFi connected with IP: ");
  Serial.println(WiFi.localIP());

  //=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=

  while (Serial.available()) // Empty the serial buffer
    Serial.read();
}

//=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=

void loop()
{
  myGNSS.checkSeptentrio(); // Check for the arrival of new GNSS data and process it.
  myGNSS.checkCallbacks();  // Check if any GNSS callbacks are waiting to be processed.
  checkIM19();              // Check for the arrival of new IM19 data and process it.

  enum states // Use a 'state machine' to open and close the connection
  {
    open_connection,
    push_data_and_wait_for_keypress,
    close_connection,
    waiting_for_keypress
  };
  static states state = open_connection;

  //=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=

  switch (state)
  {
  case open_connection:
    Serial.println("Connecting to the NTRIP caster...");
    if (beginClient()) // Try to open the connection to the caster
    {
      Serial.println("Connected to the NTRIP caster! Press any key to disconnect...");
      state = push_data_and_wait_for_keypress; // Move on
    }
    else
    {
      Serial.print("Could not connect to the caster. Trying again in 5 seconds.");
      for (int i = 0; i < 5; i++)
      {
        processData(1000); // Keep processing the GNSS and IM19 data while we wait
        Serial.print(".");
      }
      Serial.println();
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
    Serial.println("Closing the connection to the NTRIP caster...");
    closeConnection();
    Serial.println("Press any key to reconnect...");
    state = waiting_for_keypress; // Move on
    break;

    //=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=

  case waiting_for_keypress:
    // If the user has pressed a key
    if (keyPressed())
      state = open_connection; // Move on
    break;
  }
}

//=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=

// Connect to the NTRIP caster. Return true if the connection is successful.
bool beginClient()
{
  Serial.print("Opening socket to ");
  Serial.println(casterHost);

  if (ntripClient.connect(casterHost, casterPort) == false) // Attempt connection
  {
    Serial.println("Connection to caster failed");
    return false;
  }

  Serial.print("Connected to ");
  Serial.print(casterHost);
  Serial.print(" : ");
  Serial.println(casterPort);

  Serial.print("Requesting NTRIP Data from mount point ");
  Serial.println(mountPoint);

  // Set up the server request (GET)
  const int SERVER_BUFFER_SIZE = 512;
  char serverRequest[SERVER_BUFFER_SIZE + 1];
  snprintf(serverRequest,
           SERVER_BUFFER_SIZE,
           "GET /%s HTTP/1.0\r\nUser-Agent: NTRIP SparkFun Septentrio Client v1.0\r\n",
           mountPoint);

  // Set up the credentials
  char credentials[512];
  if (strlen(casterUser) == 0)
  {
    strncpy(credentials, "Accept: */*\r\nConnection: close\r\n", sizeof(credentials));
  }
  else
  {
    // Pass base64 encoded user:pw
    char userCredentials[sizeof(casterUser) + sizeof(casterUserPW) + 1]; // The ':' takes up a spot
    snprintf(userCredentials, sizeof(userCredentials), "%s:%s", casterUser, casterUserPW);

    // Encode with the ESP32 built-in library
    String strEncodedCredentials = base64::encode(userCredentials);

    snprintf(credentials, sizeof(credentials), "Authorization: Basic %s\r\n", strEncodedCredentials.c_str());
  }

  // Add the encoded credentials to the server request
  strncat(serverRequest, credentials, SERVER_BUFFER_SIZE - strlen(serverRequest));
  strncat(serverRequest, "\r\n", SERVER_BUFFER_SIZE - strlen(serverRequest));

  // Send the server request
  Serial.println("Sending server request");
  ntripClient.write((const uint8_t *)serverRequest, strlen(serverRequest));

  // Wait up to 5 seconds for response
  unsigned long startTime = millis();
  while (ntripClient.available() == 0)
  {
    if ((millis() - startTime) > 5000)
    {
      Serial.println("Caster timed out!");
      ntripClient.stop();
      return false;
    }
    myGNSS.checkSeptentrio(); // Keep processing the GNSS and IM19 data while we wait
    myGNSS.checkCallbacks();
    checkIM19();
  }

  // Check reply
  int connectionResult = 0;
  char response[512];
  size_t responseSpot = 0;
  while (ntripClient.available()) // Read bytes from the caster and store them
  {
    if (responseSpot == sizeof(response) - 1) // Exit the loop if we get too much data
      break;

    response[responseSpot++] = ntripClient.read();
    response[responseSpot] = '\0'; // NULL-terminate the response
  }

  // If the mount point is not available, the caster replies with its source table: "SOURCETABLE 200 OK"
  if (strncmp(response, "SOURCETABLE", 11) == 0)
  {
    Serial.print("The caster sent its source table. Mount point ");
    Serial.print(mountPoint);
    Serial.println(" is not available! Check the mount point name, and that its base is online.");
    connectionResult = 404;
  }
  else if (strstr(response, " 200 OK") != nullptr) // Look for 'ICY 200 OK' (NTRIP Rev1) or 'HTTP/1.x 200 OK' (Rev2)
  {
    connectionResult = 200;
  }
  else if (strstr(response, "401") != nullptr) // Look for '401 Unauthorized'
  {
    Serial.println("Hey - your credentials look bad! Check your caster username and password.");
    connectionResult = 401;
  }

  //Serial.print("Caster responded with: "); Serial.println(response); // Uncomment this line to see the full response

  if (connectionResult != 200)
  {
    Serial.print("Failed to connect to ");
    Serial.println(casterHost);
    ntripClient.stop();
    return false;
  }

  Serial.print("Connected to: ");
  Serial.println(casterHost);
  lastReceivedRTCM_ms = millis(); // Reset timeout

  return true;
} // /beginClient

//=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=

// Check for the arrival of any correction data. Push it to the GNSS.
// Return false if: the connection has dropped, or if we receive no data for maxTimeBeforeHangup_ms
bool processConnection()
{
  if (ntripClient.connected() == true) // Check that the connection is still open
  {
    uint8_t rtcmData[512 * 4]; // Most incoming data is around 500 bytes but may be larger
    size_t rtcmCount = 0;

    // Collect any available RTCM data
    while (ntripClient.available())
    {
      rtcmData[rtcmCount++] = ntripClient.read();
      if (rtcmCount == sizeof(rtcmData))
        break;
    }

    if (rtcmCount > 0)
    {
      lastReceivedRTCM_ms = millis();

      // Push RTCM to the GNSS module over Serial
      if (myGNSS.pushRawData(rtcmData, rtcmCount))
      {
        Serial.print("Pushed ");
        Serial.print(rtcmCount);
        Serial.println(" RTCM bytes to the mosaic");
      }
      else
      {
        Serial.print("FAILED to push ");
        Serial.print(rtcmCount);
        Serial.println(" RTCM bytes to the mosaic");
      }
    }
  }
  else
  {
    Serial.println("Connection dropped!");
    return false; // Connection has dropped - return false
  }

  // Timeout if we don't have new data for maxTimeBeforeHangup_ms
  if ((millis() - lastReceivedRTCM_ms) > maxTimeBeforeHangup_ms)
  {
    Serial.println("RTCM timeout!");
    return false; // Connection has timed out - return false
  }

  return true;
} // /processConnection

//=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=

void closeConnection()
{
  if (ntripClient.connected() == true)
  {
    ntripClient.stop();
  }
  Serial.println("Disconnected!");
}

//=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=

// Return true if a key has been pressed
bool keyPressed()
{
  if (Serial.available()) // Check for a new key press
  {
    delay(100); // Wait for any more keystrokes to arrive
    while (Serial.available()) // Empty the serial buffer
      Serial.read();
    return true;
  }
  return false;
}

//=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=

// Send a command to the IM19, adding CR LF. Process the replies for waitMs milliseconds (printing them), then flush the
// UART buffer: discard any partial line and any bytes still waiting
void sendIM19Command(const char *command, unsigned long waitMs)
{
  Serial.print("IM19 command: ");
  Serial.println(command);
  im19Serial.print(command);
  im19Serial.print("\r\n");

  processData(waitMs); // Process (and print) the IM19 replies - and the GNSS data - while we wait

  // Flush the UART buffer
  size_t flushed = im19LineLen;
  im19LineLen = 0;
  while (im19Serial.available())
  {
    im19Serial.read();
    flushed++;
  }
  if (printIM19Diagnostics && (flushed > 0))
  {
    Serial.print("IM19 diagnostic: flushed ");
    Serial.print(flushed);
    Serial.println(" bytes");
  }
}

// Send a command to the IM19, repeating it (up to attempts times) until the IM19 replies "OK"
bool sendIM19CommandUntilOK(const char *command, unsigned long waitMs, int attempts)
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

// Read the IM19 data and assemble it into lines. Lines end with CR and / or LF.
// $GPFMI lines are passed to parseGPFMI. Other lines (e.g. the "OK" or "Error" command replies) are printed
void checkIM19()
{
  while (im19Serial.available())
  {
    char c = im19Serial.read();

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
          Serial.print("IM19: ");
          Serial.println(im19Line);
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
        Serial.print("IM19 diagnostic: discarding a partial line: ");
        Serial.println(im19Line);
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
          Serial.println("IM19 diagnostic: line too long. Discarding it");
        im19LineLen = 0;
        im19Discarding = true;
      }
    }
    else if (printIM19Diagnostics) // Non-printable: e.g. a binary message, or noise on the line
    {
      Serial.print("IM19 diagnostic: ignoring non-printable byte 0x");
      if ((uint8_t)c < 0x10)
        Serial.print("0");
      Serial.println((uint8_t)c, HEX);
    }
  }
}

//=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=

// Parse an ASCII NAVI sentence. The sentence is modified: the commas and the '*' are replaced with null characters
// $GPFMI,UTC,LAT,LON,HGT,ROLL,PITCH,YAW,HRMS,NSAT,AGE,NAVMOD,STATUS*CHECKSUM
void parseGPFMI(char *sentence)
{
  // Check the checksum: the exclusive-OR of the characters between the '$' and the '*'
  char *star = strchr(sentence, '*');
  if ((star == nullptr) || (strlen(star) < 3))
  {
    if (printIM19Diagnostics)
    {
      Serial.print("IM19 diagnostic: no checksum: ");
      Serial.println(sentence);
    }
    return;
  }
  uint8_t checksum = 0;
  for (char *p = sentence + 1; p < star; p++)
    checksum ^= (uint8_t)*p;
  uint8_t expected = (uint8_t)strtoul(star + 1, nullptr, 16);
  if (checksum != expected)
  {
    if (printIM19Diagnostics)
    {
      Serial.print("IM19 diagnostic: checksum error (calculated 0x");
      Serial.print(checksum, HEX);
      Serial.print(", received 0x");
      Serial.print(expected, HEX);
      Serial.print("): ");
      Serial.println(sentence);
    }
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
    if (p == nullptr)
      break;
    *p++ = 0; // Replace the comma with a null
  }
  if ((fieldCount != numFields) || (p != nullptr))
  {
    if (printIM19Diagnostics)
    {
      Serial.print("IM19 diagnostic: expected ");
      Serial.print(numFields);
      Serial.print(" fields, received ");
      Serial.println((p == nullptr) ? fieldCount : numFields + 1); // (numFields + 1 means "more than numFields")
    }
    return;
  }

  // Print UTC, LAT, LON, HGT, ROLL, PITCH and YAW - as delivered
  Serial.print("UTC: ");
  Serial.print(fields[1]);
  Serial.print(" Lat: ");
  Serial.print(fields[2]);
  Serial.print(" Lon: ");
  Serial.print(fields[3]);
  Serial.print(" Hgt: ");
  Serial.print(fields[4]);
  Serial.print(" Roll: ");
  Serial.print(fields[5]);
  Serial.print(" Pitch: ");
  Serial.print(fields[6]);
  Serial.print(" Yaw: ");
  Serial.print(fields[7]);

  // Convert the STATUS from hexadecimal into the NAVI status names
  char *end;
  uint32_t status = strtoul(fields[12], &end, 16);
  Serial.print(" Status: ");
  Serial.print(fields[12]);
  if ((end == fields[12]) || (*end != 0))
  {
    Serial.println(" (not hexadecimal!)");
    return;
  }
  Serial.print(" (");
  bool first = true;
  uint32_t known = 0;
  for (const im19StatusBit &statusBit : im19StatusBits)
  {
    known |= statusBit.bit;
    if (status & statusBit.bit)
    {
      if (!first)
        Serial.print("+");
      Serial.print(statusBit.name);
      first = false;
    }
  }
  if (first)
    Serial.print("None");
  if ((status & ~known) && printIM19Diagnostics) // Bits which are not in the Integration Guide table
  {
    Serial.print(" - unknown bits 0x");
    Serial.print(status & ~known, HEX);
  }
  Serial.println(")");
}
