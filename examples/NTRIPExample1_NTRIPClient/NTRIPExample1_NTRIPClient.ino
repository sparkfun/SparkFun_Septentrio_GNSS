/*
 * @date 2026
 * @copyright Copyright (c) 2026, SparkFun Electronics Inc. This project is released under the MIT License.
 *
 * SPDX-License-Identifier: MIT
 *
 * NTRIP Client: get RTCM corrections from an NTRIP caster over WiFi, and push GGA using a callback
 * SparkFun Electronics
 *
 * This example shows how to obtain RTCM correction data from an NTRIP caster over WiFi, and push it to a Septentrio
 * mosaic module. It's confusing, but the ESP32 is acting as a 'client' to a 'caster'. In this case we will use
 * RTK2go. Enter your WiFi and caster credentials in secrets.h.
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
 * This example needs an ESP32: it uses the ESP32 WiFi and base64 libraries.
 *
 * Feel like supporting open source hardware?
 * Buy a board from SparkFun!
 * SparkFun Allband GNSS RTK Breakout - mosaic-G5 P3 (GPS-29208): https://www.sparkfun.com/sparkfun-allband-gnss-rtk-breakout-mosaic-g5-p3.html
 * SparkFun Triband GNSS RTK Breakout - mosaic-X5 (GPS-23088): https://www.sparkfun.com/sparkfun-triband-gnss-rtk-breakout-mosaic-x5.html
 * SparkFun Timing GNSS Breakout - mosaic-T (GPS-28731): https://www.sparkfun.com/sparkfun-timing-gnss-breakout-mosaic-t.html
 *
 * Hardware Connections:
 * This example is written for the SparkFun Thing Plus - ESP32 WROOM (USB-C) (WRL-20168):
 * https://www.sparkfun.com/sparkfun-thing-plus-esp32-wroom-usb-c.html
 * Connect a mosaic COM port to the Thing Plus UART: GNSS TX to Thing Plus RX (GPIO16); GNSS RX to Thing Plus TX (GPIO17); GND to GND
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

//=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=

// Callback: pushGGA will be called when a new NMEA GGA sentence arrives.
// The NMEA types are inside the SparkFun_Septentrio_GNSS namespace. (The SparkFun u-blox GNSS v4 library uses the
// same names. The namespace allows both libraries to be used in the same sketch.)
void pushGGA(SparkFun_Septentrio_GNSS::nmeaCallbackDataCommon_t *nmeaData)
{
  // Provide the caster with our current position as needed
  if ((ntripClient.connected() == true) && (transmitLocation == true))
  {
    SparkFun_Septentrio_GNSS::nmeaMessage *msg = myGNSS.getNmeaMessagePtr(nmeaData);
    const char *gga = myGNSS.getNmeaMessageRawCallback(msg); // The complete sentence, null-terminated, without CR LF

    Serial.print("Pushing GGA to server: ");
    Serial.println(gga);

    // Push our current GGA sentence to caster
    ntripClient.print(gga);
    ntripClient.print("\r\n");
  }
}

//=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=

const double radToDeg = 57.29577951308232; // Convert radians to degrees

// Callback: printPVT will be called when a new PVTGeodetic block arrives
void printPVT(sbfCallbackDataCommon_t *sbfData)
{
  sbfMessage *msg = myGNSS.getSbfMessagePtr(sbfData);

  uint8_t mode = myGNSS.getSbfMessageFieldCallback(msg, "Mode").U1; // Bits 0-3 are the PVT mode
  uint8_t error = myGNSS.getSbfMessageFieldCallback(msg, "Error").U1; // 0 = no error

  if (((mode & 0x0F) != 0) && (error == 0)) // Check that a position solution is available
  {
    double latitude = myGNSS.getSbfMessageFieldCallback(msg, "Latitude"); // Radians
    Serial.print("Lat: ");
    Serial.print(latitude * radToDeg, 7); // Print in degrees

    double longitude = myGNSS.getSbfMessageFieldCallback(msg, "Longitude"); // Radians
    Serial.print("  Long: ");
    Serial.print(longitude * radToDeg, 7); // Print in degrees
  }
  else
  {
    Serial.print("No PVT solution. Error code: ");
    Serial.print(error);
  }

  Serial.print("  Mode: "); // Print the PVT mode
  Serial.print(mode & 0x0F);
  switch (mode & 0x0F)
  {
  case 0:
    Serial.print(" (No PVT)");
    break;
  case 1:
    Serial.print(" (Stand-Alone)");
    break;
  case 2:
    Serial.print(" (Differential)");
    break;
  case 3:
    Serial.print(" (Fixed location)");
    break;
  case 4:
    Serial.print(" (RTK Fixed)");
    break;
  case 5:
    Serial.print(" (RTK Float)");
    break;
  case 6:
    Serial.print(" (SBAS)");
    break;
  case 7:
    Serial.print(" (Moving-base RTK Fixed)");
    break;
  case 8:
    Serial.print(" (Moving-base RTK Float)");
    break;
  case 10:
    Serial.print(" (PPP)");
    break;
  default:
    Serial.print(" (UNKNOWN)");
    break;
  }

  uint16_t hAccuracy = myGNSS.getSbfMessageFieldCallback(msg, "HAccuracy").U2; // Horizontal accuracy (2DRMS): 0.01m
  Serial.print("  Horizontal Accuracy: ");
  if (hAccuracy == 65535) // Do-Not-Use value
    Serial.print("unknown");
  else
  {
    Serial.print((double)hAccuracy / 100.0, 2);
    Serial.print(" (m)");
  }

  Serial.println();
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

  //myGNSS.enableDebugging(Serial); // Uncomment this line to enable helpful debug messages on Serial

  while (myGNSS.begin(mySerial) == false) // Connect to the mosaic module using mySerial (defined above)
  {
    Serial.println("Septentrio GNSS not detected. Retrying...");
    delay(1000);
  }

  Serial.print("Connected on ");
  Serial.println(myGNSS.getConnectionDescriptor());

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

  // Add GGA to an NMEA Stream on our connection, every 10 seconds. Call pushGGA() each time one arrives
  bool success = myGNSS.setAutoNMEAcallbackPtr("GGA", SEPT_INTERVAL_SEC10, &pushGGA);

  // Add PVTGeodetic to an SBF Stream on our connection, every second. Call printPVT() each time one arrives
  success &= myGNSS.setAutoSBFcallbackPtr("PVTGeodetic", SEPT_INTERVAL_SEC1, &printPVT);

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
      delay(500);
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
        unsigned long start = millis();
        while ((millis() - start) < 1000) // Keep processing the GNSS data while we wait
        {
          myGNSS.checkSeptentrio();
          myGNSS.checkCallbacks();
        }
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
    myGNSS.checkSeptentrio(); // Keep processing the GNSS data while we wait
    myGNSS.checkCallbacks();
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
