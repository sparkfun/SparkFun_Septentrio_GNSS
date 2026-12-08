/*
 * @date 2026
 * @copyright Copyright (c) 2026, SparkFun Electronics Inc. This project is released under the MIT License.
 *
 * SPDX-License-Identifier: MIT
 *
 * Reading NMEA GGA using a callback
 * SparkFun Electronics
 *
 * This example shows how to add the NMEA GGA sentence to an NMEA Stream, so the receiver outputs it automatically
 * once per second, and read its time, lat, NS, lon, EW and alt fields in a callback.
 *
 * setAutoNMEAcallbackPtr("GGA", SEPT_INTERVAL_SEC1, &printGGA) adds GGA to an NMEA Stream on our connection, and
 * tells the library to call printGGA() each time a GGA sentence arrives. Call checkSeptentrio() and
 * checkCallbacks() regularly in loop().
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
 * Open the serial monitor at 115200 baud to see the output
 */

#include <SparkFun_Septentrio_GNSS.h> //http://librarymanager/All#SparkFun_Septentrio_GNSS

SFE_SEPTENTRIO_GNSS myGNSS;

// Use Serial1 to connect to the GNSS module. Change this if required
#if defined(ARDUINO_ARCH_STM32) && !defined(HAVE_HWSERIAL1)
  // STM32duino only creates the generic 'Serial' by default. Create a serial port on USART1 (default pins for your board)
  #if defined(STM32_CORE_VERSION_MAJOR) && (STM32_CORE_VERSION_MAJOR >= 3)
    Uart mySerialPort(USART1);           // STM32duino v3: Uart
  #else
    HardwareSerial mySerialPort(USART1); // STM32duino v2: HardwareSerial
  #endif
  #define mySerial mySerialPort
#else
  #define mySerial Serial1
#endif

// Thing Plus - ESP32 WROOM (USB-C) UART pins. Change these if required
const int serialRX = 16; // Connect to GNSS TX
const int serialTX = 17; // Connect to GNSS RX

// Callback: printGGA will be called when a new NMEA GGA sentence arrives.
// The NMEA types are inside the SparkFun_Septentrio_GNSS namespace. (The SparkFun u-blox GNSS v4 library uses the
// same names. The namespace allows both libraries to be used in the same sketch.)
void printGGA(SparkFun_Septentrio_GNSS::nmeaCallbackDataCommon_t *nmeaData)
{
  SparkFun_Septentrio_GNSS::nmeaMessage *msg = myGNSS.getNmeaMessagePtr(nmeaData);

  // getNmeaMessageFieldCallback returns each field as a String.
  // Use atoi(), atof() or strtod() to convert to numeric types as needed

  Serial.print("UTC time: ");
  Serial.print(myGNSS.getNmeaMessageFieldCallback(msg, "time")); // hhmmss.ss

  Serial.print(" Lat: ");
  Serial.print(myGNSS.getNmeaMessageFieldCallback(msg, "lat")); // Latitude, converted to degrees
  Serial.print(" ");
  Serial.print(myGNSS.getNmeaMessageFieldCallback(msg, "NS")); // N or S

  Serial.print(" Long: ");
  double longitude = atof(myGNSS.getNmeaMessageFieldCallback(msg, "lon").c_str()); // Longitude, converted to degrees
  Serial.print(longitude, 7);
  Serial.print(" ");
  Serial.print(myGNSS.getNmeaMessageFieldCallback(msg, "EW")); // E or W

  Serial.print(" Alt: ");
  Serial.print(myGNSS.getNmeaMessageFieldCallback(msg, "alt")); // Altitude above mean sea level: m

  Serial.println();
}

void setup()
{
  Serial.begin(115200);
  delay(1000);
  Serial.println("SparkFun Septentrio GNSS Example");

  // The mosaic COM ports default to 115200 baud. Change this if required
#if defined(ARDUINO_ARCH_ESP32)
  mySerial.begin(115200, SERIAL_8N1, serialRX, serialTX); // ESP32: Serial1 needs its pins
#else
  mySerial.begin(115200);
#endif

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

  // Add GGA to an NMEA Stream on our connection, at an interval of one second.
  // Call printGGA() each time a GGA sentence arrives
  if (myGNSS.setAutoNMEAcallbackPtr("GGA", SEPT_INTERVAL_SEC1, &printGGA) == false)
  {
    Serial.println("setAutoNMEAcallbackPtr failed! Freezing...");
    while (1)
      ;
  }
}

void loop()
{
  myGNSS.checkSeptentrio(); // Check for the arrival of new data and process it.
  myGNSS.checkCallbacks();  // Check if any callbacks are waiting to be processed.
}
