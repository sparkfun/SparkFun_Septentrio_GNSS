/*
 * @date 2026
 * @copyright Copyright (c) 2026, SparkFun Electronics Inc. This project is released under the MIT License.
 *
 * SPDX-License-Identifier: MIT
 *
 * Reading the PVTGeodetic SBF block using a callback
 * SparkFun Electronics
 *
 * This example shows how to add the Septentrio mosaic PVTGeodetic block (block number 4007) to a Stream, so the
 * receiver outputs it automatically once per second, and read its TOW, WNc, Latitude, Longitude, Height and
 * Undulation parameters in a callback.
 *
 * setAutoSBFcallbackPtr("PVTGeodetic", SEPT_INTERVAL_SEC1, &printPVT) adds PVTGeodetic to an SBF Stream on our
 * connection, and tells the library to call printPVT() each time the block arrives. Call checkSeptentrio() and
 * checkCallbacks() regularly in loop().
 *
 * In the callback, the fields are read by name - exactly as in the Firmware Reference Guide - using
 * getSbfMessageFieldCallback(). The values are in the units of the Reference Guide: Latitude and Longitude are in
 * radians.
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

const double radToDeg = 57.29577951308232; // Convert radians to degrees

// Callback: printPVT will be called when a new PVTGeodetic block arrives
void printPVT(sbfCallbackDataCommon_t *sbfData)
{
  sbfMessage *msg = myGNSS.getSbfMessagePtr(sbfData);

  // getSbfMessageFieldCallback returns an sbfAnyType. This converts automatically to double,
  // or can be read as its true type: .U1, .U2, .U4, .I4, .F4, .F8 etc.

  uint32_t tow = myGNSS.getSbfMessageFieldCallback(msg, "TOW").U4; // Time of week: milliseconds
  Serial.print("TOW: ");
  Serial.print(tow);

  uint16_t wnc = myGNSS.getSbfMessageFieldCallback(msg, "WNc").U2; // Continuous week number
  Serial.print(" WNc: ");
  Serial.print(wnc);

  uint8_t mode = myGNSS.getSbfMessageFieldCallback(msg, "Mode").U1; // Bits 0-3 are the PVT mode. 0 = no PVT available
  uint8_t error = myGNSS.getSbfMessageFieldCallback(msg, "Error").U1; // 0 = no error

  if (((mode & 0x0F) != 0) && (error == 0)) // Check that a position solution is available
  {
    double latitude = myGNSS.getSbfMessageFieldCallback(msg, "Latitude"); // Radians
    Serial.print(" Lat: ");
    Serial.print(latitude * radToDeg, 7); // Print in degrees

    double longitude = myGNSS.getSbfMessageFieldCallback(msg, "Longitude"); // Radians
    Serial.print(" Long: ");
    Serial.print(longitude * radToDeg, 7); // Print in degrees

    double height = myGNSS.getSbfMessageFieldCallback(msg, "Height"); // Ellipsoidal height: m
    Serial.print(" Height: ");
    Serial.print(height, 3);

    float undulation = myGNSS.getSbfMessageFieldCallback(msg, "Undulation").F4; // Geoid undulation: m
    Serial.print(" Undulation: ");
    Serial.print(undulation, 3);
  }
  else
  {
    Serial.print(" No PVT solution. Error code: ");
    Serial.print(error);
  }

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

  // Add PVTGeodetic to an SBF Stream on our connection, at an interval of one second.
  // Call printPVT() each time a PVTGeodetic block arrives
  if (myGNSS.setAutoSBFcallbackPtr("PVTGeodetic", SEPT_INTERVAL_SEC1, &printPVT) == false)
  {
    Serial.println("setAutoSBFcallbackPtr failed! Freezing...");
    while (1)
      ;
  }
}

void loop()
{
  myGNSS.checkSeptentrio(); // Check for the arrival of new data and process it.
  myGNSS.checkCallbacks();  // Check if any callbacks are waiting to be processed.
}
