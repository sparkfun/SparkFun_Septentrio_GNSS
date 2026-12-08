/*
 * @date 2026
 * @copyright Copyright (c) 2026, SparkFun Electronics Inc. This project is released under the MIT License.
 *
 * SPDX-License-Identifier: MIT
 *
 * Reading the PVTCartesian SBF block periodically
 * SparkFun Electronics
 *
 * This example shows how to add the Septentrio mosaic PVTCartesian block (block number 4006) to a Stream, so the
 * receiver outputs it automatically once per second, and read its TOW, WNc, X, Y, Z and Undulation parameters.
 *
 * setAutoSBF("PVTCartesian", SEPT_INTERVAL_SEC1) adds the block to an SBF Stream on our connection. The library
 * allocates the Stream automatically: the block joins an existing library Stream with the same interval, or takes a
 * free Stream. Streams set up by the user (e.g. for internal logging) are never changed.
 *
 * getPVTCartesian() is non-blocking: it processes any data which has arrived, and returns true when a fresh copy of the
 * block is available.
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

  // Add PVTCartesian to a Stream on our connection, at an interval of one second
  if (myGNSS.setAutoSBF("PVTCartesian", SEPT_INTERVAL_SEC1) == false)
  {
    Serial.println("setAutoSBF failed! Freezing...");
    while (1)
      ;
  }
}

void loop()
{
  // getPVTCartesian() returns true when a fresh PVTCartesian block has arrived. It returns immediately if not.
  if (myGNSS.getPVTCartesian() == true)
  {
    uint32_t tow = myGNSS.getTOWFromPVTCartesian(); // Time of week: milliseconds
    Serial.print("TOW: ");
    Serial.print(tow);

    uint16_t wnc = myGNSS.getWNcFromPVTCartesian(); // Continuous week number
    Serial.print(" WNc: ");
    Serial.print(wnc);

    // There are no helper methods for the PVTCartesian Mode and Error fields. Read them by name using getSBFfield()
    sbfAnyType mode;
    sbfAnyType error;
    myGNSS.getSBFfield("PVTCartesian", "Mode", &mode);   // Bits 0-3 are the PVT mode. 0 = no PVT available
    myGNSS.getSBFfield("PVTCartesian", "Error", &error); // 0 = no error

    if (((mode.U1 & 0x0F) != 0) && (error.U1 == 0)) // Check that a position solution is available
    {
      double x = myGNSS.getECEFX(); // ECEF X: m
      Serial.print(" X: ");
      Serial.print(x, 3);

      double y = myGNSS.getECEFY(); // ECEF Y: m
      Serial.print(" Y: ");
      Serial.print(y, 3);

      double z = myGNSS.getECEFZ(); // ECEF Z: m
      Serial.print(" Z: ");
      Serial.print(z, 3);

      float undulation = myGNSS.getUndulationFromPVTCartesian(); // Geoid undulation: m
      Serial.print(" Undulation: ");
      Serial.print(undulation, 3);
    }
    else
    {
      Serial.print(" No PVT solution. Error code: ");
      Serial.print(error.U1);
    }

    Serial.println();
  }
}
