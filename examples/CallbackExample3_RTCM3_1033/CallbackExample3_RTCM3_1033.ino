/*
 * @date 2026
 * @copyright Copyright (c) 2026, SparkFun Electronics Inc. This project is released under the MIT License.
 *
 * SPDX-License-Identifier: MIT
 *
 * Reading RTCM3 message 1033 using a callback
 * SparkFun Electronics
 *
 * This example shows how to enable RTCM3 message 1033 (Receiver and Antenna Descriptors) on our connection, at an
 * interval of five seconds, and read its DF003, DF030, DF033, DF230 and DF232 data fields in a callback:
 *   DF003: Reference Station ID
 *   DF030: Antenna Descriptor
 *   DF033: Antenna Serial Number
 *   DF230: Receiver Firmware Version
 *   DF232: Receiver Serial Number
 *
 * setRTCMv3Interval("RTCM1033", 5.0) sets the interval. setRTCMv3Output(nullptr, "RTCM1033") selects the RTCM3
 * messages output on our connection. setDataInOut(<Cd>, "", "+RTCMv3") allows RTCM3 output on our connection.
 * setRTCMcallbackPtr(1033, &printRTCM1033) tells the library to call printRTCM1033() each time a 1033 arrives.
 * The callback labels each field with its text description, from getRtcmDataFieldDescription().
 *
 * The mosaic outputs RTCM in Rover mode (the default). If no 1033 messages arrive, set useStaticMode (below) to
 * true: the receiver is then put into Static (base) mode, with its reference position computed automatically.
 *
 * The RTCM field definitions are derived from pyrtcm (https://github.com/semuconsulting/pyrtcm).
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

// Set this to true to put the receiver into Static (base) mode. false: Rover mode (the receiver default)
const bool useStaticMode = false;

// Callback: printRTCM1033 will be called when a new RTCM 1033 message arrives
void printRTCM1033(rtcmCallbackDataCommon_t *rtcmData)
{
  rtcmMessage *msg = myGNSS.getRtcmMessagePtr(rtcmData);

  Serial.println("RTCM 1033:");

  // getRtcmDataFieldDescription returns the text description of a data field, e.g. "Reference Station ID" for DF003.
  // (The descriptions come from pyrtcm. They are empty strings if SFE_SEPTENTRIO_GNSS_EXCLUDE_RTCM_DESCRIPTIONS is defined)

  // getRtcmMessageFieldCallback returns an rtcmAnyType. .raw is the raw (unscaled) value
  uint16_t stationID = (uint16_t)myGNSS.getRtcmMessageFieldCallback(msg, "DF003").raw;
  Serial.print("  ");
  Serial.print(myGNSS.getRtcmDataFieldDescription("DF003"));
  Serial.print(" (DF003): ");
  Serial.println(stationID);

  // The descriptor, version and serial number fields are strings: one character per data field.
  // getRtcmMessageStringCallback reads all of the characters as a null-terminated string
  const char *stringFields[] = {"DF030", "DF033", "DF230", "DF232"};
  char str[40];

  for (const char *field : stringFields)
  {
    myGNSS.getRtcmMessageStringCallback(msg, field, str, sizeof(str));
    Serial.print("  ");
    Serial.print(myGNSS.getRtcmDataFieldDescription(field));
    Serial.print(" (");
    Serial.print(field);
    Serial.print("): ");
    Serial.println(str);
  }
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

  // Set the PVT mode. The mode is kept by the receiver, so set it explicitly
  if (useStaticMode)
    myGNSS.sendCommand("setPVTMode, Static, , auto"); // Static (base) mode. The reference position is computed by the receiver
  else
    myGNSS.sendCommand("setPVTMode, Rover, all, auto"); // Rover mode: the receiver default

  // Output RTCM3 message 1033 every five seconds
  bool success = myGNSS.setRTCMv3Interval("RTCM1033", 5.0);

  // Select the RTCM3 messages to be output on our connection: only 1033
  success &= myGNSS.setRTCMv3Output(nullptr, "RTCM1033");

  // Allow RTCM3 output on our connection. "+RTCMv3" adds RTCM3 to the existing output types (SBF, NMEA)
  success &= myGNSS.setDataInOut(myGNSS.getConnectionDescriptor(), "", "+RTCMv3");

  // Call printRTCM1033() each time a 1033 message arrives
  success &= myGNSS.setRTCMcallbackPtr(1033, &printRTCM1033);

  if (success == false)
  {
    Serial.println("RTCM configuration failed! Freezing...");
    while (1)
      ;
  }

  Serial.println("Waiting for RTCM 1033...");
}

void loop()
{
  myGNSS.checkSeptentrio(); // Check for the arrival of new data and process it.
  myGNSS.checkCallbacks();  // Check if any callbacks are waiting to be processed.
}
