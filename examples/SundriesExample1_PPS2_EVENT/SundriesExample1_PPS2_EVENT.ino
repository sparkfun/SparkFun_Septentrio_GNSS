/*
 * @date 2026
 * @copyright Copyright (c) 2026, SparkFun Electronics Inc. This project is released under the MIT License.
 *
 * SPDX-License-Identifier: MIT
 *
 * Generating a pulse on PPS2, and timing it with the ExtEvent SBF block
 * SparkFun Electronics
 *
 * This example shows how to configure the second pulse-per-second output (PPS2) of a Septentrio mosaic-G5 P3 or P6,
 * and how to time an external event with the ExtEvent block (block number 5924), read in a callback.
 *
 * PPS2 is configured with: setPPS2Parameters, sec1, , , , , 100.0
 * That is: one pulse per second, with a 100 ms pulse width. The empty arguments (Polarity, Delay, TimeScale and
 * MaxHoldover) are left unchanged. (The defaults are Low2High, 0 ns, GPS and 60 s.)
 *
 * setAutoSBFcallbackPtr("ExtEvent", SEPT_INTERVAL_ONCHANGE, &printEvent) adds ExtEvent to an SBF Stream on our
 * connection, and tells the library to call printEvent() each time the block arrives. ExtEvent is output "OnChange":
 * each time an event is detected on the EventA or EventB input. Call checkSeptentrio() and checkCallbacks() regularly.
 *
 * The callback prints the TOW, WNc, Source (EventA or EventB) and Polarity (Rising Edge or Falling Edge) of the event.
 * It also prints the time of week of the event in the GNSS time scale, in seconds, with nanosecond resolution:
 *   TOW / 1000 + Offset - RxClkBias
 * (TOW is in milliseconds; Offset and RxClkBias are in seconds. See the ExtEvent block in the Firmware Reference Guide.)
 * RxClkBias is set to its Do-Not-Use value if the receiver has not computed a PVT solution in the last 10 minutes.
 *
 * By default, the event inputs react to a rising edge (setEventParameters: Low2High). PPS2 is aligned to the second
 * on its rising edge (Polarity Low2High). So, with PPS2 connected to EventA or EventB, the event times are whole seconds.
 *
 * Hardware:
 * This example needs a mosaic-G5 P3 or P6: the mosaic-X5 does not have a PPS2 output.
 * Connect the PPS2 output to the EVENTA or EVENTB input. Check the breakout's schematic for the pins. (Some breakouts have
 * links or jumpers for these signals.)
 *
 * Feel like supporting open source hardware?
 * Buy a board from SparkFun!
 * SparkFun Allband GNSS RTK Breakout - mosaic-G5 P3 (GPS-29208): https://www.sparkfun.com/sparkfun-allband-gnss-rtk-breakout-mosaic-g5-p3.html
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

// Callback: printEvent will be called when a new ExtEvent block arrives
void printEvent(sbfCallbackDataCommon_t *sbfData)
{
  sbfMessage *msg = myGNSS.getSbfMessagePtr(sbfData);

  // getSbfMessageFieldCallback returns an sbfAnyType. This converts automatically to double,
  // or can be read as its true type: .U1, .U2, .U4, .I4, .F4, .F8 etc.

  uint32_t tow = myGNSS.getSbfMessageFieldCallback(msg, "TOW").U4; // Time of week of the event: milliseconds
  Serial.print("TOW: ");
  Serial.print(tow);

  uint16_t wnc = myGNSS.getSbfMessageFieldCallback(msg, "WNc").U2; // Continuous week number
  Serial.print(" WNc: ");
  Serial.print(wnc);

  uint8_t source = myGNSS.getSbfMessageFieldCallback(msg, "Source").U1; // 1 = EventA, 2 = EventB
  Serial.print(" Source: ");
  Serial.print(source == 1 ? "EventA" : (source == 2 ? "EventB" : "Unknown"));

  uint8_t polarity = myGNSS.getSbfMessageFieldCallback(msg, "Polarity").U1; // 0 = rising edge, 1 = falling edge
  Serial.print(" Polarity: ");
  Serial.print(polarity == 0 ? "Rising Edge" : (polarity == 1 ? "Falling Edge" : "Unknown"));

  float offset = myGNSS.getSbfMessageFieldCallback(msg, "Offset").F4;        // Event time offset with respect to TOW: s
  double rxClkBias = myGNSS.getSbfMessageFieldCallback(msg, "RxClkBias").F8; // Receiver clock bias: s

  // The time of week of the event in the GNSS time scale: TOW / 1000 + Offset - RxClkBias (seconds)
  Serial.print(" Event time: ");
  if (rxClkBias < -1.0E10) // Do-Not-Use (-2E10): no PVT solution in the last 10 minutes
    Serial.print("N/A");
  else
  {
    double eventTime = ((double)tow / 1000.0) + (double)offset - rxClkBias;
    Serial.print(eventTime, 9); // Nanosecond resolution
    Serial.print(" s");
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

  // Configure PPS2: one pulse per second, 100 ms pulse width. The empty arguments are left unchanged
  if (myGNSS.sendCommand("setPPS2Parameters, sec1, , , , , 100.0") != SEPT_REPLY_ACK)
  {
    Serial.println("setPPS2Parameters failed! (PPS2 is only supported by the mosaic-G5) Freezing...");
    while (1)
      ;
  }

  // Add ExtEvent to an SBF Stream on our connection, "OnChange": each time an event is detected.
  // Call printEvent() each time an ExtEvent block arrives
  if (myGNSS.setAutoSBFcallbackPtr("ExtEvent", SEPT_INTERVAL_ONCHANGE, &printEvent) == false)
  {
    Serial.println("setAutoSBFcallbackPtr failed! Freezing...");
    while (1)
      ;
  }

  Serial.println("Waiting for events. Connect PPS2 to EVENTA or EVENTB");
}

void loop()
{
  myGNSS.checkSeptentrio(); // Check for the arrival of new data and process it.
  myGNSS.checkCallbacks();  // Check if any callbacks are waiting to be processed.
}
