/*
 * @date 2026
 * @copyright Copyright (c) 2026, SparkFun Electronics Inc. This project is released under the MIT License.
 *
 * SPDX-License-Identifier: MIT
 *
 * Reading the AttEuler SBF block (dual-antenna attitude) using a callback
 * SparkFun Electronics
 *
 * This example shows how to configure a dual-antenna Septentrio mosaic-G5 P6 for GNSS attitude (heading, pitch and
 * roll) and read the AttEuler block (block number 5938) in a callback.
 *
 * The receiver is configured with:
 *   setFrontendMode, DualAnt               Use both antenna inputs (Main and Aux1)
 *   setAttitudeOffset, 0.0, 0.0            Set the heading and pitch offsets to zero
 *   setGNSSAttitude, MultiAntenna, Fixed   Compute the attitude from the Main-Aux1 baseline, using fixed ambiguities
 *
 * The frontend mode only takes effect after a reset, and only if it is stored in the boot configuration. So, if the
 * receiver is not already in DualAnt mode, the example sets it, copies the current configuration to the boot
 * configuration (exeCopyConfigFile, Current, Boot) and resets the receiver. This happens once: the receiver then
 * boots in DualAnt mode. Note: the whole current configuration is copied to the boot configuration, not just the
 * frontend mode. Set changeFrontendMode to false if you do not want this.
 *
 * setAutoSBFcallbackPtr("AttEuler", attitudeInterval, &printAttitude) adds AttEuler to an SBF Stream on our
 * connection, and tells the library to call printAttitude() each time the block arrives. Call checkSeptentrio() and
 * checkCallbacks() regularly. attitudeInterval defaults to one second. AttEuler supports "Flex Rate", so any interval
 * can be used. Note: SEPT_INTERVAL_ONCHANGE outputs AttEuler at the receiver's default PVT rate, which depends on its
 * permissions - 100 Hz on the mosaic-G5 P6. That is too fast to print at 115200 baud.
 *
 * The callback prints the TOW, WNc, Mode, Info, Heading, Pitch and Roll. Roll is only available with three antennas:
 * it is zero in Modes 1 and 2.
 *
 * The Heading is the bearing of the Aux1 antenna from the Main antenna (clockwise from North); the Pitch is positive
 * when Aux1 is higher than Main (minus the attitude offsets). See Appendix A of the Firmware Reference Guide.
 *
 * The example also adds the AuxAntPositions block (block number 5942), at the same interval. A second callback,
 * printBaseline(), prints the position of Aux1 relative to Main - DeltaEast, DeltaNorth and DeltaUp, in metres - and
 * the baseline length: sqrt(DeltaEast^2 + DeltaNorth^2 + DeltaUp^2). AuxAntPositions contains one sub-block per
 * auxiliary antenna: the fields are read with getSbfMessageSubBlockFieldCallback().
 *
 * Antenna setup (see "How To..." in the Firmware Reference Guide): by default, the Main and Aux1 antennas are
 * aligned with the longitudinal axis of the vehicle, with Main behind Aux1. Use cables of approximately the same
 * length and keep the antennas at the same height. If the baseline is perpendicular to the vehicle, change the
 * heading offset to 90 (Aux1 on the right of Main) or -90 (Aux1 on the left).
 *
 * Hardware:
 * This example needs a dual-antenna Septentrio mosaic-G5 P6, and two GNSS antennas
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

// The AttEuler output interval. Change this if required (e.g. SEPT_INTERVAL_MSEC100 for 10 Hz).
// SEPT_INTERVAL_ONCHANGE would output AttEuler at the receiver's default PVT rate: 100 Hz on the mosaic-G5 P6
const sept_interval_e attitudeInterval = SEPT_INTERVAL_SEC1;

// Set this to false if you do not want the example to change the frontend mode, save the configuration to the boot
// configuration and reset the receiver
const bool changeFrontendMode = true;

// The AttEuler Mode, as text
const char *attitudeModeText(uint16_t mode)
{
  switch (mode)
  {
  case 0:
    return "No attitude";
  case 1:
    return "Heading and pitch (Float)";
  case 2:
    return "Heading, Pitch (Fixed)";
  case 3:
    return "Heading, Pitch, Roll (Float)";
  case 4:
    return "Heading, Pitch, Roll (Fixed)";
  default:
    return "Unknown";
  }
}

// Print an angle, or "N/A" if it is the Do-Not-Use value (-2E10)
void printAngle(const char *name, float angle)
{
  Serial.print(name);
  if (angle < -1.0E10)
    Serial.print("N/A");
  else
    Serial.print(angle, 2);
}

// Callback: printBaseline will be called when a new AuxAntPositions block arrives
void printBaseline(sbfCallbackDataCommon_t *sbfData)
{
  sbfMessage *msg = myGNSS.getSbfMessagePtr(sbfData);

  // AuxAntPositions contains one sub-block for each auxiliary antenna. The mosaic-G5 P6 has one: Aux1
  for (uint16_t i = 0; i < myGNSS.getSbfMessageSubBlockCountCallback(msg); i++)
  {
    Serial.print("Aux");
    Serial.print(myGNSS.getSbfMessageSubBlockFieldCallback(msg, i, "AuxAntID").U1); // 1 = Aux1
    Serial.print(" baseline: ");

    // If Error is not 0, the positions are all set to their Do-Not-Use value
    uint8_t error = myGNSS.getSbfMessageSubBlockFieldCallback(msg, i, "Error").U1; // 0 = no error; 1 = not enough measurements
    if (error != 0)
    {
      Serial.print("N/A. Error code: ");
      Serial.println(error);
      continue;
    }

    double east = myGNSS.getSbfMessageSubBlockFieldCallback(msg, i, "DeltaEast");   // Position relative to Main: m
    double north = myGNSS.getSbfMessageSubBlockFieldCallback(msg, i, "DeltaNorth"); // m
    double up = myGNSS.getSbfMessageSubBlockFieldCallback(msg, i, "DeltaUp");       // m
    double length = sqrt((east * east) + (north * north) + (up * up));              // Baseline length: m

    Serial.print(length, 3);
    Serial.print(" m  DeltaEast: ");
    Serial.print(east, 3);
    Serial.print(" DeltaNorth: ");
    Serial.print(north, 3);
    Serial.print(" DeltaUp: ");
    Serial.print(up, 3);

    uint8_t ambiguity = myGNSS.getSbfMessageSubBlockFieldCallback(msg, i, "AmbiguityType").U1; // 0 = Fixed; 1 = Float
    Serial.println(ambiguity == 0 ? " (Fixed)" : " (Float)");
  }
}

// Callback: printAttitude will be called when a new AttEuler block arrives
void printAttitude(sbfCallbackDataCommon_t *sbfData)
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

  uint16_t mode = myGNSS.getSbfMessageFieldCallback(msg, "Mode").U2; // Attitude mode: 0 to 4
  Serial.print(" Mode: ");
  Serial.print(mode);
  Serial.print(" (");
  Serial.print(attitudeModeText(mode));
  Serial.print(")");

  uint8_t info = myGNSS.getSbfMessageFieldCallback(msg, "Info").U1; // Bits 0-1: attitude source. 1 = multiple antennas
  Serial.print(" Info: ");
  Serial.print(info);

  printAngle(" Heading: ", myGNSS.getSbfMessageFieldCallback(msg, "Heading").F4); // Degrees
  printAngle(" Pitch: ", myGNSS.getSbfMessageFieldCallback(msg, "Pitch").F4);     // Degrees
  printAngle(" Roll: ", myGNSS.getSbfMessageFieldCallback(msg, "Roll").F4);       // Degrees

  Serial.println();
}

// Connect to the mosaic module using mySerial (defined above)
void connectGNSS()
{
  while (myGNSS.begin(mySerial) == false)
  {
    Serial.println("Septentrio GNSS not detected. Retrying...");
    delay(1000);
  }

  Serial.print("Connected on ");
  Serial.println(myGNSS.getConnectionDescriptor());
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

  connectGNSS();

  // The receiver keeps its SBF and NMEA Stream settings when the microcontroller restarts. Remove any Streams left
  // on this connection by a previous example, so we start from a clean slate.
  // Comment this line out if you have set up Streams on this connection which you want to keep.
  myGNSS.clearStreams();

  // Check the frontend mode. getFrontendMode replies with e.g. "FrontendMode, DualAnt"
  if ((myGNSS.sendCommand("getFrontendMode") == SEPT_REPLY_ACK) && (strstr(myGNSS.getCommandReply(), "DualAnt") == nullptr))
  {
    if (changeFrontendMode == false)
    {
      Serial.println("The receiver is not in DualAnt frontend mode. Set changeFrontendMode to true. Freezing...");
      while (1)
        ;
    }

    // Select DualAnt mode. This only takes effect after a reset, and only if it is in the boot configuration
    if (myGNSS.sendCommand("setFrontendMode, DualAnt") != SEPT_REPLY_ACK)
    {
      Serial.println("setFrontendMode failed! Does this receiver support two antennas? Freezing...");
      while (1)
        ;
    }

    Serial.println("Saving the configuration to the boot configuration, and resetting the receiver...");
    myGNSS.sendCommand("exeCopyConfigFile, Current, Boot"); // Copy the current configuration to the boot configuration
    myGNSS.sendCommand("exeResetReceiver, Hard, none");      // Hard reset: the receiver restarts with the boot configuration
    delay(10000);                                            // Give the receiver time to restart
    connectGNSS();
  }

  // Set the attitude offsets (heading, pitch) to zero
  bool success = (myGNSS.sendCommand("setAttitudeOffset, 0.0, 0.0") == SEPT_REPLY_ACK);

  // Compute the attitude from the Main-Aux1 baseline, using fixed ambiguities
  success &= (myGNSS.sendCommand("setGNSSAttitude, MultiAntenna, Fixed") == SEPT_REPLY_ACK);

  if (success == false)
  {
    Serial.println("Attitude configuration failed! Does this receiver support two antennas? Freezing...");
    while (1)
      ;
  }

  // Add AttEuler to an SBF Stream on our connection, at attitudeInterval (default: once per second).
  // Call printAttitude() each time an AttEuler block arrives
  success = myGNSS.setAutoSBFcallbackPtr("AttEuler", attitudeInterval, &printAttitude);

  // Add AuxAntPositions at the same interval. Call printBaseline() each time an AuxAntPositions block arrives
  success &= myGNSS.setAutoSBFcallbackPtr("AuxAntPositions", attitudeInterval, &printBaseline);

  if (success == false)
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
