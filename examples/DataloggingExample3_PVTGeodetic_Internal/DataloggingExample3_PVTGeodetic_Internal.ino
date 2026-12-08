/*
 * @date 2026
 * @copyright Copyright (c) 2026, SparkFun Electronics Inc. This project is released under the MIT License.
 *
 * SPDX-License-Identifier: MIT
 *
 * Logging the PVTGeodetic SBF block to the mosaic's own SD card (internal logging)
 * SparkFun Electronics
 *
 * This example shows how to log the Septentrio mosaic PVTGeodetic block (block number 4007) to the SD card
 * connected to the mosaic module itself: the "internal" disk, DSK1. The data does not pass through the
 * microcontroller.
 *
 * logSBF("PVTGeodetic", SEPT_INTERVAL_SEC1, true, SEPT_LOG_INTERNAL) adds PVTGeodetic to an SBF Stream whose
 * connection descriptor (Cd) is DSK1. setInternalLogFileNaming("FileName", "pvt_log") sets the log file name: the
 * SBF blocks are written to pvt_log.sbf. startInternalLogging() enables SBF output to DSK1.
 *
 * pvt_log.sbf can be opened with Septentrio's RxTools (e.g. SBF Converter or SBF Analyzer).
 *
 * While logging, the example polls the DiskStatus block (block number 4059) once per second and prints the disk
 * status and usage. "writing" (the DISK_ACTIVITY bit) shows that data is being written to the disk once per second.
 * Press any key to stop logging.
 *
 * The SparkFun mosaic-X5 and mosaic-T breakouts have a microSD socket. The SparkFun mosaic-G5 P3 breakout has an SD
 * socket. The card must be formatted FAT32.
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
 * Connect a mosaic COM port to the Thing Plus UART: GNSS TX to Thing Plus RX (GPIO16); GNSS RX to Thing Plus TX
 * (GPIO17); GND to GND If you are using a different board, change the pin definitions below The mosaic COM ports
 * default to 115200 baud Insert a FAT32-formatted SD card into the SD socket on the mosaic breakout Open the serial
 * monitor at 115200 baud to see the output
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

  // The receiver keeps its DSK1 Streams too. Remove any left by a previous run of this example.
  // Comment this line out if you have set up internal logging Streams which you want to keep.
  myGNSS.clearStreams("DSK1");

  // Make sure the disk is mounted. (It is mounted automatically when the receiver starts, if a card is present)
  myGNSS.sendCommand("exeManageDisk, DSK1, Mount");

  // Log to a file called pvt_log.sbf. Other options: "Incremental" naming, or IGS naming - see the Reference Guide
  bool success = myGNSS.setInternalLogFileNaming("FileName", "pvt_log");

  // Add PVTGeodetic to a DSK1 SBF Stream, at an interval of one second
  success &= myGNSS.logSBF("PVTGeodetic", SEPT_INTERVAL_SEC1, true, SEPT_LOG_INTERNAL);

  // Start logging: enable SBF output to DSK1
  success &= myGNSS.startInternalLogging(true, false); // sbf = true, nmea = false

  if (success == false)
  {
    Serial.println("Internal logging configuration failed! Freezing...");
    while (1)
      ;
  }

  Serial.println("Logging PVTGeodetic to DSK1. Press any key to stop logging.");
}

void loop()
{
  // Poll the DiskStatus block. The receiver replies at its next PVT epoch, so this prints once per second
  if (myGNSS.getSBF("DiskStatus") == true)
  {
    // DiskStatus contains one DiskData sub-block for each disk
    uint16_t numDisks = myGNSS.getSBFsubBlockCount("DiskStatus");
    if (numDisks == 0)
      Serial.println("No disk detected! Is the card inserted?");

    for (uint16_t disk = 0; disk < numDisks; disk++)
    {
      sbfAnyType status, usageMSB, usageLSB, size, error;
      myGNSS.getSBFsubBlockField("DiskStatus", disk, "Status", &status);
      myGNSS.getSBFsubBlockField("DiskStatus", disk, "DiskUsageMSB", &usageMSB);
      myGNSS.getSBFsubBlockField("DiskStatus", disk, "DiskUsageLSB", &usageLSB);
      myGNSS.getSBFsubBlockField("DiskStatus", disk, "DiskSize", &size);
      myGNSS.getSBFsubBlockField("DiskStatus", disk, "Error", &error);

      Serial.print("DSK");
      Serial.print(disk + 1);
      Serial.print(": ");
      Serial.print((status.U1 & 0x01) ? "mounted" : "not mounted"); // Bit 0: DISK_MOUNTED
      if (status.U1 & 0x04) // Bit 2: DISK_ACTIVITY - set for one second each time data is written to the disk
        Serial.print(", writing");
      if (status.U1 & 0x08) // Bit 3: LOGGING_ENABLED - set while a file is open. (The file may be closed between writes)
        Serial.print(", file open");
      if (status.U1 & 0x02) // Bit 1: DISK_FULL
        Serial.print(", FULL");

      if (!((usageMSB.U2 == 65535) && (usageLSB.U4 == 4294967295UL))) // Check the usage is valid
      {
        double usage = ((double)usageMSB.U2 * 4294967296.0) + (double)usageLSB.U4; // Bytes
        Serial.print(". Used: ");
        Serial.print(usage / 1048576.0, 3); // Print in megabytes
        Serial.print(" of ");
        Serial.print(size.U4);
        Serial.print(" MB");
      }

      if (error.U1 != 0)
      {
        Serial.print(". Error: ");
        Serial.print(error.U1);
      }

      Serial.println();
    }
  }

  if (keyPressed()) // Check if the user wants to stop logging
  {
    myGNSS.stopInternalLogging(); // Stop logging: disable SBF and NMEA output to DSK1
    myGNSS.logSBF("PVTGeodetic", SEPT_INTERVAL_OFF, false, SEPT_LOG_INTERNAL); // Remove PVTGeodetic from the DSK1 Stream
    Serial.println("Logging stopped. Freezing...");
    while (1)
      ;
  }
}
