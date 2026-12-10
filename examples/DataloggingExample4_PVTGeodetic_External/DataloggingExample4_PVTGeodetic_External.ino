/*
 * @date 2026
 * @copyright Copyright (c) 2026, SparkFun Electronics Inc. This project is released under the MIT License.
 *
 * SPDX-License-Identifier: MIT
 *
 * Logging the PVTGeodetic SBF block to an SD card connected to the microcontroller (external logging)
 * SparkFun Electronics
 *
 * This example shows how to log the Septentrio mosaic PVTGeodetic block (block number 4007) to an SD card connected
 * to the microcontroller: "external" logging.
 *
 * logSBF("PVTGeodetic", SEPT_INTERVAL_SEC1) adds PVTGeodetic to an SBF Stream on our connection, and tells the
 * library to copy each complete PVTGeodetic block - header, data and CRC - into its file buffer (a ring buffer).
 * setFileBufferSize() sets the size of the file buffer: it must be called before begin(). The sketch extracts the
 * data from the file buffer with extractFileBufferData() and writes it to the SD card in blocks of 512 bytes. The
 * file is called PVT_GEO.sbf. It can be opened with Septentrio's RxTools (e.g. SBF Converter or SBF Analyzer).
 *
 * Before logging starts, the sketch polls the ReceiverTime block (getReceiverTime) until the UTC date and time are valid
 * and the receiver time is fully synchronized (SyncLevel bits 0-2 set). It then sets the ESP32 clock to UTC, so the log
 * file gets the correct (UTC) creation and modification times. The log file is only created after the clock is set.
 *
 * The log file is flushed to the SD card once a minute (see flushInterval), so a reset or power loss loses at most the
 * last minute of data - and the file size and modification time on the card stay up to date.
 *
 * Press any key to stop logging. Any data left in the file buffer is written to the card, and the file is closed.
 * Note: opening the serial monitor resets the ESP32. The sketch then starts again and overwrites the log file. So press a
 * key in the same serial monitor session to stop logging, before removing the SD card.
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
 * default to 115200 baud Insert a FAT32-formatted microSD card into the socket on the Thing Plus. Change sd_cs
 * (below) if you are using a different board Open the serial monitor at 115200 baud to see the output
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

#include <SPI.h>
#include <SD.h>

#if defined(ARDUINO_ARCH_ESP32)
#include <sys/time.h> // settimeofday
#include <time.h>     // tzset
#endif

File myFile; // The log file

const int sd_cs = 5; // The SD card chip select pin. Thing Plus C: GPIO5. Change this if required

#define sdWriteSize 512      // Write data to the SD card in blocks of 512 bytes
#define fileBufferSize 16384 // Allocate 16KBytes of RAM for the library's file buffer
uint8_t *myBuffer;           // Use myBuffer to hold the data while we write it to SD card

unsigned long lastPrint; // Record when the last Serial print took place
unsigned long bytesWritten = 0; // Count the bytes written to the SD card

const unsigned long flushInterval = 60000; // Flush the log file to the SD card once per minute (milliseconds)
unsigned long lastFlush; // Record when the log file was last flushed

const char *fileName = "/PVT_GEO.sbf"; // The name of the log file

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

  while (Serial.available()) // Make sure the Serial buffer is empty
    Serial.read();

  Serial.println("Initializing SD card...");

  if (!SD.begin(sd_cs))
  {
    Serial.println("Card failed, or not present. Freezing...");
    while (1)
      ;
  }
  Serial.println("SD card initialized.");

  myGNSS.setFileBufferSize(fileBufferSize); // setFileBufferSize must be called _before_ .begin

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

  // Poll the ReceiverTime block until the UTC date and time are valid, and the receiver time is fully synchronized.
  // getReceiverTime() returns true when the block arrives - at the receiver's next PVT epoch: up to one second
  Serial.println("Waiting for valid UTC time from the GNSS...");
  while (true)
  {
    if ((myGNSS.getReceiverTime() == true) && myGNSS.getDateValid() && myGNSS.getTimeValid() &&
        ((myGNSS.getSyncLevel() & 0x07) == 0x07)) // SyncLevel bits 0-2 (WNSET, TOWSET, FINETIME): full synchronization
      break;
    Serial.println("UTC time not yet valid. Retrying...");
    delay(1000);
  }

  char dateTime[32];
  snprintf(dateTime, sizeof(dateTime), "%04d-%02d-%02d %02d:%02d:%02d", myGNSS.getYear(), myGNSS.getMonth(), myGNSS.getDay(),
           myGNSS.getHour(), myGNSS.getMinute(), myGNSS.getSecond());
  Serial.print("GNSS UTC time: ");
  Serial.println(dateTime);

#if defined(ARDUINO_ARCH_ESP32)
  // Set the ESP32 clock to UTC, so the log file gets the correct creation and modification times.
  // The FAT file times are local time: setting TZ to UTC0 makes local time = UTC
  setenv("TZ", "UTC0", 1);
  tzset();
  struct timeval now = {(time_t)myGNSS.getUnixEpoch(), 0}; // Seconds since 1970-01-01 00:00:00 UTC
  settimeofday(&now, nullptr);
  Serial.println("ESP32 clock set to UTC");
#else
  Serial.println("Note: the clock is only set on ESP32. The log file times may not be valid");
#endif

  myFile = SD.open(fileName, FILE_WRITE); // Create the log file. (On ESP32, an existing file is overwritten)
  if (!myFile)
  {
    Serial.println("Failed to create the log file! Freezing...");
    while (1)
      ;
  }

  // Add PVTGeodetic to an SBF Stream on our connection, at an interval of one second.
  // Copy each PVTGeodetic block into the file buffer
  if (myGNSS.logSBF("PVTGeodetic", SEPT_INTERVAL_SEC1) == false)
  {
    Serial.println("logSBF failed! Freezing...");
    while (1)
      ;
  }

  myBuffer = new uint8_t[sdWriteSize]; // Create our own buffer to hold the data while we write it to SD card

  Serial.print("Logging PVTGeodetic to the SD card (");
  Serial.print(fileName);
  Serial.println("). Press any key to stop logging.");

  lastPrint = millis(); // Initialize lastPrint
  lastFlush = millis(); // Initialize lastFlush
}

void loop()
{
  myGNSS.checkSeptentrio(); // Check for the arrival of new data and process it.

  while (myGNSS.fileBufferAvailable() >= sdWriteSize) // Check to see if we have at least sdWriteSize waiting in the buffer
  {
    myGNSS.extractFileBufferData(myBuffer, sdWriteSize); // Extract exactly sdWriteSize bytes from the file buffer and put them into myBuffer

    myFile.write(myBuffer, sdWriteSize); // Write exactly sdWriteSize bytes from myBuffer to the log file on the SD card
    bytesWritten += sdWriteSize;

    myGNSS.checkSeptentrio(); // Check for the arrival of new data and process it.
  }

  if ((millis() - lastFlush) >= flushInterval) // Flush the log file once per minute
  {
    myFile.flush(); // Write any cached data to the card, and update the file size and modification time
    Serial.println("Log file flushed to the SD card");
    lastFlush = millis(); // Update lastFlush
  }

  if ((millis() - lastPrint) > 1000) // Print the progress once per second
  {
    Serial.print("Bytes written to SD: ");
    Serial.print(bytesWritten);
    Serial.print(" Waiting in the file buffer: ");
    Serial.println(myGNSS.fileBufferAvailable());

    uint16_t maxBufferBytes = myGNSS.getMaxFileBufferAvail(); // Get how full the file buffer has been (not how full it is now)

    if (maxBufferBytes > ((fileBufferSize / 5) * 4)) // Warn the user if fileBufferSize was more than 80% full
    {
      Serial.println("Warning: the file buffer has been over 80% full. Some data may have been lost.");
    }

    lastPrint = millis(); // Update lastPrint
  }

  if (keyPressed()) // Check if the user wants to stop logging
  {
    uint16_t remainingBytes = myGNSS.fileBufferAvailable(); // Check if there are any bytes remaining in the file buffer

    while (remainingBytes > 0) // While there is still data in the file buffer
    {
      uint16_t bytesToWrite = remainingBytes; // Write the remaining bytes to SD card sdWriteSize bytes at a time
      if (bytesToWrite > sdWriteSize)
      {
        bytesToWrite = sdWriteSize;
      }

      myGNSS.extractFileBufferData(myBuffer, bytesToWrite); // Extract bytesToWrite bytes from the file buffer and put them into myBuffer

      myFile.write(myBuffer, bytesToWrite); // Write bytesToWrite bytes from myBuffer to the log file on the SD card
      bytesWritten += bytesToWrite;

      remainingBytes -= bytesToWrite; // Decrement remainingBytes
    }

    myFile.close(); // Close the log file

    myGNSS.logSBF("PVTGeodetic", SEPT_INTERVAL_OFF, false); // Stop the PVTGeodetic output and logging

    Serial.print("Logging stopped. ");
    Serial.print(bytesWritten);
    Serial.print(" bytes written to ");
    Serial.print(fileName);
    Serial.println(". Freezing...");
    while (1)
      ;
  }
}
