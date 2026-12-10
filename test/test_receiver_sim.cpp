#include <cstddef>
// Integration test: the library talking to a simulated mosaic receiver.
//
// The simulator answers ASCII commands the way the receiver does ("$R: ..." / "$R? ..." followed by the
// "COM1>" prompt), keeps its own SBF / NMEA Stream table, outputs blocks for exeSBFOnce and for its
// Streams, and can inject NMEA sentences and RTCM frames interleaved with everything else.
//
// Build: g++ -std=c++11 -Wall -DSFE_SEPTENTRIO_GNSS_NATIVE -I../src test_receiver_sim.cpp ../src/septentrio_GNSS.cpp
//        ../src/septentrio_GNSS_messages.cpp ../src/rtcmDataFields.cpp ../src/sfe_debug.cpp -o test_receiver_sim
#include "SparkFun_Septentrio_GNSS.h"
#include <cmath>
#include <cstdio>
#include <deque>
#include <string>
#include <vector>

using namespace SparkFun_Septentrio_GNSS;

static int failures = 0;
#define CHECK(c)                                          \
  do                                                      \
  {                                                       \
    if (!(c))                                             \
    {                                                     \
      printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #c); \
      failures++;                                         \
    }                                                     \
  } while (0)

// An independent CRC-CCITT (XModem) implementation, checked against the standard check value
static uint16_t crcXmodem(const uint8_t *d, size_t n)
{
  uint16_t crc = 0;
  for (size_t i = 0; i < n; i++)
  {
    crc ^= (uint16_t)(d[i] << 8);
    for (int b = 0; b < 8; b++)
      crc = (crc & 0x8000) ? (uint16_t)((crc << 1) ^ 0x1021) : (uint16_t)(crc << 1);
  }
  return crc;
}

static uint32_t crc24q(const uint8_t *d, size_t n)
{
  uint32_t crc = 0;
  for (size_t i = 0; i < n; i++)
  {
    crc ^= (uint32_t)d[i] << 16;
    for (int b = 0; b < 8; b++)
    {
      crc <<= 1;
      if (crc & 0x1000000)
        crc ^= 0x1864CFB;
    }
  }
  return crc & 0xFFFFFF;
}

// Build an SBF block with a correct CRC
static std::vector<uint8_t> makeBlock(uint16_t number, uint8_t rev, std::vector<uint8_t> body /* from offset 8 */)
{
  while ((body.size() + 8) % 4)
    body.push_back(0);
  std::vector<uint8_t> b(8);
  b[0] = '$';
  b[1] = '@';
  uint16_t id = (uint16_t)(number | (rev << 13));
  uint16_t len = (uint16_t)(body.size() + 8);
  b[4] = id & 0xFF;
  b[5] = id >> 8;
  b[6] = len & 0xFF;
  b[7] = len >> 8;
  b.insert(b.end(), body.begin(), body.end());
  uint16_t crc = crcXmodem(&b[4], b.size() - 4);
  b[2] = crc & 0xFF;
  b[3] = crc >> 8;
  return b;
}

template <typename T>
static void put(std::vector<uint8_t> &v, size_t off, T x)
{
  if (v.size() < off + sizeof(T))
    v.resize(off + sizeof(T));
  memcpy(&v[off], &x, sizeof(T));
}

static std::vector<uint8_t> pvtGeodetic(uint32_t tow, double latDeg, double lonDeg, double h)
{
  std::vector<uint8_t> body(96 - 8, 0);
  put(body, 0, tow);
  put(body, 4, (uint16_t)2400);
  body[6] = 4; // Mode: RTK fixed
  body[7] = 0; // Error
  put(body, 8, latDeg / 57.29577951308232);
  put(body, 16, lonDeg / 57.29577951308232);
  put(body, 24, h);
  put(body, 32, 47.25f);         // Undulation
  body[66] = 17;                 // NrSV at offset 74
  put(body, 90 - 8, (uint16_t)123); // HAccuracy 1.23 m
  return makeBlock(4007, 2, body);
}

static std::vector<uint8_t> receiverTime(uint32_t tow)
{
  std::vector<uint8_t> body(24 - 8, 0);
  put(body, 0, tow);
  put(body, 4, (uint16_t)2400);
  body[6] = 26; // UTCYear
  body[7] = 12;
  body[8] = 3;
  body[9] = 16;
  body[10] = 30;
  body[11] = 59;
  body[12] = 18; // DeltaLS
  body[13] = 7;  // SyncLevel
  return makeBlock(5914, 0, body);
}

static std::string nmea(const std::string &body) // body without $ and *hh
{
  uint8_t c = 0;
  for (char ch : body)
    c ^= (uint8_t)ch;
  char tail[8];
  snprintf(tail, sizeof(tail), "*%02X\r\n", c);
  return "$" + body + tail;
}

// RTCM 1033 frame: DF002 1033, DF003 station, antenna descriptor, serial, receiver type, firmware, receiver serial
static std::vector<uint8_t> makeRtcm1033(uint16_t station, const std::string &ant, const std::string &antSer,
                                     const std::string &rxType, const std::string &fw, const std::string &rxSer)
{
  std::vector<uint8_t> bits;
  auto add = [&](uint64_t v, int n)
  {
    for (int i = n - 1; i >= 0; i--)
      bits.push_back((uint8_t)((v >> i) & 1));
  };
  auto addStr = [&](const std::string &s)
  {
    add(s.size(), 8);
    for (char c : s)
      add((uint8_t)c, 8);
  };
  add(1033, 12);
  add(station, 12);
  addStr(ant);
  add(0, 8); // DF031 setup ID
  addStr(antSer);
  addStr(rxType);
  addStr(fw);
  addStr(rxSer);
  while (bits.size() % 8)
    bits.push_back(0);
  std::vector<uint8_t> msg(bits.size() / 8);
  for (size_t i = 0; i < bits.size(); i++)
    if (bits[i])
      msg[i / 8] |= (uint8_t)(0x80 >> (i % 8));
  std::vector<uint8_t> f = {0xD3, (uint8_t)(msg.size() >> 8), (uint8_t)(msg.size() & 0xFF)};
  f.insert(f.end(), msg.begin(), msg.end());
  uint32_t crc = crc24q(f.data(), f.size());
  f.push_back((uint8_t)(crc >> 16));
  f.push_back((uint8_t)(crc >> 8));
  f.push_back((uint8_t)crc);
  return f;
}

// Bus-lock checking: when lockCheckEnabled is true, every bus access must happen while LockingGNSS holds its lock
static bool lockCheckEnabled = false;
static bool lockHeld = false;
static int lockViolations = 0;
static void checkLockHeld(void)
{
  if (lockCheckEnabled && !lockHeld)
    lockViolations++;
}

// A subclass which overrides the bus-lock hooks, as an RTOS user would with a (non-recursive) mutex
class LockingGNSS : public SFE_SEPTENTRIO_GNSS
{
public:
  int creates = 0, locks = 0, unlocks = 0, deletes = 0, nested = 0, unbalanced = 0;
  bool failLock = false;
  bool createLock(void) override
  {
    creates++;
    return true;
  }
  bool lock(void) override
  {
    if (failLock)
      return false;
    if (lockHeld)
      nested++; // A non-recursive mutex would deadlock here
    lockHeld = true;
    locks++;
    return true;
  }
  void unlock(void) override
  {
    if (!lockHeld)
      unbalanced++;
    lockHeld = false;
    unlocks++;
  }
  void deleteLock(void) override { deletes++; }
};

class SimReceiver : public GNSSDeviceBus
{
public:
  std::deque<uint8_t> out; // Receiver -> host
  std::string line;        // Host -> receiver: the command being received
  std::vector<std::string> commands;
  struct Stream
  {
    std::string cd = "none", msgs = "none", interval = "off";
  } sbf[10], nmeaS[10];
  bool stuffBeforeReply = false; // Interleave some periodic output before each reply

  SimReceiver()
  {
    sbf[0].cd = "DSK1"; // The user's own internal logging Stream - must not be touched
    sbf[0].msgs = "PVTGeodetic";
    sbf[0].interval = "sec10";
  }

  uint16_t available()
  {
    checkLockHeld();
    return (uint16_t)std::min<size_t>(out.size(), 0xFFFF);
  }
  uint16_t readBytes(uint8_t *d, uint16_t n)
  {
    checkLockHeld();
    uint16_t i = 0;
    while ((i < n) && !out.empty())
    {
      d[i++] = out.front();
      out.pop_front();
    }
    return i;
  }
  uint16_t writeBytes(const uint8_t *d, uint16_t n)
  {
    checkLockHeld();
    for (uint16_t i = 0; i < n; i++)
    {
      char c = (char)d[i];
      if (c == '\n')
      {
        if (!line.empty() && line.back() == '\r')
          line.pop_back();
        command(line);
        line.clear();
      }
      else
        line += c;
    }
    return n;
  }
  void emit(const std::string &s) { out.insert(out.end(), s.begin(), s.end()); }
  void emit(const std::vector<uint8_t> &v) { out.insert(out.end(), v.begin(), v.end()); }

  static std::vector<std::string> split(const std::string &s)
  {
    std::vector<std::string> f;
    std::string cur;
    for (char c : s)
    {
      if (c == ',')
      {
        f.push_back(cur);
        cur.clear();
      }
      else if (c != ' ')
        cur += c;
    }
    f.push_back(cur);
    return f;
  }

  void command(const std::string &cmd)
  {
    commands.push_back(cmd);
    if (stuffBeforeReply)
    {
      emit(pvtGeodetic(1000, 1, 2, 3));
      emit(nmea("GPGGA,123519.00,4807.0380000,N,01131.0000000,E,4,08,0.9,545.4,M,46.9,M,1.0,0000"));
    }
    if (cmd.empty())
    {
      emit("\r\nCOM1>");
      return;
    }
    auto f = split(cmd);
    if (f[0] == "setSBFOutput" || f[0] == "setNMEAOutput")
    {
      int n = atoi(f[1].c_str() + 6);
      Stream &s = (f[0] == "setSBFOutput") ? sbf[n - 1] : nmeaS[n - 1];
      s.cd = f[2];
      s.msgs = f[3];
      s.interval = f[4];
      emit("$R: " + cmd + "\r\n  " + f[0].substr(3) + ", Stream" + std::to_string(n) + ", " + s.cd + ", " + s.msgs + ", " + s.interval + "\r\nCOM1>");
      return;
    }
    if (f[0] == "getSBFOutput" || f[0] == "getNMEAOutput")
    {
      std::string r = "$R: " + cmd + "\r\n";
      Stream *st = (f[0] == "getSBFOutput") ? sbf : nmeaS;
      for (int i = 0; i < 10; i++)
        r += "  " + f[0].substr(3) + ", Stream" + std::to_string(i + 1) + ", " + st[i].cd + ", " + st[i].msgs + ", " + st[i].interval + "\r\n";
      emit(r + "COM1>");
      return;
    }
    if (f[0] == "exeSBFOnce")
    {
      emit("$R: " + cmd + "\r\n  SBFOnce, " + f[1] + ", " + f[2] + "\r\nCOM1>");
      if (f[2] == "PVTGeodetic")
        emit(pvtGeodetic(345600000, 40.0901, -105.1850, 1600.5));
      else if (f[2] == "ReceiverTime")
        emit(receiverTime(345600000));
      return;
    }
    if (f[0] == "exeNMEAOnce")
    {
      emit("$R: " + cmd + "\r\n  NMEAOnce, " + f[1] + ", " + f[2] + "\r\nCOM1>");
      emit(nmea("GPGGA,172814.00,3723.4655000,N,12202.2696000,W,4,12,0.8,18.9,M,-25.7,M,1.0,0000"));
      return;
    }
    if (f[0] == "setRTCMv3Interval" || f[0] == "setRTCMv3Output" || f[0] == "setDataInOut" || f[0] == "setFileNaming")
    {
      emit("$R: " + cmd + "\r\n  " + f[0].substr(3) + ", ...\r\nCOM1>");
      return;
    }
    emit("$R? " + cmd + ": Invalid command!\r\nCOM1>");
  }
};

static int sbfCallbacks = 0;
static double cbLat = 0;
static uint32_t cbTow = 0;
static SFE_SEPTENTRIO_GNSS *gnssPtr;

static void pvtCallback(sbfCallbackDataCommon_t *d)
{
  sbfCallbacks++;
  sbfMessage *m = gnssPtr->getSbfMessagePtr(d);
  cbLat = gnssPtr->getSbfMessageFieldCallback(m, "Latitude") * 57.29577951308232;
  cbTow = gnssPtr->getSbfMessageFieldCallback(m, "TOW").U4;
}

static int ggaCallbacks = 0;
static std::string ggaTime, ggaNS;
static double ggaLat = 0;
static void ggaCallback(nmeaCallbackDataCommon_t *d)
{
  ggaCallbacks++;
  nmeaMessage *m = gnssPtr->getNmeaMessagePtr(d);
  ggaTime = gnssPtr->getNmeaMessageFieldCallback(m, "time");
  ggaNS = gnssPtr->getNmeaMessageFieldCallback(m, "NS");
  ggaLat = atof(gnssPtr->getNmeaMessageFieldCallback(m, "lat").c_str());
}

static int rtcmCallbacks = 0;
static uint16_t rtcmStation = 0;
static char rtcmAnt[64], rtcmFw[64];
static void rtcmCallback1033(rtcmCallbackDataCommon_t *d)
{
  rtcmCallbacks++;
  rtcmMessage *m = gnssPtr->getRtcmMessagePtr(d);
  rtcmStation = (uint16_t)gnssPtr->getRtcmMessageFieldCallback(m, "DF003").raw;
  gnssPtr->getRtcmMessageStringCallback(m, "DF030", rtcmAnt, sizeof(rtcmAnt));
  gnssPtr->getRtcmMessageStringCallback(m, "DF230", rtcmFw, sizeof(rtcmFw));
}

int main()
{
  // The CRC used by the test is the standard CRC-CCITT (XModem): check value 0x31C3
  CHECK(crcXmodem((const uint8_t *)"123456789", 9) == 0x31C3);

  SimReceiver rx;
  SFE_SEPTENTRIO_GNSS gnss;
  gnssPtr = &gnss;
  gnss.setFileBufferSize(4096);
  gnss.setRTCMBufferSize(2048);

  // ---- begin: escape sequence, Cd detection, Stream table
  CHECK(gnss.begin(rx, 200));
  CHECK(strcmp(gnss.getConnectionDescriptor(), "COM1") == 0);
  CHECK(rx.commands.size() >= 3 && rx.commands[0] == "SSSSSSSSSS");
  CHECK(gnss.getSBFStream(1)->inUse && strcmp(gnss.getSBFStream(1)->cd, "DSK1") == 0);
  CHECK(!gnss.getSBFStream(2)->inUse);

  // ---- Polling
  CHECK(gnss.getPVTGeodetic(200));
  CHECK(fabs(gnss.getLatitude() - 40.0901) < 1e-9);
  CHECK(fabs(gnss.getLongitude() - -105.1850) < 1e-9);
  CHECK(fabs(gnss.getHeight() - 1600.5) < 1e-9);
  CHECK(fabs(gnss.getUndulation() - 47.25f) < 1e-6);
  CHECK(fabs(gnss.getAltitudeMSL() - (1600.5 - 47.25)) < 1e-6);
  CHECK(gnss.getTOW() == 345600000);
  CHECK(gnss.getWNc() == 2400);
  CHECK(gnss.getPVTMode() == 4 && gnss.getPVTValid());
  CHECK(gnss.getSIV() == 17);
  CHECK(fabs(gnss.getHorizontalAccuracy() - 1.23f) < 1e-5);
  CHECK(rx.commands.back() == "exeSBFOnce, COM1, PVTGeodetic");

  CHECK(gnss.getReceiverTime(200));
  CHECK(gnss.getYear() == 2026 && gnss.getMonth() == 12 && gnss.getDay() == 3);
  CHECK(gnss.getHour() == 16 && gnss.getMinute() == 30 && gnss.getSecond() == 59);
  CHECK(gnss.getDateValid() && gnss.getTimeValid());
  CHECK(gnss.getUnixEpoch() == 1796315459UL); // 2026-12-03 16:30:59 UTC

  // A block which cannot be polled
  CHECK(!gnss.getSBF("GPSNav", 50));

  // NMEA polling
  CHECK(gnss.getNMEA("GGA", 200));
  sfe_string_t val;
  CHECK(gnss.getNMEAfield("GGA", "time", val) && val == "172814.00");
  CHECK(gnss.getNMEAfield("GGA", "EW", val) && val == "W");

  // ---- Periodic: Stream allocation. Stream1 belongs to the user (DSK1) and must not be used
  CHECK(gnss.setAutoSBF("PVTGeodetic", SEPT_INTERVAL_SEC1));
  CHECK(rx.commands.back() == "setSBFOutput, Stream2, COM1, PVTGeodetic, sec1");
  CHECK(gnss.setAutoSBF("ReceiverTime", SEPT_INTERVAL_SEC1));
  CHECK(rx.commands.back() == "setSBFOutput, Stream2, COM1, PVTGeodetic+ReceiverTime, sec1");
  CHECK(gnss.setAutoSBF("DOP", SEPT_INTERVAL_MSEC500));
  CHECK(rx.commands.back() == "setSBFOutput, Stream3, COM1, DOP, msec500");
  // Changing the interval moves the block to another Stream
  CHECK(gnss.setAutoSBF("ReceiverTime", SEPT_INTERVAL_MSEC500));
  CHECK(rx.sbf[1].msgs == "PVTGeodetic" && rx.sbf[2].msgs == "DOP+ReceiverTime");
  // Turning a block off frees its Stream when empty
  CHECK(gnss.setAutoSBF("PVTGeodetic", SEPT_INTERVAL_OFF));
  CHECK(rx.sbf[1].cd == "none" && rx.sbf[1].msgs == "none");
  CHECK(rx.sbf[0].cd == "DSK1" && rx.sbf[0].msgs == "PVTGeodetic"); // Untouched
  // A block without Flex Rate is forced to OnChange
  CHECK(gnss.setAutoSBF("GPSNav", SEPT_INTERVAL_SEC1));
  CHECK(rx.commands.back() == "setSBFOutput, Stream2, COM1, GPSNav, OnChange");
  CHECK(gnss.setAutoSBF("GPSNav", SEPT_INTERVAL_OFF));
  // Unknown block
  CHECK(!gnss.setAutoSBF("NoSuchBlock", SEPT_INTERVAL_SEC1));

  // ---- Periodic data, callbacks, interleaving with NMEA, RTCM and command replies
  CHECK(gnss.setAutoSBFcallbackPtr("PVTGeodetic", SEPT_INTERVAL_SEC1, pvtCallback));
  CHECK(gnss.setAutoNMEAcallbackPtr("GGA", SEPT_INTERVAL_SEC1, ggaCallback));
  CHECK(rx.commands.back() == "setNMEAOutput, Stream1, COM1, GGA, sec1");
  CHECK(gnss.setRTCMcallbackPtr(1033, rtcmCallback1033));
  CHECK(gnss.setRTCMv3Interval("RTCM1033", 10));
  CHECK(rx.commands.back() == "setRTCMv3Interval, RTCM1033, 10.0");

  rx.emit(pvtGeodetic(2000, 51.5, -0.1, 50));
  rx.emit(nmea("GPGGA,120000.00,5130.0000000,N,00006.0000000,W,4,10,0.8,45.0,M,47.0,M,1.0,0000"));
  rx.emit(makeRtcm1033(1234, "TRM59800.00     NONE", "12345", "SEPT MOSAIC-G5", "1.1.1", "3001234"));
  std::vector<uint8_t> bad = pvtGeodetic(3000, 10, 10, 10);
  bad[20] ^= 0xFF; // Corrupt: CRC fail
  rx.emit(bad);
  rx.emit("random noise $GPXX junk\r\n");
  rx.emit(receiverTime(2000));
  gnss.checkSeptentrio();
  gnss.checkCallbacks();
  CHECK(sbfCallbacks == 1);
  CHECK(fabs(cbLat - 51.5) < 1e-9 && cbTow == 2000);
  CHECK(ggaCallbacks == 1 && ggaTime == "120000.00" && ggaNS == "N" && fabs(ggaLat - 51.5) < 1e-9);
  CHECK(rtcmCallbacks == 1 && rtcmStation == 1234);
  CHECK(strcmp(rtcmAnt, "TRM59800.00     NONE") == 0);
  CHECK(strcmp(rtcmFw, "1.1.1") == 0);
  CHECK(gnss.rtcmBufferAvailable() > 0);
  // Periodic ReceiverTime: fresh once, then stale
  CHECK(gnss.getReceiverTime());
  CHECK(!gnss.getReceiverTime());

  // A command sent while periodic output is flowing
  rx.stuffBeforeReply = true;
  CHECK(gnss.setRTCMv3Output(nullptr, "RTCM1005+RTCM1033"));
  CHECK(rx.commands.back() == "setRTCMv3Output, COM1, RTCM1005+RTCM1033");
  CHECK(gnss.sendCommand("bogusCommand") == SEPT_REPLY_NACK);
  rx.stuffBeforeReply = false;
  gnss.checkCallbacks();
  CHECK(sbfCallbacks >= 2 && ggaCallbacks >= 2);


  // ---- External logging
  gnss.clearFileBuffer();
  CHECK(gnss.logNMEA("GGA", SEPT_INTERVAL_SEC1, true, SEPT_LOG_EXTERNAL));
  CHECK(gnss.logSBF("ReceiverTime", SEPT_INTERVAL_SEC1, true, SEPT_LOG_EXTERNAL));
  CHECK(gnss.logRTCMv3(1033));
  CHECK(!gnss.logRTCMv3(1005, true, SEPT_LOG_INTERNAL)); // Not supported on DSK1
  gnss.clearFileBuffer();
  std::string gga = nmea("GPGGA,130000.00,5130.0000000,N,00006.0000000,W,4,10,0.8,45.0,M,47.0,M,1.0,0000");
  std::vector<uint8_t> rt = receiverTime(5000);
  std::vector<uint8_t> r33 = makeRtcm1033(1, "A", "B", "C", "D", "E");
  rx.emit(gga);
  rx.emit(rt);
  rx.emit(pvtGeodetic(5000, 1, 1, 1)); // Not logged
  rx.emit(r33);
  gnss.checkSeptentrio();
  std::vector<uint8_t> expected(gga.begin(), gga.end());
  expected.insert(expected.end(), rt.begin(), rt.end());
  expected.insert(expected.end(), r33.begin(), r33.end());
  CHECK(gnss.fileBufferAvailable() == expected.size());
  std::vector<uint8_t> got(gnss.fileBufferAvailable());
  CHECK(gnss.extractFileBufferData(got.data(), (uint16_t)got.size()) == got.size());
  CHECK(got == expected);

  // ---- NMEA sentence lengths: int16_t max byte count, and the per-message storage limit
  CHECK(gnss.getMaxNMEAByteCount() == SFE_SEPTENTRIO_GNSS_MAX_NMEA_BYTE_COUNT);
  gnss.setMaxNMEAByteCount(8);
  CHECK(gnss.getMaxNMEAByteCount() == 16);
  gnss.setMaxNMEAByteCount(2000);
  CHECK(gnss.getMaxNMEAByteCount() == 1024);
  {
    auto ggaOfLength = [](size_t len) // Sentence length excluding CR LF
    {
      std::string head = "GPGGA,140000.00,5130.0000000,N,00006.0000000,W,4,10,0.8,45.0,M,47.0,M,1.0,0000,";
      std::string s = nmea(head + std::string(len - head.size() - 4, 'X'));
      return s;
    };
    auto sentLen = [](const std::string &s) { return s.size() - 2; };
    std::string longGga = ggaOfLength(300);
    CHECK(sentLen(longGga) == 300);

    // Longer than the max byte count: discarded, not logged
    gnss.setMaxNMEAByteCount(256);
    gnss.checkCallbacks(); // Clear any GGA still queued from the logging test
    int before = ggaCallbacks;
    gnss.clearFileBuffer();
    rx.emit(longGga);
    gnss.checkSeptentrio();
    gnss.checkCallbacks();
    CHECK(gnss.fileBufferAvailable() == 0);
    CHECK(ggaCallbacks == before);

    // Within the max byte count (> 255): logged whole, but too long for the GGA storage - no callback
    gnss.setMaxNMEAByteCount(400);
    CHECK(gnss.getMaxNMEAByteCount() == 400);
    gnss.clearFileBuffer();
    rx.emit(longGga);
    gnss.checkSeptentrio();
    gnss.checkCallbacks();
    CHECK(gnss.fileBufferAvailable() == longGga.size());
    std::vector<uint8_t> logged(gnss.fileBufferAvailable());
    gnss.extractFileBufferData(logged.data(), (uint16_t)logged.size());
    CHECK(std::string(logged.begin(), logged.end()) == longGga);
    CHECK(ggaCallbacks == before);

    // The storage edge: NMEA_GGA_MAX_LENGTH - 1 bytes fits, NMEA_GGA_MAX_LENGTH does not
    rx.emit(ggaOfLength(NMEA_GGA_MAX_LENGTH));
    gnss.checkSeptentrio();
    gnss.checkCallbacks();
    CHECK(ggaCallbacks == before);
    rx.emit(ggaOfLength(NMEA_GGA_MAX_LENGTH - 1));
    gnss.checkSeptentrio();
    gnss.checkCallbacks();
    CHECK(ggaCallbacks == before + 1 && ggaTime == "140000.00");

    // A short sentence after a long one: no stale tail (the last field is read up to the '*')
    rx.emit(nmea("GPGGA,150000.00,5130.0000000,N,00006.0000000,W,4,10,0.8,45.0,M,47.0,M,1.0,0000"));
    gnss.checkSeptentrio();
    gnss.checkCallbacks();
    CHECK(ggaCallbacks == before + 2 && ggaTime == "150000.00");
    std::string station;
    CHECK(gnss.getNMEAfield("GGA", "diffStation", station) && station == "0"); // Numeric field
    gnss.setMaxNMEAByteCount(SFE_SEPTENTRIO_GNSS_MAX_NMEA_BYTE_COUNT);
    gnss.clearFileBuffer();
  }

  // ---- Internal logging: a DSK1 Stream
  CHECK(gnss.setInternalLogFileNaming("Incremental", "mylog"));
  CHECK(rx.commands.back() == "setFileNaming, DSK1, Incremental, mylog");
  CHECK(gnss.logNMEA("GGA", SEPT_INTERVAL_SEC5, true, SEPT_LOG_INTERNAL));
  CHECK(rx.commands.back() == "setNMEAOutput, Stream2, DSK1, GGA, sec5");
  CHECK(gnss.logSBF("PVTCartesian", SEPT_INTERVAL_SEC5, true, SEPT_LOG_INTERNAL));
  bool foundDsk = false;
  for (int i = 0; i < 10; i++)
    if (rx.sbf[i].cd == "DSK1" && rx.sbf[i].msgs == "PVTCartesian" && rx.sbf[i].interval == "sec5")
      foundDsk = true;
  CHECK(foundDsk);
  CHECK(gnss.startInternalLogging());
  CHECK(rx.commands.back() == "setDataInOut, DSK1, , +SBF+NMEA");

  // ---- Static position formatting
  rx.commands.clear();
  gnss.setStaticPositionGeodetic(40.123456789, -105.000000001, 1600.25);
  CHECK(rx.commands.size() == 1 && rx.commands[0] == "setStaticPosGeodetic, Geodetic1, 40.123456789, -105.000000001, 1600.2500");

  // ---- RTCM data field descriptions
  CHECK(strcmp(gnss.getRtcmDataFieldDescription("DF011"), "GPS L1 Pseudorange") == 0);
  CHECK(strcmp(gnss.getRtcmDataFieldDescription("DF087"), "GPS Delta n (Mean motion difference from computed value)") == 0);
  CHECK(strcmp(gnss.getRtcmDataFieldDescription("NoSuchField"), "") == 0);
  CHECK(strcmp(gnss.getRtcmDataFieldDescription(nullptr), "") == 0);
  CHECK(strcmp(SparkFun_Septentrio_GNSS::rtcmDataFieldDescription(0xFFFF), "") == 0);
  for (uint16_t f = 0; f < SparkFun_Septentrio_GNSS::rtcmNumDataFields; f++)
  {
    const char *d = SparkFun_Septentrio_GNSS::rtcmDataFieldDescription(f);
    CHECK(strlen(d) > 0);
    for (const char *c = d; *c; c++)
      CHECK((*c >= 32) && (*c < 127)); // ASCII
  }
  // The description offset sits in the padding before resolution: the table entries are no larger than before
  CHECK(offsetof(SparkFun_Septentrio_GNSS::rtcmDataField, description) + 2 <= offsetof(SparkFun_Septentrio_GNSS::rtcmDataField, resolution));
  CHECK(sizeof(SparkFun_Septentrio_GNSS::rtcmDataField) == offsetof(SparkFun_Septentrio_GNSS::rtcmDataField, resolution) + sizeof(double));

  // ---- clearStreams: a "restarted microcontroller" sees the previous run's Streams as user Streams
  {
    SFE_SEPTENTRIO_GNSS gnss2;
    CHECK(gnss2.begin(rx, 200));
    int com1Streams = 0;
    for (int i = 1; i <= 10; i++)
      if (gnss2.getSBFStream(i)->inUse && !gnss2.getSBFStream(i)->ours && strcmp(gnss2.getSBFStream(i)->cd, "COM1") == 0)
        com1Streams++;
    CHECK(com1Streams > 0);
    CHECK(gnss2.clearStreams());
    for (int i = 0; i < 10; i++)
    {
      CHECK(rx.sbf[i].cd != "COM1" && rx.nmeaS[i].cd != "COM1");
      CHECK(!(gnss2.getSBFStream(i + 1)->inUse && strcmp(gnss2.getSBFStream(i + 1)->cd, "COM1") == 0));
    }
    CHECK(rx.sbf[0].cd == "DSK1" && rx.sbf[0].msgs == "PVTGeodetic"); // DSK1 untouched
    // DSK1 can be cleared explicitly
    CHECK(gnss2.clearStreams("DSK1"));
    for (int i = 0; i < 10; i++)
      CHECK(rx.sbf[i].cd != "DSK1" && rx.nmeaS[i].cd != "DSK1");
    CHECK(gnss2.setAutoSBF("PVTGeodetic", SEPT_INTERVAL_SEC1));
    CHECK(rx.commands.back() == "setSBFOutput, Stream1, COM1, PVTGeodetic, sec1");
  }

  // ---- Bus locking: createLock / lock / unlock / deleteLock
  {
    SimReceiver rx;
    rx.stuffBeforeReply = true; // Periodic output interleaved with the replies
    LockingGNSS lg;
    lockCheckEnabled = true;
    lockViolations = 0;
    CHECK(lg.begin(rx, 200));
    CHECK(lg.creates == 1);
    CHECK(lg.getPVTGeodetic(200));                        // sendCommand + checkSeptentrio
    CHECK(lg.setAutoSBF("PVTGeodetic", SEPT_INTERVAL_SEC1)); // Commands
    for (int i = 0; i < 5; i++)
      rx.emit(pvtGeodetic(345600000 + i * 1000, 40.0901, -105.1850, 1600.5));
    lg.checkSeptentrio();
    const uint8_t rtcm[300] = {0xD3, 0x00, 0x00};
    CHECK(lg.pushRawData(rtcm, sizeof(rtcm), true));  // Held for the whole push, including the reads
    CHECK(lg.pushRawData(rtcm, sizeof(rtcm), false));
    CHECK(lg.locks > 10);
    CHECK(lg.locks == lg.unlocks);
    CHECK(lg.nested == 0 && lg.unbalanced == 0);
    CHECK(!lockHeld);
    CHECK(lockViolations == 0); // Every bus access happened while the lock was held
    // A failed lock skips the bus access
    lg.failLock = true;
    int writes = (int)rx.commands.size();
    CHECK(lg.sendCommand("getReceiverCapabilities", 50) == SEPT_REPLY_NONE);
    CHECK(!lg.pushRawData(rtcm, 10));
    CHECK(!lg.checkSeptentrio());
    CHECK((int)rx.commands.size() == writes);
    CHECK(lockViolations == 0);
    lg.failLock = false;
    lg.end();
    CHECK(lg.deletes == 1);
    lockCheckEnabled = false;
  }

  printf("%s (%d failures)\n", failures ? "FAILED" : "PASSED", failures);
  return failures ? 1 : 0;
}
