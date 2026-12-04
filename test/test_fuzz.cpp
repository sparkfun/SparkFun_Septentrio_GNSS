// Robustness: feed the parser random bytes, mixed with fragments of valid frames, with every feature enabled.
// Build with -fsanitize=address,undefined. Must not crash or read out of bounds.
#include "SparkFun_Septentrio_GNSS.h"
#include <cstdio>
#include <cstdlib>
using namespace SparkFun_Septentrio_GNSS;
class NullBus : public GNSSDeviceBus
{
public:
  uint16_t available() { return 0; }
  uint16_t writeBytes(const uint8_t *, uint16_t n) { return n; }
  uint16_t readBytes(uint8_t *, uint16_t) { return 0; }
};
static void sbfcb(sbfCallbackDataCommon_t *) {}
static void nmeacb(nmeaCallbackDataCommon_t *) {}
static void rtcmcb(rtcmCallbackDataCommon_t *) {}
int main()
{
  NullBus bus;
  SFE_SEPTENTRIO_GNSS g;
  g.setFileBufferSize(2048);
  g.setRTCMBufferSize(1024);
  g.begin(bus, 1, true);
  for (auto m : g.sbfMessages.sbfMessageVectors) { g.setSBFcallbackPtr(m->_blockName, sbfcb); g.assumeAutoSBF(m->_blockName, true); g.logSBF(m->_blockName, true); }
  for (auto m : g.nmeaMessages.nmeaMessageVectors) g.setNmeaCallbackPtr(m->_msgId, nmeacb);
  for (auto m : g.rtcmMessages.rtcmMessageVectors) g.setRTCMcallbackPtr(m->_messageNumber, rtcmcb);
  g.setNMEALoggingMask();
  g.logRTCMv3(0);
  srand(1);
  const char *frags[] = {"$@", "$R: ", "COM1>", "$GPGGA,", "*", "\r\n", "\xD3\x00\x13", "$PSSN,HRP,"};
  for (long i = 0; i < 3000000; i++)
  {
    if ((rand() % 50) == 0)
    {
      const char *f = frags[rand() % 8];
      while (*f) g.process((uint8_t)*f++);
    }
    else
      g.process((uint8_t)(rand() & 0xFF));
    if ((i % 1000) == 0) { g.checkCallbacks(); uint8_t buf[512]; g.extractFileBufferData(buf, sizeof(buf)); g.extractRTCMBufferData(buf, sizeof(buf)); }
  }
  // Read fields from whatever was stored
  for (auto m : g.sbfMessages.sbfMessageVectors) { g.getSBFsubBlockCount(m->_blockName); sbfAnyType v; g.getSBFsubBlockField(m->_blockName, 3, "SVID", &v); }
  for (auto m : g.rtcmMessages.rtcmMessageVectors) g.getRtcmMessageField(m, "DF003", 5);
  printf("fuzz done\n");
  return 0;
}
