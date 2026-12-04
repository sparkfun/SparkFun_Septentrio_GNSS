// Cross-validation of the RTCM decoder against pyrtcm.
// Reads lines "FRAME <number> <hex>" and prints every occurrence of every field in the message layout,
// in walk order, as "  NAME=value". test/rtcm_xval.py compares this with pyrtcm's own output.
//
// Build: g++ -std=c++11 -DSFE_SEPTENTRIO_GNSS_NATIVE -I../src test_rtcm_xval.cpp ../src/rtcmDataFields.cpp ../src/sfe_debug.cpp -o test_rtcm_xval
#include "rtcmMessageVector.h"
#include <cstdio>
#include <cstring>
#include <string>
#include <vector>

using namespace SparkFun_Septentrio_GNSS;

int main(int argc, char **argv)
{
  rtcmMessageVector v;
  FILE *f = (argc > 1) ? fopen(argv[1], "r") : stdin;
  if (f == nullptr)
    return 1;
  char line[8192];
  while (fgets(line, sizeof(line), f))
  {
    if (strncmp(line, "FRAME ", 6) != 0)
      continue;
    unsigned number = 0;
    char hex[8000];
    if (sscanf(line + 6, "%u %7999s", &number, hex) != 2)
      continue;
    std::vector<uint8_t> frame;
    for (size_t i = 0; hex[i] && hex[i + 1]; i += 2)
    {
      unsigned b;
      sscanf(&hex[i], "%2x", &b);
      frame.push_back((uint8_t)b);
    }
    rtcmMessage *m = v.find((uint16_t)number);
    printf("FRAME %u\n", number);
    if (m == nullptr)
    {
      printf("  (no class)\n");
      continue;
    }
    // Unique field names in layout order
    std::vector<uint16_t> seen;
    for (uint16_t i = 0; i < m->_numItems; i++)
    {
      if (m->_items[i].op != RTCM_OP_FIELD)
        continue;
      uint16_t fld = m->_items[i].field;
      bool dup = false;
      for (auto s : seen)
        if (s == fld)
          dup = true;
      if (dup)
        continue;
      seen.push_back(fld);
      const char *name = rtcmDataFields[fld].name;
      uint16_t n = m->getFieldCount(frame.data(), (uint16_t)frame.size(), name);
      for (uint16_t k = 0; k < n; k++)
      {
        rtcmAnyType a;
        if (!m->extractField(frame.data(), (uint16_t)frame.size(), name, &a, k))
        {
          printf("  %s[%u]=MISSING\n", name, k);
          continue;
        }
        if ((a.rtcmDataType == RTCM_TYPE_CHA) || (a.rtcmDataType == RTCM_TYPE_STR))
          printf("  %s[%u]=c%lld\n", name, k, (long long)a.raw);
        else if ((a.rtcmDataType == RTCM_TYPE_BIT) || (a.rtcmDataType == RTCM_TYPE_UINT))
          printf("  %s[%u]=%.12g|%llu\n", name, k, a.value, (unsigned long long)a.raw);
        else
          printf("  %s[%u]=%.12g|%lld\n", name, k, a.value, (long long)a.raw);
      }
    }
  }
  return 0;
}
