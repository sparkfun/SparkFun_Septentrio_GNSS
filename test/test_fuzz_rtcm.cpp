// Robustness of the RTCM layout walker: random message bodies for every message type, every field read.
#include "rtcmMessageVector.h"
#include <cstdio>
#include <cstdlib>
#include <vector>
using namespace SparkFun_Septentrio_GNSS;
int main()
{
  rtcmMessageVector v;
  srand(2);
  long reads = 0;
  for (int iter = 0; iter < 200; iter++)
    for (auto m : v.rtcmMessageVectors)
    {
      uint16_t len = (uint16_t)(rand() % 1024);
      std::vector<uint8_t> f(len + 6);
      f[0] = 0xD3;
      f[1] = (uint8_t)(len >> 8);
      f[2] = (uint8_t)len;
      for (uint16_t i = 3; i < len + 3; i++)
        f[i] = (uint8_t)rand();
      for (uint16_t i = 0; i < m->_numItems; i++)
        if (m->_items[i].op == RTCM_OP_FIELD)
        {
          const char *name = rtcmDataFields[m->_items[i].field].name;
          uint16_t n = m->getFieldCount(f.data(), (uint16_t)f.size(), name);
          rtcmAnyType a;
          m->extractField(f.data(), (uint16_t)f.size(), name, &a, n ? (uint16_t)(n - 1) : 0);
          char s[32];
          m->extractString(f.data(), (uint16_t)f.size(), name, s, sizeof(s));
          reads++;
        }
    }
  printf("rtcm fuzz done: %ld reads\n", reads);
  return 0;
}
