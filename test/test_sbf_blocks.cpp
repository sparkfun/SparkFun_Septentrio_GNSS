// Desktop unit test for the SBF block tables and sbfMessage field extraction.
// Build: g++ -std=c++11 -Wall -Wextra -DSFE_SEPTENTRIO_GNSS_NATIVE -I../src test_sbf_blocks.cpp ../src/sfe_debug.cpp -o test_sbf_blocks
#include "sbfMessageVector.h"
#include <cassert>
#include <cmath>
#include <cstdio>

using namespace SparkFun_Septentrio_GNSS;

static int failures = 0;
#define CHECK(c)                                                    \
  do                                                                \
  {                                                                 \
    if (!(c))                                                       \
    {                                                               \
      printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #c);           \
      failures++;                                                   \
    }                                                               \
  } while (0)

static void put(uint8_t *b, int off, const void *v, int n) { memcpy(b + off, v, n); }

int main()
{
  sbfMessageVector v;
  printf("%u blocks registered (mosaic-G5 + mosaic-X5)\n", (unsigned)v.sbfMessageVectors.size());
  CHECK(v.sbfMessageVectors.size() == 124);

  // Every block: unique number and name; header fields start with the standard header; offsets ascending
  for (auto m : v.sbfMessageVectors)
  {
    for (auto n : v.sbfMessageVectors)
      if (m != n)
      {
        CHECK(m->_blockNumber != n->_blockNumber);
        CHECK(strcmp(m->_blockName, n->_blockName) != 0);
      }
    if (m->_numFields >= 7)
    {
      CHECK(strcmp(m->_fields[5].fieldName, "TOW") == 0 && m->_fields[5].offset == 8);
      CHECK(strcmp(m->_fields[6].fieldName, "WNc") == 0 && m->_fields[6].offset == 12);
    }
    for (uint8_t i = 1; i < m->_numFields; i++)
      CHECK(m->_fields[i].offset >= m->_fields[i - 1].offset);
    CHECK((m->_maxLength % 4) == 0);
  }

  // PVTGeodetic: build a block and read it back
  sbfMessage *pvt = v.find("PVTGeodetic");
  CHECK(pvt != nullptr && pvt == v.find((uint16_t)4007));
  uint8_t b[96] = {0};
  b[0] = '$';
  b[1] = '@';
  uint16_t id = 4007 | (2 << 13);
  put(b, 4, &id, 2);
  uint16_t len = 96;
  put(b, 6, &len, 2);
  uint32_t tow = 123456789;
  put(b, 8, &tow, 4);
  uint16_t wnc = 2345;
  put(b, 12, &wnc, 2);
  double lat = 0.7, lon = -0.02, h = 123.25;
  put(b, 16, &lat, 8);
  put(b, 24, &lon, 8);
  put(b, 32, &h, 8);
  float und = 47.5f;
  put(b, 40, &und, 4);
  uint16_t hacc = 1234;
  put(b, 90, &hacc, 2);
  CHECK(v.storeBlock(pvt, b, 96) == SFE_SEPTENTRIO_STATUS_SUCCESS);
  CHECK(pvt->_revision == 2);
  sbfAnyType a;
  CHECK(pvt->extractHeaderField(pvt->_storage, pvt->_actualLength, "TOW", &a) && a.U4 == tow);
  CHECK(pvt->extractHeaderField(pvt->_storage, pvt->_actualLength, "WNc", &a) && a.U2 == wnc);
  CHECK(pvt->extractHeaderField(pvt->_storage, pvt->_actualLength, "Latitude", &a) && a.F8 == lat);
  CHECK(pvt->extractHeaderField(pvt->_storage, pvt->_actualLength, "Longitude", &a) && (double)a == lon);
  CHECK(pvt->extractHeaderField(pvt->_storage, pvt->_actualLength, "Height", &a) && a.F8 == h);
  CHECK(pvt->extractHeaderField(pvt->_storage, pvt->_actualLength, "Undulation", &a) && a.F4 == und);
  CHECK(pvt->extractHeaderField(pvt->_storage, pvt->_actualLength, "HAccuracy", &a) && a.U2 == hacc);
  CHECK(!pvt->extractHeaderField(pvt->_storage, pvt->_actualLength, "NoSuchField", &a) && !a.valid());
  // A short (old revision) block: HAccuracy is beyond the end
  CHECK(!pvt->extractHeaderField(pvt->_storage, 88, "HAccuracy", &a));

  // SatVisibility: header + N SatInfo sub-blocks
  sbfMessage *sv = v.find("SatVisibility");
  CHECK(sv && sv->hasSubBlocks() && !sv->hasNestedSubBlocks());
  uint8_t s[16 + 3 * 12] = {0};
  s[0] = '$';
  s[1] = '@';
  id = 4012;
  put(s, 4, &id, 2);
  len = sizeof(s);
  put(s, 6, &len, 2);
  s[14] = 3;  // N
  s[15] = 12; // SBLength - longer than the 10 bytes defined: a future revision. Must be honoured
  for (int i = 0; i < 3; i++)
  {
    s[16 + i * 12] = (uint8_t)(10 + i); // SVID
    int16_t el = (int16_t)(100 * (i + 1));
    put(s, 16 + i * 12 + 4, &el, 2); // Elevation
  }
  v.storeBlock(sv, s, sizeof(s));
  CHECK(sv->getSubBlockCount(sv->_storage, sv->_actualLength) == 3);
  CHECK(sv->extractSubBlockField(sv->_storage, sv->_actualLength, 2, "SVID", &a) && a.U1 == 12);
  CHECK(sv->extractSubBlockField(sv->_storage, sv->_actualLength, 1, "Elevation", &a) && a.I2 == 200);
  CHECK(!sv->extractSubBlockField(sv->_storage, sv->_actualLength, 3, "SVID", &a));
  // Header claims more sub-blocks than fit: count must be limited by Length
  s[14] = 9;
  v.storeBlock(sv, s, sizeof(s));
  CHECK(sv->getSubBlockCount(sv->_storage, sv->_actualLength) == 3);

  // MeasEpoch: nested sub-blocks
  sbfMessage *me = v.find("MeasEpoch");
  CHECK(me && me->hasNestedSubBlocks());
  // Two Type1 (20 bytes) with N2 = 2 and 0 Type2 (12 bytes)
  uint8_t m[20 + 20 + 2 * 12 + 20] = {0};
  m[0] = '$';
  m[1] = '@';
  id = 4027;
  put(m, 4, &id, 2);
  len = sizeof(m);
  put(m, 6, &len, 2);
  m[14] = 2;  // N1
  m[15] = 20; // SB1Length
  m[16] = 12; // SB2Length
  m[20 + 2] = 5;   // SVID of first Type1
  m[20 + 19] = 2;  // N2
  m[40 + 0] = 17;  // Type of first Type2
  m[52 + 0] = 20;  // Type of second Type2
  m[64 + 2] = 77;  // SVID of second Type1
  m[64 + 19] = 0;  // N2
  v.storeBlock(me, m, sizeof(m));
  CHECK(me->getSubBlockCount(me->_storage, me->_actualLength) == 2);
  CHECK(me->extractSubBlockField(me->_storage, me->_actualLength, 1, "SVID", &a) && a.U1 == 77);
  CHECK(me->getNestedSubBlockCount(me->_storage, me->_actualLength, 0) == 2);
  CHECK(me->getNestedSubBlockCount(me->_storage, me->_actualLength, 1) == 0);
  CHECK(me->extractNestedSubBlockField(me->_storage, me->_actualLength, 0, 1, "Type", &a) && a.U1 == 20);

  // ReceiverSetup: strings
  sbfMessage *rs = v.find("ReceiverSetup");
  uint8_t r[424] = {0};
  r[0] = '$';
  r[1] = '@';
  id = 5902;
  put(r, 4, &id, 2);
  len = sizeof(r);
  put(r, 6, &len, 2);
  memcpy(r + 196, "4.14.0", 6); // RxVersion c1[20]
  v.storeBlock(rs, r, sizeof(r));
  char str[32];
  CHECK(rs->extractString(rs->_storage, rs->_actualLength, "RxVersion", str, sizeof(str)) == 6 && strcmp(str, "4.14.0") == 0);
  CHECK(rs->extractString(rs->_storage, rs->_actualLength, "RxVersion", str, 4) == 3 && strcmp(str, "4.1") == 0);

  // GPSRawCA: u4[10] array
  sbfMessage *raw = v.find("GPSRawCA");
  uint8_t g[60] = {0};
  g[0] = '$';
  g[1] = '@';
  id = 4017;
  put(g, 4, &id, 2);
  len = sizeof(g);
  put(g, 6, &len, 2);
  uint32_t w9 = 0xDEADBEEF;
  put(g, 20 + 36, &w9, 4);
  v.storeBlock(raw, g, sizeof(g));
  CHECK(raw->extractHeaderField(raw->_storage, raw->_actualLength, "NAVBits", &a, 9) && a.U4 == w9);
  CHECK(!raw->extractHeaderField(raw->_storage, raw->_actualLength, "NAVBits", &a, 10));
  CHECK(raw->_numCallbackCopies == 16);

  printf("%s (%d failures)\n", failures ? "FAILED" : "PASSED", failures);
  return failures ? 1 : 0;
}
