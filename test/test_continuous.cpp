#include <unity.h>
#include "continuous_logic.h"

namespace live = logic::continuous;
namespace am1 = logic::am1;

void test_am1_v3_signed_adc_and_validity() {
  TEST_ASSERT_EQUAL_INT16(-1, live::signedAdc(0xfff0));
  TEST_ASSERT_EQUAL_INT16(-2048, live::signedAdc(0x8000));
  TEST_ASSERT_EQUAL_INT16(2047, live::signedAdc(0x7ff0));
  TEST_ASSERT_EQUAL_INT16(960, live::signedAdc(0x3c00));
  TEST_ASSERT_TRUE(live::outOfRange(2047, 12.0f));
  TEST_ASSERT_TRUE(live::outOfRange(310, 3.9f));
  TEST_ASSERT_TRUE(live::outOfRange(1650, 20.1f));
  TEST_ASSERT_FALSE(live::outOfRange(320, 4));
  TEST_ASSERT_FALSE(live::outOfRange(1600, 20));
  const int16_t raw[4] = {960, -1, 0, 0};
  auto r = live::makeRecord(25000, raw, 3, 6);
  TEST_ASSERT_EQUAL_UINT8(3, r.frame.converted);
  TEST_ASSERT_EQUAL_UINT8(2, r.frame.outOfRange);
  TEST_ASSERT_EQUAL_INT16(-1, r.frame.sample.raw[1]);
  TEST_ASSERT_EQUAL_UINT32(2500, r.frame.sample.t_10us);
}

void test_am1_v3_header_run_and_clock() {
  am1::HeaderV3 h{};
  h.capture.base = {{'A','M','0','1'},3,212,0,10};
  strcpy(h.serial,"CCAABB112233");
  h.enabled = 7;
  h.channels = 4;
  h.adc = 1;
  h.frameSize = 14;
  live::setPart(h, 1700000000123456ULL, 41, 0, 0, 0);
  TEST_ASSERT_TRUE(live::validRunId(h.runId));
  TEST_ASSERT_FALSE(live::validRunId("v3_12345678_12345678_12..3456"));
  am1::Layout layout{};
  auto bytes = reinterpret_cast<const uint8_t*>(&h);
  TEST_ASSERT_TRUE(am1::inspectLayout(bytes, sizeof(h), layout));
  TEST_ASSERT_EQUAL_UINT32(212, layout.headerSize);
  TEST_ASSERT_EQUAL_UINT32(14, layout.frameSize);
  TEST_ASSERT_EQUAL_UINT32(123456, h.startMicros);
  TEST_ASSERT_EQUAL_UINT32(1700000000, h.capture.base.start_epoch);
  auto second = h;
  live::setPart(second, 1700000000123456ULL, 41, 0, 1, 50.5f);
  TEST_ASSERT_EQUAL_STRING(h.runId, second.runId);
  TEST_ASSERT_EQUAL_UINT32(h.capture.base.start_epoch, second.capture.base.start_epoch);
  TEST_ASSERT_EQUAL_UINT32(1, second.partIndex);
  live::setPart(second, 0, 41, 1, 0, 50.5f);
  TEST_ASSERT_FALSE(second.flags);
  TEST_ASSERT_TRUE(am1::validHeader(second));
  TEST_ASSERT_TRUE(strcmp(h.runId, second.runId) != 0);
  TEST_ASSERT_FALSE(am1::inspectLayout(bytes, sizeof(h)-1, layout));
  h.frameSize = 12;
  TEST_ASSERT_FALSE(am1::inspectLayout(bytes, sizeof(h), layout));
  h.frameSize = 14;
  h.capture.base.ver = 4;
  TEST_ASSERT_FALSE(am1::inspectLayout(bytes, sizeof(h), layout));
}

void test_am1_v3_rotates_without_stopping() {
  const int16_t raw[4] = {};
  // Simulate 48 hours across the old 32-bit tick limit and 12 logical runs.
  for (uint32_t i=0; i<=1440; ++i) {
    auto r = live::makeRecord(i * uint64_t(live::kPartTicks) * 10, raw, 0xF, 0);
    uint32_t part = r.frame.sample.t_10us / live::kPartTicks;
    TEST_ASSERT_EQUAL_UINT32(i, r.generation*live::kPartsPerRun + part);
    TEST_ASSERT_EQUAL_UINT32(i/120, r.generation);
  }
  auto r = live::makeRecord(live::kRunUs-1, raw, 0xF, 0);
  TEST_ASSERT_EQUAL_UINT32(119, r.frame.sample.t_10us / live::kPartTicks);
  TEST_ASSERT_TRUE(live::validPartSize(212 + 14));
  TEST_ASSERT_FALSE(live::validPartSize(212));
  TEST_ASSERT_FALSE(live::validPartSize(212 + 15));
}

void test_am1_v3_retention_and_leds() {
  TEST_ASSERT_FALSE(live::expired(864000, 1, 0));
  TEST_ASSERT_FALSE(live::expired(864000, 0, 1));
  TEST_ASSERT_FALSE(live::expired(864000, 864001, 1));
  TEST_ASSERT_FALSE(live::expired(864000, 775000, 1));
  TEST_ASSERT_TRUE(live::expired(864000, 750000, 1));
  TEST_ASSERT_FALSE(live::confirmed(true, 4000, 0));
  TEST_ASSERT_FALSE(live::confirmed(true, 6000, 1));
  TEST_ASSERT_FALSE(live::confirmed(false, 6000, 5999));
  TEST_ASSERT_TRUE(live::confirmed(true, 2000, UINT32_MAX-1000));
  TEST_ASSERT_FALSE(live::networkLed(false, 5, 3, 60));
  TEST_ASSERT_FALSE(live::networkLed(true, 5, 0, 60));
  TEST_ASSERT_TRUE(live::networkLed(true, 120005, 3, 1));
  TEST_ASSERT_FALSE(live::networkLed(true, 126000, 3, 1));
}
