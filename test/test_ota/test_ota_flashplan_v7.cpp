#include <gtest/gtest.h>

// The same staging geometry for boards on S140 7.3.0 (XIAO nRF52840, Wio Tracker L1, SenseCAP Solar,
// T1000-E): their SoftDevice is 4 KB bigger, so the app starts at 0x27000 instead of 0x26000. On a device
// the build takes this from nrf_sdm.h; here it is forced so both layouts are checked natively.
#define MOTA_NRF52_SD_END 0x00027000u
#include "helpers/ota/OtaFlashLayout_nrf52.h"

using namespace mesh::ota;

TEST(OtaFlashPlanS140v7, AppStartsAfterTheBiggerSoftDevice) {
  EXPECT_EQ(MOTA_NRF52_APP_BASE, 0x27000u);
  EXPECT_EQ(MOTA_NRF52_FS_START, 0xD4000u);                       // the filesystem doesn't move
  EXPECT_EQ(MOTA_NRF52_APP_BASE + MOTA_NRF52_INPLACE_MEMORY, 0xBF000u);   // same window size, one page higher
}

// The apply workspace is one page higher, so the in-place ceiling is one page smaller: 86,016 B.
TEST(OtaFlashPlanS140v7, InPlaceFetchCeilingIs86016) {
  EXPECT_EQ(MOTA_NRF52_INPLACE_STAGE_MAX, 86016u);
  EXPECT_TRUE(mota_nrf52_fetch_fits(false, 86016u));
  EXPECT_FALSE(mota_nrf52_fetch_fits(false, 86017u));
  uint32_t start = 0;
  ASSERT_TRUE(mota_nrf52_stage_plan(86016u, MOTA_NRF52_APP_BASE + 520u * 1024u, start));
  EXPECT_EQ(start, MOTA_NRF52_APP_BASE + MOTA_NRF52_INPLACE_MEMORY);   // right at the top of the workspace
  ASSERT_TRUE(mota_nrf52_stage_plan(86017u, MOTA_NRF52_APP_BASE + 520u * 1024u, start));
  EXPECT_LT(start, MOTA_NRF52_APP_BASE + MOTA_NRF52_INPLACE_MEMORY);   // would sit inside it: refused
}

// Staging still stays above the running app and below the filesystem.
TEST(OtaFlashPlanS140v7, StagesBelowFilesystemAndAboveApp) {
  uint32_t app_end = MOTA_NRF52_APP_BASE + 520u * 1024u;
  uint32_t start = 0;
  ASSERT_TRUE(mota_nrf52_stage_plan(64u * 1024u, app_end, start));
  EXPECT_GE(start, app_end);
  EXPECT_LE(start + 64u * 1024u, MOTA_NRF52_FS_START);
  // the largest container exactly fills [APP_BASE, FS_START), one page less than on 6.1.1
  EXPECT_TRUE(mota_nrf52_stage_plan(MOTA_NRF52_FS_START - MOTA_NRF52_APP_BASE, MOTA_NRF52_APP_BASE, start));
  EXPECT_EQ(start, 0x27000u);
  EXPECT_FALSE(mota_nrf52_stage_plan(MOTA_NRF52_FS_START - MOTA_NRF52_APP_BASE + 1, MOTA_NRF52_APP_BASE, start));
}
