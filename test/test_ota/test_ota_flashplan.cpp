#include <gtest/gtest.h>

#include "helpers/ota/OtaFlashLayout_nrf52.h"

using namespace mesh::ota;

// These lock down the nRF52 (RAK4631) single-slot staging geometry that OtaStoreFlashNrf52::begin()/
// reopen() rely on. A received `.mota` is placed bottom-aligned below the filesystem region — ExtraFS
// (0xD4000) / InternalFS (0xED000), where the node's user preferences live — and above the running image.
// The prefs region is assumed IMMUTABLE (its bytes are outside the served/hashed self-image), so staging
// or an in-place apply must never reach into it. If a layout constant or the placement math is edited
// inconsistently, these fail here instead of silently corrupting prefs / the app on real hardware.

static constexpr uint32_t CAP = MOTA_NRF52_FS_START - MOTA_NRF52_APP_BASE;   // 0xAE000, 696 KB

// A typical running image (~520 KB) leaves room; the container lands strictly within (app_end, FS_START].
TEST(OtaFlashPlan, StagesBelowFilesystemAndAboveApp) {
  uint32_t app_end = MOTA_NRF52_APP_BASE + 520u * 1024u;
  uint32_t start = 0xDEADBEEF;
  ASSERT_TRUE(mota_nrf52_stage_plan(64u * 1024u, app_end, start));
  EXPECT_GE(start, app_end);                                    // never overlaps the running image
  EXPECT_LE(start + 64u * 1024u, MOTA_NRF52_FS_START);          // never reaches into ExtraFS/InternalFS/prefs
  EXPECT_EQ(start % MOTA_NRF52_FLASH_PAGE, 0u);                 // page-aligned (the flash erase unit)
}

// Bottom-aligned: the container's trailer ends AT FS_START (the bootloader scans downward from there),
// so start is the page-aligned FS_START - total_size and sits within one page of the ceiling.
TEST(OtaFlashPlan, BottomAlignedTrailerEndsAtCeiling) {
  uint32_t start = 0;
  uint32_t total = 100000;
  ASSERT_TRUE(mota_nrf52_stage_plan(total, MOTA_NRF52_APP_BASE, start));
  EXPECT_EQ(start, (MOTA_NRF52_FS_START - total) & ~(MOTA_NRF52_FLASH_PAGE - 1));
  EXPECT_LE(start + total, MOTA_NRF52_FS_START);
  EXPECT_GT(start + total, MOTA_NRF52_FS_START - MOTA_NRF52_FLASH_PAGE);   // within one page of the ceiling
}

// An exactly-capacity container (no app below it) fills the whole staging region; one byte more never fits.
TEST(OtaFlashPlan, RejectsOversizedContainer) {
  uint32_t start = 0;
  ASSERT_TRUE(mota_nrf52_stage_plan(CAP, MOTA_NRF52_APP_BASE, start));
  EXPECT_EQ(start, MOTA_NRF52_APP_BASE);                        // exactly fills [APP_BASE, FS_START)
  EXPECT_EQ(start + CAP, MOTA_NRF52_FS_START);
  EXPECT_FALSE(mota_nrf52_stage_plan(CAP + 1, MOTA_NRF52_APP_BASE, start));
}

// A container that would fit below FS_START on its own but overlaps the running image is refused —
// the pull fails cleanly rather than corrupting the app that is currently executing.
TEST(OtaFlashPlan, RejectsCollisionWithRunningImage) {
  uint32_t app_end = MOTA_NRF52_FS_START - 8u * 1024u;         // only 8 KB free below the ceiling
  uint32_t start = 0;
  EXPECT_TRUE(mota_nrf52_stage_plan(4u * 1024u, app_end, start));       // 4 KB fits in the 8 KB gap
  EXPECT_GE(start, app_end);
  EXPECT_FALSE(mota_nrf52_stage_plan(16u * 1024u, app_end, start));     // 16 KB does not
}

// Minimum container is header(8)+trailer(5)=13 bytes; anything smaller is not a container.
TEST(OtaFlashPlan, RejectsUndersizedContainer) {
  uint32_t start = 0;
  EXPECT_FALSE(mota_nrf52_stage_plan(12, MOTA_NRF52_APP_BASE, start));
  EXPECT_TRUE(mota_nrf52_stage_plan(13, MOTA_NRF52_APP_BASE, start));
}

// The user-preferences filesystems (ExtraFS @ 0xD4000, InternalFS @ 0xED000) are entirely ABOVE any
// staged container AND above the in-place apply workspace — the immutability the shared-firmware hashes
// depend on. Hard-code the FS addresses here (independent of the layout header) so a future edit to
// FS_START that drifts into a filesystem is caught.
TEST(OtaFlashPlan, PrefsRegionNeverStaged) {
  const uint32_t EXTRAFS_START    = 0xD4000u;   // companion ExtraFS (CustomLFS(0xD4000, 0x19000))
  const uint32_t INTERNALFS_START = 0xED000u;   // primary LittleFS (holds /com_prefs)
  EXPECT_LE(MOTA_NRF52_FS_START, EXTRAFS_START);      // staging ceiling at/below the first filesystem
  EXPECT_LT(EXTRAFS_START, INTERNALFS_START);
  // the largest possible staged container still ends at the ceiling, never into a filesystem
  uint32_t start = 0;
  ASSERT_TRUE(mota_nrf52_stage_plan(CAP, MOTA_NRF52_APP_BASE, start));
  EXPECT_LE(start + CAP, EXTRAFS_START);
  // and the in-place apply workspace ends below the filesystem too
  EXPECT_LE(MOTA_NRF52_APP_BASE + MOTA_NRF52_INPLACE_MEMORY, EXTRAFS_START);
}

// out_start is only written on success — a rejected plan must not clobber the caller's variable.
TEST(OtaFlashPlan, LeavesOutputUntouchedOnReject) {
  uint32_t start = 0x1234ABCD;
  EXPECT_FALSE(mota_nrf52_stage_plan(CAP + 1, MOTA_NRF52_APP_BASE, start));
  EXPECT_EQ(start, 0x1234ABCDu);
}

// The in-place staging ceiling the bootloader can actually apply from: 0xD4000 - 0xBE000 = 90,112 B.
// A larger delta stages fine (mota_nrf52_stage_plan accepts it) but the apply's first erase is refused,
// so the fetch must be rejected at MANIFEST time instead of after the whole LoRa transfer.
TEST(OtaFlashPlan, InPlaceFetchCeilingIs90112) {
  EXPECT_EQ(MOTA_NRF52_INPLACE_STAGE_MAX, 90112u);
  EXPECT_TRUE(mota_nrf52_fetch_fits(false, 86609u));      // the real 1.17.0 -> 1.17.1 RAK4631 delta
  EXPECT_TRUE(mota_nrf52_fetch_fits(false, 90112u));      // exactly at the ceiling
  EXPECT_FALSE(mota_nrf52_fetch_fits(false, 90113u));     // one byte over -> refuse before transfer
  EXPECT_FALSE(mota_nrf52_fetch_fits(true, 50000u));      // a full image can never be applied single-slot
  EXPECT_FALSE(mota_nrf52_fetch_fits(false, 12u));        // smaller than header + trailer
  // the ceiling matches the bottom-aligned stage address the bootloader uses as its workspace limit
  uint32_t start = 0;
  ASSERT_TRUE(mota_nrf52_stage_plan(90112u, MOTA_NRF52_APP_BASE + 520u * 1024u, start));
  EXPECT_EQ(start, MOTA_NRF52_APP_BASE + MOTA_NRF52_INPLACE_MEMORY);
  ASSERT_TRUE(mota_nrf52_stage_plan(90113u, MOTA_NRF52_APP_BASE + 520u * 1024u, start));
  EXPECT_LT(start, MOTA_NRF52_APP_BASE + MOTA_NRF52_INPLACE_MEMORY);   // would sit inside the workspace
}

#include "helpers/ota/OtaLaneSpec.h"

// `ota pull <id> flash F,BW,SF,CR[,MIN]` / `ota lane ...` — the spec that retunes a node off its home channel.
TEST(OtaLaneSpec, ParsesCommasSpacesAndDefaultTimeout) {
  float f, bw; uint8_t sf, cr; uint16_t m;
  ASSERT_TRUE(ota_parse_lane_spec("915.5,500,7,5,20", f, bw, sf, cr, m));
  EXPECT_FLOAT_EQ(f, 915.5f); EXPECT_FLOAT_EQ(bw, 500.0f); EXPECT_EQ(sf, 7); EXPECT_EQ(cr, 5); EXPECT_EQ(m, 20);
  ASSERT_TRUE(ota_parse_lane_spec("910.4 62.5 8 5", f, bw, sf, cr, m));
  EXPECT_FLOAT_EQ(bw, 62.5f); EXPECT_EQ(m, 20);                       // MIN defaults to 20
  ASSERT_TRUE(ota_parse_lane_spec("916.0, 250, 7, 5, 5", f, bw, sf, cr, m));
  EXPECT_EQ(m, 5);
}

TEST(OtaLaneSpec, RejectsBadValues) {
  float f, bw; uint8_t sf, cr; uint16_t m;
  EXPECT_FALSE(ota_parse_lane_spec("915.5,500,7", f, bw, sf, cr, m));        // too few
  EXPECT_FALSE(ota_parse_lane_spec("915.5,50,7,5", f, bw, sf, cr, m));       // not a LoRa bandwidth
  EXPECT_FALSE(ota_parse_lane_spec("915.5,500,13,5", f, bw, sf, cr, m));     // SF out of range
  EXPECT_FALSE(ota_parse_lane_spec("915.5,500,7,9", f, bw, sf, cr, m));      // CR out of range
  EXPECT_FALSE(ota_parse_lane_spec("915.5,500,7.5,5", f, bw, sf, cr, m));    // SF not whole
  EXPECT_FALSE(ota_parse_lane_spec("915.5,500,7,5,0", f, bw, sf, cr, m));    // zero timeout
  EXPECT_FALSE(ota_parse_lane_spec("915.5,500,7,5,121", f, bw, sf, cr, m));  // > 2 h
  EXPECT_FALSE(ota_parse_lane_spec("91.5,500,7,5", f, bw, sf, cr, m));       // freq out of range
  EXPECT_FALSE(ota_parse_lane_spec("915.5,500,7,5,20,1", f, bw, sf, cr, m)); // trailing junk
  EXPECT_FALSE(ota_parse_lane_spec("915.5x,500,7,5", f, bw, sf, cr, m));     // garbage
  EXPECT_FALSE(ota_parse_lane_spec("", f, bw, sf, cr, m));
}
