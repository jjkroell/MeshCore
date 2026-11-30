// `ota cancel` must destroy the stored copy: clear() alone leaves it for reopen() to re-adopt, so a later
// pull of the same id "completed" in 3 s without a transfer (bench, 2026-11-28).
#include <gtest/gtest.h>
#include <cstring>
#include "helpers/ota/OtaStore.h"
#include "helpers/ota/OtaFormat.h"

using namespace mesh::ota;

TEST(OtaDiscard, ClearKeepsTheCopyDiscardDestroysIt) {
  static OtaStoreRam<4096> st;
  ASSERT_TRUE(st.begin(64));
  uint8_t hdr[8] = {0};
  memcpy(hdr, MOTA_MAGIC, 4); hdr[4] = 64;
  ASSERT_TRUE(st.write(0, hdr, 8));
  st.clear();
  EXPECT_TRUE(st.reopen()) << "clear() is expected to leave the copy (that's the resume path)";
  st.discard();
  EXPECT_FALSE(st.reopen()) << "discard() must leave nothing to re-adopt";
  EXPECT_EQ(0u, st.staged_size());
}
