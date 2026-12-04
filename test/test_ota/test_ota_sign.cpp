// `ota sign`: what the desk radio agrees to sign, and proof that its signature is standard Ed25519 (RFC 8032),
// so the browser page (WebCrypto) and motatool verify what the radio signs.
#include <gtest/gtest.h>
#include <cstring>
#include <vector>

#include "helpers/ota/OtaSign.h"

extern "C" {
#include <ed_25519.h>
}

using namespace mesh::ota;

static std::vector<uint8_t> hexb(const char* h) {
  std::vector<uint8_t> v;
  for (size_t i = 0; h[i] && h[i + 1]; i += 2) { unsigned x; sscanf(h + i, "%2x", &x); v.push_back((uint8_t)x); }
  return v;
}

// RFC 8032 section 7.1, TEST 2. MeshCore keeps the private key in the 64-byte expanded form
// (SHA-512(seed), clamped) that LocalIdentity::sign hands to ed25519_sign.
TEST(OtaSign, RadioSignatureIsStandardEd25519) {
  auto prv = hexb("68bd9ed75882d52815a97585caf4790a7f6c6b3b7f821c5e259a24b02e502e51"
                  "4566848291dacaf225cc63deb348da318e2c2e17b00b8160f9ce6bfa0472911d");
  auto pub = hexb("3d4017c3e843895a92b70aa74d1b7ebc9c982ccf2ec4968cc0cd55f12af4660c");
  auto want = hexb("92a009a9f0d4cab8720e820b5f642540a2b27b5416503f8fb3762223ebdb69da"
                   "085ac1e43e15996e458f3613d0f11d8c387b2eaeb4302aeeb00d291612bb0c00");
  uint8_t msg[1] = {0x72};
  uint8_t sig[64];
  ed25519_sign(sig, msg, 1, pub.data(), prv.data());
  EXPECT_EQ(0, memcmp(sig, want.data(), 64));
  EXPECT_EQ(1, ed25519_verify(sig, msg, 1, pub.data()));
}

TEST(OtaSign, OnlySignsAManifestNamingThisRadio) {
  uint8_t pub[32]; memset(pub, 0x5A, 32);
  uint8_t m[129] = {0};
  m[0] = MOTA_FORMAT_VER; m[1] = MFLAG_SIGNED; m[2] = HASH_ALGO_SHA256;
  m[15] = 0x00; m[16] = 0x08;          // payload 2048
  m[19] = 11;                          // 2 KB blocks
  memcpy(m + MOTA_OFF_SIGNER, pub, 32);
  EXPECT_EQ(nullptr, ota_sign_check(m, 129, pub));
  EXPECT_NE(nullptr, ota_sign_check(m, 128, pub));                                   // wrong length
  uint8_t other[32]; memset(other, 0x11, 32);
  EXPECT_NE(nullptr, ota_sign_check(m, 129, other));                                 // names another key
  uint8_t x[129];
  memcpy(x, m, 129); x[0] = 0x01; EXPECT_NE(nullptr, ota_sign_check(x, 129, pub));  // not a manifest
  memcpy(x, m, 129); x[1] = MFLAG_FULL; EXPECT_NE(nullptr, ota_sign_check(x, 129, pub));   // not marked signed
  memcpy(x, m, 129); x[2] = 0x13; EXPECT_NE(nullptr, ota_sign_check(x, 129, pub));
  memcpy(x, m, 129); x[19] = 0; EXPECT_NE(nullptr, ota_sign_check(x, 129, pub));
  memcpy(x, m, 129); x[15] = x[16] = 0; EXPECT_NE(nullptr, ota_sign_check(x, 129, pub));
}
