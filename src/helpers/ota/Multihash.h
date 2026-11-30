#pragma once

#include <stdint.h>
#include <stddef.h>
#include "Utils.h"        // mesh::Utils::sha256 (real on device; real host SHA-256 via test/mocks)
#include "OtaFormat.h"
#if defined(USE_CC310_HW_CRYPTO)
#include <SHA256.h>   // software SHA-256 for the tiny merkle combines (see sha256_trunc2)
#endif

// Thin multihash helpers: SHA-256 truncated to N bytes. No state, no allocation.

namespace mesh {
namespace ota {

// Uses sha256_region(), not sha256(): OTA routinely hashes data that lives in memory-mapped FLASH (the
// running image's body for its EndF check, a staged .mota's payload, merkle blocks read back from the
// staging area). On nRF52 with USE_CC310_HW_CRYPTO the CryptoCell hashes by DMA, which cannot read flash
// and returns a wrong digest silently. sha256_region() bounces through RAM; for RAM sources it is the
// same result at negligible extra cost.
inline void sha256_trunc(uint8_t* out, size_t out_len, const uint8_t* data, size_t len) {
  mesh::Utils::sha256_region(out, out_len, data, len);
}

// Two-part hash (the merkle combine: left||right, 8 bytes). On nRF52 with USE_CC310_HW_CRYPTO,
// Utils::sha256() powers the CryptoCell up and down (nRFCrypto.begin/end) on EVERY call, ~95 ms each
// whatever the input size. A proof is ~30 combines, so a server spent ~2.9 s per proof with its main
// loop blocked (deaf to the radio, sends held) -- the whole reason lane transfers ran at ~7 s/block.
// Hash these tiny inputs in software instead: identical digest, microseconds. RAM-only inputs here
// (leaf hashes / scratch), so no flash-DMA concern either.
inline void sha256_trunc2(uint8_t* out, size_t out_len,
                          const uint8_t* a, size_t a_len,
                          const uint8_t* b, size_t b_len) {
#if defined(USE_CC310_HW_CRYPTO)
  SHA256 sha;
  sha.update(a, a_len);
  sha.update(b, b_len);
  sha.finalize(out, out_len);
#else
  mesh::Utils::sha256(out, out_len, a, (int)a_len, b, (int)b_len);
#endif
}

inline void mh4(uint8_t out[4], const uint8_t* data, size_t len)  { sha256_trunc(out, 4, data, len); }
inline void mh8(uint8_t out[8], const uint8_t* data, size_t len)  { sha256_trunc(out, 8, data, len); }
inline void mh32(uint8_t out[32], const uint8_t* data, size_t len){ sha256_trunc(out, 32, data, len); }

} // namespace ota
} // namespace mesh
