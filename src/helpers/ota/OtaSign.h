#pragma once

#include <stdint.h>
#include <string.h>
#include "OtaFormat.h"

// "Desk radio signs": the browser page builds an update's manifest and asks the radio plugged into the computer
// to sign it with the radio's OWN identity key (`ota sign begin|add|end`, USB serial only). The private key
// never leaves the radio; repeaters trust the radio's public key (`ota key add <hex>`).
//
// The radio refuses to sign anything that isn't an update manifest naming THIS radio as the signer, so the
// command can't be used as a general-purpose signing oracle for the node's identity key.

namespace mesh {
namespace ota {

// nullptr if `m` (the signed region, manifest[0, 129)) may be signed by the key `own_pub`; else why not.
inline const char* ota_sign_check(const uint8_t* m, uint32_t len, const uint8_t* own_pub) {
  if (len != MOTA_SIGNED_LEN) return "need exactly 129 bytes";
  if (m[0] != MOTA_FORMAT_VER) return "not an update manifest";
  if (!(m[1] & MFLAG_SIGNED)) return "manifest isn't marked signed";
  if (m[2] != HASH_ALGO_SHA256) return "unknown hash type";
  uint32_t payload = (uint32_t)m[15] | ((uint32_t)m[16] << 8) | ((uint32_t)m[17] << 16) | ((uint32_t)m[18] << 24);
  if (m[19] < 1 || m[19] > 24 || payload == 0) return "bad block size or payload";
  if (memcmp(m + MOTA_OFF_SIGNER, own_pub, 32) != 0) return "signer field isn't this radio's key";
  return nullptr;
}

} // namespace ota
} // namespace mesh
