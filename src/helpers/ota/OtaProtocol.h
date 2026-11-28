#pragma once

#include <stdint.h>
#include <stddef.h>
#include "OtaFormat.h"
#include "OtaLaneSpec.h"

// Encode/decode for the OTA LoRa messages (docs/ota_protocol.md §8). Each message is a packet payload:
// [0]=ota_msg_type, then a fixed body. Portable + allocation-free; unit-tested on the host.
//
// manifest_id == the manifest's merkle_root (4 bytes), a compact content id.

namespace mesh {
namespace ota {

// ---- OTA_ADV: tiny per-NODE beacon (flood, periodic). CONSTANT size regardless of how many mOTAs a
// node serves — it just says "I'm a source, here's how many + a digest of my set". A peer that's
// interested asks for the catalog via OTA_QUERY. (Replaces the old per-mOTA advert so a folder node with
// N images costs one 10-byte beacon, not N adverts.) ----
struct AdvMsg {
  uint8_t  seeder_id[4];     // advertiser's node id = pubkey[0:4]; the QUERY address + distinct-source id
  uint8_t  n_motas;          // # of complete, servable mOTAs (saturates at 255)
  uint8_t  set_digest[4];    // sha2-256:4 over the sorted set of served mids; "did my offering change?"
};

// ---- OTA_QUERY: "list what you serve" — addressed to a source by seeder_id, FLOODED so neighbours
// overhear it (storm suppression). set_digest identifies the offering being asked about (so an overhearer
// can suppress its own pending query for the same {source,digest}). filter_target=0 = everything. ----
struct QueryMsg {
  uint8_t  seeder_id[4];     // which source this query is for (the source matches its own id)
  uint8_t  set_digest[4];    // the offering digest we're asking about (for overhear-suppression)
  uint32_t filter_target;    // 0 = all (the scalable default); else only mOTAs for this target_id
};

// ---- OTA_HAVE: the compact catalog (source -> mesh), FLOODED + tagged with set_digest so EVERY node
// that overhears it caches the rows (passive, no query needed). Fragmented. ----
// body: seeder_id(4) set_digest(4) frag_idx(1) frag_total(1) n_rows(1) rows[ mid(4) target(4) fwver(4) codec(1) flags(1) ]
struct HaveRow { uint8_t mid[4]; uint32_t target_id; uint32_t fw_version; uint8_t codec_id; uint8_t flags;
                 uint16_t have_count; };   // blocks the advertiser holds (== block_count if complete; less => partial source)
struct HaveMsg {
  uint8_t  seeder_id[4];
  uint8_t  set_digest[4];    // the offering this catalog describes (overhearers cache by it)
  uint8_t  frag_idx, frag_total;
  uint8_t  n_rows;           // rows in THIS fragment
  const uint8_t* rows;       // points into buf: n_rows * OTA_HAVE_ROW_BYTES
};
static const uint8_t OTA_HAVE_ROW_BYTES = 16;   // mid4 + target4 + fwver4 + codec1 + flags1 + have_count2

// ---- OTA_GET_MANIFEST: request the manifest for a content id (direct) ----
// body: manifest_id(4) want_mask(2). want_mask bit k = "send manifest fragment k"; 0xFFFF = "send all"
// (used on the first ask, before frag_total is known). A retry requests only the still-missing fragments,
// so a lost manifest fragment doesn't force the whole manifest to be re-bursted (same rationale as OTA_REQ).
struct GetManifestMsg { uint8_t manifest_id[4]; uint16_t want_mask; };

// ---- OTA_MANIFEST: the manifest-minus-leaves[], fragmented (direct) ----
// body: manifest_id(4) frag_idx(1) frag_total(1) bytes[]
struct ManifestMsg {
  uint8_t  manifest_id[4];
  uint8_t  frag_idx, frag_total;
  const uint8_t* bytes; uint16_t len;
};

// ---- OTA_REQ: request specific fragments of ONE block (direct) ----
// body: manifest_id(4) block_idx(2) want_mask(2). want_mask bit k = "send fragment k" (the slice at byte
// offset k*OTA_FRAG_DATA). A fetcher requests the full mask ((1<<nf)-1) for a fresh block and only the
// missing bits to recover holes, so a lost fragment costs one fragment to re-send — not the whole block
// (saves airtime and avoids the re-REQ colliding with a multi-fragment burst on half-duplex radios).
// Optional trailing `flags` byte (written only when non-zero, so the classic 9-byte REQ is unchanged; old
// decoders read the first 9 bytes and ignore the rest). bit0 = OTA_REQF_DIRECT: "I'm on a fast lane — send
// this block's DATA as direct frames, sliced by ota_frag_len(block_size, true)". A server that can't
// (or an old one) answers with normal 160-byte fragments, and the fetcher falls back (OtaManager::handleData).
struct ReqMsg { uint8_t manifest_id[4]; uint16_t block_idx; uint16_t want_mask; uint8_t flags; };
static const uint8_t OTA_REQF_DIRECT = 0x01;

// ---- Direct frames (fast lane only) ----
// A raw LoRa frame that is NOT a MeshCore packet: [OTA_DIRECT_HDR][0x00][one OTA message, <= 253 B]. The
// header byte has MeshCore version bits = 3 (reserved), so every stock node's parser rejects it before
// reading anything else; it is never relayed (zero-hop by construction). It lifts the 184-byte packet
// payload cap, so a DATA fragment carries up to 244 bytes instead of 160. Same header as mikecarper's
// fork (v4 | PAYLOAD_TYPE_OTA | ROUTE_DIRECT), though the two are not otherwise wire-compatible.
static const uint8_t  OTA_DIRECT_HDR = 0xF2;
static const uint16_t OTA_DIRECT_HDR_LEN = 2;
static const uint16_t OTA_DIRECT_MSG_MAX = 255 - OTA_DIRECT_HDR_LEN;   // 253
static const uint16_t OTA_DATA_HDR_LEN = 9;                            // type1 + mid4 + block2 + off2
static const uint16_t OTA_DIRECT_FRAG_MAX = OTA_DIRECT_MSG_MAX - OTA_DATA_HDR_LEN;   // 244
// Unwrap a received raw frame: true (and msg/len set) if it is a well-formed direct OTA frame.
inline bool ota_direct_unwrap(const uint8_t* raw, int len, const uint8_t*& msg, uint16_t& mlen) {
  if (!raw || len < (int)OTA_DIRECT_HDR_LEN + 1 || len > 255 || raw[0] != OTA_DIRECT_HDR || raw[1] != 0)
    return false;
  msg = raw + OTA_DIRECT_HDR_LEN; mlen = (uint16_t)(len - OTA_DIRECT_HDR_LEN);
  return true;
}

// ---- OTA_DATA: one self-describing fragment of a block's data (proof is fetched separately) ----
// body: manifest_id(4) block_idx(2) frag_off(2) data[]
// `frag_off` is the byte offset of `data` within block `block_idx` (global position = block_idx*block_size
// + frag_off), so a fragment is self-placing and can be requested from ANY peer (BitTorrent-style).
struct DataMsg {
  uint8_t  manifest_id[4];
  uint16_t block_idx;
  uint16_t frag_off;
  const uint8_t* data; uint16_t data_len;
};

// ---- OTA_GET_LEAVES: request the target's merkle leaves[] in bulk (direct; motatool warm-start only) ----
// body: manifest_id(4) want_mask(2). want_mask bit k = "send leaves fragment k"; 0xFFFF = "send all" on the
// first ask (before frag_total is known); a retry requests only the still-missing fragments (anti-burst,
// same rationale as OTA_GET_MANIFEST). Lets a folder-capture fetcher diff a seed build's blocks against the
// target's authenticated leaves and pull DATA only for the ones that differ.
struct GetLeavesMsg { uint8_t manifest_id[4]; uint16_t want_mask; };

// ---- OTA_LEAVES: one fragment of the leaves[] array (block_count*4 bytes total), direct ----
// body: manifest_id(4) frag_idx(1) frag_total(1) bytes[]   (up to OTA_LEAVES_FRAG leaf bytes per fragment)
struct LeavesMsg {
  uint8_t  manifest_id[4];
  uint8_t  frag_idx, frag_total;
  const uint8_t* bytes; uint16_t len;
};

// ---- OTA_REQ_PROOF: request the merkle proof for one (reassembled) block (direct) ----
struct ReqProofMsg { uint8_t manifest_id[4]; uint16_t block_idx; };

// ---- OTA_PROOF: the merkle proof (ordered sibling digests) for one block (direct) ----
struct ProofMsg { uint8_t manifest_id[4]; uint16_t block_idx; uint8_t n_proof; const uint8_t* proof; };

// ---- OTA_LANE: automatic fast-lane handshake between DIRECT neighbours (home channel, never relayed) ----
// body: kind(1) to(4) from(4) mid(4) lane(10, packed LaneSpec) reason(1)
//   ASK  fetcher -> holder : "meet me on this lane for <mid>" (one of the fetcher's approved lanes)
//   OK   holder  -> fetcher: agreed; both retune ~2 s later (the holder's own copy of the same lane)
//   BUSY holder  -> fetcher: not now / not possible, see reason
//   DONE either  -> anyone : "my lane with <to> is over, I'm back" (neighbours drop their hold)
//   INVITE holder -> a neighbour it turned away as busy: "your turn, ask me now" (it then ASKs as usual)
// Anyone who overhears an ASK/OK for another pair holds off its own lanes (one lane per neighbourhood).
enum : uint8_t { LANE_ASK = 1, LANE_OK = 2, LANE_BUSY = 3, LANE_DONE = 4, LANE_INVITE = 5 };
enum : uint8_t { LANE_R_NONE = 0, LANE_R_BUSY = 1, LANE_R_WINDOW = 2, LANE_R_NOLANE = 3, LANE_R_NOTHAVE = 4,
                 LANE_R_OFF = 5, LANE_R_NEARBY = 6, LANE_R_UNFINISHED = 7 };
struct LaneMsg {
  uint8_t  kind;
  uint8_t  to[4], from[4];   // node ids (pubkey[0:4]), like seeder_id
  uint8_t  mid[4];
  LaneSpec lane;
  uint8_t  reason;           // BUSY: why; DONE: 0 = transfer finished, LANE_R_UNFINISHED = it didn't
};

// Each encode_* returns the total payload length (incl. the leading msg-type byte), 0 on overflow.
// Each decode_* returns true on success (and points struct fields into `buf`).

uint16_t encode_adv(uint8_t* buf, uint16_t cap, const AdvMsg& m);
bool     decode_adv(const uint8_t* buf, uint16_t len, AdvMsg& m);

uint16_t encode_query(uint8_t* buf, uint16_t cap, const QueryMsg& m);
bool     decode_query(const uint8_t* buf, uint16_t len, QueryMsg& m);

uint16_t encode_have(uint8_t* buf, uint16_t cap, const HaveMsg& m);
bool     decode_have(const uint8_t* buf, uint16_t len, HaveMsg& m);

uint16_t encode_get_manifest(uint8_t* buf, uint16_t cap, const GetManifestMsg& m);
bool     decode_get_manifest(const uint8_t* buf, uint16_t len, GetManifestMsg& m);

uint16_t encode_manifest(uint8_t* buf, uint16_t cap, const ManifestMsg& m);
bool     decode_manifest(const uint8_t* buf, uint16_t len, ManifestMsg& m);

uint16_t encode_req(uint8_t* buf, uint16_t cap, const ReqMsg& m);
bool     decode_req(const uint8_t* buf, uint16_t len, ReqMsg& m);

uint16_t encode_data(uint8_t* buf, uint16_t cap, const DataMsg& m);
bool     decode_data(const uint8_t* buf, uint16_t len, DataMsg& m);

uint16_t encode_get_leaves(uint8_t* buf, uint16_t cap, const GetLeavesMsg& m);
bool     decode_get_leaves(const uint8_t* buf, uint16_t len, GetLeavesMsg& m);

uint16_t encode_leaves(uint8_t* buf, uint16_t cap, const LeavesMsg& m);
bool     decode_leaves(const uint8_t* buf, uint16_t len, LeavesMsg& m);

uint16_t encode_req_proof(uint8_t* buf, uint16_t cap, const ReqProofMsg& m);
bool     decode_req_proof(const uint8_t* buf, uint16_t len, ReqProofMsg& m);

uint16_t encode_proof(uint8_t* buf, uint16_t cap, const ProofMsg& m);
bool     decode_proof(const uint8_t* buf, uint16_t len, ProofMsg& m);

uint16_t encode_lane(uint8_t* buf, uint16_t cap, const LaneMsg& m);
bool     decode_lane(const uint8_t* buf, uint16_t len, LaneMsg& m);

inline uint8_t ota_msg_type(const uint8_t* buf, uint16_t len) { return len ? buf[0] : 0xFF; }

} // namespace ota
} // namespace mesh
