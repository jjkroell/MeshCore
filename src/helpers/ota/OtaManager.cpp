#include "OtaManager.h"
#include "OtaProtocol.h"
#include "MerkleTree.h"
#include "Multihash.h"
#include "OtaByteIO.h"
#include "OtaDebug.h"
#include <string.h>
#include <stdlib.h>   // malloc/free for the (transient) leaf-diff buffer

namespace mesh {
namespace ota {

void OtaManager::begin(uint32_t my_target_id, OtaSend send, void* ctx) {
  _target = my_target_id; _send = send; _ctx = ctx;
  _fstate = IDLE; _have = 0; _fbc = 0;
  _n_serve = 0; _n_src_obj = 0; _view0.valid = false; _srcv.valid = false; _fetch_served = false;
  for (uint8_t i = 0; i < 8; i++) _recent_blk[i] = NO_BLOCK;      // empty slot (never a real block index)
}

// ---------------- serve (multi-mota registry) ----------------
//
// A node offers a SET of mOTAs: its own firmware (view0) plus any external "folder" sources (OtaSource).
// Every fetch message carries the manifest_id, so a request dispatches to the matching ServeView via
// resolve() — view0 is resident; an external mota is (re)loaded on demand into _srcv. The catalog (what
// we advertise / answer OTA_QUERY with) is the lightweight _serve[] registry.

bool OtaManager::serve(const uint8_t* mota, uint32_t len) {
  if (!mota_parse(mota, len, _view0.m)) return false;
  _view0.mfl = (uint16_t)(_view0.m.leaves - _view0.m.manifest_start);  // contiguous container
  _view0.read = nullptr; _view0.read_ctx = nullptr;                    // payload is contiguous _view0.m.payload
  _view0.scratch = _scratch; _view0.scratch_sz = sizeof(_scratch);     // <=1024 blocks (RAM .mota is small)
  _view0.valid = true;
  refresh_sources();   // rebuild: slot 0 = our fw, then anything already served (a carried copy re-adopted at boot)
  return true;
}

bool OtaManager::serve_self(const uint8_t* manifest, uint16_t mfl, const uint8_t* leaves,
                            uint32_t block_count, uint8_t* proof_scratch, uint32_t proof_scratch_sz,
                            ServeReadFn read, void* ctx) {
  if (proof_scratch_sz < (uint64_t)block_count * 4) return false;   // proof-gen needs count*4 working bytes
  if (!mota_parse_manifest(manifest, mfl, _view0.m)) return false;  // fixed fields: root, image_hash, sizes
  _view0.m.manifest_start = manifest;
  _view0.m.leaves   = leaves;        // pre-computed, caller-owned (heap)
  _view0.m.payload  = nullptr;       // read on demand via `read`
  _view0.m.block_count = block_count;
  _view0.mfl = mfl; _view0.read = read; _view0.read_ctx = ctx;
  _view0.scratch = proof_scratch; _view0.scratch_sz = proof_scratch_sz;   // sized for our (large) image
  _view0.valid = true;
  refresh_sources();   // rebuild: slot 0 = our fw, then anything already served (a carried copy re-adopted at boot)
  return true;
}

// (Re)build registry slot 0 from view0 (our own fw / RAM mota). Keeps any source entries in [1..].
void OtaManager::registerSelfEntry() {
  if (!_view0.valid) return;
  ServeEntry& e = _serve[0];
  memcpy(e.mid, _view0.m.merkle_root, 4);
  e.target_id = _view0.m.target_id; e.fw_version = _view0.m.fw_version;
  e.codec_id = _view0.m.codec_id; e.flags = _view0.m.flags; e.have_count = _view0.m.block_count;
  e.is_self = true; e.is_fetch = false; e.src = nullptr; e.src_idx = 0;
  if (_n_serve == 0) _n_serve = 1;
}

bool OtaManager::add_source(MotaSource* src) {
  if (!src || _n_src_obj >= OTA_MAX_SOURCE_OBJ) return false;
  _src_list[_n_src_obj++] = src;
  refresh_sources();
  return true;
}

void OtaManager::refresh_sources() {
  uint8_t base = _view0.valid ? 1 : 0;       // entry 0 stays our own fw
  if (_view0.valid) registerSelfEntry();
  _n_serve = base;
  for (uint8_t s = 0; s < _n_src_obj; s++) {
    MotaSource* src = _src_list[s];
    if (!src) continue;
    uint8_t cnt = src->count();
    for (uint8_t i = 0; i < cnt && _n_serve < OTA_MAX_SERVE; i++) {
      MotaDesc d;
      if (!src->describe(i, d)) continue;
      if (serveEntryIndex(d.mid) >= 0) continue;             // already offered (e.g. our own fw in the folder)
      ServeEntry& e = _serve[_n_serve++];
      memcpy(e.mid, d.mid, 4);
      e.target_id = d.target_id; e.fw_version = d.fw_version;
      e.codec_id = d.codec_id; e.flags = d.flags; e.have_count = d.block_count;   // a folder mota is fully held
      e.is_self = false; e.is_fetch = false; e.src = src; e.src_idx = i; e.desc = d;
    }
  }
  // re-seed a completed download (epidemic spread) as one more served mota, backed by the fetch store
  if (_fetch_served && _n_serve < OTA_MAX_SERVE && serveEntryIndex(_fetch_desc.mid) < 0) {
    ServeEntry& e = _serve[_n_serve++];
    memcpy(e.mid, _fetch_desc.mid, 4);
    e.target_id = _fetch_desc.target_id; e.fw_version = _fetch_desc.fw_version;
    e.codec_id = _fetch_desc.codec_id; e.flags = _fetch_desc.flags; e.have_count = _fetch_desc.block_count;
    e.is_self = false; e.is_fetch = true; e.src = nullptr; e.src_idx = 0; e.desc = _fetch_desc;
  }
  _srcv.valid = false;                        // a loaded source view may now be stale; reloads on demand
}

void OtaManager::clear_sources() {
  _n_src_obj = 0; _srcv.valid = false;
  _n_serve = _view0.valid ? 1 : 0;
  if (_view0.valid) registerSelfEntry();
}

int OtaManager::serveEntryIndex(const uint8_t* mid) const {
  for (uint8_t i = 0; i < _n_serve; i++)
    if (memcmp(_serve[i].mid, mid, 4) == 0) return i;
  return -1;
}

OtaManager::ServeView* OtaManager::resolve(const uint8_t* mid) {
  if (_view0.valid && memcmp(mid, _view0.m.merkle_root, 4) == 0) return &_view0;
  if (_srcv.valid  && memcmp(mid, _srcv_mid, 4) == 0)             return &_srcv;
  int i = serveEntryIndex(mid);
  if (i < 0) return nullptr;
  if (_serve[i].is_self) return _view0.valid ? &_view0 : nullptr;
  return loadSource(_serve[i]) ? &_srcv : nullptr;
}

// Load an external mota into the on-demand _srcv: read its manifest-minus-leaves + leaves[] from the
// source into RAM, parse, and wire a payload reader that streams blocks from the source on REQ. (The
// payload itself is NOT held in RAM — only the small head + the leaves, <=4 KB for <=1024 blocks.)
bool OtaManager::loadSource(const ServeEntry& e) {
  const MotaDesc& d = e.desc;
  if (d.leaves_off < 8) return false;
  if (e.is_fetch ? (_fetch == nullptr) : (e.src == nullptr)) return false;
  uint16_t mfl = (uint16_t)(d.leaves_off - 8);
  if (mfl == 0 || mfl > sizeof(_src_manifest)) return false;
  if (d.block_count == 0 || (uint64_t)d.block_count * 4 > sizeof(_src_leaves)) return false;
  // read the manifest-minus-leaves + leaves[] from the backing — an external folder MotaSource, or (for a
  // completed download we re-seed) our own fetch store. Container offsets are absolute, so a store read
  // at the same offsets works identically.
  bool ok = e.is_fetch ? _fetch->read(8, _src_manifest, mfl)
                       : e.src->read(e.src_idx, 8, _src_manifest, mfl);
  if (!ok || !mota_parse_manifest(_src_manifest, mfl, _srcv.m)) return false;
  if (memcmp(_srcv.m.merkle_root, d.mid, 4) != 0) return false;       // descriptor/bytes disagree
  if (_srcv.m.block_count != d.block_count) return false;
  ok = e.is_fetch ? _fetch->read(d.leaves_off, _src_leaves, d.block_count * 4)
                  : e.src->read(e.src_idx, d.leaves_off, _src_leaves, d.block_count * 4);
  if (!ok) return false;
  _srcv.m.manifest_start = _src_manifest;
  _srcv.m.leaves   = _src_leaves;
  _srcv.m.payload  = nullptr;
  _srcv.mfl = mfl;
  _srcv_rdctx.src = e.is_fetch ? nullptr : e.src; _srcv_rdctx.idx = e.src_idx;
  _srcv_rdctx.payload_off = d.payload_off; _srcv_rdctx.store = e.is_fetch ? _fetch : nullptr;
  _srcv.read = srcReadTramp; _srcv.read_ctx = &_srcv_rdctx;
  _srcv.scratch = _scratch; _srcv.scratch_sz = sizeof(_scratch);
  memcpy(_srcv_mid, d.mid, 4);
  _srcv.valid = true;
  return true;
}

// ServeReadFn trampoline: payload-relative offset -> absolute read of the backing (external source or fetch store).
bool OtaManager::srcReadTramp(void* c, uint32_t off, uint8_t* buf, uint32_t len) {
  SrcReadCtx* x = (SrcReadCtx*)c;
  if (x->store) return x->store->read(x->payload_off + off, buf, len);
  return x->src->read(x->idx, x->payload_off + off, buf, len);
}

// After a download COMPLETEs, advertise + serve the staged container so this node re-seeds it to peers
// (epidemic spread: the origin seeds a few, they seed the next ring -> load on the origin is O(log N), not
// O(N)). The completed container has ALL blocks + leaves, so it serves DATA *and* proofs correctly. Re-uses
// the on-demand source view; serving is reactive + lowest-priority, so it never competes with real traffic.
void OtaManager::serveFetched() {
  if (!_fetch || _fstate != COMPLETE || _fbc == 0 || _floff < 8) return;
  uint16_t mfl = (uint16_t)(_floff - 8);
  if (mfl == 0 || mfl > sizeof(_src_manifest)) return;
  if ((uint64_t)_fbc * 4 > sizeof(_src_leaves)) return;     // proof-gen scratch caps re-seed at <=1024 blocks
  uint8_t head[OTA_SRC_MANIFEST_MAX];
  if (!_fetch->read(8, head, mfl)) return;
  MotaManifest m;
  if (!mota_parse_manifest(head, mfl, m)) return;
  MotaDesc& d = _fetch_desc;
  memcpy(d.mid, _fid, 4);
  _fcarry = m.target_id != _target;
  _fdepth = _fcarry ? (uint8_t)((memcmp(_cand_mid, _fid, 4) == 0 ? _cand_depth : 0) + 1) : 0;
  if (_fdepth > 3) _fdepth = 3;
  _carry_touch = _now_ms;
  d.target_id = m.target_id; d.fw_version = m.fw_version; d.codec_id = m.codec_id;
  d.flags = (uint8_t)((m.flags & 0x0F) | (_fdepth << OTA_ROWF_DEPTH_SHIFT));
  d.total_size = _ftotal; d.leaves_off = _floff; d.block_count = _fbc;
  d.payload_off = _fpoff; d.payload_size = _fpsize;
  _fetch_served = true;
  refresh_sources();        // add the fetch entry to the catalog; the set-digest change makes the next beacon advertise it
}

void OtaManager::unserveFetched() {
  if (!_fetch_served) return;
  _fetch_served = false;
  _srcv.valid = false;      // the loaded source view may be the fetch we're dropping
  refresh_sources();
}

// sha2-256:4 over the SORTED set of mids we serve — peers use it to tell if our offering changed. Sorting
// makes it canonical across nodes regardless of insert order; for a single mota it is mh4(mid) (unchanged).
void OtaManager::setDigest(uint8_t out[4]) const {
  if (_n_serve == 0) { memset(out, 0, 4); return; }
  uint8_t order[OTA_MAX_SERVE];
  for (uint8_t i = 0; i < _n_serve; i++) order[i] = i;
  for (uint8_t i = 1; i < _n_serve; i++) {                 // insertion sort by mid (n <= 12)
    uint8_t v = order[i]; int j = (int)i - 1;
    while (j >= 0 && memcmp(_serve[order[j]].mid, _serve[v].mid, 4) > 0) { order[j+1] = order[j]; j--; }
    order[j+1] = v;
  }
  uint8_t cat[OTA_MAX_SERVE * 4];
  for (uint8_t i = 0; i < _n_serve; i++) memcpy(cat + (uint32_t)i * 4, _serve[order[i]].mid, 4);
  mh4(out, cat, (size_t)_n_serve * 4);
}

void OtaManager::announce() {       // tiny per-node beacon (constant size, independent of how many mOTAs)
  AdvMsg a;
  memcpy(a.seeder_id, _seeder_id, 4);
  a.n_motas = _n_serve;
  setDigest(a.set_digest);
  uint8_t b[16];
  emit(b, encode_adv(b, sizeof(b), a), true);
  if (adv_tx < 0xFFFF) adv_tx++;
}

// OTA_QUERY: two roles. (1) OVERHEAR-SUPPRESSION — any node that has a pending query for the same
// {source,digest} cancels it (someone else already asked; the broadcast HAVE is coming). (2) If the query
// is addressed to US, reply with our catalog (broadcast, tagged with our digest so every overhearer caches
// it). All served mOTAs matching filter_target are returned, fragmented if they exceed one packet.
void OtaManager::handleQuery(const uint8_t* m, uint16_t n) {
  QueryMsg q;
  if (!decode_query(m, n, q)) return;
  if (_pq_active && memcmp(_pq_seeder, q.seeder_id, 4) == 0 && memcmp(_pq_digest, q.set_digest, 4) == 0)
    _pq_active = false;                                      // (1) suppress our own pending query
  if (_n_serve == 0 || memcmp(q.seeder_id, _seeder_id, 4) != 0) return;   // (2) only WE answer queries to us
  uint8_t dg[4]; setDigest(dg);
  uint8_t rowbuf[OTA_MAX_SERVE * OTA_HAVE_ROW_BYTES];
  uint8_t nm = 0;
  for (uint8_t i = 0; i < _n_serve; i++) {
    const ServeEntry& e = _serve[i];
    if (q.filter_target != 0 && q.filter_target != e.target_id) continue;
    uint8_t* row = rowbuf + (uint32_t)nm * OTA_HAVE_ROW_BYTES;
    memcpy(row, e.mid, 4);
    wr_u32le(row + 4, e.target_id); wr_u32le(row + 8, e.fw_version);
    row[12] = e.codec_id; row[13] = e.flags;
    uint32_t hc = e.have_count > 0xFFFFu ? 0xFFFFu : e.have_count;   // blocks we hold (awareness for fetchers)
    row[14] = (uint8_t)(hc & 0xFF); row[15] = (uint8_t)(hc >> 8);
    nm++;
  }
  const uint8_t per = (uint8_t)((MAX_PACKET_PAYLOAD - 12) / OTA_HAVE_ROW_BYTES);  // rows per HAVE fragment
  uint8_t ftotal = (uint8_t)((nm + per - 1) / per); if (ftotal == 0) ftotal = 1;
  for (uint8_t fi = 0; fi < ftotal; fi++) {
    uint8_t bse = (uint8_t)(fi * per);
    uint8_t cnt = (uint8_t)((nm - bse > per) ? per : (nm - bse));
    HaveMsg hv; memcpy(hv.seeder_id, _seeder_id, 4); memcpy(hv.set_digest, dg, 4);
    hv.frag_idx = fi; hv.frag_total = ftotal; hv.n_rows = cnt;
    hv.rows = cnt ? (rowbuf + (uint32_t)bse * OTA_HAVE_ROW_BYTES) : nullptr;
    uint8_t b[MAX_PACKET_PAYLOAD];
    emit(b, encode_have(b, sizeof(b), hv), true);            // broadcast: all neighbours cache it
  }
}

void OtaManager::handleGetManifest(const uint8_t* m, uint16_t n) {
  if (offLaneBlocked()) return;   // lane-only: serve transfers on a lane only
  GetManifestMsg gm;
  if (!decode_get_manifest(m, n, gm)) return;
  ServeView* v = resolve(gm.manifest_id);
  if (!v) return;
  // A signed v2 manifest (with hw_id[32]) exceeds one LoRa packet, so send it as fragments. Each carries
  // up to OTA_MF_FRAG manifest bytes; the client reassembles by frag_idx. Only the fragments requested in
  // want_mask are sent (0xFFFF = all), so a retry re-sends just the holes, not the whole manifest.
  uint32_t mfl = v->mfl;
  const uint8_t* src = v->m.manifest_start;
  uint8_t ftotal = (uint8_t)((mfl + OTA_MF_FRAG - 1) / OTA_MF_FRAG); if (ftotal == 0) ftotal = 1;
  for (uint8_t fi = 0; fi < ftotal; fi++) {
    if (!(gm.want_mask & (1u << fi))) continue;      // fetcher didn't ask for this manifest fragment
    uint32_t off = (uint32_t)fi * OTA_MF_FRAG;
    uint32_t fl = mfl - off; if (fl > OTA_MF_FRAG) fl = OTA_MF_FRAG;
    ManifestMsg mm;
    memcpy(mm.manifest_id, v->m.merkle_root, 4);
    mm.frag_idx = fi; mm.frag_total = ftotal;
    mm.bytes = src + off; mm.len = (uint16_t)fl;
    uint8_t b[MAX_PACKET_PAYLOAD];
    emit(b, encode_manifest(b, sizeof(b), mm), false);
  }
}

// Serve the target's merkle leaves[] in fragments (for a motatool folder-capture warm-start). Only the
// fragments set in want_mask are emitted, so a want_mask retry re-sends just the holes — never a full burst
// (same anti-deadlock rationale as OTA_MANIFEST). This is the only leaf-diff piece that runs on every node.
void OtaManager::handleGetLeaves(const uint8_t* m, uint16_t n) {
  if (offLaneBlocked()) return;
  GetLeavesMsg gl;
  if (!decode_get_leaves(m, n, gl)) return;
  ServeView* v = resolve(gl.manifest_id);
  if (!v || !v->m.leaves) return;
  uint32_t leaves_len = v->m.block_count * 4;
  uint8_t ftotal = (uint8_t)((leaves_len + OTA_LEAVES_FRAG - 1) / OTA_LEAVES_FRAG); if (ftotal == 0) ftotal = 1;
  for (uint8_t fi = 0; fi < ftotal; fi++) {
    if (!(gl.want_mask & (1u << fi))) continue;      // fetcher didn't ask for this leaves fragment
    uint32_t off = (uint32_t)fi * OTA_LEAVES_FRAG;
    uint32_t fl = leaves_len - off; if (fl > OTA_LEAVES_FRAG) fl = OTA_LEAVES_FRAG;
    LeavesMsg lm;
    memcpy(lm.manifest_id, v->m.merkle_root, 4);
    lm.frag_idx = fi; lm.frag_total = ftotal;
    lm.bytes = v->m.leaves + off; lm.len = (uint16_t)fl;
    uint8_t b[MAX_PACKET_PAYLOAD];
    emit(b, encode_leaves(b, sizeof(b), lm), false);
  }
}

// Smallest mask covering `nf` fragments: bit k set for k in [0, nf). Caps at 16 (matches _reasm_mask and
// the manifest reassembly), which bounds a block at 16 fragments — our 1 KB blocks are 7.
static inline uint16_t frag_full_mask(uint32_t nf) {
  return (nf >= 16) ? 0xFFFFu : (uint16_t)((1u << nf) - 1);
}

// Emit one block's data as self-describing DATA fragments (frag_off); only the fragments whose bit is set
// in `want_mask` are sent (bit k = the slice at k*frag). The proof is fetched separately. `direct` sends
// them as direct frames sliced by ota_frag_len(bs, true) (fast lane); otherwise mesh packets of 160 B.
void OtaManager::emitBlockData(const uint8_t* mid, uint32_t idx, const uint8_t* data, uint32_t blen,
                               uint32_t bs, uint16_t want_mask, bool direct) {
  const uint32_t frag = ota_frag_len(bs, direct);
  uint32_t k = 0;
  for (uint32_t fo = 0; fo < blen && k < 16; fo += frag, k++) {
    if (!(want_mask & (1u << k))) continue;         // fetcher didn't ask for this fragment
    uint32_t fl = (fo + frag <= blen) ? frag : (blen - fo);
    DataMsg dm;
    memcpy(dm.manifest_id, mid, 4);
    dm.block_idx = (uint16_t)idx; dm.frag_off = (uint16_t)fo;
    dm.data = data + fo; dm.data_len = (uint16_t)fl;
    uint8_t b[OTA_DIRECT_MSG_MAX];
    uint16_t n = encode_data(b, direct ? sizeof(b) : MAX_PACKET_PAYLOAD, dm);
    if (direct) { if (n) _send_direct(_ctx, b, n, false); }
    else        emit(b, n, false);
  }
}

// True if we recently overheard ANOTHER holder broadcast this block's DATA — so we should not re-serve it
// (avoids N sources duplicate-broadcasting one block; keeps OTA airtime minimal). See noteOverheardData().
bool OtaManager::recentlyServed(uint32_t blk) const {
  for (uint8_t i = 0; i < 8; i++)
    if (_recent_blk[i] == blk && (uint32_t)(_now_ms - _recent_at[i]) < OTA_SERVE_SUPPRESS_MS) return true;
  return false;
}

void OtaManager::noteOverheardData(const uint8_t* m, uint16_t n) {
  DataMsg dm;
  if (!decode_data(m, n, dm)) return;
  _recent_blk[_recent_i] = dm.block_idx; _recent_at[_recent_i] = _now_ms;
  _recent_i = (uint8_t)((_recent_i + 1) & 7);
}

void OtaManager::handleReq(const uint8_t* m, uint16_t n) {
  if (offLaneBlocked()) return;
  ReqMsg rq;
  if (!decode_req(m, n, rq)) return;
  uint32_t idx = rq.block_idx;
  // Direct frames only when the fetcher asked (it's on a fast lane) AND we can send them; otherwise normal
  // 160-byte mesh fragments, which the fetcher detects and falls back to.
  const bool direct = (rq.flags & OTA_REQF_DIRECT) && _send_direct != nullptr;
  ServeView* v = resolve(rq.manifest_id);
  if (v) {                                          // serve a fully-held mota (own fw / folder / completed fetch)
    if (idx >= v->m.block_count || recentlyServed(idx)) return;   // another holder just broadcast it — don't dup
    uint32_t bs = v->m.block_size();
    if (bs == 0 || bs > OTA_MAX_BLOCK) return;
    uint32_t off = idx * bs;
    uint32_t blen = (off + bs <= v->m.payload_size) ? bs : (v->m.payload_size - off);
    const uint8_t* data;
    if (v->read) { if (!v->read(v->read_ctx, off, _blk, blen)) return; data = _blk; }
    else         { data = v->m.payload + off; }
    emitBlockData(v->m.merkle_root, idx, data, blen, bs, rq.want_mask, direct);
    return;
  }
  // Partial re-serve (swarm DURING the transfer): we're fetching this mid and already hold this block — serve
  // its requested DATA (not proofs; we may lack sibling leaves) from our staging store, so peers can source
  // from us, not only the origin. Reactive + lowest-priority, so real traffic is never impacted.
  if (_fetch && _fstate == FETCHING && memcmp(rq.manifest_id, _fid, 4) == 0) {
    if (idx >= _fbc || !blockPresent(idx) || recentlyServed(idx)) return;
    uint32_t blen = blockLen(idx);
    if (!_fetch->read(_fpoff + idx * _fbs, _blk, blen)) return;
    emitBlockData(_fid, idx, _blk, blen, _fbs, rq.want_mask, direct);
  }
}

void OtaManager::handleReqProof(const uint8_t* m, uint16_t n) {
  if (offLaneBlocked()) return;
  ReqProofMsg rp;
  if (!decode_req_proof(m, n, rp)) return;
  ServeView* v = resolve(rp.manifest_id);
  if (!v) return;
  if (rp.block_idx >= v->m.block_count) return;
  if ((uint64_t)v->m.block_count * 4 > v->scratch_sz) return;     // proof-gen needs block_count*4 scratch
  uint8_t proof[32 * 4];
  uint8_t np = merkle_gen_proof(v->m.leaves, v->m.block_count, rp.block_idx, v->scratch, proof);
  ProofMsg pm;
  memcpy(pm.manifest_id, v->m.merkle_root, 4);
  pm.block_idx = rp.block_idx; pm.n_proof = np; pm.proof = proof;
  uint8_t b[MAX_PACKET_PAYLOAD];
  emit(b, encode_proof(b, sizeof(b), pm), false);
}

// ---------------- fetch ----------------

// A tiny per-node BEACON: record the source; ask it for its catalog (OTA_QUERY) only when we're
// interested AND its set-digest is one we haven't catalogued yet (so a stable mesh is query-free).
void OtaManager::handleAdv(const uint8_t* m, uint16_t n) {
  AdvMsg a;
  if (!decode_adv(m, n, a)) return;
  bool have_sid = (_seeder_id[0] | _seeder_id[1] | _seeder_id[2] | _seeder_id[3]) != 0;
  if (have_sid && memcmp(a.seeder_id, _seeder_id, 4) == 0) return;   // our own beacon, re-flooded
  heardHome(a.seeder_id);
  if (adv_rx < 0xFFFF) adv_rx++;
  // We hold another board's update and a neighbour just beaconed (boot, `ota announce` or its daily beacon):
  // it may have rebooted and forgotten what we offer, and our own beacon won't come again for up to a day.
  // Answer once with ours (jittered; at most one per OTA_REOFFER_GAP_MS so two carriers can't ping-pong).
  // Checked before the "offers nothing" return: a hello sent before the radio serves anything still counts.
  if (_rx_hops == 0 && carrying() && !_reoffer_at
      && (!_reoffered || (uint32_t)(_now_ms - _reoffer_last) >= OTA_REOFFER_GAP_MS)) {
    _reoffer_at = _now_ms + OTA_REOFFER_MIN_MS + rngNext() % OTA_REOFFER_SPREAD_MS;
    if (!_reoffer_at) _reoffer_at = 1;
  }
  if (a.n_motas == 0) return;                                        // source offers nothing

  int slot = -1, lru = 0;                                            // find/insert the source (LRU evict)
  for (int i = 0; i < _n_src; i++) {
    if (memcmp(_sources[i].seeder, a.seeder_id, 4) == 0) { slot = i; break; }
    if (_sources[i].last_ms < _sources[lru].last_ms) lru = i;
  }
  bool fresh = (slot < 0);
  if (fresh) { slot = (_n_src < OTA_MAX_SOURCES) ? _n_src++ : lru; _sources[slot] = Source{}; }
  Source& s = _sources[slot];
  bool changed = fresh || memcmp(s.digest, a.set_digest, 4) != 0;
  memcpy(s.seeder, a.seeder_id, 4); memcpy(s.digest, a.set_digest, 4);
  s.n_motas = a.n_motas; s.last_ms = _now_ms;
  if (changed) s.have_catalog = false;
  if (_rx_hops == 0) { s.direct = true; s.direct_ms = _now_ms; }   // its own beacon, heard directly

  // interested = auto-fetch enabled, or a manual pull/want is pending. (Browsing queries via queryAll().)
  bool interested = (_autofetch != AUTOFETCH_OFF) || _have_desired_mid || _desired_target;
  if (interested && !s.have_catalog) scheduleQuery(a.seeder_id, a.set_digest);  // jittered + suppressible
}

// Schedule a catalog query after a random jitter (id ⊕ digest, so neighbours pick different delays). The
// node with the shortest jitter sends; the rest overhear that QUERY (or the broadcast HAVE) and suppress.
void OtaManager::scheduleQuery(const uint8_t* seeder, const uint8_t* digest) {
  if (_pq_active && memcmp(_pq_seeder, seeder, 4) == 0 && memcmp(_pq_digest, digest, 4) == 0) return;  // already pending
  memcpy(_pq_seeder, seeder, 4); memcpy(_pq_digest, digest, 4);
  uint32_t j = (rd_u32le(seeder) ^ rd_u32le(digest) ^ rd_u32le(_seeder_id)) % OTA_QUERY_SPREAD_MS;
  _pq_at = _now_ms + OTA_QUERY_MIN_MS + j;
  _pq_active = true;
}

void OtaManager::sendQuery(const uint8_t* seeder, const uint8_t* digest, uint32_t filter_target) {
  QueryMsg q; memcpy(q.seeder_id, seeder, 4); memcpy(q.set_digest, digest, 4); q.filter_target = filter_target;
  uint8_t b[16];
  emit(b, encode_query(b, sizeof(b), q), true);     // FLOODED so neighbours overhear it and suppress
}

// User-initiated browse (`ota neighbors`): ask every known source now (no jitter — infrequent + explicit).
void OtaManager::queryAll() { for (uint8_t i = 0; i < _n_src; i++) sendQuery(_sources[i].seeder, _sources[i].digest, 0); }

void OtaManager::reconsiderCatalog() {
  if (_autofetch == AUTOFETCH_OFF && !_have_desired_mid && !_desired_target) return;
  // A source whose beacon came while we weren't interested (autofetch off) was noted but never asked for its
  // list - and won't beacon again for up to a day. Ask now, one per re-check (jittered, suppressible). Bench:
  // a ProMicro switched to autofetch knew only the desk's old list; the T114 next to it holding the very
  // update was never asked.
  if (!_pq_active)
    for (uint8_t i = 0; i < _n_src; i++)
      if (!_sources[i].have_catalog && (uint32_t)(_now_ms - _sources[i].last_ms) <= OTA_RECHECK_MAX_AGE_MS) {
        scheduleQuery(_sources[i].seeder, _sources[i].digest);
        break;
      }
  // Holding another board's update only to pass it on must not keep us off our OWN update: re-check for it.
  bool carry_held = _fstate == COMPLETE && carrying();
  if (_fstate != IDLE && _fstate != FAILED && !carry_held) return;
  if (_al_state != AL_IDLE || _al_serving) return;
  for (uint8_t pass = 0; pass < 2; pass++) {       // our own update first, then anything to carry
    for (uint8_t i = 0; i < _n_cat; i++) {
      const CatRow& c = _catalog[i];
      if ((c.target_id == _target) != (pass == 0)) continue;
      if ((uint32_t)(_now_ms - c.last_ms) > OTA_RECHECK_MAX_AGE_MS) continue;
      if (!wantRow(c.mid, c.target_id, c.codec, c.flags)) continue;
      int8_t pick = -1;                            // first direct source not known to refuse a lane (else
      for (uint8_t k = 0; k < c.n_seeders; k++) {   // the first direct one: it starts the usual wait)
        if (!sourceDirect(c.seeders[k])) continue;
        if (pick < 0) pick = (int8_t)k;
        if (!alBad(c.mid, c.seeders[k])) { pick = (int8_t)k; break; }
      }
      if (pick < 0) continue;
      if (c.target_id != _target) {
        memcpy(_cand_mid, c.mid, 4); _cand_depth = (uint8_t)((c.flags & OTA_ROWF_DEPTH_MASK) >> OTA_ROWF_DEPTH_SHIFT);
      }
      considerFetch(c.mid, c.target_id, c.seeders[pick], true);
      return;
    }
  }
}

void OtaManager::heardHome(const uint8_t* id) {
  if (!alHeld() || _rx_hops != 0) return;
  if (memcmp(id, _hold_a, 4) != 0 && memcmp(id, _hold_b, 4) != 0) return;
  _hold_until = 0;
  if (_al_state == AL_WAIT && _al_reason == LANE_R_NEARBY) {   // ask again soon (holder gets ~15 s to INVITE)
    uint32_t soon = _now_ms + 15000 + rngNext() % 10000;
    if ((int32_t)(_al_next - soon) > 0) _al_next = soon;
  }
}

// A catalog reply: record each mOTA (deduped by mid; distinct-source count for the UI), and if a row
// matches our fetch interest (auto-fetch own-target, or a pending pull/want), begin fetching it.
void OtaManager::handleHave(const uint8_t* m, uint16_t n) {
  HaveMsg hv;
  if (!decode_have(m, n, hv)) return;
  heardHome(hv.seeder_id);
  bool have_sid = (_seeder_id[0] | _seeder_id[1] | _seeder_id[2] | _seeder_id[3]) != 0;
  if (have_sid && memcmp(hv.seeder_id, _seeder_id, 4) == 0) return;   // our own catalog
  // PASSIVE: any overheard HAVE marks its source catalogued + cancels a pending query for it (storm
  // suppression) — every node caches the rows below, even one that never queried.
  for (uint8_t i = 0; i < _n_src; i++)
    if (memcmp(_sources[i].seeder, hv.seeder_id, 4) == 0 && memcmp(_sources[i].digest, hv.set_digest, 4) == 0)
      _sources[i].have_catalog = true;
  if (_pq_active && memcmp(_pq_seeder, hv.seeder_id, 4) == 0 && memcmp(_pq_digest, hv.set_digest, 4) == 0)
    _pq_active = false;
  if (_rx_hops == 0)                                                   // the source itself is a direct neighbour
    for (uint8_t i = 0; i < _n_src; i++)
      if (memcmp(_sources[i].seeder, hv.seeder_id, 4) == 0) { _sources[i].direct = true; _sources[i].direct_ms = _now_ms; }
  bool src_direct = (_rx_hops == 0) || sourceDirect(hv.seeder_id);
  for (uint8_t r = 0; r < hv.n_rows && hv.rows; r++) {
    const uint8_t* row = hv.rows + (uint32_t)r * OTA_HAVE_ROW_BYTES;
    const uint8_t* mid = row;
    uint32_t target = rd_u32le(row + 4), fwver = rd_u32le(row + 8);
    uint8_t codec = row[12], flags = row[13];
    uint32_t have_count = rd_u16le(row + 14);   // this source's progress
    int slot = -1, lru = 0;                                           // upsert into the catalog (dedup by mid)
    for (int i = 0; i < _n_cat; i++) {
      if (memcmp(_catalog[i].mid, mid, 4) == 0) { slot = i; break; }
      if (_catalog[i].last_ms < _catalog[lru].last_ms) lru = i;
    }
    if (slot < 0) {
      slot = (_n_cat < OTA_MAX_CATALOG) ? _n_cat++ : lru;
      _catalog[slot] = CatRow{};
      memcpy(_catalog[slot].mid, mid, 4);
      memcpy(_catalog[slot].seeders[0], hv.seeder_id, 4);
      _catalog[slot].n_seeders = 1;
    } else {
      CatRow& cc = _catalog[slot];                                   // count DISTINCT sources (no double-count)
      bool known = false;
      for (uint8_t k = 0; k < cc.n_seeders; k++)
        if (memcmp(cc.seeders[k], hv.seeder_id, 4) == 0) { known = true; break; }
      if (!known && cc.n_seeders < OTA_CAT_SEEDERS) memcpy(cc.seeders[cc.n_seeders++], hv.seeder_id, 4);
    }
    CatRow& c = _catalog[slot];
    c.target_id = target; c.fw_version = fwver; c.codec = codec; c.flags = flags; c.last_ms = _now_ms;
    if (have_count > c.have_max) c.have_max = have_count;             // best-known progress among sources
  }
  // Our own update first: a source listing another board's update ahead of ours must not tie up our one
  // fetch slot with a carry while our own update sits right there in the same list.
  for (uint8_t pass = 0; pass < 2; pass++) {
    for (uint8_t r = 0; r < hv.n_rows && hv.rows; r++) {
      const uint8_t* row = hv.rows + (uint32_t)r * OTA_HAVE_ROW_BYTES;
      const uint8_t* mid = row;
      uint32_t target = rd_u32le(row + 4);
      uint8_t codec = row[12], flags = row[13];
      if ((target == _target) != (pass == 0)) continue;
      if (wantRow(mid, target, codec, flags)) {
        if (target != _target) {   // carry: remember how deep in a carry chain this copy already is
          memcpy(_cand_mid, mid, 4); _cand_depth = (uint8_t)((flags & OTA_ROWF_DEPTH_MASK) >> OTA_ROWF_DEPTH_SHIFT);
        }
        considerFetch(mid, target, hv.seeder_id, src_direct);
      }
    }
  }
}

bool OtaManager::wantRow(const uint8_t* mid, uint32_t target, uint8_t codec, uint8_t flags) const {
  if (!_fetch || _fstate == FETCHING || _fstate == WANT_MANIFEST || _fstate == PAUSED) return false;  // busy
  if (_fstate == COMPLETE && memcmp(mid, _fid, 4) == 0) return false;             // already have it
  if (!_have_desired_mid && !_desired_target && skipped(mid)) return false;       // wrong base / carried before
  if (target != _target && !_have_desired_mid && !_desired_target) {              // another board's update
    if (!_carry || _autofetch == AUTOFETCH_OFF) return false;
    if (!(flags & MFLAG_SIGNED)) return false;                                    // carry signed updates only
    if (((flags & OTA_ROWF_DEPTH_MASK) >> OTA_ROWF_DEPTH_SHIFT) >= OTA_CARRY_MAX) return false;   // chain long enough
    if (_fstate == COMPLETE) return false;     // holding an update (ours or another carry): one at a time
    return true;                               // codec not checked: we never apply it
  }
  if (!codecOk(codec)) return false;                                              // can't apply this codec
  if (_have_desired_mid)                                                          // manual pull of a specific mid
    return memcmp(mid, _desired_mid, 4) == 0 && (_desired_target == 0 || target == _desired_target);
  if (_desired_target) return target == _desired_target;                          // cross-target want (role switch)
  if (_autofetch == AUTOFETCH_OFF) return false;                                  // discover only
  if (target != _target) return false;                                            // auto-fetch = our own target
  if (_autofetch == AUTOFETCH_SIGNED && !(flags & MFLAG_SIGNED)) return false;    // signed-only policy
  return true;
}

// Forget the block currently being reassembled / awaited (back to NO_BLOCK). Safe to call between blocks:
// the next DATA fragment re-derives the slice mask for whatever block it belongs to.
void OtaManager::clearReassembly() {
  _reasm_block = NO_BLOCK; _reasm_mask = 0; _reasm_need = 0; _awaiting_proof = false;
}

// De-sync the first REQ across the swarm: hold it a random fraction of OTA_REQ_SPREAD_MS so N nodes that
// just discovered the same mid don't burst-request block 0 in lockstep (loop() fires it once the hold
// elapses). Assumes the per-node RNG is already seeded; also forgets any peer-REQ note from a prior session.
void OtaManager::armFirstReqHold() {
  _req_hold_at = _now_ms + (rngNext() % OTA_REQ_SPREAD_MS);
  _peer_req_block = NO_BLOCK; _peer_req_at = 0;
}


// ---------------- automatic fast lane (autolane) ----------------

bool OtaManager::sourceDirect(const uint8_t* seeder) const {
  for (uint8_t i = 0; i < _n_src; i++)
    if (memcmp(_sources[i].seeder, seeder, 4) == 0)
      return _sources[i].direct && (uint32_t)(_now_ms - _sources[i].direct_ms) < 26UL * 3600UL * 1000UL;
  return false;
}

// An auto-fetch candidate (wantRow said yes). Without autolane (or for a manual pull) fetch as before, on
// the home channel. With autolane, only a DIRECT neighbour is asked for a lane; a further source is left
// alone (one of our neighbours will get the update and offer it to us).
// Sources are judged one by one: one that can't do a lane (a desk radio with autolane off, one away on
// another lane) doesn't stop us asking another neighbour that has the same update. While we're waiting on
// or asking one source, another one offering the update is noted, and asked as soon as the first says no or
// stays silent (at once if we're only sitting out a back-off).
void OtaManager::considerFetch(const uint8_t* mid, uint32_t target, const uint8_t* src, bool src_direct) {
  bool manual = _have_desired_mid || _desired_target;
  if (_lane_only) {
    if (!autolaneActive()) return;   // lane-only: no autolane -> only a manual lane pull fetches (CLI/remote admin)
    // manual wants go through the lane handshake too; there is no "gave up on lanes" home-channel fallback
  } else {
    if (manual || !autolaneActive()) { startFetch(mid, target); return; }
    if (_nolane_set && memcmp(_nolane_mid, mid, 4) == 0) { startFetch(mid, target); return; }   // gave up on lanes
  }
  if (!src_direct) return;
  if (alBad(mid, src)) {                           // this source can't do a lane: wait a while for one that can
    if (_al_state == AL_IDLE) {
      memcpy(_al_mid, mid, 4); memcpy(_al_peer, src, 4); _al_target = target; _al_alt_set = false;
      alWait(OTA_AL_OFF_WAIT_MS, LANE_R_OFF);       // alTick fetches on the home channel when it runs out
    }
    return;
  }
  if (_al_state != AL_IDLE) {                      // already negotiating / waiting
    if (memcmp(mid, _al_mid, 4) == 0 && memcmp(src, _al_peer, 4) != 0) {
      memcpy(_al_alt, src, 4); _al_alt_set = true;
      if (_al_state == AL_WAIT) alSwitchToAlt();   // only sitting out a back-off: ask the other one now
    }
    return;
  }
  memcpy(_al_mid, mid, 4); memcpy(_al_peer, src, 4); _al_target = target; _al_alt_set = false;
  _al_spec = 0; _al_tries = 0; _al_rounds = 0; _al_reason = LANE_R_NONE;
  alTry();
}

bool OtaManager::alBad(const uint8_t* mid, const uint8_t* peer) const {
  if (!_al_n_bad || memcmp(mid, _al_bad_mid, 4) != 0) return false;
  for (uint8_t i = 0; i < _al_n_bad; i++)
    if (memcmp(_al_bad[i], peer, 4) == 0) return true;
  return false;
}

void OtaManager::alMarkBad() {
  if (memcmp(_al_bad_mid, _al_mid, 4) != 0) { memcpy(_al_bad_mid, _al_mid, 4); _al_n_bad = 0; }   // new update
  if (alBad(_al_mid, _al_peer)) return;
  if (_al_n_bad < OTA_AL_BAD) memcpy(_al_bad[_al_n_bad++], _al_peer, 4);
}

bool OtaManager::alSwitchToAlt() {
  if (!_al_alt_set) {
    // No other offer arrived during this plan - but the catalogue may already list another direct neighbour
    // holding the same update (heard before the plan began). Bench: a desk that had stopped serving was asked
    // first, said "autolane off", and a T114 one hop away holding the very same update was never tried.
    for (uint8_t i = 0; i < _n_cat && !_al_alt_set; i++) {
      const CatRow& c = _catalog[i];
      if (memcmp(c.mid, _al_mid, 4) != 0) continue;
      for (uint8_t k = 0; k < c.n_seeders; k++) {
        const uint8_t* sd = c.seeders[k];
        if (memcmp(sd, _al_peer, 4) == 0 || alBad(_al_mid, sd) || !sourceDirect(sd)) continue;
        memcpy(_al_alt, sd, 4); _al_alt_set = true; break;
      }
    }
    if (!_al_alt_set) return false;
  }
  _al_alt_set = false;
  if (memcmp(_al_alt, _al_peer, 4) == 0 || alBad(_al_mid, _al_alt)) return false;
  memcpy(_al_peer, _al_alt, 4);
  _al_spec = 0; _al_tries = 0; _al_rounds = 0; _al_reason = LANE_R_NONE;
  alTry();
  return true;
}

void OtaManager::sendLane(uint8_t kind, const uint8_t* to, const uint8_t* mid, const LaneSpec& l, uint8_t reason) {
  LaneMsg lm;
  lm.kind = kind; memcpy(lm.to, to, 4); memcpy(lm.from, _seeder_id, 4); memcpy(lm.mid, mid, 4);
  lm.lane = l; lm.reason = reason;
  uint8_t b[40];
  emit(b, encode_lane(b, sizeof(b), lm), true);    // the Mesh adapter never relays OTA_LANE (direct only)
}

void OtaManager::alWait(uint32_t ms, uint8_t reason) {
  _al_state = AL_WAIT; _al_next = _now_ms + ms; _al_reason = reason; _al_tries = 0;
}

void OtaManager::alTry() {
  // Already got it another way (a manual `ota pull`, or another neighbour's lane) while this plan waited:
  // drop the plan instead of asking for a lane for an update we hold.
  if (_fstate == COMPLETE && memcmp(_fid, _al_mid, 4) == 0) { alReset(); _al_reason = LANE_R_NONE; return; }
  // ...or it has been ruled out meanwhile (built for another base): drop the plan, never re-ask for it
  if (!_have_desired_mid && !_desired_target && skipped(_al_mid)) { alReset(); _al_reason = LANE_R_NONE; return; }
  if (_al_serving) { alWait(30000, LANE_R_BUSY); return; }                      // we're on a lane ourselves
  if (!laneWindowOpen()) { alWait(60000, LANE_R_WINDOW); return; }              // re-check every minute
  if (alHeld()) { alWait(_hold_until - _now_ms + 2000 + rngNext() % 8000, LANE_R_NEARBY); return; }
  sendLane(LANE_ASK, _al_peer, _al_mid, _lanes[_al_spec], LANE_R_NONE);
  _al_state = AL_ASKING; _al_tries++; _al_next = _now_ms + OTA_AL_ASK_TIMEOUT_MS;
}

// The neighbour can't (or won't ever) do a lane for this update: fetch it the normal way.
void OtaManager::alFallback() {
  if (_fstate == COMPLETE && memcmp(_fid, _al_mid, 4) == 0) { alReset(); _al_reason = LANE_R_NONE; return; }   // already have it
  if (_lane_only) {   // never fall back to the home channel: the wait is over, forget who said no and ask again
    // now (it may have turned autolane on meanwhile, or say it no longer has the update, which ends the plan).
    // A second full wait here kept a radio tied to a stale plan for ~20 min, ignoring everything else.
    if (memcmp(_al_bad_mid, _al_mid, 4) == 0) _al_n_bad = 0;
    _al_tries = 0; _al_rounds = 0; _al_spec = 0;
    alTry();
    return;
  }
  memcpy(_nolane_mid, _al_mid, 4); memcpy(_nolane_peer, _al_peer, 4); _nolane_set = true;
  uint8_t mid[4]; memcpy(mid, _al_mid, 4);
  uint32_t target = _al_target;
  alReset(); _al_reason = LANE_R_OFF;
  startFetch(mid, target);
}

void OtaManager::alTick() {
  // Got the update another way (a manual lane pull, another neighbour) while a plan for it waited: drop the
  // plan now rather than when its wait runs out. (A plan on its lane is closed by on_lane_end.)
  if (_al_state != AL_IDLE && _al_state != AL_LANE && _fstate == COMPLETE && memcmp(_fid, _al_mid, 4) == 0) {
    alReset(); _al_reason = LANE_R_NONE;
  }
  // serve side: the invited neighbour never asked (gone, or got it elsewhere) -> next in line
  if (_inv_pending && (int32_t)(_now_ms - _inv_at) >= (int32_t)OTA_AL_INVITE_MS) { _inv_pending = false; inviteNext(); }
  if (_al_state == AL_ASKING && (int32_t)(_now_ms - _al_next) >= 0) {
    if (_al_tries < OTA_AL_ASKS_PER_ROUND) { alTry(); return; }
    // No answer at all. It may be on someone else's lane right now (deaf to the home channel). If another
    // neighbour has offered the update meanwhile, ask that one; otherwise back off, and only after several
    // silent rounds conclude its firmware has no autolane.
    if (alSwitchToAlt()) return;
    if (++_al_rounds >= OTA_AL_NOREPLY_ROUNDS) { alMarkBad(); alFallback(); return; }
    alWait(OTA_AL_BACKOFF_MS + rngNext() % OTA_AL_BACKOFF_MS, LANE_R_NONE);
  } else if (_al_state == AL_WAIT && (int32_t)(_now_ms - _al_next) >= 0) {
    // waited for a lane-capable neighbour after this source said it can't: fetch the normal way after all
    if ((_al_reason == LANE_R_OFF || _al_reason == LANE_R_NOLANE) && alBad(_al_mid, _al_peer)) { alFallback(); return; }
    alTry();
  }
}

void OtaManager::handleLane(const uint8_t* m, uint16_t n) {
  LaneMsg lm;
  if (!decode_lane(m, n, lm)) return;
  if (memcmp(lm.from, _seeder_id, 4) == 0) return;                 // our own
  if (_rx_hops != 0) return;                                       // lanes are strictly between neighbours
  bool to_me = memcmp(lm.to, _seeder_id, 4) == 0;

  if (!to_me) {   // another pair's handshake: one lane per neighbourhood, hold off ours until they're done
    if (lm.kind == LANE_ASK || lm.kind == LANE_OK) {
      uint32_t mins = lm.lane.mins < OTA_AL_HOLD_MAX_MINS ? lm.lane.mins : OTA_AL_HOLD_MAX_MINS;
      uint32_t until = _now_ms + (lm.kind == LANE_ASK ? OTA_AL_HOLD_ASK_MS : mins * 60000UL);
      if (!alHeld() || (int32_t)(until - _hold_until) > 0) _hold_until = until;
      if (!_hold_until) _hold_until = 1;
      memcpy(_hold_a, lm.from, 4); memcpy(_hold_b, lm.to, 4);
    } else if (lm.kind == LANE_BUSY) {
      // the pair we're holding off for didn't happen (no lane, not on, busy...): nothing is on the air now.
      // (Holding on regardless made the asker's next try - at us - get "busy nearby" and back off minutes.)
      if (alHeld() && memcmp(lm.from, _hold_b, 4) == 0 && memcmp(lm.to, _hold_a, 4) == 0) _hold_until = 0;
    } else if (lm.kind == LANE_DONE) {
      bool held_pair = alHeld() && (memcmp(lm.from, _hold_a, 4) == 0 || memcmp(lm.from, _hold_b, 4) == 0);
      if (held_pair) _hold_until = 0;
      // we were waiting for exactly this lane to finish: try again soon instead of sitting out the back-off,
      // but leave the holder ~15 s to INVITE whoever is first in its queue (the invite makes them ask now)
      if (_al_state == AL_WAIT && (_al_reason == LANE_R_NEARBY || _al_reason == LANE_R_BUSY)
          && (held_pair || memcmp(lm.from, _al_peer, 4) == 0)) {
        uint32_t soon = _now_ms + 15000 + rngNext() % 10000;
        if ((int32_t)(_al_next - soon) > 0) _al_next = soon;
      }
    }
    return;
  }

  if (lm.kind == LANE_ASK) {   // serve side: someone wants an update we hold
    if (_al_serving && memcmp(lm.from, _al_serve_peer, 4) == 0 && memcmp(lm.mid, _al_serve_mid, 4) == 0) {
      sendLane(LANE_OK, lm.from, lm.mid, _al_serve_lane, LANE_R_NONE);   // our OK was lost: repeat it
      return;
    }
    if (_inv_pending && memcmp(lm.from, _inv_peer, 4) == 0) _inv_pending = false;   // the invitee came
    for (uint8_t i = 0; i < _q_n; i++)                                                // it's asking now: dequeue
      if (memcmp(_q[i].peer, lm.from, 4) == 0) { for (uint8_t k = i + 1; k < _q_n; k++) _q[k - 1] = _q[k]; _q_n--; break; }
    uint8_t reason = LANE_R_NONE;
    const LaneSpec* mine = nullptr;
    if (!autolaneActive()) reason = LANE_R_OFF;
    else if (!laneWindowOpen()) reason = LANE_R_WINDOW;
    else if (serveEntryIndex(lm.mid) < 0) reason = LANE_R_NOTHAVE;
    else if (_al_serving || _al_state == AL_LANE || _al_state == AL_ASKING) reason = LANE_R_BUSY;
    else if (alHeld()) reason = LANE_R_NEARBY;
    else {
      for (uint8_t i = 0; i < _n_lanes; i++) if (lane_same(_lanes[i], lm.lane)) { mine = &_lanes[i]; break; }
      if (!mine) reason = LANE_R_NOLANE;          // only ever retune to a lane OUR owner approved
    }
    if (!reason && !_lane_start(_ctx, LANE_ROLE_SERVE, *mine, lm.mid, 0)) reason = LANE_R_BUSY;
    if (reason) {
      if (reason == LANE_R_BUSY) queueAdd(lm);   // remember it: invited when we're free
      sendLane(LANE_BUSY, lm.from, lm.mid, lm.lane, reason);
      return;
    }
    _al_serving = true; _al_serve_lane = *mine;
    memcpy(_al_serve_peer, lm.from, 4); memcpy(_al_serve_mid, lm.mid, 4);
    _al_served_ms = _now_ms; _al_n_served++;
    sendLane(LANE_OK, lm.from, lm.mid, *mine, LANE_R_NONE);
    return;
  }

  if (lm.kind == LANE_INVITE) {   // our turn at a holder that turned us away as busy
    if (_al_state == AL_WAIT && memcmp(lm.mid, _al_mid, 4) == 0 && !_al_serving) {
      memcpy(_al_peer, lm.from, 4);          // (it's the holder we asked; adopt it in case we'd moved on)
      _al_tries = 0;
      alTry();                               // ASK now (window/hold checks still apply)
    }
    return;
  }
  if (lm.kind == LANE_DONE) {   // addressed to us: on the lane, our fetcher saying goodbye
    done_rx++;
    if (!_al_serving) done_why = 1;
    else if (memcmp(lm.from, _al_serve_peer, 4) != 0) done_why = 2;
    else if (memcmp(lm.mid, _al_serve_mid, 4) != 0) done_why = 3;
    else { _al_peer_left = true; done_ok++; }
    return;
  }

  // fetch side: the answer to our ASK
  if (_al_state != AL_ASKING || memcmp(lm.from, _al_peer, 4) != 0 || memcmp(lm.mid, _al_mid, 4) != 0) return;
  _al_rounds = 0;                                                  // it answered: it does have autolane
  if (lm.kind == LANE_OK) {
    const LaneSpec& mine = _lanes[_al_spec];
    if (!lane_same(mine, lm.lane)) { alWait(10000, LANE_R_NOLANE); return; }
    if (!_lane_start(_ctx, LANE_ROLE_FETCH, mine, _al_mid, _al_target)) { alWait(30000, LANE_R_BUSY); return; }
    _al_state = AL_LANE; _al_reason = LANE_R_NONE;
  } else if (lm.kind == LANE_BUSY) {
    switch (lm.reason) {
      case LANE_R_NOLANE:                                          // try our next approved lane
        if (++_al_spec < _n_lanes) { _al_tries = 0; alTry(); break; }
        // fall through: none of our lanes is on its list
      case LANE_R_OFF:                                             // it can't do a lane with us: try another
        alMarkBad();                                               // neighbour, or wait a while for one
        // (keep the real reason for `ota autolane`: "no shared lane" sends the owner to the lane lists,
        // "autolane off" to the other radio's switch)
        if (!alSwitchToAlt()) alWait(OTA_AL_OFF_WAIT_MS, lm.reason == LANE_R_NOLANE ? LANE_R_NOLANE : LANE_R_OFF);
        break;
      case LANE_R_NOTHAVE: alReset(); _al_reason = LANE_R_NOTHAVE; break;
      case LANE_R_WINDOW: alWait(600000UL + rngNext() % 300000UL, LANE_R_WINDOW); break;
      default: alWait(OTA_AL_BACKOFF_MS / 3 + rngNext() % OTA_AL_BACKOFF_MS, lm.reason); break;   // busy/nearby
    }
  }
}

void OtaManager::queueAdd(const LaneMsg& ask) {
  for (uint8_t i = 0; i < _q_n; i++)
    if (memcmp(_q[i].peer, ask.from, 4) == 0) { memcpy(_q[i].mid, ask.mid, 4); _q[i].lane = ask.lane; return; }  // keep its place
  if (_q_n >= OTA_AL_QUEUE) return;                  // full: it falls back to its own back-off
  QEntry& e = _q[_q_n++];
  memcpy(e.peer, ask.from, 4); memcpy(e.mid, ask.mid, 4); e.lane = ask.lane; e.at = _now_ms;
}

void OtaManager::inviteNext() {
  while (_q_n) {
    QEntry e = _q[0];
    for (uint8_t k = 1; k < _q_n; k++) _q[k - 1] = _q[k];
    _q_n--;
    if ((uint32_t)(_now_ms - e.at) > OTA_AL_QUEUE_TTL_MS) continue;   // stale
    if (!autolaneActive() || _al_serving || !laneWindowOpen() || serveEntryIndex(e.mid) < 0) { _q_n = 0; return; }
    sendLane(LANE_INVITE, e.peer, e.mid, e.lane, LANE_R_NONE);
    memcpy(_inv_peer, e.peer, 4); _inv_at = _now_ms; _inv_pending = true;
    return;
  }
}

void OtaManager::lane_bye() {
  if (_al_state != AL_LANE) { bye_skip++; return; }
  bye_tx++;
  // On the lane everything else travels as raw direct frames, and those demonstrably arrive; the goodbye used
  // to go as a mesh flood packet and no server ever acted on it (they all went home on the quiet timer). So
  // send it the same way as the transfer itself (fall back to a flood if direct frames aren't available).
  LaneMsg lm;
  lm.kind = LANE_DONE; memcpy(lm.to, _al_peer, 4); memcpy(lm.from, _seeder_id, 4); memcpy(lm.mid, _al_mid, 4);
  lm.lane = _lanes[_al_spec]; lm.reason = _fstate == COMPLETE ? LANE_R_NONE : LANE_R_UNFINISHED;
  uint8_t b[40];
  uint16_t n = encode_lane(b, sizeof(b), lm);
  if (_send_direct && n) _send_direct(_ctx, b, n, false);
  else emit(b, n, true);
}

// The Mesh adapter calls this once an AUTOMATIC lane is over and the radio is home again.
void OtaManager::on_lane_end(uint8_t role, bool fetch_complete) {
  if (role == LANE_ROLE_SERVE) {
    if (!_al_serving) return;
    _al_serving = false; _al_peer_left = false; _al_served_ms = _now_ms;
    sendLane(LANE_DONE, _al_serve_peer, _al_serve_mid, _al_serve_lane, LANE_R_NONE);
    inviteNext();                                    // next neighbour in line, straight away
    return;
  }
  if (_al_state != AL_LANE) return;
  sendLane(LANE_DONE, _al_peer, _al_mid, _lanes[_al_spec], fetch_complete ? LANE_R_NONE : LANE_R_UNFINISHED);
  if (fetch_complete) { _al_n_fetched++; alReset(); _al_reason = LANE_R_NONE; return; }
  // Dropped at its manifest for good (a delta built for another base): don't come back for it.
  if (!_have_desired_mid && !_desired_target && skipped(_al_mid)) { alReset(); _al_reason = LANE_R_NONE; return; }
  // Not finished: stop here rather than crawl on over the home channel. What's staged is kept, so the next
  // lane resumes it (startFetch -> resumeStaged).
  if (_fstate == FETCHING || _fstate == WANT_MANIFEST || _fstate == WANT_LEAVES) reset_session();
  alWait(60000 + rngNext() % 60000, LANE_R_UNFINISHED);
}

// Begin (or resume) fetching a chosen mid: try a staged-partial resume first, else request the manifest.
void OtaManager::startFetch(const uint8_t* mid, uint32_t target, bool validate) {
  (void)target;
  if (offLaneBlocked()) return;                  // lane-only: transfers start on a lane, never the home channel
  if (!_fetch || _fstate == FETCHING || _fstate == WANT_MANIFEST || _fstate == WANT_LEAVES || _fstate == PAUSED) return;
  _validate = validate;                          // motatool folder-capture warm-start (seed leaf-diff)
  // A validate pull is a FRESH seed capture, not a resume: the store already holds the seed's payload (not a
  // real partial), so never adopt it via resumeStaged — always re-begin and run the manifest→leaves→diff.
  if (!validate && resumeStaged(mid)) return;    // (non-validate) resume a partial container left in flash
  if (!_have_desired_mid && !_desired_target && skipped(mid)) return;   // resumeStaged found it can't be used here
  memcpy(_fid, mid, 4);
  seedBlockRng();                                // per-node block-pick/jitter sequence (distinct per node)
  _fstate = WANT_MANIFEST; _stall_reqs = 0; _fail_why = FAIL_NONE;
  _mf_total = 0; _mf_mask = 0; _mf_len = 0; _mf_retries = 0; _loop_last_mfmask = 0;   // fresh manifest reassembly
  GetManifestMsg gm; memcpy(gm.manifest_id, _fid, 4); gm.want_mask = 0xFFFF;   // first ask: send all fragments
  uint8_t b[16];
  emit(b, encode_get_manifest(b, sizeof(b), gm), false);
}

void OtaManager::handleManifest(const uint8_t* m, uint16_t n) {
  ManifestMsg mm;
  if (!decode_manifest(m, n, mm) || !_fetch) return;
  if (_fstate != WANT_MANIFEST || memcmp(mm.manifest_id, _fid, 4) != 0) return;
  if (mm.frag_total == 0 || mm.frag_total > OTA_MF_MAXFRAG || mm.frag_idx >= mm.frag_total) return;

  // reassemble the (possibly multi-fragment) manifest into _mf_buf; place fragment frag_idx at its offset
  uint32_t foff = (uint32_t)mm.frag_idx * OTA_MF_FRAG;
  if (foff + mm.len > sizeof(_mf_buf)) return;
  if (mm.frag_total != _mf_total) { _mf_total = mm.frag_total; _mf_mask = 0; _mf_len = 0; }  // (re)start
  memcpy(_mf_buf + foff, mm.bytes, mm.len);
  _mf_mask |= (uint16_t)(1u << mm.frag_idx);
  if (mm.frag_idx == mm.frag_total - 1) _mf_len = foff + mm.len;     // last fragment fixes the length
  uint16_t full = (mm.frag_total >= 16) ? 0xFFFF : (uint16_t)((1u << mm.frag_total) - 1);
  if (_mf_mask != full || _mf_len == 0) return;                     // wait until every fragment is in

  const uint8_t* mf = _mf_buf;                   // fully reassembled manifest-minus-leaves
  uint32_t mfl = _mf_len;
  if (mfl != MOTA_MFL) { _fstate = FAILED; return; }   // manifest-minus-leaves is a fixed 197 bytes
  bool foreign = rd_u32le(mf + 3) != _target;          // another board's update: carry it, never apply it
  if (foreign && !_carry && !_desired_target) { _fstate = IDLE; return; }
  if (!foreign && !codecOk(mf[56])) { _fstate = IDLE; return; }   // codec we can't apply (lying/stale ADV) — abort
  // An auto-fetched delta for our board built on another base (already installed it, or we're on older/other
  // firmware) can never be installed here: stop now and don't try it again.
  if (!foreign && !(mf[1] & MFLAG_FULL) && _self_base_set && !_have_desired_mid && !_desired_target
      && memcmp(mf + 89, _self_base, 8) != 0) {
    skip(_fid); _fstate = IDLE; return;
  }
  uint32_t payload_size = rd_u32le(mf + 15);
  uint8_t  bsl = mf[19];
  uint32_t bs = 1u << bsl;
  // a block must fit our reassembly buffer (and be non-empty) — reject an oversized block_size up front
  if (bs == 0 || bs > OTA_MAX_BLOCK || payload_size == 0) { _fstate = FAILED; return; }
  uint32_t bc = (payload_size + bs - 1) / bs;
  if (bc > 0xFFFFu) { _fstate = FAILED; return; }   // block_idx is uint16 on the wire — can't address more
  memcpy(_froot, mf + 20, 4);

  uint32_t leaves_off = 8 + mfl;
  uint32_t payload_off = leaves_off + bc * 4;
  uint32_t total = payload_off + payload_size + 5;

  // Hand the store the parsed layout BEFORE begin(), so a partition-backed store (ESP32) can choose
  // placement and refuse an unfittable fetch up front: a FULL payload streams to the inactive slot,
  // a delta's whole container is staged together. (image_size at mf+11, is_full from flags at mf+1.)
  bool is_full = (mf[1] & MFLAG_FULL) != 0;
  // nRF52: an in-place delta bigger than the staging window would cross the whole mesh and only THEN be
  // refused by the bootloader — the store's plan_layout rejects it here, before a single block is fetched.
  if (!_fetch->plan_layout(is_full, rd_u32le(mf + 11), payload_off, payload_size)) {
    _fail_why = FAIL_NOFIT; _fstate = FAILED; return;
  }
  unserveFetched();   // the store is about to be overwritten by this new fetch — stop re-seeding the old one
  if (!_fetch->begin(total)) { _fail_why = FAIL_NOFIT; _fstate = FAILED; return; }
  // declare the metadata extent so a flash store can pin it (leaves are written all transfer long)
  if (!_fetch->set_meta_size(payload_off)) { _fstate = FAILED; return; }
  uint8_t hdr[8];
  memcpy(hdr, MOTA_MAGIC, 4);
  wr_u32le(hdr + 4, total);
  if (!_fetch->write(0, hdr, 8) ||
      !_fetch->write(8, mf, mfl) ||
      !_fetch->write(total - 5, MOTA_TRAILER, 5)) { _fstate = FAILED; return; }

  _fflags = mf[1];   // manifest flags (FULL/SIGNED) of the fetch in progress (auto-install gate)
  _fpoff = payload_off; _floff = leaves_off; _fpsize = payload_size; _fbc = bc; _fbs = bs;
  _ftotal = total; _have = 0;
  clearReassembly();                             // fresh transfer: drop any prior per-block state
  _loop_last_have = 0; _loop_last_mask = 0;
  if (_rng == 0) seedBlockRng();
  // Warm-start (folder-capture): if requested and the image is small enough for the fixed leaves bitmap,
  // bulk-fetch the target leaves and diff the seed already staged in the store; else just transfer normally.
  if (_validate && beginLeafDiff()) {
    OTA_DBG("OTA: WANT_LEAVES bc=%u (seed leaf-diff)\n", (unsigned)bc);
    return;
  }
  _fstate = FETCHING;
  armFirstReqHold();
  OTA_DBG("OTA: FETCHING bc=%u bs=%u total=%u\n", (unsigned)bc, (unsigned)bs, (unsigned)total);
}

// --- leaf-diff warm-start (fetcher side; motatool folder-capture only) -----------------------------

void OtaManager::freeLeaves() {
  if (_leaves_buf) { free(_leaves_buf); _leaves_buf = nullptr; }
  _lv_total = 0; _lv_mask = 0; _diffing = false; _diff_idx = 0;
}

// Enter WANT_LEAVES: allocate the target-leaves buffer and request them (bitmap-fragmented). Returns false
// — caller falls back to a normal full fetch — if the image is too big for the fixed uint16 leaves bitmap or
// the heap allocation fails. Called from handleManifest once geometry is known.
bool OtaManager::beginLeafDiff() {
  freeLeaves();
  if (_fbc == 0 || _fbc > OTA_DIFF_MAX_BLOCKS) return false;   // must fit the fixed want_mask (16 fragments)
  _leaves_buf = (uint8_t*)malloc((size_t)_fbc * 4);
  if (!_leaves_buf) return false;
  _lv_total = 0; _lv_mask = 0; _lv_retries = 0; _loop_last_lvmask = 0;
  _fstate = WANT_LEAVES;
  GetLeavesMsg gl; memcpy(gl.manifest_id, _fid, 4); gl.want_mask = 0xFFFF;   // first ask: all fragments
  uint8_t b[16];
  emit(b, encode_get_leaves(b, sizeof(b), gl), false);
  return true;
}

// Reassemble the target leaves[] (like the manifest), authenticate them against _froot, then diff the seed.
void OtaManager::handleLeaves(const uint8_t* m, uint16_t n) {
  LeavesMsg lv;
  if (!decode_leaves(m, n, lv) || !_fetch || !_leaves_buf) return;
  if (_fstate != WANT_LEAVES || memcmp(lv.manifest_id, _fid, 4) != 0) return;
  uint32_t leaves_len = _fbc * 4;
  uint8_t ftotal = (uint8_t)((leaves_len + OTA_LEAVES_FRAG - 1) / OTA_LEAVES_FRAG); if (ftotal == 0) ftotal = 1;
  if (lv.frag_total != ftotal || lv.frag_idx >= ftotal) return;
  uint32_t foff = (uint32_t)lv.frag_idx * OTA_LEAVES_FRAG;
  if (foff + lv.len > leaves_len) return;                       // slice out of range
  if (lv.frag_total != _lv_total) { _lv_total = lv.frag_total; _lv_mask = 0; }   // (re)start
  memcpy(_leaves_buf + foff, lv.bytes, lv.len);
  _lv_mask |= (uint16_t)(1u << lv.frag_idx);
  OTA_DBG("OTA: LEAVES rx frag=%u/%u len=%u mask=%04x\n",
          (unsigned)lv.frag_idx, (unsigned)lv.frag_total, (unsigned)lv.len, (unsigned)_lv_mask);
  uint16_t full = (ftotal >= 16) ? 0xFFFF : (uint16_t)((1u << ftotal) - 1);
  if (_lv_mask != full) return;                                 // wait for every fragment
  uint8_t root[4]; merkle_root(root, _leaves_buf, _fbc);        // authenticate the leaves against the manifest root
  if (memcmp(root, _froot, 4) != 0) {                           // can't trust them -> just fetch normally
    OTA_DBG("OTA: leaves root mismatch -> full fetch\n");
    freeLeaves(); _fstate = FETCHING; armFirstReqHold(); requestMissing(); return;
  }
  // leaves authenticated -> diff the seed against them a batch at a time in loop() (559 store reads must not
  // block the mesh loop / starve the radio / trip the watchdog). Stay WANT_LEAVES; diffStep() drives it.
  _diffing = true; _diff_idx = 0;
  OTA_DBG("OTA: leaves ok (root match); diffing seed...\n");
}

// Diff up to OTA_DIFF_BATCH seed blocks per call: every block whose seed bytes (already staged in the store
// payload) hash to the authenticated target leaf is marked present; the rest stay missing and are pulled over
// LoRa. When all blocks are diffed, continue as a normal FETCHING of the holes (or finalize if none differ).
void OtaManager::diffStep() {
  uint8_t* blk = _blk;
  for (uint32_t k = 0; k < OTA_DIFF_BATCH && _diff_idx < _fbc; k++, _diff_idx++) {
    uint32_t blen = blockLen(_diff_idx);
    if (!_fetch->read(_fpoff + _diff_idx * _fbs, blk, blen)) continue;      // read fail -> leave missing
    uint8_t leaf[4]; merkle_leaf(leaf, blk, blen);
    if (memcmp(leaf, _leaves_buf + (size_t)_diff_idx * 4, 4) == 0 &&        // seed block == target block
        _fetch->write(_floff + _diff_idx * 4, _leaves_buf + (size_t)_diff_idx * 4, 4))
      _have++;                                                             // mark present (payload already seeded)
  }
  if (_diff_idx < _fbc) return;                                            // more to diff on the next tick
  OTA_DBG("OTA: leaf-diff %u/%u already valid; fetching the rest\n", (unsigned)_have, (unsigned)_fbc);
  freeLeaves();                                                            // clears _diffing + frees the buffer
  if (_have >= _fbc) {                                                      // seed covered the whole image
    _fstate = COMPLETE; _fetch->finalize(); serveFetched();
    return;
  }
  _fstate = FETCHING; armFirstReqHold(); requestMissing();
}

void OtaManager::bootResume() {
  if (_fstate != IDLE || !resumeStaged(nullptr)) return;
  if (_fstate == COMPLETE && !carrying()) reset_session();
}

bool OtaManager::resumeStaged(const uint8_t* want_mid) {
  if (!_fetch || _fstate == FETCHING || _fstate == WANT_MANIFEST) return false;
  if (!_fetch->reopen()) return false;                  // nothing persisted in the store
  uint32_t total = _fetch->staged_size();
  uint8_t hdr[8];
  if (total < 13 || !_fetch->read(0, hdr, 8) || memcmp(hdr, MOTA_MAGIC, 4) != 0) return false;
  // read + parse the stored manifest (everything before leaves[]) to recompute the geometry
  uint8_t mbuf[256];
  uint32_t mread = total - 8; if (mread > sizeof(mbuf)) mread = sizeof(mbuf);
  MotaManifest m;
  if (!_fetch->read(8, mbuf, mread) || !mota_parse_manifest(mbuf, mread, m)) return false;
  if (want_mid && memcmp(m.merkle_root, want_mid, 4) != 0) return false;   // a different fw is staged
  bool foreign = m.target_id != _target;
  if (!foreign && !codecOk(m.codec_id)) return false;
  if (foreign && !_carry) return false;
  // A delta for our board built on another base can never be installed here — most often the update we
  // ALREADY installed (its container stays in flash after the install). Never adopt or re-serve it: erase
  // it and don't fetch it again.
  if (!foreign && !m.is_full() && _self_base_set && m.base_hash && memcmp(m.base_hash, _self_base, 8) != 0) {
    skip(m.merkle_root);
    _fetch->discard();
    return false;
  }
  uint32_t mfl = (uint32_t)(m.approval - m.manifest_start) + 4;            // manifest-minus-leaves length
  uint32_t bs = m.block_size();
  if (bs == 0 || bs > OTA_MAX_BLOCK) return false;
  uint32_t bc = m.block_count;
  uint32_t leaves_off = 8 + mfl;
  uint32_t payload_off = leaves_off + bc * 4;
  if ((uint64_t)payload_off + m.payload_size + 5 != total) return false;   // geometry must match the header

  // The trailer is held in RAM until finalize, so a container staged before a reboot has none in flash yet:
  // write it again (it's a constant).
  if (!_fetch->write(total - 5, MOTA_TRAILER, 5)) return false;
  memcpy(_fid, m.merkle_root, 4);
  memcpy(_froot, m.merkle_root, 4);
  _fflags = m.flags;
  _fpoff = payload_off; _floff = leaves_off; _fpsize = m.payload_size; _fbc = bc; _fbs = bs;
  _ftotal = total;
  _have = 0;
  for (uint32_t i = 0; i < bc; i++) if (blockPresent(i)) _have++;   // count blocks whose leaf survived
  clearReassembly();
  _loop_last_have = 0; _loop_last_mask = 0;
  OTA_DBG("OTA: RESUME have=%u/%u total=%u\n", (unsigned)_have, (unsigned)bc, (unsigned)total);

  if (_have >= bc) dropBadBlocks();                   // a bad stored block -> _have drops: fetched below
  if (_have >= bc) {                                  // already complete -> verify root + finalize
    if (bc * 4 <= sizeof(_scratch) && _fetch->read(_floff, _scratch, bc * 4)) {
      uint8_t root[4]; merkle_root(root, _scratch, bc);
      _fstate = (memcmp(root, _froot, 4) == 0) ? COMPLETE : FAILED;
    } else {
      _fstate = COMPLETE;
    }
    if (_fstate == COMPLETE) { _fetch->finalize(); serveFetched(); }
    return true;
  }
  _fstate = FETCHING;                                 // resume fetching the holes
  // De-sync the first REQ exactly like a fresh fetch, so a coordinated reboot (whole-site power-cycle)
  // doesn't make every resuming node REQ in lockstep.
  seedBlockRng();
  armFirstReqHold();
  _loop_last_have = _have; _loop_last_mask = _reasm_mask;   // "no progress yet" -> loop will request after the hold
  return true;
}

uint32_t OtaManager::blockLen(uint32_t i) const {
  uint32_t off = i * _fbs;
  return (off + _fbs <= _fpsize) ? _fbs : (_fpsize - off);
}

bool OtaManager::blockPresent(uint32_t i) const {
  uint8_t leaf[4];
  if (!_fetch->read(_floff + i * 4, leaf, 4)) return false;
  return !(leaf[0]==0xFF && leaf[1]==0xFF && leaf[2]==0xFF && leaf[3]==0xFF);
}

void OtaManager::handleData(const uint8_t* m, uint16_t n, bool via_direct) {
  DataMsg dm;
  if (!decode_data(m, n, dm) || !_fetch) return;
  if (_fstate != FETCHING || memcmp(dm.manifest_id, _fid, 4) != 0) return;
  if (dm.block_idx >= _fbc) return;
  if (blockPresent(dm.block_idx)) return;                   // already stored + verified
  // Slices only make sense in the scheme we're reassembling with. A mesh-packet fragment while we asked for
  // direct frames means the server can't send them (old firmware, or no direct sender): fall back to mesh
  // slicing for the rest of this fetch, and take this fragment. A direct frame we didn't ask for is ignored.
  if (via_direct && !_direct) return;
  if (!via_direct && _direct) { _direct = false; _direct_fell_back = true; clearReassembly(); }
  const uint32_t frag = fetchFragLen();
  uint32_t blen = blockLen(dm.block_idx);
  if (dm.frag_off % frag != 0) return;                      // canonical slice boundaries only
  if ((uint32_t)dm.frag_off + dm.data_len > blen) return;   // slice out of the block
  // exact slice length (last slice of the block may be short): rejects a slice cut with another size
  if (dm.data_len != ((dm.frag_off + frag <= blen) ? frag : (blen - dm.frag_off))) return;
  if (dm.block_idx != _reasm_block) {                       // (re)start reassembly for this block
    _reasm_block = dm.block_idx; _reasm_mask = 0; _awaiting_proof = false;
    uint32_t nf = (blen + frag - 1) / frag;
    _reasm_need = (nf >= 16) ? 0xFFFF : (uint16_t)((1u << nf) - 1);
  }
  uint32_t kf = dm.frag_off / frag;
  if (kf >= 16) return;
  memcpy(_reasm_buf + dm.frag_off, dm.data, dm.data_len);
  _reasm_mask |= (uint16_t)(1u << kf);
  if (_reasm_mask != _reasm_need || _awaiting_proof) return;  // wait for all slices (or proof already asked)
  // block fully reassembled -> request its proof (data + proof are fetched separately)
  _awaiting_proof = true;
  ReqProofMsg rp; memcpy(rp.manifest_id, _fid, 4); rp.block_idx = (uint16_t)_reasm_block;
  uint8_t b[16]; emit(b, encode_req_proof(b, sizeof(b), rp), false);
}

void OtaManager::handleProof(const uint8_t* m, uint16_t n) {
  ProofMsg pm;
  if (!decode_proof(m, n, pm) || !_fetch) return;
  if (_fstate != FETCHING || memcmp(pm.manifest_id, _fid, 4) != 0) return;
  if (!_awaiting_proof || pm.block_idx != _reasm_block) return;   // not the block we're verifying
  uint32_t blen = blockLen(_reasm_block);
  if (!merkle_verify(_reasm_buf, blen, _reasm_block, pm.proof, pm.n_proof, _froot, _fbc)) {
    clearReassembly();                                                      // bad -> drop, re-fetch the block
    return;
  }
  // verified -> commit the payload block, then its leaf (the present marker). A write failure here means a
  // FOLDER destination's seeder link dropped mid-transfer: PAUSE (hold progress on the host, stop
  // requesting, do NOT fall back to RAM/flash). The block is left uncommitted (its leaf stays 0xFF), so on
  // reconnect resumeStaged() re-requests exactly it. (A flash store never fails these writes.)
  uint8_t leaf[4]; merkle_leaf(leaf, _reasm_buf, blen);
  if (!_fetch->write(_fpoff + (uint32_t)_reasm_block * _fbs, _reasm_buf, blen) ||
      !_fetch->write(_floff + (uint32_t)_reasm_block * 4, leaf, 4)) {
    _fstate = PAUSED; clearReassembly(); return;
  }
  _have++;
  OTA_DBG("OTA: block %u OK  have=%u/%u\n", (unsigned)_reasm_block, (unsigned)_have, (unsigned)_fbc);
  clearReassembly();
  // periodically persist progress (meta/leaf page + open payload) so a reboot can resume (no-op for RAM);
  // cadence is runtime-tunable via `ota config checkpoint <N>` (0 = never)
  if (_checkpoint_blocks && _have % _checkpoint_blocks == 0) _fetch->checkpoint();
  if (_have < _fbc) { requestMissing(); return; }            // next block
  if (dropBadBlocks()) { requestMissing(); return; }         // a stored block doesn't match its leaf: refetch
  // all blocks present -> final root cross-check + finalize
  if (_fbc * 4 <= sizeof(_scratch) && _fetch->read(_floff, _scratch, _fbc * 4)) {
    uint8_t root[4]; merkle_root(root, _scratch, _fbc);
    _fstate = (memcmp(root, _froot, 4) == 0) ? COMPLETE : FAILED;
  } else {
    _fstate = COMPLETE;   // per-block proofs already guaranteed integrity vs the root
  }
  if (_fstate == COMPLETE) { _fetch->finalize(); serveFetched(); }   // commit + re-seed (epidemic spread)
  OTA_DBG("OTA: transfer %s\n", _fstate == COMPLETE ? "COMPLETE" : "FAILED(root)");
}

// Every leaf is present: re-hash each stored block against its leaf before calling the copy complete. A
// block whose bytes don't match (a store that lost data - e.g. across a reboot) gets its leaf cleared so it
// is fetched again; a corrupt copy is never served, re-seeded or installed. Returns how many were bad.
uint32_t OtaManager::dropBadBlocks() {
  static const uint8_t none[4] = {0xFF, 0xFF, 0xFF, 0xFF};
  uint32_t bad = 0;
  clearReassembly();                                  // _reasm_buf is free: use it to read each block
  for (uint32_t i = 0; i < _fbc; i++) {
    uint32_t blen = blockLen(i);
    uint8_t want[4], got[4];
    if (!_fetch->read(_floff + i * 4, want, 4) || !_fetch->read(_fpoff + i * _fbs, _reasm_buf, blen)) continue;
    merkle_leaf(got, _reasm_buf, blen);
    if (memcmp(got, want, 4) == 0) continue;
    _fetch->write(_floff + i * 4, none, 4);           // "missing" again
    bad++;
  }
  if (bad) {
    _have = _have > bad ? _have - bad : 0;
    _bad_blocks += bad;
    OTA_DBG("OTA: %u stored block(s) failed their leaf: fetching them again\n", (unsigned)bad);
  }
  return bad;
}

void OtaManager::requestMissing() {
  if (offLaneBlocked()) return;
  if (_fstate != FETCHING) return;
  // Per-block serial flow (split data/proof). If the current block's data is fully reassembled and we
  // are waiting on its proof, (re)send the proof request rather than re-fetching the data — this also
  // recovers from a lost PROOF reply.
  if (_awaiting_proof && _reasm_block != NO_BLOCK) {
    ReqProofMsg rp; memcpy(rp.manifest_id, _fid, 4); rp.block_idx = (uint16_t)_reasm_block;
    uint8_t b[16]; emit(b, encode_req_proof(b, sizeof(b), rp), false);
    OTA_DBG("OTA: REQ_PROOF block=%u (have=%u/%u)\n",
            (unsigned)_reasm_block, (unsigned)_have, (unsigned)_fbc);
    return;
  }
  // Otherwise request the DATA fragments of the next missing block. One block at a time keeps the
  // server's TX queue tiny so OTA never floods the mesh (docs/ota_protocol.md §8); a block's fragments
  // are self-describing (frag_off) so they may be served by ANY peer, BitTorrent-style.
  uint32_t start = pickMissingBlock();
  if (start >= _fbc) return;
  _req_start = start; _req_count = 1;
  // Ask only for fragments we still lack: the holes of the in-flight partial block (_reasm_need & ~mask),
  // or all fragments of a fresh block. A lost fragment then costs one fragment to re-fetch, not the whole
  // block — and the re-REQ can't collide with a multi-fragment burst (half-duplex) as before.
  const uint32_t frag = fetchFragLen();
  uint32_t nf = (blockLen(start) + frag - 1) / frag;
  uint16_t need = frag_full_mask(nf);
  uint16_t have = (start == _reasm_block) ? _reasm_mask : 0;
  uint16_t want = (uint16_t)(need & ~have);
  if (want == 0) want = need;                       // safety: never send an empty request
  ReqMsg rq; memcpy(rq.manifest_id, _fid, 4);
  rq.block_idx = (uint16_t)start; rq.want_mask = want;
  rq.flags = _direct ? OTA_REQF_DIRECT : 0;
  uint8_t b[16];
  OTA_DBG("OTA: REQ block=%u want=%04x (have=%u/%u mask=%04x)\n",
          (unsigned)start, (unsigned)want, (unsigned)_have, (unsigned)_fbc, (unsigned)_reasm_mask);
  emit(b, encode_req(b, sizeof(b), rq), false);
}

// Choose which block to request next. Swarm-aware so N fetchers of the same mid spread their load instead
// of marching in lockstep on the same block:
//  - finish an in-flight partially-reassembled block first (don't waste received fragments);
//  - otherwise pick a RANDOM missing block (de-correlates fetchers -> they collectively pull different
//    blocks, and every broadcast DATA fills everyone's hole);
//  - skip a block a peer just REQ'd (its DATA is already coming over the air) unless it's all that's left.
// Returns _fbc if nothing to request.
uint32_t OtaManager::pickMissingBlock() {
  if (_fbc == 0) return _fbc;
  // (1) keep finishing a block we've already started reassembling (recover its lost fragments)
  if (_reasm_block < _fbc && !blockPresent(_reasm_block) && _reasm_mask != 0) return _reasm_block;
  // (2) count missing blocks
  uint32_t miss = 0;
  for (uint32_t i = 0; i < _fbc; i++) if (!blockPresent(i)) miss++;
  if (miss == 0) return _fbc;
  bool suppress = (_peer_req_block < _fbc) && ((uint32_t)(_now_ms - _peer_req_at) < OTA_REQ_SUPPRESS_MS);
  // (3) pick the k-th missing block (k from the per-node RNG), optionally skipping the peer-REQ'd one
  uint32_t k = rngNext() % miss;
  uint32_t seen = 0, chosen = _fbc, firstAny = _fbc;
  for (uint32_t i = 0; i < _fbc; i++) {
    if (blockPresent(i)) continue;
    if (firstAny == _fbc) firstAny = i;
    if (seen == k) { chosen = i; }
    seen++;
  }
  if (suppress && chosen == _peer_req_block) {          // pick a different missing block than the one in flight elsewhere
    for (uint32_t i = 0; i < _fbc; i++) {
      uint32_t j = (chosen + 1 + i) % _fbc;
      if (!blockPresent(j) && j != _peer_req_block) { chosen = j; break; }
    }
    // if the suppressed block is the ONLY one left, chosen stays == it (we still need it eventually)
  }
  return (chosen < _fbc) ? chosen : firstAny;
}

// Observe a peer's OTA_REQ for the mid we're fetching: its block's DATA is broadcast, so it will fill our
// hole too — note it so pickMissingBlock() spends our next REQ on a DIFFERENT block (swarm de-dup).
void OtaManager::noteOverheardReq(const uint8_t* m, uint16_t n) {
  if (_fstate != FETCHING) return;
  ReqMsg rq;
  if (!decode_req(m, n, rq) || memcmp(rq.manifest_id, _fid, 4) != 0) return;
  _peer_req_block = rq.block_idx;
  _peer_req_at = _now_ms;
}

void OtaManager::loop() {
  if (carrying() && !_al_serving && (int32_t)(_now_ms - _carry_touch) >= (int32_t)OTA_CARRY_HOLD_MS) {
    skip(_fid);                      // ... and don't carry it again (the source may still be offering it)
    reset_session();                 // nobody asked for it for the whole hold: erase the carried copy
    if (_fetch) _fetch->discard();
    if (_carry_dropped < 0xFFFF) _carry_dropped++;
  }
  if ((int32_t)(_now_ms - _recheck_at) >= 0) { _recheck_at = _now_ms + OTA_RECHECK_MS; reconsiderCatalog(); }
  alTick();                                  // autolane: ASK timeouts / retries (independent of the fetch state)
  if (_reoffer_at && (int32_t)(_now_ms - _reoffer_at) >= 0 && !_on_lane) {   // carry: answer a neighbour's beacon
    bool second = _reoffer_again;
    _reoffer_at = 0; _reoffer_again = false;
    if (!second) { _reoffer_last = _now_ms; _reoffered = true; }
    if (carrying()) {
      announce(); if (reoffer_tx < 0xFFFF) reoffer_tx++;
      if (!second) {                           // once more after the boot traffic has died down
        _reoffer_at = _now_ms + OTA_REOFFER_AGAIN_MS + rngNext() % OTA_REOFFER_AGAIN_SPREAD_MS;
        if (!_reoffer_at) _reoffer_at = 1;
        _reoffer_again = true;
      }
    }
  }
  // fire a scheduled catalog query once its jitter has elapsed (unless overhearing already suppressed it)
  if (_pq_active && (int32_t)(_now_ms - _pq_at) >= 0) {
    _pq_active = false;
    sendQuery(_pq_seeder, _pq_digest, 0);    // unfiltered: one broadcast HAVE serves everyone
  }
  if (offLaneBlocked()) return;              // lane-only: no fetch traffic off the lane (Mesh ends such fetches)
  if (_fstate == WANT_MANIFEST) {
    // Retry GET_MANIFEST ONLY when a tick passed with no new fragment — re-bursting every tick would congest
    // the link and burn the retry cap while fragments are still arriving (mirrors FETCHING + WANT_LEAVES).
    // Give up after a cap of stalled retries so an unreachable mid doesn't pin the single fetch slot forever.
    if (_mf_mask == _loop_last_mfmask) {
      if (++_mf_retries > OTA_MANIFEST_MAX_RETRY) { _fstate = FAILED; return; }
      GetManifestMsg gm; memcpy(gm.manifest_id, _fid, 4);
      // request only the manifest fragments still missing; 0xFFFF ("send all") until we know frag_total
      gm.want_mask = (_mf_total > 0) ? (uint16_t)(frag_full_mask(_mf_total) & ~_mf_mask) : 0xFFFF;
      if (gm.want_mask == 0) gm.want_mask = 0xFFFF;    // safety: never send an empty request
      uint8_t b[16];
      emit(b, encode_get_manifest(b, sizeof(b), gm), false);
    }
    _loop_last_mfmask = _mf_mask;
    return;
  }
  if (_fstate == WANT_LEAVES) {
    if (_diffing) { diffStep(); return; }   // leaves in — diff the seed a batch at a time (non-blocking)
    // Re-request ONLY when a whole tick passed with no new fragment — otherwise re-bursting the holes every
    // tick congests the link (and burns the retry cap) while fragments are still streaming in. On a stall,
    // ask for just the missing bitmap (anti-burst); give up (FAILED) after a cap of stalled retries.
    if (_lv_mask == _loop_last_lvmask) {
      if (++_lv_retries > OTA_LEAVES_MAX_RETRY) { freeLeaves(); _fstate = FAILED; return; }
      GetLeavesMsg gl; memcpy(gl.manifest_id, _fid, 4);
      gl.want_mask = (_lv_total > 0) ? (uint16_t)(frag_full_mask(_lv_total) & ~_lv_mask) : 0xFFFF;
      if (gl.want_mask == 0) gl.want_mask = 0xFFFF;    // safety: never send an empty request
      OTA_DBG("OTA: GET_LEAVES retry=%u want=%04x (mask=%04x/%u)\n",
              (unsigned)_lv_retries, (unsigned)gl.want_mask, (unsigned)_lv_mask, (unsigned)_lv_total);
      uint8_t b[16];
      emit(b, encode_get_leaves(b, sizeof(b), gl), false);
    }
    _loop_last_lvmask = _lv_mask;
    return;
  }
  if (_fstate != FETCHING) return;
  if ((int32_t)(_now_ms - _req_hold_at) < 0) return;   // swarm: initial random hold (de-sync N fetchers)
  // retry only when a whole tick passed with NO progress — neither a committed block nor a new fragment
  // of the in-flight block. This avoids re-request spam while a block's fragments are still streaming in.
  if (_have == _loop_last_have && _reasm_mask == _loop_last_mask) { _stall_reqs++; requestMissing(); }
  _loop_last_have = _have;
  _loop_last_mask = _reasm_mask;
}

// ---------------- dispatch ----------------

void OtaManager::on_message(const uint8_t* msg, uint16_t len, bool via_direct) {
  if (_fcarry && _fstate == COMPLETE && len >= 5 && memcmp(msg + 1, _fid, 4) == 0 &&
      (msg[0] == OTA_GET_MANIFEST || msg[0] == OTA_GET_LEAVES || msg[0] == OTA_REQ || msg[0] == OTA_REQ_PROOF))
    _carry_touch = _now_ms;          // a neighbour is fetching the carried copy: keep it another full hold
  switch (ota_msg_type(msg, len)) {
    case OTA_ADV:          handleAdv(msg, len); break;
    case OTA_QUERY:        handleQuery(msg, len); break;
    case OTA_HAVE:         handleHave(msg, len); break;
    case OTA_GET_MANIFEST: handleGetManifest(msg, len); break;
    case OTA_MANIFEST:     handleManifest(msg, len); break;
    case OTA_GET_LEAVES:   handleGetLeaves(msg, len); break;
    case OTA_LEAVES:       handleLeaves(msg, len); break;
    case OTA_REQ:          noteOverheardReq(msg, len); handleReq(msg, len); break;
    case OTA_DATA:         handleData(msg, len, via_direct); noteOverheardData(msg, len); break;
    case OTA_REQ_PROOF:    handleReqProof(msg, len); break;
    case OTA_PROOF:        handleProof(msg, len); break;
    case OTA_LANE:         handleLane(msg, len); break;
    default: break;
  }
}

} // namespace ota
} // namespace mesh
