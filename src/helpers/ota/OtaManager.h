#pragma once

#include <stdint.h>
#include <stddef.h>
#include "OtaFormat.h"
#include "OtaByteIO.h"
#include "OtaStore.h"
#include "MotaContainer.h"
#include "OtaSource.h"
#include "OtaProtocol.h"   // direct-frame constants (ota_frag_len)

// Transport-agnostic OTA session engine (docs/ota_protocol.md §5/§8). It SERVES a complete `.mota`
// (answering GET_MANIFEST / REQ) and/or FETCHES one into an OtaStore (verifying every block against
// the signed merkle root via proofs). It is portable (no Arduino / radio / Ed25519) so it can be
// driven by a host simulation; a thin Mesh adapter wires it to PAYLOAD_TYPE_OTA on device.
//
// Transfer is per-block and 2-phase: a 1 KB logical block is fetched as self-describing DATA fragments
// (frag_off, so any peer can serve any fragment — BitTorrent-style), reassembled, then its merkle PROOF
// is requested separately and verified against the signed root before the block is committed.

namespace mesh {
namespace ota {

// Emit an OTA message (one packet payload). `flood`=true for announce/query, false for direct replies.
typedef void (*OtaSend)(void* ctx, const uint8_t* msg, uint16_t len, bool flood);

// Read `len` payload bytes at offset `off` from the serve source (flash-backed self-serve); false on
// error. nullptr means the payload is a contiguous RAM buffer (the staged `.mota`).
typedef bool (*ServeReadFn)(void* ctx, uint32_t off, uint8_t* buf, uint32_t len);

#ifndef OTA_PROOFGEN_SCRATCH
#define OTA_PROOFGEN_SCRATCH 4096   // server proof-gen working buffer (supports up to 1024 blocks)
#endif

#ifndef OTA_MAX_BLOCK
#define OTA_MAX_BLOCK 2048          // largest logical block (merkle leaf unit) = reassembly buffer size.
                                    // 2 KB halves the per-block REQ/DATA/REQ_PROOF/PROOF round trips vs 1 KB;
                                    // 1 KB (and smaller) containers are still accepted. Build with
                                    // `motatool build --block-size 2048`.
#endif
#ifndef OTA_CHECKPOINT_BLOCKS
#define OTA_CHECKPOINT_BLOCKS 4     // persist progress (store.checkpoint) every N committed blocks (resume)
#endif
#ifndef OTA_ADVERT_INTERVAL_MINS
#define OTA_ADVERT_INTERVAL_MINS 1440   // re-advertise our served set every N minutes after the boot burst (24h)
#endif
#ifndef OTA_HOP_LIMIT_DEFAULT
#define OTA_HOP_LIMIT_DEFAULT 3         // default OTA flood reach in hops: accept <= N, relay while < N (0=direct)
#endif
#ifndef OTA_MF_FRAG
#define OTA_MF_FRAG 176             // manifest bytes per OTA_MANIFEST fragment (<= MAX_PACKET_PAYLOAD - header)
#endif
#ifndef OTA_MF_MAXFRAG
#define OTA_MF_MAXFRAG 4            // max manifest fragments (the fixed 197 B manifest is always 2)
#endif
#ifndef OTA_MANIFEST_MAX_RETRY
#define OTA_MANIFEST_MAX_RETRY 20   // give up (FAILED) after this many GET_MANIFEST retries — frees the slot
#endif
// Leaf-diff warm-start (motatool folder-capture only): bulk-fetch the target's leaves[], diff a seed build
// locally, pull DATA only for mismatches. OTA_LEAVES is bitmap-fragmented like OTA_MANIFEST so a want_mask
// retry never re-bursts (anti-deadlock). The mask is a fixed uint16, so leaves are capped at MAXFRAG frags.
#ifndef OTA_LEAVES_FRAG
#define OTA_LEAVES_FRAG 176         // leaf bytes per OTA_LEAVES fragment (<= MAX_PACKET_PAYLOAD - 7 header) = 44 leaves
#endif
#ifndef OTA_LEAVES_MAXFRAG
#define OTA_LEAVES_MAXFRAG 16       // fixed want_mask width (uint16) -> at most 16 leaf fragments
#endif
#ifndef OTA_DIFF_MAX_BLOCKS
#define OTA_DIFF_MAX_BLOCKS 704     // = MAXFRAG*(OTA_LEAVES_FRAG/4); warm-start unavailable above this (full fetch)
#endif
#ifndef OTA_LEAVES_MAX_RETRY
#define OTA_LEAVES_MAX_RETRY 20     // give up (FAILED) after this many GET_LEAVES retries
#endif
#ifndef OTA_DIFF_BATCH
#define OTA_DIFF_BATCH 48           // seed blocks diffed per loop tick (bounded so the diff never blocks the
#endif                              // main loop long enough to starve the radio / trip the watchdog)
#ifndef OTA_MAX_SOURCES
#define OTA_MAX_SOURCES 12          // heard OTA sources (beacon senders) tracked (LRU); ~12 B each
#endif
#ifndef OTA_MAX_SERVE
#define OTA_MAX_SERVE 12            // mOTAs THIS node offers (own fw + external folder); == one HAVE fragment
#endif
#ifndef OTA_MAX_SOURCE_OBJ
#define OTA_MAX_SOURCE_OBJ 4        // external MotaSource objects (folders/transports) attached at once
#endif
#ifndef OTA_SRC_MANIFEST_MAX
#define OTA_SRC_MANIFEST_MAX 256    // manifest-minus-leaves buffer for the loaded source mota (head+sig+approval)
#endif
#ifndef OTA_MAX_CATALOG
#define OTA_MAX_CATALOG 12          // distinct mOTAs catalogued from OTA_HAVE replies (LRU)
#endif
#ifndef OTA_QUERY_MIN_MS
#define OTA_QUERY_MIN_MS 300        // min delay before sending a catalog query (overhear-suppression window)
#endif
#ifndef OTA_QUERY_SPREAD_MS
#define OTA_QUERY_SPREAD_MS 4000    // random jitter span so 50 neighbours don't all query at once (storm)
#endif
#ifndef OTA_REQ_SPREAD_MS
#define OTA_REQ_SPREAD_MS 3000      // initial random hold before a fetch's first REQ (de-sync N fetchers)
#endif
#ifndef OTA_REQ_SUPPRESS_MS
#define OTA_REQ_SUPPRESS_MS 2500    // after overhearing a peer's REQ for a block, don't also request it —
#endif                              // its DATA is broadcast and will fill our hole too (swarm de-dup)
#ifndef OTA_SERVE_SUPPRESS_MS
#define OTA_SERVE_SUPPRESS_MS 1500  // don't re-serve a block whose DATA we just overheard another holder send
#endif                              // (so multiple sources of the same mota don't duplicate-broadcast it)
// ---- automatic fast lane (see "autolane" below) ----
#ifndef OTA_AL_ASK_TIMEOUT_MS
#define OTA_AL_ASK_TIMEOUT_MS 7000     // no OK/BUSY this long after an ASK -> ask again
#endif
#ifndef OTA_AL_ASKS_PER_ROUND
#define OTA_AL_ASKS_PER_ROUND 3        // ASKs per round before backing off
#endif
#ifndef OTA_AL_NOREPLY_ROUNDS
#define OTA_AL_NOREPLY_ROUNDS 4        // silent rounds before deciding the neighbour can't do lanes (old fw)
#endif                                 // and falling back to a normal home-channel fetch from it
#ifndef OTA_AL_BACKOFF_MS
#define OTA_AL_BACKOFF_MS 180000UL     // wait before the next round (+ up to the same again, random)
#endif
#ifndef OTA_AL_HOLD_ASK_MS
#define OTA_AL_HOLD_ASK_MS 20000UL     // overheard someone else's ASK: hold off this long (their OK may follow)
#endif
#ifndef OTA_AL_HOLD_MAX_MINS
#define OTA_AL_HOLD_MAX_MINS 15        // overheard an OK: hold off until their DONE, or this many minutes
#endif
#ifndef OTA_AL_QUEUE
#define OTA_AL_QUEUE 4                 // neighbours a holder remembers turning away as busy (invited in order)
#endif
#ifndef OTA_AL_QUEUE_TTL_MS
#define OTA_AL_QUEUE_TTL_MS 1800000UL  // forget a waiting neighbour after 30 min
#endif
#ifndef OTA_AL_OFF_WAIT_MS
#ifndef OTA_RECHECK_MS
#define OTA_RECHECK_MS 60000UL                 // idle: re-check cached catalog rows this often
#endif
#ifndef OTA_RECHECK_MAX_AGE_MS
#define OTA_RECHECK_MAX_AGE_MS (60UL * 60UL * 1000UL)   // ... only rows heard within the last hour
#endif
#ifndef OTA_CARRY_MAX
#define OTA_CARRY_MAX 3                  // carry: at most this many radios of OTHER hardware in a row hold one update
#endif
// carry: a neighbour beacons only at boot, on `ota announce` or once a day, so a beacon means it may have just
// rebooted and forgotten us. A carrier answers with its own beacon (jittered) at most once per this gap.
#define OTA_REOFFER_GAP_MS (5UL * 60UL * 1000UL)
// It answers twice: the first beacon often meets the boot traffic (the radio's own node advert and its relays;
// bench: lost 1 of 1), the second goes out once that has died down.
#define OTA_REOFFER_MIN_MS 5000UL
#define OTA_REOFFER_SPREAD_MS 10000UL
#define OTA_REOFFER_AGAIN_MS 25000UL
#define OTA_REOFFER_AGAIN_SPREAD_MS 20000UL
#ifndef OTA_CARRY_HOLD_MS
#define OTA_CARRY_HOLD_MS (15UL * 60UL * 1000UL)   // carry: erase the copy this long after the last request for it
#endif
// HAVE row flags byte: low nibble = the manifest's flags; bits 4-5 = carry depth (how many carriers in a row,
// counting the advertiser; 0 = held by a radio of its own board).
static const uint8_t OTA_ROWF_DEPTH_SHIFT = 4;
static const uint8_t OTA_ROWF_DEPTH_MASK  = 0x30;
#define OTA_AL_OFF_WAIT_MS 600000UL    // the source can't do lanes (autolane off, no shared lane, never answers):
                                       // wait this long for a neighbour that can before fetching on the home channel
#endif
#ifndef OTA_AL_BAD
#define OTA_AL_BAD 4                   // sources remembered as "no lane" for the update being negotiated
#endif
#ifndef OTA_AL_INVITE_MS
#define OTA_AL_INVITE_MS 20000UL       // invited neighbour didn't ASK within this -> invite the next one
#endif
#ifndef OTA_FRAG_DATA
#define OTA_FRAG_DATA 160           // data bytes per DATA fragment (<= MAX_PACKET_PAYLOAD - 9-byte header)
#endif
// The REQ want_mask / reassembly bitmap is 16 bits, so a block may span at most 16 fragments.
static_assert((OTA_MAX_BLOCK + OTA_FRAG_DATA - 1) / OTA_FRAG_DATA <= 16, "OTA block needs > 16 mesh fragments");

// Fragment (slice) length for a block of `bs` bytes. Mesh packets use the fixed OTA_FRAG_DATA (160). Direct
// frames (fast lane) use the fewest slices that fit OTA_DIRECT_FRAG_MAX (244) and then spread the block
// evenly over them, so a 2 KB block is 9 x 228 B and a 1 KB block 5 x 205 B. Both ends derive it from the
// signed manifest's block size, so no slice size is ever sent on the wire.
inline uint32_t ota_frag_len(uint32_t bs, bool direct) {
  if (!direct || bs == 0) return OTA_FRAG_DATA;
  uint32_t nf = (bs + OTA_DIRECT_FRAG_MAX - 1) / OTA_DIRECT_FRAG_MAX;
  return (bs + nf - 1) / nf;
}
// nRF52 note: a flash page-erase halts the CPU (~85 ms, code runs from flash) and starves the LoRa RX,
// so writing to flash on every received packet drops in-flight DATA and the transfer stalls. The SD-safe
// driver (Adafruit flash_nrf5x) always erases on flush, so there is no erase-free write; instead
// OtaStoreFlashNrf52 COALESCES to the 4 KB page (the erase unit) and writes each page once — RAM stays
// O(one page), never O(mota). It pins flash page 0 (header+manifest+merkle leaves, which update all
// transfer long) in RAM and streams the payload through one sliding page buffer, flushing page 0 and the
// last page at finalize() (radio idle). Flash is then touched ~once per 4 KB (≈1 per 4 blocks), not per
// packet; a small delta that fits page 0 does ZERO flash I/O until COMPLETE. (Pacing alone is not enough.)

class OtaManager {
public:
  // PAUSED: a folder-destination write failed mid-transfer (the seeder link dropped). Progress is held on
  // the host; the manager stops requesting and does NOT fall back to RAM/flash. resumeStaged() (called on
  // reconnect) re-STATs the host file, recomputes which blocks are missing, and resumes.
  enum FetchState : uint8_t { IDLE, WANT_MANIFEST, WANT_LEAVES, FETCHING, COMPLETE, FAILED, PAUSED };

  // Sentinel for "no block" in the reassembly / peer-REQ / recently-served slots (a real block index is
  // a small uint16, so 0xFFFFFFFF is never valid).
  static const uint32_t NO_BLOCK = 0xFFFFFFFFu;

  // --- multi-mota serve ---  A ServeView is everything a serve handler needs for ONE mota. Two can be
  // resident: view0 = our own fw / a RAM `.mota` (always loaded), plus one on-demand source view that is
  // (re)loaded from a MotaSource when a request targets a different external mota. Requests dispatch by
  // manifest_id (carried in every fetch message) -> the matching ServeView via resolve().
  struct ServeView {
    bool          valid = false;
    MotaManifest  m;                       // parsed manifest (fields/pointers into the backing buffers)
    uint16_t      mfl = 0;                 // manifest-minus-leaves length (the OTA_MANIFEST payload)
    ServeReadFn   read = nullptr;          // payload reader (nullptr => m.payload is contiguous in RAM)
    void*         read_ctx = nullptr;
    uint8_t*      scratch = nullptr;       // proof-gen working buffer (>= block_count*4)
    uint32_t      scratch_sz = 0;
  };
  // A lightweight catalog entry: what we advertise per mota + how to load its ServeView on demand.
  struct ServeEntry {
    uint8_t     mid[4];
    uint32_t    target_id, fw_version;
    uint8_t     codec_id, flags;
    uint32_t    have_count;                // blocks we currently hold (== block_count when complete)
    bool        is_self;                   // true => entry is view0 (our own fw / RAM mota)
    bool        is_fetch;                  // true => load from our own fetch store (a completed download we re-seed)
    MotaSource* src;                       // else: load from this external source ...
    uint8_t     src_idx;                   // ... at this index
    MotaDesc    desc;                      // cached region offsets (source / fetch entries)
  };
  // Context for the source-payload reader trampoline (maps a payload-relative offset to a backing read:
  // an external MotaSource, or — when `store` is set — our own fetch store, for re-seeding a completed mota).
  struct SrcReadCtx { MotaSource* src; uint8_t idx; uint32_t payload_off; OtaStore* store; };

  void begin(uint32_t my_target_id, OtaSend send, void* ctx);

  // --- serve ---  Provide a complete, contiguous `.mota` to serve (caller keeps it alive).
  bool serve(const uint8_t* mota, uint32_t len);
  // Serve from a non-contiguous source (e.g. our own firmware in flash): a pre-assembled manifest
  // (manifest-minus-leaves, `mfl` bytes), the pre-computed merkle `leaves` (kept alive by caller), and a
  // `read` callback for payload blocks. Lets a node host its own image without holding it in RAM.
  bool serve_self(const uint8_t* manifest, uint16_t mfl, const uint8_t* leaves, uint32_t block_count,
                  uint8_t* proof_scratch, uint32_t proof_scratch_sz, ServeReadFn read, void* ctx);
  // Attach an external "folder" of `.mota` images (USB-serial daemon, BLE, WiFi URLs, NFS/samba, ...).
  // The node then advertises + RELAYS them transparently alongside its own fw — peers just see more mOTAs.
  // Re-enumerates the source into the serve registry. Returns false if no slots remain. (Trustless: the
  // fetcher verifies merkle+signature, so the source is never trusted — see OtaSource.h.)
  bool add_source(MotaSource* src);
  // Re-read every attached source's catalog (call when the folder's contents change). Rebuilds entries
  // [1..] from the sources; entry 0 (our own fw) is preserved.
  void refresh_sources();
  // Drop all external sources (keep serving our own fw).
  void clear_sources();
  uint8_t servedCount() const { return _n_serve; }   // total mOTAs we offer (own fw + folder)
  // Read-only view of one served entry (for `ota serve` listing): mid/target/fwver/codec/flags + is_self.
  const ServeEntry* servedEntry(uint8_t i) const { return i < _n_serve ? &_serve[i] : nullptr; }
  // 4-byte fingerprint of our served set (== the set_digest carried in the beacon); for admin OTA stats.
  void servedDigest(uint8_t out[4]) const { setDigest(out); }

  // Broadcast the tiny per-node BEACON (OTA_ADV): seeder_id + count + set-digest of everything we serve.
  // Constant size regardless of how many mOTAs — peers ask for the catalog via OTA_QUERY only on interest.
  void announce();

  // --- fetch ---  Provide the staging store; fetching starts on a matching OTA_ADV.
  void set_fetch_store(OtaStore* s) { _fetch = s; }

  // Resume a fetch from a container already persisted in the store (after a reboot). want_mid=nullptr
  // accepts whatever is staged; otherwise only resumes if the staged manifest_id matches. Re-parses the
  // stored manifest, recomputes geometry, counts present blocks, and continues FETCHING the holes (or goes
  // straight to COMPLETE if all blocks are present). Returns true if it adopted a staged container.
  bool resumeStaged(const uint8_t* want_mid);
  // Once at boot: re-adopt what is staged in flash. A partial container resumes fetching. A complete one for
  // OUR board is set aside (left for `ota install` / auto-install, never adopted just because we rebooted);
  // a complete CARRIED one (another board's, never installed) is served again with a fresh hold.
  void bootResume();

  // Manual cross-target override (decision: deliberate role switch, e.g. companion -> repeater on the
  // same hardware). Normally a node only auto-fetches its OWN target_id; `want(T)` makes it accept an
  // ADV for target T instead (T=0 restores auto). The user takes responsibility for HW compatibility;
  // a hw_id brick-safety check is the planned safety layer (see docs/ota_protocol.md / plan).
  void want(uint32_t target_id) { _desired_target = target_id; reDiscover(); }
  uint32_t wanted() const { return _desired_target; }
  uint32_t target() const { return _target; }   // this node's own OTA target_id (set in begin)

  // Pull a SPECIFIC advertised mOTA by manifest_id (e.g. `ota pull <#>` picks the one more peers have),
  // not just any firmware for the target. mid=nullptr clears the filter (accept any mid for the target).
  void want_mid(const uint8_t* mid) {
    if (mid) { for (int i = 0; i < 4; i++) _desired_mid[i] = mid[i]; _have_desired_mid = true; }
    else _have_desired_mid = false;
    reDiscover();
  }

  // Begin fetching a chosen mid now (sets want + starts the manifest fetch / resume). Used by `ota pull`
  // once the user picks a catalogued mOTA (the source is reached via the flooded GET_MANIFEST).
  // `validate` enables the motatool folder-capture warm-start: bulk-fetch the target leaves, diff a seed
  // build already staged in the destination, and pull DATA only for the differing blocks. Ignored unless a
  // seed is present (a plain fetch just re-transfers everything). Normal P2P pulls pass false.
  void pull(const uint8_t* mid, uint32_t target, bool validate = false) {
    want(target); want_mid(mid); startFetch(mid, target, validate);
  }
  // Ask every known source for its catalog (populates `ota neighbors`). Async — rows arrive via OTA_HAVE.
  void queryAll();
  // Coarse clock for source/catalog ages + LRU (the Mesh adapter feeds millis; 0 in host tests is fine).
  void set_clock(uint32_t ms) { _now_ms = ms; }

  // Codec compatibility: a node only fetches/accepts fw it can actually apply. CODEC_FULL is always
  // acceptable; the platform's single delta codec is set here (ESP32 A/B -> sequential, nRF52 single-
  // slot -> in-place). A mismatching `.mota` is rejected at OTA_ADV time, before fetching anything.
  void set_apply_codec(uint8_t c) { _apply_codec = c; }
  // A platform may apply MORE than one delta codec (ESP32 does both sequential AND in-place, so a single
  // in-place `.mota` can target both ESP32 and nRF52). 0xFF = unset.
  void set_apply_codec2(uint8_t c) { _apply_codec2 = c; }
  bool codecOk(uint8_t c) const { return c == CODEC_FULL || c == _apply_codec || c == _apply_codec2; }

  // Auto-fetch policy (manual `ota pull` always works regardless): 0=off (discover only), 1=any
  // compatible own-target advert, 2=only signed adverts. Conservative default = off.
  static const uint8_t AUTOFETCH_OFF = 0, AUTOFETCH_ANY = 1, AUTOFETCH_SIGNED = 2;
  void set_autofetch(uint8_t p) { _autofetch = p; reDiscover(); }
  uint8_t autofetch() const { return _autofetch; }

  // Resume checkpoint cadence (runtime-tunable, persisted in NodePrefs): persist progress every N
  // committed blocks. 0 = never (resume only from a finalized container). Default OTA_CHECKPOINT_BLOCKS.
  void set_checkpoint_blocks(uint16_t n) { _checkpoint_blocks = n; }
  uint16_t checkpoint_blocks() const { return _checkpoint_blocks; }

  // Beacon re-advertise cadence in MINUTES (runtime-tunable, persisted in NodePrefs): after the boot burst,
  // re-send the discovery beacon every N minutes so a long-running node stays discoverable. 0 = disabled
  // (boot burst only). Default OTA_ADVERT_INTERVAL_MINS (24h).
  void set_advert_mins(uint16_t m) { _advert_mins = m; }
  uint16_t advert_mins() const { return _advert_mins; }

  // Max OTA flood reach in HOPS (runtime-tunable, persisted): a node accepts OTA from up to N hops away and
  // relays packets still under N hops; 0 = direct only (accept path_count 0, never relay). Bounds duty-cycle
  // when crossing repeaters. Default OTA_HOP_LIMIT_DEFAULT. Set via `ota config hops`.
  void set_max_hops(uint8_t h) { _max_hops = h; }
  uint8_t max_hops() const { return _max_hops; }
  bool fetched_is_signed() const { return (_fflags & MFLAG_SIGNED) != 0; }  // flags of the fetched manifest

  // This node's id (pubkey[0:4]), stamped into adverts we send so receivers can count distinct seeders.
  void set_seeder_id(const uint8_t* id4) { if (id4) for (int i = 0; i < 4; i++) _seeder_id[i] = id4[i]; }

  // --- automatic fast lane ("autolane") ---  With autolane on, an auto-fetch does not start on the home
  // channel. Instead the node asks the DIRECT neighbour that has the update (OTA_LANE ASK) to meet it on
  // one of its approved lanes; on OK both call the lane starter (the Mesh adapter retunes, runs the
  // transfer, comes home and calls on_lane_end, which sends DONE). Updates therefore spread hop by hop:
  // a node never auto-fetches from a source that isn't a direct neighbour, it waits until one of its
  // neighbours has the update. One lane at a time per node, and nodes that overhear another pair's ASK/OK
  // hold off until that pair's DONE. Manual `ota pull` / `ota lane` are unaffected.
  // role: 1 = fetch, 2 = serve (== OtaContext::Lane::Role). Returns false if the node can't start a lane now.
  typedef bool (*OtaLaneStartFn)(void* ctx, uint8_t role, const LaneSpec& lane, const uint8_t* mid, uint32_t target);
  static const uint8_t LANE_ROLE_FETCH = 1, LANE_ROLE_SERVE = 2;
  void set_lane_starter(OtaLaneStartFn fn) { _lane_start = fn; }
  void set_autolane(bool on) { _autolane = on; if (!on) alReset(); }
  bool autolane() const { return _autolane; }
  bool autolaneActive() const { return _autolane && _n_lanes > 0 && _lane_start != nullptr; }
  bool set_lanes(const LaneSpec* l, uint8_t n) {
    if (n > OTA_MAX_LANES) return false;
    for (uint8_t i = 0; i < n; i++) if (!lane_valid(l[i])) return false;
    for (uint8_t i = 0; i < n; i++) _lanes[i] = l[i];
    _n_lanes = n; if (!n) alReset();
    return true;
  }
  uint8_t laneCount() const { return _n_lanes; }
  const LaneSpec* laneAt(uint8_t i) const { return i < _n_lanes ? &_lanes[i] : nullptr; }
  void set_lane_window(bool on, uint8_t start, uint8_t end, int8_t utc_off) {
    _win_on = on; _win_start = start; _win_end = end; _win_utc = utc_off;
  }
  bool laneWindowOn() const { return _win_on; }
  uint8_t laneWindowStart() const { return _win_start; }
  uint8_t laneWindowEnd() const { return _win_end; }
  int8_t laneWindowUtc() const { return _win_utc; }
  bool laneWindowOpen() const { return ota_lane_window_open(_wall, _win_on, _win_start, _win_end, _win_utc); }
  void set_wallclock(uint32_t epoch) { _wall = epoch; }        // UTC seconds (RTC), for the window
  // Hops the message about to be fed to on_message() travelled (0 = heard directly). The Mesh adapter sets
  // it per packet; direct frames are always 0. Lane handshakes are only honoured from direct neighbours.
  void set_rx_hops(uint8_t h) { _rx_hops = h; }
  // Called by the Mesh adapter once an AUTOMATIC lane has ended and the radio is back on its saved settings.
  void on_lane_end(uint8_t role, bool fetch_complete);
  // Fetch side, still ON the lane: tell the server we're leaving (DONE on the lane), so it goes home at once
  // instead of idling there while the next hop's lane may already be starting on the same frequency.
  void lane_bye();
  // Serve side: our fetcher said goodbye on the lane (Mesh ends the serve lane). Clears the flag.
  bool takeServePeerLeft() { bool r = _al_peer_left; _al_peer_left = false; return r; }
  // Begin fetching `mid` now with no pull filter (the fetch half of an auto lane, started once on the lane).
  void fetchNow(const uint8_t* mid, uint32_t target) { startFetch(mid, target); }
  enum AlState : uint8_t { AL_IDLE = 0, AL_ASKING, AL_WAIT, AL_LANE };
  uint8_t alState() const { return _al_state; }
  const uint8_t* alPeer() const { return _al_peer; }
  const uint8_t* alMid() const { return _al_mid; }
  uint8_t alLastReason() const { return _al_reason; }
  uint32_t alNextInMs() const { return (_al_state == AL_WAIT || _al_state == AL_ASKING) && (int32_t)(_al_next - _now_ms) > 0 ? _al_next - _now_ms : 0; }
  bool alServing() const { return _al_serving; }
  bool alHeld() const { return _hold_until && (int32_t)(_hold_until - _now_ms) > 0; }
  // A radio of the pair we're holding off for was heard on the home channel (beacon, catalog, query): their
  // lane is over even if both DONEs were lost (they go home and send DONE at the same instant — they collide).
  void heardHome(const uint8_t* id);
  // Catalog rows are judged when they arrive; one heard while we were busy, holding something or not
  // interested would never be looked at again (the source's beacon only re-triggers a query when its set
  // changes). While idle, re-check the cached rows from direct neighbours now and then (no radio traffic
  // unless one is wanted).
  void reconsiderCatalog();
  // The running image's base hash (EndF body hash, first 8 bytes): an auto-fetched delta for our own board
  // built on a different base is dropped at its manifest, before any block moves, and never tried again.
  void set_self_base(const uint8_t* h8) { memcpy(_self_base, h8, 8); _self_base_set = true; }
  bool skipped(const uint8_t* mid) const {
    for (uint8_t i = 0; i < OTA_SKIP_N; i++) if (_skip_used[i] && memcmp(_skip[i], mid, 4) == 0) return true;
    return false;
  }
  void skip(const uint8_t* mid) {
    if (skipped(mid)) return;
    memcpy(_skip[_skip_next], mid, 4); _skip_used[_skip_next] = true; _skip_next = (uint8_t)((_skip_next + 1) % OTA_SKIP_N);
  }
  uint32_t alHoldLeftMs() const { return alHeld() ? _hold_until - _now_ms : 0; }
  uint32_t lastLaneServedMs() const { return _al_served_ms; }   // last time this node served on an auto lane
  uint16_t lanesServed() const { return _al_n_served; }
  uint16_t lanesFetched() const { return _al_n_fetched; }
  uint8_t laneQueueLen() const { return _q_n; }     // neighbours waiting for their turn here

  // Feed one received OTA message. `via_direct` = it arrived as a direct frame (fast lane), not a packet.
  void on_message(const uint8_t* msg, uint16_t len, bool via_direct = false);

  // --- direct frames (fast lane) ---
  // Sender for direct frames (raw 255-byte LoRa frames, zero-hop). nullptr = this node can't send them, so it
  // always answers a direct REQ with normal mesh fragments. Uses the same ctx as the normal sender.
  void set_direct_sender(OtaSend fn) { _send_direct = fn; }
  // Fetch side: ask servers for direct frames (set while this node is on a fast lane). Changing it drops the
  // in-flight block's partial reassembly, because the slice size changes.
  // Lane-only transfers (the firmware turns this on in Mesh::begin): fetch traffic (manifest, leaves, blocks,
  // proofs) is sent and answered ONLY while this node is on a lane (manual `ota lane`/`ota pull … flash F,BW,…`
  // or autolane). Nothing is ever transferred over the home channel; discovery (beacons, catalogs) and the
  // lane handshake still use it. Off by default so the host tests can exercise the plain protocol.
  // Carry (lane-only firmware): also fetch, hold and serve SIGNED updates for OTHER boards, so an update
  // crosses radios that can't use it (T114 -> RAK -> T114). Never installed (the hw_id/base/signature checks at
  // install refuse it anyway). At most OTA_CARRY_MAX carriers in a row; the copy is erased OTA_CARRY_HOLD_MS
  // after the last neighbour request (or after it arrived, if nobody asks).
  void set_carry(bool on) { _carry = on; }
  bool carry() const { return _carry; }
  bool carrying() const { return _fstate == COMPLETE && _fcarry; }
  uint8_t carryDepth() const { return _fdepth; }
  uint32_t carryTarget() const { return _fetch_desc.target_id; }
  uint32_t carryLeftMs() const {
    if (!carrying()) return 0;
    uint32_t el = _now_ms - _carry_touch;
    return el >= OTA_CARRY_HOLD_MS ? 0 : OTA_CARRY_HOLD_MS - el;
  }
  uint16_t carryDropped() const { return _carry_dropped; }
  void set_lane_only(bool on) { _lane_only = on; }
  bool lane_only() const { return _lane_only; }
  void set_on_lane(bool on) { _on_lane = on; }
  bool offLaneBlocked() const { return _lane_only && !_on_lane; }
  // The lane this node fetched on is over: in lane-only mode an unfinished fetch stops here (the staged part
  // is kept and resumes on the next lane) instead of carrying on over the home channel.
  void lane_fetch_over() {
    if (_lane_only && (_fstate == FETCHING || _fstate == WANT_MANIFEST || _fstate == WANT_LEAVES)) reset_session();
  }
  void set_direct(bool on) { if (on != _direct) { _direct = on; _direct_fell_back = false; clearReassembly(); } }
  bool direct() const { return _direct; }
  bool directFellBack() const { return _direct_fell_back; }   // server answered with mesh fragments instead
  void loop();                                         // drive fetch (re-request missing blocks)

  // Drop the current fetch session back to IDLE (so a fresh `ota pull` / advert starts a new one). Also
  // stops re-seeding a previously-completed download — callers clear the staging store right after, so the
  // re-seed view would otherwise advertise a mota we can no longer serve.
  void reset_session() {
    _fstate = IDLE; _have = 0; _req_count = 0; _mf_retries = 0; _stall_reqs = 0; _fail_why = FAIL_NONE;
    clearReassembly();
    _loop_last_have = 0; _loop_last_mask = 0;
    _mf_total = 0; _mf_mask = 0; _mf_len = 0; _loop_last_mfmask = 0;
    freeLeaves(); _validate = false; _lv_retries = 0; _loop_last_lvmask = 0;
    unserveFetched();
    _fcarry = false; _fdepth = 0;
  }

  FetchState fetchState() const { return _fstate; }
  uint32_t blocksHave() const { return _have; }
  // Diagnostics: block re-requests sent because a whole tick passed with no progress (lost fragment/proof
  // or a collision). On a clean direct link this stays near 0; if it tracks the block count, the transfer
  // is paced by the stall tick, not by the radio.
  uint32_t stallRetries() const { return _stall_reqs; }
  enum FailWhy : uint8_t { FAIL_NONE = 0, FAIL_NOFIT = 1 };
  uint8_t failWhy() const { return _fail_why; }   // why the last fetch FAILED (when known)
  uint32_t blocksTotal() const { return _fbc; }
  const uint8_t* fetchManifestId() const { return _fid; }

  // --- discovery catalog (for `ota neighbors`): mOTAs heard around us via OTA_HAVE, deduped by mid ---
  static const uint8_t OTA_CAT_SEEDERS = 4;   // distinct sources tracked per catalog row (for "N nodes have it")
  struct CatRow {
    uint8_t  mid[4];
    uint32_t target_id, fw_version;
    uint8_t  codec, flags;
    uint8_t  seeders[OTA_CAT_SEEDERS][4];  // distinct sources advertising this mid (deduped; capped)
    uint8_t  n_seeders;                    // count of the above (capped at OTA_CAT_SEEDERS) — "N+ nodes have it"
    uint32_t have_max;                     // best block-count any source reported (== total when a full copy exists)
    uint32_t last_ms;
  };
  uint32_t badBlocks() const { return _bad_blocks; }
  bool blockPresentForTest(uint32_t i) const { return _fetch && i < _fbc && blockPresent(i); }
  uint32_t payloadOffsetForTest() const { return _fpoff; }
  uint8_t catalogCount() const { return _n_cat; }
  const CatRow* catalogRow(uint8_t i) const { return i < _n_cat ? &_catalog[i] : nullptr; }
  uint8_t sourceCount() const { return _n_src; }   // distinct OTA sources (beacon senders) heard

private:
  void emit(const uint8_t* b, uint16_t n, bool flood) { if (_send && n) _send(_ctx, b, n, flood); }
  void handleAdv(const uint8_t* m, uint16_t n);     // beacon -> sources table (+ query if interested)
  void handleLane(const uint8_t* m, uint16_t n);    // autolane handshake (ASK/OK/BUSY/DONE)
  void considerFetch(const uint8_t* mid, uint32_t target, const uint8_t* src, bool src_direct);
  void alTry();                                     // ask the chosen neighbour (or wait: window / hold)
  void alTick();                                    // timeouts + retries (from loop)
  void alWait(uint32_t ms, uint8_t reason);         // back off, then alTry again
  void alFallback();                                // neighbour can't do lanes: normal home-channel fetch
  bool alBad(const uint8_t* mid, const uint8_t* peer) const;   // this source said it can't do a lane for mid
  void alMarkBad();                                 // ...the one we're negotiating with (_al_peer for _al_mid)
  uint32_t dropBadBlocks();                         // re-hash stored blocks vs leaves; clear + count bad ones
  bool alSwitchToAlt();                             // another direct neighbour offers _al_mid: ask it instead
  void alReset() { _al_state = AL_IDLE; _al_tries = 0; _al_rounds = 0; _al_spec = 0; }
  void sendLane(uint8_t kind, const uint8_t* to, const uint8_t* mid, const LaneSpec& l, uint8_t reason);
  bool sourceDirect(const uint8_t* seeder) const;   // heard this source's own beacon/catalog at 0 hops
  void queueAdd(const LaneMsg& ask);                // remember a neighbour we turned away as busy
  void inviteNext();                                // invite the first waiting neighbour (if we can serve now)
  void handleQuery(const uint8_t* m, uint16_t n);   // serve: reply OTA_HAVE catalog
  void handleHave(const uint8_t* m, uint16_t n);    // peer: catalog rows (+ startFetch if a row matches)
  void handleGetManifest(const uint8_t* m, uint16_t n);
  void handleManifest(const uint8_t* m, uint16_t n);
  void handleGetLeaves(const uint8_t* m, uint16_t n);    // serve: send the requested leaf fragments
  void handleLeaves(const uint8_t* m, uint16_t n);       // fetcher (validate): reassemble the target leaves
  bool beginLeafDiff();                                  // enter WANT_LEAVES if a seed diff is viable
  void diffStep();                                       // diff one batch of seed blocks per loop tick
  void freeLeaves();                                     // release the heap leaves buffer + diff state
  void handleReq(const uint8_t* m, uint16_t n);
  void handleData(const uint8_t* m, uint16_t n, bool via_direct);
  void handleReqProof(const uint8_t* m, uint16_t n);
  void handleProof(const uint8_t* m, uint16_t n);
  void startFetch(const uint8_t* mid, uint32_t target, bool validate = false);   // begin/resume a fetch
  bool wantRow(const uint8_t* mid, uint32_t target, uint8_t codec, uint8_t flags) const;  // fetch this row?
  void noteOverheardReq(const uint8_t* m, uint16_t n);    // observe a peer's OTA_REQ (swarm de-dup)
  uint32_t rngNext() { _rng = _rng * 1664525u + 1013904223u; return _rng; }  // per-node LCG (block pick/jitter)
  void seedBlockRng() { _rng = (rd_u32le(_seeder_id) ^ rd_u32le(_fid)) | 1u; }   // distinct per node (id^mid)
  void clearReassembly();                                 // forget the in-flight block (reset to NO_BLOCK)
  void armFirstReqHold();                                 // de-sync the first REQ across swarm peers (jitter)
  uint32_t pickMissingBlock();                            // choose the next block to request (swarm-aware)
  int  serveEntryIndex(const uint8_t* mid) const;         // registry slot serving this mid (-1 if none)
  ServeView* resolve(const uint8_t* mid);                 // pick/load the ServeView for this mid (nullptr)
  bool loadSource(const ServeEntry& e);                   // load an external mota into _srcv (head+leaves)
  void registerSelfEntry();                               // (re)build entry[0] from view0
  static bool srcReadTramp(void* c, uint32_t off, uint8_t* buf, uint32_t len);  // source payload reader
  void serveFetched();                                    // after COMPLETE: re-seed the staged mota (epidemic)
  void unserveFetched();                                  // stop re-seeding (store about to be overwritten)
  void emitBlockData(const uint8_t* mid, uint32_t idx, const uint8_t* data, uint32_t blen,
                     uint32_t bs, uint16_t want_mask, bool direct);   // emit only the requested fragments
  uint32_t fetchFragLen() const { return ota_frag_len(_fbs, _direct); }   // slice length for this fetch
  bool recentlyServed(uint32_t blk) const;                // a peer just broadcast this block's DATA?
  void noteOverheardData(const uint8_t* m, uint16_t n);   // remember overheard DATA (serve de-dup)
  void sendQuery(const uint8_t* seeder, const uint8_t* digest, uint32_t filter_target);  // ask a source for its catalog
  void scheduleQuery(const uint8_t* seeder, const uint8_t* digest);   // jittered + suppressible
  void reDiscover() { for (uint8_t i = 0; i < _n_src; i++) _sources[i].have_catalog = false; _pq_active = false; }
  void setDigest(uint8_t out[4]) const;                   // sha2-256:4 over our served mids
  bool blockPresent(uint32_t i) const;
  void requestMissing();
  uint32_t blockLen(uint32_t i) const;

  uint32_t _target = 0;
  OtaSend  _send = nullptr;
  OtaSend  _send_direct = nullptr;   // direct-frame sender (fast lane); nullptr = unsupported
  void*    _ctx = nullptr;
  bool     _direct = false;          // fetch: request direct frames (see set_direct)
  bool     _lane_only = false;       // see set_lane_only
  bool     _carry = false;           // see set_carry
  bool     _fcarry = false;          // the completed fetch is for another board (we only carry it)
  uint8_t  _fdepth = 0;              // carry depth we advertise for it (source depth + 1)
  uint8_t  _cand_mid[4] = {0};       // last foreign catalog row we chose to fetch, and its carry depth
  uint8_t  _cand_depth = 0;
  uint32_t _reoffer_at = 0;          // carry: answer a neighbour's beacon with ours at this time (0 = none)
  uint32_t _reoffer_last = 0;        // ... when we last did (at most one per OTA_REOFFER_GAP_MS)
  bool     _reoffered = false;       // ... we have answered at least once (so _reoffer_last means something)
  bool     _reoffer_again = false;   // ... the pending one is the second of the pair
  uint32_t _carry_touch = 0;         // when the carried copy arrived / was last asked for
  uint16_t _carry_dropped = 0;       // carried copies erased after their hold
  uint32_t _recheck_at = 0;          // next reconsiderCatalog()
  static const uint8_t OTA_SKIP_N = 6;
  uint8_t  _skip[OTA_SKIP_N][4] = {{0}};   // updates not to auto-fetch again (wrong base; carried + erased)
  bool     _skip_used[OTA_SKIP_N] = {false};
  uint8_t  _skip_next = 0;
  uint8_t  _self_base[8] = {0};
  bool     _self_base_set = false;
  bool     _on_lane = false;         // this node is on a lane right now (Mesh sets it)
  bool     _direct_fell_back = false;
  // Block buffer for the serve paths (handleReq) and the warm-start diff. Kept off the stack: a 2 KB block
  // on the nRF52's 4 KB loop-task stack would leave too little headroom.
  uint8_t  _blk[OTA_MAX_BLOCK];

  // serve (multi-mota): view0 = our own fw / a RAM `.mota`; _srcv = the currently-loaded external mota.
  ServeView   _view0;
  ServeView   _srcv;
  uint8_t     _srcv_mid[4] = {0};
  SrcReadCtx  _srcv_rdctx = {nullptr, 0, 0};
  ServeEntry  _serve[OTA_MAX_SERVE];                 // catalog (what we advertise) — entry 0 is view0
  uint8_t     _n_serve = 0;
  MotaSource* _src_list[OTA_MAX_SOURCE_OBJ] = {nullptr};
  uint8_t     _n_src_obj = 0;
  bool        _fetch_served = false;                 // we re-seed our last completed download (epidemic spread)
  MotaDesc    _fetch_desc;                            // its catalog descriptor (mid + region offsets)
  uint8_t     _src_manifest[OTA_SRC_MANIFEST_MAX];   // manifest-minus-leaves of the loaded source mota
  uint8_t     _src_leaves[OTA_PROOFGEN_SCRATCH];     // leaves[] of the loaded source mota (<=1024 blocks)
  uint8_t     _scratch[OTA_PROOFGEN_SCRATCH];        // proof-gen / fetch root-check working buffer

  // fetch
  OtaStore*  _fetch = nullptr;
  FetchState _fstate = IDLE;
  uint8_t    _fid[4] = {0};
  uint8_t    _froot[4] = {0};
  uint32_t   _ftotal = 0, _fpoff = 0, _floff = 0, _fpsize = 0, _fbc = 0, _fbs = 0;
  uint32_t   _have = 0;
  uint32_t   _req_start = 0, _req_count = 0;   // last block requested (per-block serial flow; telemetry)
  uint32_t   _loop_last_have = 0;              // for stall detection in loop()
  uint32_t   _stall_reqs = 0;                  // stall-driven re-requests this session (stallRetries())
  uint8_t    _fail_why = FAIL_NONE;
  uint32_t   _bad_blocks = 0;            // stored blocks that later failed their leaf (re-fetched)
  // swarm load-spreading (so 50 fetchers don't all hammer the seeder for the same block in lockstep)
  uint32_t   _rng = 0;                         // per-node LCG state (seeded from seeder_id^fid)
  uint32_t   _req_hold_at = 0;                 // _now_ms before which we hold the first REQ (startup jitter)
  uint32_t   _peer_req_block = NO_BLOCK;       // a block a peer just REQ'd (its broadcast DATA will fill us)
  uint32_t   _peer_req_at = 0;                 // when we overheard it (suppression window)
  // serve-side de-dup: blocks whose DATA we recently overheard ANOTHER holder broadcast (don't re-serve)
  uint32_t   _recent_blk[8];
  uint32_t   _recent_at[8] = {0};
  uint8_t    _recent_i = 0;
  uint32_t   _desired_target = 0;              // manual cross-target override (0 = auto / own target)
  uint8_t    _desired_mid[4] = {0,0,0,0};      // pull a specific manifest_id (see want_mid)
  bool       _have_desired_mid = false;
  uint8_t    _apply_codec = CODEC_DETOOLS_SEQUENTIAL;  // platform's delta codec (OtaContext sets it)
  uint8_t    _apply_codec2 = 0xFF;                     // optional 2nd accepted delta codec (ESP32: in-place)
  uint8_t    _seeder_id[4] = {0,0,0,0};        // our node id (pubkey[0:4]) for advert seeder counting
  uint8_t    _autofetch = AUTOFETCH_OFF;       // auto-fetch policy (persisted in NodePrefs)
  uint16_t   _checkpoint_blocks = OTA_CHECKPOINT_BLOCKS;  // resume checkpoint cadence (persisted)
  uint16_t   _advert_mins = OTA_ADVERT_INTERVAL_MINS;    // beacon re-advertise cadence, minutes; 0=off (persisted)
  uint8_t    _max_hops = OTA_HOP_LIMIT_DEFAULT;          // OTA flood reach in hops; 0=direct only (persisted)
  uint8_t    _fflags = 0;                       // flags of the manifest currently being fetched
  // multi-fragment reassembly of the current block (per-block 2-phase: fetch data, then its proof)
  uint32_t   _reasm_block = NO_BLOCK;          // block being reassembled / awaiting proof (none)
  uint16_t   _reasm_mask = 0;                  // received FRAG_DATA-slice bitmap (bit k = slice @ k*FRAG_DATA)
  uint16_t   _reasm_need = 0;                  // full mask once all slices of the current block are in
  bool       _awaiting_proof = false;          // data complete; REQ_PROOF sent, verify on PROOF
  uint16_t   _loop_last_mask = 0;              // fragment-level stall detection in loop()
  uint8_t    _reasm_buf[OTA_MAX_BLOCK];
  // multi-fragment manifest reassembly (a signed v2 manifest exceeds one packet)
  uint8_t    _mf_buf[OTA_MF_MAXFRAG * OTA_MF_FRAG];   // sized to the fragment cap so no valid manifest is silently dropped
  uint16_t   _mf_retries = 0;                          // GET_MANIFEST retries while WANT_MANIFEST (give up after a cap)
  uint8_t    _mf_total = 0;                    // frag_total of the manifest being reassembled (0 = none)
  uint16_t   _mf_mask = 0;                     // received manifest-fragment bitmap
  uint16_t   _loop_last_mfmask = 0;            // manifest bitmap last loop tick (retry only on no-progress)
  uint32_t   _mf_len = 0;                      // assembled manifest length (set by the last fragment)

  // leaf-diff warm-start (motatool folder-capture only; buffer is heap-allocated only while WANT_LEAVES)
  bool       _validate = false;                // this fetch should try the seed leaf-diff before transferring
  uint8_t*   _leaves_buf = nullptr;            // target leaves[] (bc*4), malloc'd on WANT_LEAVES, freed after diff
  uint8_t    _lv_total = 0;                    // frag_total of the leaves reply being reassembled (0 = none)
  uint16_t   _lv_mask = 0;                     // received leaves-fragment bitmap
  uint16_t   _lv_retries = 0;                  // GET_LEAVES *stalled* retries while WANT_LEAVES
  uint16_t   _loop_last_lvmask = 0;            // leaves bitmap last loop tick (retry only on no-progress)
  bool       _diffing = false;                 // leaves are in; diffing the seed a batch per tick
  uint32_t   _diff_idx = 0;                    // next block index to diff against the seed

  // discovery: heard sources (beacon senders) + the catalog assembled from their OTA_HAVE replies
  struct Source { uint8_t seeder[4]; uint8_t digest[4]; uint8_t n_motas; uint32_t last_ms; bool have_catalog;
                  bool direct; uint32_t direct_ms; };   // heard it at 0 hops (a direct neighbour), and when
  Source     _sources[OTA_MAX_SOURCES];
  uint8_t    _n_src = 0;
  CatRow     _catalog[OTA_MAX_CATALOG];
  uint8_t    _n_cat = 0;
  uint32_t   _now_ms = 0;                       // coarse clock (fed by set_clock; for ages/LRU/jitter)
  // pending catalog query (jittered + suppressed on overhearing a matching QUERY/HAVE — anti-storm)
  bool       _pq_active = false;
  uint8_t    _pq_seeder[4] = {0};
  uint8_t    _pq_digest[4] = {0};
  uint32_t   _pq_at = 0;                         // _now_ms deadline to actually send the query

  // autolane
  OtaLaneStartFn _lane_start = nullptr;
  bool       _autolane = false;
  LaneSpec   _lanes[OTA_MAX_LANES];
  uint8_t    _n_lanes = 0;
  bool       _win_on = false;
  uint8_t    _win_start = 0, _win_end = 0;
  int8_t     _win_utc = 0;
  uint32_t   _wall = 0;                          // RTC epoch (UTC s)
  uint8_t    _rx_hops = 0;                       // hops of the message being handled
  uint8_t    _al_state = AL_IDLE;                // fetch side of the handshake
  uint8_t    _al_mid[4] = {0}, _al_peer[4] = {0};
  uint32_t   _al_target = 0;
  uint8_t    _al_spec = 0;                       // which of our lanes we're proposing
  uint8_t    _al_tries = 0, _al_rounds = 0;      // ASKs this round / silent rounds so far
  uint8_t    _al_reason = LANE_R_NONE;           // last BUSY reason heard (or why we're waiting)
  uint32_t   _al_next = 0;                       // ASKING: reply deadline; WAIT: when to try again
  bool       _al_serving = false;                // serve side: an auto lane we accepted is in progress
  bool       _al_peer_left = false;              // serve side: our fetcher said DONE on the lane
  uint8_t    _al_serve_peer[4] = {0}, _al_serve_mid[4] = {0};
  LaneSpec   _al_serve_lane = {0, 0, 0, 0, 0};
  uint32_t   _al_served_ms = 0;
  uint16_t   _al_n_served = 0, _al_n_fetched = 0;
public:
  // goodbye (LANE_DONE) diagnostics, shown by `ota autolane bye`
  uint16_t   adv_tx = 0, adv_rx = 0, reoffer_tx = 0;   // beacons sent / heard from others / sent to answer one
  uint16_t   bye_tx = 0, bye_skip = 0;            // fetch side: DONE sent on the lane / lane_bye with no AL_LANE
  uint16_t   done_rx = 0, done_ok = 0;            // DONE addressed to us / ... that matched our serve lane
  uint8_t    done_why = 0;                        // last mismatch: 1 not serving, 2 other peer, 3 other mid
private:
  uint8_t    _al_alt[4] = {0};                   // another direct source of _al_mid heard while negotiating
  bool       _al_alt_set = false;
  uint8_t    _al_bad_mid[4] = {0};               // sources that can't do a lane for this update (per source,
  uint8_t    _al_bad[OTA_AL_BAD][4] = {{0}};     //  not per update: a desk radio saying "off" must not stop
  uint8_t    _al_n_bad = 0;                      //  us taking a lane from a repeater that has it too)
  uint8_t    _nolane_mid[4] = {0}, _nolane_peer[4] = {0};   // gave up on lanes for this update: fetch normally
  bool       _nolane_set = false;
  struct QEntry { uint8_t peer[4]; uint8_t mid[4]; LaneSpec lane; uint32_t at; };
  QEntry     _q[OTA_AL_QUEUE];                   // serve side: neighbours waiting for their turn (FIFO)
  uint8_t    _q_n = 0;
  bool       _inv_pending = false;               // invited _inv_peer, waiting for its ASK
  uint8_t    _inv_peer[4] = {0};
  uint32_t   _inv_at = 0;
  uint32_t   _hold_until = 0;                    // overheard another pair's lane: no lanes of ours until then
  uint8_t    _hold_a[4] = {0}, _hold_b[4] = {0};
};

} // namespace ota
} // namespace mesh
