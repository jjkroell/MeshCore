#pragma once

#include <stdio.h>          // snprintf (hw_id mismatch message)
#include <string.h>         // strncmp/strncpy (hw_id)
#include "OtaManager.h"
#include "OtaLaneSpec.h"      // fast-lane radio spec parser (pure; unit-tested)
#include "OtaStore.h"
#include "SignerAllowlist.h"
#include "OtaApply.h"
#include "OtaFormat.h"
#include "OtaSelf.h"          // ota_self_firmware() — prefer self-describing EndF identity at begin()
#include "OtaBlInfo.h"        // bootloader OTA-apply capability marker (nRF52); cached after first read
#include "OtaSign.h"          // `ota sign`: the desk radio signs an update manifest with its own key
#if defined(NRF52_PLATFORM) && defined(OTA_FLASH_STORE)
  #include "OtaStoreFlashNrf52.h"
#elif defined(ESP32_PLATFORM) && defined(OTA_FLASH_STORE)
  #include "OtaStoreFlashEsp32.h"
#endif
#if defined(OTA_FOLDER_SERIAL)
  #include "MotaSourceSerial.h"   // relay an external folder served by a host daemon over the USB serial
  #ifndef OTA_FOLDER_SERIAL_STREAM
    #define OTA_FOLDER_SERIAL_STREAM Serial      // default: the same USB console the CLI uses (no extra HW)
  #endif
  #ifndef OTA_FOLDER_SERIAL_BAUD
    #define OTA_FOLDER_SERIAL_BAUD 115200
  #endif
  // The console Serial is already begun by the example; a DEDICATED UART (override the stream) needs init,
  // so define OTA_FOLDER_SERIAL_BEGIN to have attach_folder() call .begin(baud) on it.
#endif

// Per-device OTA singleton shared by the CLI (OtaCli) and the mesh adapter (the example's MyMesh).
// Holds the session engine, a staging store (fetch), a RAM serve buffer, and the signer allowlist.
// nRF52 stages into FLASH (OtaStoreFlashNrf52): a delta can be 100 KB+, too big to hold in RAM, and the
// COMPLETE container must persist so the bootloader can apply it after reboot. A flash page-erase halts
// the CPU (~85 ms) and starves the LoRa RX, so the store COALESCES writes to the 4 KB page (the erase
// unit) and commits each page once, off the per-packet path (see OtaManager.h) — RAM stays O(one page).
// (v1 has no mid-transfer resume; an interrupted fetch simply restarts.) ESP32/native use the RAM store.

namespace mesh {
namespace ota {

class FolderMotaStore;   // pull destination over the seeder link (full type only where instantiated/used)

#ifndef OTA_SERVE_BUF_SIZE
#define OTA_SERVE_BUF_SIZE 16384
#endif
#ifndef OTA_FETCH_BUF_SIZE
#define OTA_FETCH_BUF_SIZE 16384
#endif

struct OtaContext {
  OtaManager manager;
#if defined(NRF52_PLATFORM) && defined(OTA_FLASH_STORE)
  OtaStoreFlashNrf52 fetch_store;            // persistent flash staging (survives reboot; large deltas)
#elif defined(ESP32_PLATFORM) && defined(OTA_FLASH_STORE)
  OtaStoreFlashEsp32 fetch_store;            // stages in the inactive A/B slot (delta + full, RX-safe)
#else
  OtaStoreRam<OTA_FETCH_BUF_SIZE> fetch_store;
#endif
  SignerAllowlist allow;
  uint8_t  serve_buf[OTA_SERVE_BUF_SIZE];
  uint32_t serve_expected = 0;   // size declared by `ota stage`
  bool     serving = false;      // manager.serve() succeeded
  // flash-backed self-serve: cached merkle leaves (heap, freed on re-serve) + assembled manifest of our
  // own running firmware. The payload is read from flash per block; only the metadata is held in RAM.
  // serve_self_proof is the proof-gen working buffer (>= block_count*4) — sized to OUR image's block
  // count (the manager's fixed 4 KB scratch only covers <=1024 blocks; a >1 MB image needs more).
  uint8_t* serve_self_leaves = nullptr;
  uint8_t* serve_self_proof  = nullptr;
  uint8_t  serve_self_manifest[MOTA_MFL];   // fixed-layout full+unsigned manifest-minus-leaves (197 B)
  ApplyState apply_st;           // pending apply (P6)

  // OTA policy (persisted via NodePrefs; autofetch lives in the manager). Conservative defaults: a fresh
  // node discovers + announces but never fetches/installs without operator intent.
  static const uint8_t AUTOINSTALL_OFF = 0, AUTOINSTALL_TRUSTED = 1;
  uint8_t  autoinstall = AUTOINSTALL_OFF;   // 1 = auto-apply a COMPLETE fetch IF signed + allowlisted
  bool     config_dirty = false;            // CLI set a policy/key -> CommonCLI persists + clears
  // `ota install` only QUEUES the install; the mesh loop runs it (Mesh::otaRunQueuedInstall). Over remote
  // admin the CLI runs deep inside the radio receive chain, and apply_fetched (Ed25519 verify ~3 KB of stack)
  // on top of that overflowed the 4 KB nRF52 loop stack and hung the node. install_msg = the last refusal
  // reason (shown by `ota status`); cleared by a new `ota install`.
  bool     install_req = false;
  // goodbye diagnostics (`ota autolane bye`): fetch side wait for the DONE to go out, OTA floods heard on a lane
  uint16_t bye_capped = 0, bye_wait_ms = 0, lane_flood_rx = 0;
  uint16_t serve_end_bye = 0, serve_end_quiet = 0;   // automatic serve lanes: ended by the goodbye / quiet timer
  char     install_msg[96] = {0};
  char     hw_id[33] = {0};                 // this device's hardware tag (from board.getOtaHwId(), set in begin)

  // ---- Pull destinations (`ota pull <#> <dest>`): where a fetched .mota is staged. `flash` (fetch_store,
  //      always present) or `folder` — an external host folder over the seeder link, registered by the app
  //      while a motatool `serve` connection is attached (else no `folder` dest is offered). Captures the
  //      container to the host as <mid>.mota so an exact firmware copy can be pulled for delta-building. ----
  FolderMotaStore* folder_dest = nullptr;   // non-null == a folder destination is currently connected
  char     folder_dest_info[24] = {0};      // human id of the link (e.g. "tcp 192.168.4.5", "serial")
  void set_folder_dest(FolderMotaStore* fs, const char* info) {
    folder_dest = fs;
    strncpy(folder_dest_info, info ? info : "?", sizeof(folder_dest_info) - 1);
    folder_dest_info[sizeof(folder_dest_info) - 1] = 0;
  }
  void clear_folder_dest() { folder_dest = nullptr; folder_dest_info[0] = 0; }

  // True if the staged .mota's hw_id is compatible with this device: equal tags, or either side empty
  // ("unknown" -> can't enforce -> permissive). Brick-safety gate for apply (esp. manual cross-target).
  bool hwMatches(const uint8_t* mhw /*32B, may be null*/) const {
    if (!hw_id[0] || !mhw) return true;
    bool declared = false; for (int i = 0; i < 32; i++) if (mhw[i]) { declared = true; break; }
    if (!declared) return true;
    return strncmp((const char*)mhw, hw_id, 32) == 0;
  }

  // Apply the COMPLETE fetched .mota (platform dispatch) and arm the slot; sets apply_pending on success
  // so the deferred-reboot path (mesh loop) takes over. Caller ensures the fetch is COMPLETE. Shared by
  // manual `ota applydelta` and the auto-install path.
  bool apply_fetched(char* msg) {
    // hardware-compatibility gate (brick-safety) — refuse a .mota whose hw_id is for different hardware,
    // independent of signature; covers a manual cross-target `ota dev want` onto an incompatible board.
    {
      uint8_t hdr[8], mb[256];
      uint32_t total = fetch_store.staged_size();
      if (total >= 13 && fetch_store.read(0, hdr, 8) && memcmp(hdr, MOTA_MAGIC, 4) == 0) {
        uint32_t mr = total - 8; if (mr > sizeof(mb)) mr = sizeof(mb);
        MotaManifest mm;
        if (fetch_store.read(8, mb, mr) && mota_parse_manifest(mb, mr, mm) && !hwMatches(mm.hw_id)) {
          char want[33] = {0}; memcpy(want, mm.hw_id, 32);
          snprintf(msg, 96, "refused: .mota hw_id '%.32s' != this device '%s' (incompatible hardware)", want, hw_id);
          return false;
        }
      }
    }
    bool ok;
#if defined(NRF52_PLATFORM)
    ok = ota_apply_mota_nrf52(fetch_store.data(), fetch_store.staged_size(), allow, apply_st, msg);
#elif defined(ESP32_PLATFORM) && defined(OTA_FLASH_STORE)
    ok = ota_apply_detools_mota(fetch_store, allow, apply_st, msg);
#else
    ok = ota_apply_detools_mota(fetch_store.data(), fetch_store.staged_size(), allow, apply_st, msg);
#endif
    if (ok) apply_pending = true;
    return ok;
  }

  // Deferred apply-reboot: a verified `ota applydelta` approves the update but does NOT reboot inline,
  // so the CLI can first deliver the "verified; applying" reply (over LoRa it's the only way the
  // operator learns the apply started). The mesh loop then calls ota_reboot_to_apply() once that reply
  // has actually been transmitted. apply_at/apply_hard are mesh-clock deadlines the loop fills in.
  bool     apply_pending = false;
  uint32_t apply_at = 0;         // earliest reboot time (lets the reply get queued + start sending)
  uint32_t apply_hard = 0;       // hard cap, in case the TX queue never idles on a busy node

  // Bootloader OTA-apply capability (nRF52): can THIS device's bootloader apply a .mota? Read from flash
  // ONCE (the scan is ~40 KB) and cached in RAM. On other platforms present=false (apply is in-app).
  OtaBlCaps _bl_caps;
  bool      _bl_caps_read = false;
  const OtaBlCaps& bootloaderCaps() {
    if (!_bl_caps_read) { _bl_caps = ota_bootloader_caps(); _bl_caps_read = true; }
    return _bl_caps;
  }

  // --- discovery: the "what mOTAs are available around me" view ----------------------------------
  // The catalog (heard mOTAs) + the heard-sources table now live in OtaManager (built from beacons +
  // OTA_HAVE catalog replies, the two-tier discovery). `ota neighbors` renders manager.catalogRow();
  // `ota pull` acts on a mid. Here we only keep the fetch-session age stamp.
  uint32_t session_started_ms = 0;   // when the fetch session last left IDLE (for the age display)
  uint8_t  prev_fstate = OtaManager::IDLE;
  bool     folder_active = false;    // an external `.mota` folder is attached + being relayed

  // Attach/detach an external folder of `.mota` served by a host daemon over the seeder UART (the node
  // then advertises + relays them alongside its own fw). Only built when OTA_FOLDER_SERIAL is configured.
#if defined(OTA_FOLDER_SERIAL)
  bool attach_folder(char* msg, size_t cap) {
    static SerialMotaSource src(OTA_FOLDER_SERIAL_STREAM, 600);
#ifdef OTA_FOLDER_SERIAL_BEGIN
    OTA_FOLDER_SERIAL_STREAM.begin(OTA_FOLDER_SERIAL_BAUD);     // dedicated UART; console is already up
#endif
    manager.clear_sources();                                   // idempotent re-attach
    if (!manager.add_source(&src)) { strncpy(msg, "ERR no free source slot", cap); return false; }
    folder_active = true;
    snprintf(msg, cap, "OK folder attached (serial) — serving %u mOTA total (own fw + folder)",
             (unsigned)manager.servedCount());
    return true;
  }
#endif
  void detach_folder() { manager.clear_sources(); folder_active = false; }

  // ---- fast lane: move ONE direct seeder<->target transfer onto temporary radio settings ----
  // `ota pull <id> flash F,BW,SF,CR[,MIN]` (target) or `ota lane F,BW,SF,CR[,MIN]` (seeder) arms it; Mesh::loop
  // retunes once the CLI reply has been sent, and puts the radio back on its SAVED settings as soon as the
  // transfer finishes / fails / goes quiet, or at the timeout — whichever is first. A reboot always comes up
  // on the saved settings anyway, so a lane can never strand a node. While on the lane the OTA hop limit is
  // forced to 0 (direct only): relays on the main channel can't hear us, and re-flooding every DATA fragment
  // on a two-node link just doubles airtime and collides with the next fragment (half-duplex).
  struct Lane {
    enum Role : uint8_t { NONE = 0, FETCH = 1, SERVE = 2 };
    enum End  : uint8_t { E_NONE = 0, E_DONE, E_FAILED, E_STOPPED, E_IDLE, E_TIMEOUT, E_OFF, E_NORADIO };
    uint8_t  role = NONE;          // NONE = no lane armed
    bool     on_air = false;       // retuned to the lane settings
    float    freq = 0, bw = 0;
    uint8_t  sf = 0, cr = 0;
    uint16_t mins = 0;             // hard cap on time spent on the lane
    uint32_t arm_at = 0, arm_hard = 0;   // retune after arm_at once TX is idle (hard cap arm_hard)
    uint32_t on_at = 0, end_at = 0, last_rx = 0;
    bool     heard = false;        // any OTA packet received while on the lane
    bool     off_req = false;      // `ota lane off` while on air
    uint8_t  saved_hops = 0;
    bool     pull_pending = false; // FETCH: start the pull only AFTER retuning (its GET_MANIFEST goes out on the lane)
    uint8_t  pull_mid[4] = {0};
    uint32_t pull_target = 0;
    // last finished lane (for `ota lane`)
    uint8_t  last_end = E_NONE;
    uint32_t last_secs = 0;
    uint32_t direct_rx = 0;           // direct frames received this lane (fast-lane DATA)
    bool     autolane = false;        // started by the automatic handshake (OtaManager), not a CLI command
    bool     bye_sent = false;        // autolane fetch: DONE sent on the lane, leaving once it's out
    uint32_t bye_at = 0;
    uint8_t  bye_why = 0;
  } lane;
  bool lane_supported = false;     // set by Mesh::begin(): this firmware can retune its radio at runtime

  // ---- `ota sign`: sign an update manifest with this node's identity key (USB serial only) ----
  typedef void (*SignFn)(void* ctx, uint8_t* sig, const uint8_t* msg, int len);
  SignFn         sign_fn = nullptr;       // set by Mesh::begin() (LocalIdentity::sign)
  void*          sign_ctx = nullptr;
  const uint8_t* sign_pub = nullptr;      // this node's public key (32 B)
  uint8_t        sign_buf[MOTA_SIGNED_LEN];
  uint16_t       sign_len = 0;
  bool           cli_local = false;       // CommonCLI: the command being handled came over USB serial

  static bool parse_lane_spec(const char* s, float& f, float& bw, uint8_t& sf, uint8_t& cr, uint16_t& mins) {
    return ota_parse_lane_spec(s, f, bw, sf, cr, mins);
  }
  void arm_lane(uint8_t role, float f, float bw, uint8_t sf, uint8_t cr, uint16_t mins, uint32_t now) {
    lane.role = role; lane.on_air = false; lane.heard = false; lane.pull_pending = false; lane.off_req = false;
    lane.autolane = false; lane.bye_sent = false;
    lane.freq = f; lane.bw = bw; lane.sf = sf; lane.cr = cr; lane.mins = mins;
    lane.arm_at = now + 2000;       // let the CLI reply (often our only confirmation, over LoRa) go out first
    lane.arm_hard = now + 12000;    // ...but don't wait forever on a busy TX queue
  }

  void track_session(uint8_t fstate, uint32_t now) {            // stamp the session start (age display)
    if (fstate != prev_fstate) {
      if (prev_fstate == OtaManager::IDLE && fstate != OtaManager::IDLE) session_started_ms = now;
      prev_fstate = fstate;
    }
  }

  void begin(uint32_t target_id, OtaSend send, void* ctx, const char* hw = nullptr) {
    // Prefer the firmware's SELF-DESCRIBING EndF identity (docs §2) over the build-flag values the caller
    // passed — it's correct on any build (build.sh injection, bare IDE build, ...), so `ota ls`/`status`
    // and fetch-routing show the right hardware/role instead of 0 / "".
    SelfFwInfo _fi;
    if (ota_self_firmware(_fi) && _fi.valid) {
      if (_fi.target_id) target_id = _fi.target_id;
      if (_fi.hw_id[0]) hw = _fi.hw_id;
    }
    manager.begin(target_id, send, ctx);
    if (hw) { strncpy(hw_id, hw, sizeof(hw_id) - 1); hw_id[sizeof(hw_id) - 1] = 0; }
    // a node only fetches firmware it can apply: ESP32 A/B -> sequential, nRF52 single-slot -> in-place
#if defined(NRF52_PLATFORM)
    manager.set_apply_codec(CODEC_DETOOLS_INPLACE);
#elif defined(ESP32_PLATFORM)
    manager.set_apply_codec(CODEC_DETOOLS_SEQUENTIAL);   // preferred (streams straight to the slot)
    manager.set_apply_codec2(CODEC_DETOOLS_INPLACE);     // also accepted -> a single in-place .mota fits both
#endif
    manager.set_fetch_store(&fetch_store);
  }
};

OtaContext& ota_ctx();   // process-wide singleton

} // namespace ota
} // namespace mesh
