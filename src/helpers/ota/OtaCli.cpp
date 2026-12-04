#include "OtaCli.h"
#include "OtaContext.h"
#include "FolderMotaStore.h"   // `ota pull <#> folder` destination (set_mid on the connected folder store)
#include "OtaVerify.h"
#include "OtaSelf.h"
#include "OtaTargets.h"   // ota_target_env_name(): human-readable name for a target_id (no string on the wire)
#if defined(NRF52_PLATFORM)
  #include "OtaBlInfo.h"  // ota_bootloader_caps(): can this device's bootloader apply a .mota?
#endif
#include "Utils.h"
#include <stdio.h>
#include <string.h>
#include <strings.h>   // strncasecmp
#include <stdlib.h>
#include <Arduino.h>   // millis() for session-age display (device-only command surface)

namespace mesh {
namespace ota {

static uint32_t parse_u32(const char* s) {
  uint32_t n = 0;
  while (*s == ' ') s++;
  while (*s >= '0' && *s <= '9') n = n * 10 + (uint32_t)(*s++ - '0');
  return n;
}

static char fstate_char(OtaManager::FetchState s) {
  switch (s) {
    case OtaManager::IDLE: return 'I';
    case OtaManager::WANT_MANIFEST: return 'W';
    case OtaManager::WANT_LEAVES: return 'L';
    case OtaManager::FETCHING: return 'F';
    case OtaManager::COMPLETE: return 'C';
    case OtaManager::PAUSED: return 'P';
    default: return 'X';
  }
}

// For users, the only distinction that matters is full image vs. delta (which delta codec is internal).
static const char* codec_kind(uint8_t c) { return c == CODEC_FULL ? "full" : "delta"; }

// A plain-language word for the fetch state (shown in `ota status`).
static const char* state_word(OtaManager::FetchState s) {
  switch (s) {
    case OtaManager::IDLE:          return "idle";
    case OtaManager::WANT_MANIFEST: return "starting";
    case OtaManager::WANT_LEAVES:   return "validating seed";
    case OtaManager::FETCHING:      return "downloading";
    case OtaManager::COMPLETE:      return "ready to install";
    case OtaManager::FAILED:        return "failed";
    case OtaManager::PAUSED:        return "paused (folder link lost — reconnect to resume)";
    default:                        return "?";
  }
}

// A compact one-word fetch state for the dense `ota stats` line (state_word's phrases are too long).
static const char* state_short(OtaManager::FetchState s) {
  switch (s) {
    case OtaManager::WANT_MANIFEST: return "manifest";
    case OtaManager::WANT_LEAVES:   return "leaves";
    case OtaManager::FETCHING:      return "dl";
    case OtaManager::COMPLETE:      return "done";
    case OtaManager::FAILED:        return "failed";
    case OtaManager::PAUSED:        return "paused";
    default:                        return "idle";
  }
}

// Render the packed fw_version as "v1.2.3" (or "v1.2.3.4" when a prerelease byte is set).
static void ver_str(char* out, size_t cap, uint32_t v) {
  FwVersion fw = FwVersion::unpack(v);
  if (fw.prerelease) snprintf(out, cap, "v%u.%u.%u.%u", fw.major, fw.minor, fw.patch, fw.prerelease);
  else               snprintf(out, cap, "v%u.%u.%u", fw.major, fw.minor, fw.patch);
}

// Match the first word of `a` against any of the '|'-separated names (so commands have intuitive aliases
// and short forms); on a match, point `*rest` at the argument text. Keeps the dispatch table readable.
static bool is_cmd(const char* a, const char* names, const char** rest) {
  size_t tlen = 0; while (a[tlen] && a[tlen] != ' ') tlen++;
  for (const char* s = names; *s; ) {
    const char* d = s; while (*d && *d != '|') d++;
    if ((size_t)(d - s) == tlen && tlen && strncmp(a, s, tlen) == 0) {
      const char* r = a + tlen; while (*r == ' ') r++;
      if (rest) *rest = r;
      return true;
    }
    s = (*d == '|') ? d + 1 : d;
  }
  return false;
}

// The everyday OTA surface is BitTorrent-shaped: `ota` shows what you're holding (your running firmware
// as a full mOTA + your one fetch session), `ota neighbors` shows the mOTAs heard around you, `ota pull`
// starts fetching one, `ota drop` frees the session. The raw primitives (manual content load, low-level
// apply steps) live under `ota dev ...` so they don't clutter the everyday surface. Every reply fits one
// packet so it works as remote-admin over LoRa.
static bool handle_dev(const char* d, char* reply, OtaContext& c);

bool handle_ota_command(const char* command, char* reply, mesh::MainBoard& board) {
  const char* a = command + 3;
  if (*a != 0 && *a != ' ') return false;
  while (*a == ' ') a++;
  OtaContext& c = ota_ctx();
  const char* rest = a;

  // ---- raw / internal primitives, tucked under `ota dev ...` ----
  if (is_cmd(a, "dev", &rest)) {
    return handle_dev(rest, reply, c);
  }

  // ---- help: list the commands in plain words (aliases in parentheses) ----
  if (is_cmd(a, "help|?|h", &rest)) {
    snprintf(reply, 160,
      "OTA: status | stats | ls=find updates | get <#>=download | install | cancel | "
      "lane | autolane | announce | self | folder | config | key | sign. Try `ota ls`.");

  // ---- inventory dashboard: running fw (self), the one fetch session, serving state ----
  } else if (*a == 0 || is_cmd(a, "status|st", &rest)) {
    SelfFwInfo fi; bool s = ota_self_firmware(fi);
    char selfhx[9]; if (s && fi.valid) mesh::Utils::toHex(selfhx, fi.body_hash, 4); else strcpy(selfhx, "?");
    OtaManager::FetchState fs = c.manager.fetchState();
    char dl[80];
    if (c.install_msg[0] && !c.apply_pending && !c.install_req) {   // the last `ota install` was refused: say why
      snprintf(dl, sizeof dl, "install refused: %s", c.install_msg);
    } else if (fs == OtaManager::IDLE) {
      strcpy(dl, "no download");
    } else {
      char midhx[9]; mesh::Utils::toHex(midhx, c.manager.fetchManifestId(), 4);
      unsigned have = (unsigned)c.manager.blocksHave(), tot = (unsigned)c.manager.blocksTotal();
      unsigned pct = tot ? (unsigned)((uint64_t)have * 100 / tot) : 0;
      unsigned age = c.session_started_ms ? (unsigned)((millis() - c.session_started_ms) / 1000) : 0;
      const char* sw = (fs == OtaManager::FAILED && c.manager.failWhy() == OtaManager::FAIL_NOFIT)
                         ? "failed: too big for this board" : state_word(fs);
      if (c.manager.carrying())
        snprintf(dl, sizeof dl, "carrying %s for %08X (depth %u, erased in %us)", midhx,
                 (unsigned)c.manager.carryTarget(), (unsigned)c.manager.carryDepth(),
                 (unsigned)(c.manager.carryLeftMs() / 1000));
      else {
        int k = snprintf(dl, sizeof dl, "download: %s %u/%u (%u%%) id=%s %us", sw, have, tot, pct, midhx, age);
        // blocks that failed their hash check after being stored and were fetched again (a store that lost data)
        if (c.manager.badBlocks() && k > 0 && k < (int)sizeof dl - 12)
          snprintf(dl + k, sizeof dl - k, " bad:%u", (unsigned)c.manager.badBlocks());
      }
    }
    const char* hw = (c.hw_id[0]) ? c.hw_id : "?";
    const char* tenv = ota_target_env_name(c.manager.target());   // env name, or "?" if not in the table
    int n = snprintf(reply, 160, "OTA | this fw %s (%uK) hw=%s | %s | serving:%s (%u) | keys:%u | target:%08X (%s)",
             selfhx, (unsigned)((s ? fi.image_len : 0) / 1024), hw, dl,
             c.serving ? "on" : "off", (unsigned)c.manager.servedCount(),
             (unsigned)c.allow.count(), (unsigned)c.manager.target(), tenv ? tenv : "?");
#if defined(NRF52_PLATFORM)
    // nRF52 applies via the bootloader — show (cached) whether it can, so `ota get`/`install` won't surprise.
    // blrc = the bootloader's last in-place-apply code (diagnostic; 0xB8=success, see ota_delta.c).
    if (n < 146) n += snprintf(reply + n, 160 - n, " | bl:%s blrc:%02X",
                               c.bootloaderCaps().present ? "apply" : "NONE", ota_bootloader_last_rc());
#endif

  // ---- admin OTA stats: crypto identities (our fw's content-id + body_hash), serving set, live fetch,
  //      policy — one dense line. The remote-admin CLI path is admin-gated, so this is admin-only over the
  //      mesh (send it from the app's repeater command screen, or the WiFi/serial OTA console).
  } else if (is_cmd(a, "stats", &rest)) {
    // our running fw's merkle content-id (mid) comes from the self serve entry; the EndF body_hash (fw
    // identity, matched against a delta base) is separate — surface BOTH (only body_hash showed before).
    const OtaManager::ServeEntry* self = nullptr;
    for (uint8_t i = 0; i < c.manager.servedCount(); i++) {
      const OtaManager::ServeEntry* e = c.manager.servedEntry(i);
      if (e && e->is_self) { self = e; break; }
    }
    SelfFwInfo fi; bool sok = ota_self_firmware(fi);
    char midhx[9], bodyhx[9], verbuf[20], dighx[9];
    if (self)            mesh::Utils::toHex(midhx, self->mid, 4);        else strcpy(midhx, "?");
    if (sok && fi.valid) mesh::Utils::toHex(bodyhx, fi.body_hash, 4);    else strcpy(bodyhx, "?");
    if (self)            ver_str(verbuf, sizeof verbuf, self->fw_version); else strcpy(verbuf, "v?");
    uint8_t dig[4]; c.manager.servedDigest(dig); mesh::Utils::toHex(dighx, dig, 4);
    OtaManager::FetchState fs = c.manager.fetchState();
    char fbuf[72];
    if (fs == OtaManager::IDLE) {
      strcpy(fbuf, "fetch idle");
    } else {
      char fmid[9]; mesh::Utils::toHex(fmid, c.manager.fetchManifestId(), 4);
      unsigned have = (unsigned)c.manager.blocksHave(), tot = (unsigned)c.manager.blocksTotal();
      unsigned pct = tot ? (unsigned)((uint64_t)have * 100 / tot) : 0;
      unsigned age = c.session_started_ms ? (unsigned)((millis() - c.session_started_ms) / 1000) : 0;
      snprintf(fbuf, sizeof fbuf, "fetch %s %u/%u %u%% id=%s %us", state_short(fs), have, tot, pct, fmid, age);
    }
    uint8_t af = c.manager.autofetch();
    snprintf(reply, 160, "OTA | fw %s id=%s body=%s %ub %uK | serv %u dg=%s | %s | af=%s hops=%u",
             verbuf, midhx, bodyhx, (unsigned)(self ? self->have_count : 0),
             (unsigned)((sok ? fi.image_len : 0) / 1024), (unsigned)c.manager.servedCount(), dighx, fbuf,
             af == OtaManager::AUTOFETCH_ANY ? "any" : af == OtaManager::AUTOFETCH_SIGNED ? "signed" : "off",
             (unsigned)c.manager.max_hops());

  // ---- what's available around me (catalogued from beacons + OTA_HAVE), best/most-recent first ----
  } else if (is_cmd(a, "neighbors|nbrs|updates|ls|n", &rest)) {
    // Kick a fresh round of catalog queries (async — rows arrive over the next seconds); render what we
    // have now in plain words. The reply buffer is 160 B (serial / one LoRa packet for remote-admin), so
    // writes are bounded and extra rows collapse to "+N more".
    c.manager.queryAll();
    const int CAP = 160;
    int n = snprintf(reply, CAP, "Updates nearby (%u src) — `ota get <#>` to download:",
                     (unsigned)c.manager.sourceCount());
    OtaManager::FetchState fs = c.manager.fetchState();
    const uint8_t* cur = (fs != OtaManager::IDLE) ? c.manager.fetchManifestId() : nullptr;
    uint32_t myt = c.manager.target();   // effective target (EndF identity if present, else build flag)
    uint32_t now = millis(); int shown = 0, more = 0;
    for (uint8_t i = 0; i < c.manager.catalogCount(); i++) {
      const OtaManager::CatRow* h = c.manager.catalogRow(i);
      if (CAP - n < 48) { more++; continue; }
      bool on = cur && memcmp(cur, h->mid, 4) == 0;
      // Tag the active session by real fetch state (not always "downloading" — COMPLETE is ready).
      const char* tag = "";
      if (on) {
        if (fs == OtaManager::COMPLETE)      tag = " [ready]";
        else if (fs == OtaManager::PAUSED)   tag = " [paused]";
        else if (fs == OtaManager::FAILED)   tag = " [failed]";
        else                                 tag = " [downloading]";  // WANT_*/FETCHING
      }
      uint32_t age = (now - h->last_ms) / 1000; if (age > 99999) age = 99999;
      char ver[20]; ver_str(ver, sizeof ver, h->fw_version);
      // What is this update for? "yours" if same target (hw+role) as us; else the target's env name when we
      // know it (named locally from its 4-byte target_id — no string travels on the wire); else the raw
      // target_id hex (an env this build's OtaTargets.h table doesn't know) or '?' for an unset target.
      char hwbuf[16];
      const char* fit;
      const char* env = ota_target_env_name(h->target_id);
      if (myt && h->target_id == myt) fit = "yours";
      else if (env)                   fit = env;
      else if (h->target_id == 0)     fit = "?";
      else { snprintf(hwbuf, sizeof hwbuf, "hw %08X", (unsigned)h->target_id); fit = hwbuf; }
      n += snprintf(reply + n, CAP - n, "\n %d) %s %s [%s] %un %us%s", shown + 1, ver,
                    codec_kind(h->codec), fit, (unsigned)h->n_seeders, (unsigned)age, tag);
      shown++;
    }
    if (more && n < CAP) snprintf(reply + n, CAP - n, "\n +%d more", more);
    if (shown == 0) strcpy(reply, "No updates seen yet — re-run `ota ls` in a few seconds (just asked around).");

  // ---- start fetching a specific catalogued mOTA (by list index or manifest_id) ----
  } else if (is_cmd(a, "pull|get|download", &rest)) {
    const char* p = rest; while (*p == ' ') p++;
    // split into "<selector> [destination]": selector = #N / N (catalogue index) or mid hex; destination =
    // flash | folder (MANDATORY — `folder` captures the .mota onto the connected motatool folder as <mid>.mota).
    char selstr[24]; int i = 0;
    while (p[i] && p[i] != ' ' && i < (int)sizeof(selstr) - 1) { selstr[i] = p[i]; i++; }
    selstr[i] = 0;
    const char* dst = p + i; while (*dst == ' ') dst++;
    if (selstr[0] == 0) { strcpy(reply, "usage: ota pull <#> <flash|folder>   (see `ota ls`)"); return true; }
    // resolve the catalogue row (index or explicit manifest_id)
    const OtaManager::CatRow* sel = nullptr; uint8_t mid[4];
    bool isnum = (selstr[0] == '#');
    if (!isnum) { isnum = true; for (const char* x = selstr; *x; x++) if (*x < '0' || *x > '9') { isnum = false; break; } }
    // An 8-char selector is always a manifest id (a catalogue index is at most 2 digits), even if all digits.
    if (strlen(selstr) == 8 && selstr[0] != '#') isnum = false;
    if (isnum) {
      int idx = atoi(selstr[0] == '#' ? selstr + 1 : selstr);
      if (idx >= 1 && idx <= c.manager.catalogCount()) sel = c.manager.catalogRow((uint8_t)(idx - 1));
    } else if (mesh::Utils::fromHex(mid, 4, selstr)) {
      for (uint8_t k = 0; k < c.manager.catalogCount(); k++)
        if (memcmp(c.manager.catalogRow(k)->mid, mid, 4) == 0) { sel = c.manager.catalogRow(k); break; }
    }
    // Pull by ID without a catalogue row: an 8-hex manifest id the node has never heard advertised (e.g. the
    // seeder is already waiting on a fast lane). Our own target is assumed; the manifest's signature, hw_id,
    // codec and base_hash are still checked end-to-end, so a wrong id simply never matches anything.
    bool by_id = false; uint8_t idmid[4];
    if (!sel && !isnum && strlen(selstr) == 8 && mesh::Utils::fromHex(idmid, 4, selstr)) by_id = true;
    if (!sel && !by_id) {
      strcpy(reply, "ERR no such update (use a number from `ota ls`, or the 8-hex id from `motatool inspect`)");
      return true;
    }
    // destination is MANDATORY: with none given, show the choices (flash always; folder iff a link is up).
    if (*dst == 0) {
      if (c.folder_dest)
        snprintf(reply, 160, "choose a destination: `ota pull %s flash` | `ota pull %s folder`  (folder: %s)",
                 selstr, selstr, c.folder_dest_info);
      else
        snprintf(reply, 160, "choose a destination: `ota pull %s flash`  (folder: none connected — motatool serve)",
                 selstr);
      return true;
    }
    if (c.apply_pending) { strcpy(reply, "ERR busy applying"); return true; }
    // optional 3rd token: `folder validate` -> leaf-diff warm-start against a seed motatool staged (capture only),
    // or (flash) a fast-lane radio spec F,BW,SF,CR[,MIN]: retune, fetch on the lane, come home when done.
    bool validate = false;
    const char* third = dst; while (*third && *third != ' ') third++; while (*third == ' ') third++;
    if (strncasecmp(third, "validate", 8) == 0) validate = true;
    bool use_lane = false; float lf = 0, lbw = 0; uint8_t lsf = 0, lcr = 0; uint16_t lmin = 0;
    if (*third && !validate) {
      if (strncasecmp(dst, "flash", 5) != 0) { strcpy(reply, "ERR radio settings only with `flash`"); return true; }
      if (!OtaContext::parse_lane_spec(third, lf, lbw, lsf, lcr, lmin)) {
        strcpy(reply, "ERR radio: F,BW,SF,CR[,MIN]  e.g. 915.5,500,7,5,20  (BW 7-500, SF 5-12, CR 5-8, MIN 1-120)");
        return true;
      }
      if (!c.lane_supported) { strcpy(reply, "ERR this firmware can't retune for OTA (repeater only)"); return true; }
      if (c.lane.role != OtaContext::Lane::NONE) { strcpy(reply, "ERR a lane is already active (`ota lane off`)"); return true; }
      use_lane = true;
    }
    // Lane-only firmware: a transfer never runs on the home channel. Without radio settings the pull only
    // makes sense while this node is already on a lane.
    if (!use_lane && c.manager.lane_only() && !(c.lane.role != OtaContext::Lane::NONE && c.lane.on_air)) {
      snprintf(reply, 160, "ERR transfers run on a lane only: ota pull %s flash F,BW,SF,CR[,MIN]  e.g. 915.5,500,5,5,20",
               selstr);
      return true;
    }
#if defined(NRF52_PLATFORM)
    // Check the bootloader BEFORE fetching: without the OTA-apply marker the install is refused anyway, after
    // the whole transfer has crossed the mesh.
    if (strncasecmp(dst, "flash", 5) == 0 && !c.bootloaderCaps().present) {
      strcpy(reply, "ERR this bootloader can't install OTA updates — update the bootloader first (no download started)");
      return true;
    }
#endif
    uint8_t selmid[4]; uint32_t seltgt;
    if (sel) { seltgt = sel->target_id; memcpy(selmid, sel->mid, 4); }   // sel may move on reset
    else     { seltgt = c.manager.target(); memcpy(selmid, idmid, 4); }
    OtaStore* store; const char* dname;
    if (strncasecmp(dst, "flash", 5) == 0) {
      store = &c.fetch_store; c.fetch_store.clear(); dname = "flash"; validate = false;   // seed lives in the folder
    } else if (strncasecmp(dst, "folder", 6) == 0) {
      if (!c.folder_dest) { strcpy(reply, "ERR no folder connected (run motatool serve --tcp/--serial)"); return true; }
      c.folder_dest->set_mid(selmid); store = c.folder_dest; dname = validate ? "folder+validate" : "folder";
    } else if (dst[0] >= '0' && dst[0] <= '9' && strchr(dst, ',')) {   // `ota pull <id> 915.5,500,5,5,20`
      snprintf(reply, 160, "ERR add `flash` before the radio settings: ota pull %s flash %.40s", selstr, dst);
      return true;
    } else { strcpy(reply, "ERR destination must be `flash` or `folder`"); return true; }
    c.manager.reset_session();
    c.manager.set_fetch_store(store);                        // stage this pull to the chosen destination
    char midhx[9]; mesh::Utils::toHex(midhx, selmid, 4);
    if (use_lane) {   // defer the pull until we're ON the lane, so even the first GET_MANIFEST goes out there
      c.arm_lane(OtaContext::Lane::FETCH, lf, lbw, lsf, lcr, lmin, millis());
      memcpy(c.lane.pull_mid, selmid, 4); c.lane.pull_target = seltgt; c.lane.pull_pending = true;
      char fbuf[16]; snprintf(fbuf, sizeof fbuf, "%.3f", lf);
      snprintf(reply, 160, "OK id=%s: moving to %s/%.1f/SF%u/CR%u in 2s; back when done or %umin. `ota status` after.",
               midhx, fbuf, lbw, (unsigned)lsf, (unsigned)lcr, (unsigned)lmin);
    } else {
      c.manager.pull(selmid, seltgt, validate);              // sets want + begins the manifest fetch now
      snprintf(reply, 160, "OK pulling mid=%s -> %s (low priority)%s", midhx, dname,
               by_id ? " — by id, not in `ota ls`" : "");
    }

  // ---- `ota sign`: the desk radio signs an update manifest with its own key (private key never leaves it).
  //      key = print our public key (what repeaters must trust); begin/add <hex>/end = sign 129 bytes, USB only.
  } else if (is_cmd(a, "sign", &rest)) {
    if (!c.sign_fn || !c.sign_pub) { strcpy(reply, "ERR this firmware can't sign"); return true; }
    if (*rest == 0 || strcmp(rest, "key") == 0) {
      char hx[65]; mesh::Utils::toHex(hx, c.sign_pub, 32);
      snprintf(reply, 160, "signkey %s", hx);
      return true;
    }
    if (!c.cli_local) { strcpy(reply, "ERR signing only over USB, on the radio itself"); return true; }
    if (strcmp(rest, "begin") == 0) {
      c.sign_len = 0; strcpy(reply, "OK send the manifest with `ota sign add <hex>`");
    } else if (strncmp(rest, "add ", 4) == 0) {
      const char* h = rest + 4;
      size_t hl = strlen(h);
      while (hl && (h[hl - 1] == ' ' || h[hl - 1] == '\r')) hl--;
      size_t nb = hl / 2;
      if (hl == 0 || (hl & 1) || nb > 64 || c.sign_len + nb > MOTA_SIGNED_LEN) {
        c.sign_len = 0; strcpy(reply, "ERR bad chunk (even hex, <= 64 bytes, 129 total) - start again"); return true;
      }
      char tmp[129]; memcpy(tmp, h, hl); tmp[hl] = 0;
      if (!mesh::Utils::fromHex(c.sign_buf + c.sign_len, (int)nb, tmp)) {
        c.sign_len = 0; strcpy(reply, "ERR not hex - start again"); return true;
      }
      c.sign_len += (uint16_t)nb;
      sprintf(reply, "OK %u/%u", (unsigned)c.sign_len, (unsigned)MOTA_SIGNED_LEN);
    } else if (strcmp(rest, "end") == 0) {
      const char* why = ota_sign_check(c.sign_buf, c.sign_len, c.sign_pub);
      if (why) { snprintf(reply, 160, "ERR won't sign: %s", why); c.sign_len = 0; return true; }
      uint8_t sig[64];
      c.sign_fn(c.sign_ctx, sig, c.sign_buf, (int)c.sign_len);
      c.sign_len = 0;
      char hx[129]; mesh::Utils::toHex(hx, sig, 64);
      snprintf(reply, 160, "sig %s", hx);
    } else {
      strcpy(reply, "ERR usage: ota sign [key] | begin | add <hex> | end");
    }

  // ---- automatic fast lane: settings + what it's doing now (`ota autolane`, `ota autolane lanes`) ----
  } else if (is_cmd(a, "autolane|al", &rest)) {
    OtaManager& m = c.manager;
    if (strcmp(rest, "bye") == 0) {                   // goodbye (LANE_DONE) diagnostics
      static const char* const WHY[] = {"-", "not serving", "other peer", "other id"};
      snprintf(reply, 160, "bye: sent %u skip %u wait %ums cap %u | DONE rx %u ok %u miss %s | floods %u | serve ends: bye %u quiet %u"
               " | adv tx %u rx %u reoffer %u",
               (unsigned)m.bye_tx, (unsigned)m.bye_skip, (unsigned)c.bye_wait_ms, (unsigned)c.bye_capped,
               (unsigned)m.done_rx, (unsigned)m.done_ok, WHY[m.done_why < 4 ? m.done_why : 0], (unsigned)c.lane_flood_rx,
               (unsigned)c.serve_end_bye, (unsigned)c.serve_end_quiet,
               (unsigned)m.adv_tx, (unsigned)m.adv_rx, (unsigned)m.reoffer_tx);
    } else if (strcmp(rest, "lanes") != 0) {
      static const char* const ST[] = {"idle", "asking", "waiting", "on lane"};
      static const char* const RS[] = {"", "busy", "window", "no shared lane", "doesn't have it", "autolane off",
                                       "lane nearby", "unfinished"};
      char win[24];
      if (m.laneWindowOn()) snprintf(win, sizeof win, "%02u-%02u UTC%+d %s", (unsigned)m.laneWindowStart(),
                                     (unsigned)m.laneWindowEnd(), (int)m.laneWindowUtc(), m.laneWindowOpen() ? "open" : "shut");
      else strcpy(win, "any time");
      int n = snprintf(reply, 160, "autolane %s | lanes:%u | %s | ", m.autolane() ? "on" : "off",
                       (unsigned)m.laneCount(), win);
      uint8_t st = m.alState();
      if (m.alServing()) {
        n += snprintf(reply + n, 160 - n, "serving a neighbour");
      } else if (st == OtaManager::AL_IDLE) {
        n += snprintf(reply + n, 160 - n, "idle");
      } else {
        char peer[9], mid[9];
        mesh::Utils::toHex(peer, m.alPeer(), 4); mesh::Utils::toHex(mid, m.alMid(), 4);
        n += snprintf(reply + n, 160 - n, "%s %s from %s", ST[st < 4 ? st : 0], mid, peer);
      }
      uint8_t r = m.alLastReason();
      if (r && r < 8 && n < 130) n += snprintf(reply + n, 160 - n, " (%s)", RS[r]);
      // Waiting out a neighbour's lane (or a busy holder): we try again as soon as that lane ends, so the
      // time left is only the longest it can take.
      bool early = st == OtaManager::AL_WAIT && (r == LANE_R_NEARBY || r == LANE_R_BUSY);
      if (m.alNextInMs() && n < 136) n += snprintf(reply + n, 160 - n, early ? " up to %us" : " %us",
                                                   (unsigned)(m.alNextInMs() / 1000));
      if (m.alHeld() && n < 135) n += snprintf(reply + n, 160 - n, " | hold %us", (unsigned)(m.alHoldLeftMs() / 1000));
      if (n < 125) n += snprintf(reply + n, 160 - n, " | done:%u served:%u", (unsigned)m.lanesFetched(), (unsigned)m.lanesServed());
      if (m.laneQueueLen() && n < 150) snprintf(reply + n, 160 - n, " q:%u", (unsigned)m.laneQueueLen());
    } else {                                          // `ota autolane lanes`: the approved list
      int n = snprintf(reply, 160, "lanes:");
      for (uint8_t i = 0; i < m.laneCount() && n < 120; i++) {
        const LaneSpec* l = m.laneAt(i);
        n += snprintf(reply + n, 160 - n, " %u.%03u/%g/SF%u/CR%u/%um", (unsigned)(l->f_khz / 1000), (unsigned)(l->f_khz % 1000),
                      (double)lane_bw(*l), (unsigned)l->sf, (unsigned)l->cr, (unsigned)l->mins);
      }
      if (m.laneCount() == 0) strcpy(reply, "no lanes approved (ota config lanes F,BW,SF,CR[,MIN][;...])");
    }

  // ---- fast lane (seeder side, or status): `ota lane F,BW,SF,CR[,MIN]` | `ota lane off` | `ota lane` ----
  } else if (is_cmd(a, "lane", &rest)) {
    typedef OtaContext::Lane LN;
    LN& L = c.lane;
    static const char* const ENDS[] = {"-", "done", "failed", "stopped", "quiet", "timeout", "off", "no-radio"};
    if (*rest == 0) {
      char fbuf[16]; snprintf(fbuf, sizeof fbuf, "%.3f", L.freq);
      if (L.role == LN::NONE) {
        snprintf(reply, 160, "lane: off | last: %s %us | retries:%u | direct:%u%s",
                 ENDS[L.last_end < 8 ? L.last_end : 0], (unsigned)L.last_secs, (unsigned)c.manager.stallRetries(),
                 (unsigned)L.direct_rx, c.manager.directFellBack() ? " (seeder sent packets)" : "");
      } else {
        unsigned left = L.on_air ? (unsigned)((int32_t)(L.end_at - millis()) / 1000) : 0;
        snprintf(reply, 160, "lane: %s %s %s/%.1f/SF%u/CR%u | %us left | heard:%s | retries:%u | direct:%u%s",
                 L.role == LN::FETCH ? "fetch" : "serve", L.on_air ? "ON" : "arming", fbuf, L.bw,
                 (unsigned)L.sf, (unsigned)L.cr, left, L.heard ? "yes" : "no", (unsigned)c.manager.stallRetries(),
                 (unsigned)L.direct_rx, c.manager.directFellBack() ? " (seeder sent packets)" : "");
      }
    } else if (strcmp(rest, "off") == 0) {
      if (L.role == LN::NONE) { strcpy(reply, "lane: already off"); return true; }
      L.pull_pending = false;
      if (L.on_air) L.off_req = true;   // Mesh::loop restores the radio on its next pass
      else { L.role = LN::NONE; L.last_end = LN::E_OFF; L.last_secs = 0; }
      strcpy(reply, "OK lane ending — radio back to saved settings");
    } else {
      float f, bw; uint8_t sf, cr; uint16_t mins;
      if (!OtaContext::parse_lane_spec(rest, f, bw, sf, cr, mins)) {
        strcpy(reply, "ERR usage: ota lane F,BW,SF,CR[,MIN] | off   e.g. ota lane 915.5,500,7,5,20");
        return true;
      }
      if (!c.lane_supported) { strcpy(reply, "ERR this firmware can't retune for OTA (repeater only)"); return true; }
      if (L.role != LN::NONE) { strcpy(reply, "ERR a lane is already active (`ota lane off`)"); return true; }
      c.arm_lane(LN::SERVE, f, bw, sf, cr, mins, millis());
      char fbuf[16]; snprintf(fbuf, sizeof fbuf, "%.3f", f);
      snprintf(reply, 160, "OK serving on %s/%.1f/SF%u/CR%u in 2s for up to %umin (home 2min after last request)",
               fbuf, bw, (unsigned)sf, (unsigned)cr, (unsigned)mins);
    }

  // ---- discard the current session (e.g. a stalled old fetch) to free the slot ----
  } else if (is_cmd(a, "drop|cancel|stop", &rest)) {
    OtaManager::FetchState fs = c.manager.fetchState();
    char midhx[9]; strcpy(midhx, "-");
    if (fs != OtaManager::IDLE) mesh::Utils::toHex(midhx, c.manager.fetchManifestId(), 4);
    c.manager.reset_session(); c.manager.want(0); c.manager.want_mid(nullptr);
    c.manager.set_fetch_store(&c.fetch_store);   // revert to the default flash store (a folder pull switched it)
    c.fetch_store.discard(); c.serving = false; c.serve_expected = 0; c.session_started_ms = 0;   // erase the stored copy too
    snprintf(reply, 160, "OK dropped session (was %c mid=%s); stored copy erased, slot free for a new pull", fstate_char(fs), midhx);

  // ---- broadcast our tiny beacon so peers discover us. If not already serving, set up flash-backed
  //      self-serve first (so we're a real, fetchable source of our own running firmware). ----
  } else if (is_cmd(a, "announce|adv", &rest)) {
    if (!c.serving) c.serving = ota_serve_self(c, 0);
    c.manager.announce();
    sprintf(reply, "OK beacon sent (serving=%s)", c.serving ? "self fw" : "nothing");

  // ---- running firmware identity (compare against a delta's base_hash) ----
  } else if (is_cmd(a, "self|id", &rest)) {
    SelfFwInfo fi;
    if (!ota_self_firmware(fi) || !fi.valid) { strcpy(reply, "ERR no EndF (firmware lacks the trailer?)"); return true; }
    char hx[17]; mesh::Utils::toHex(hx, fi.body_hash, 8);
    int n = snprintf(reply, 160, "self body=%u image=%u base_hash=%s", (unsigned)fi.body_len, (unsigned)fi.image_len, hx);
#if defined(NRF52_PLATFORM)
    // nRF52 applies via the bootloader, so surface whether THIS device's bootloader can (delta install gate)
    const OtaBlCaps& bl = c.bootloaderCaps();   // cached (flash scanned once)
    if (bl.present) snprintf(reply + n, 160 - n, " | bootloader: apply OK (abi=%u codecs=0x%x)", bl.apply_abi, bl.codec_mask);
    else            snprintf(reply + n, 160 - n, " | bootloader: NO mota-apply support (delta install will refuse)");
#endif

  } else if (is_cmd(a, "install|apply|applydelta", &rest)) {
    // Apply the fetched update. Destructive (reflashes + reboots) and GATED, not interactive (no "type
    // yes" round-trip — unreliable over LoRa): refuse unless the fetch is COMPLETE, then the apply path
    // validates in order (payload hash -> built-for-this-firmware -> signature/trust) and returns the
    // FIRST failing gate, so the operator knows exactly why it refused; it proceeds only if all pass.
    // After a reboot a finished download is still in flash but not loaded (Mesh.cpp doesn't adopt a complete
    // container at boot): pick it up here. Safe — apply_fetched still checks payload, base and signature.
    // The checks + approval run from the mesh loop, NOT here: over remote admin this handler sits deep in the
    // radio receive chain and the Ed25519 verify on top of it overflowed the nRF52 loop stack (node hung).
    // So queue it and reply at once; the loop verifies, approves, and reboots once this reply has been sent.
    // A refusal is kept in install_msg and shown by `ota status`.
    if (c.apply_pending) {
      strcpy(reply, "OK already installing: rebooting into the bootloader once replies are sent");
    } else if (c.manager.fetchState() != OtaManager::IDLE && c.manager.fetchState() != OtaManager::COMPLETE) {
      sprintf(reply, "ERR download not finished (fetch=%c %u/%u)", fstate_char(c.manager.fetchState()),
              (unsigned)c.manager.blocksHave(), (unsigned)c.manager.blocksTotal());
    } else {
      c.install_msg[0] = 0;
      c.install_req = true;
      strcpy(reply, "OK install queued: checking now; reboots to install in a few s if it passes, else `ota status` says why");
    }

  // ---- external folder relay: advertise + serve `.mota` from a host daemon over the seeder UART, so the
  //      node hosts MANY images (any architecture) it doesn't hold in flash. Trustless (fetchers verify). --
  } else if (is_cmd(a, "folder|fold", &rest)) {
    const char* p = rest;
    if (strncmp(p, "on", 2) == 0) {
#if defined(OTA_FOLDER_SERIAL)
      if (!c.serving) c.serving = ota_serve_self(c, 0);   // keep serving our own fw alongside the folder
      char m2[120]; c.attach_folder(m2, sizeof(m2)); c.manager.announce();
      strncpy(reply, m2, 159); reply[159] = 0;
#else
      strcpy(reply, "ERR not built with OTA_FOLDER_SERIAL (set the seeder UART in platformio.ini)");
#endif
    } else if (strncmp(p, "off", 3) == 0) {
      c.detach_folder(); c.manager.announce();
      strcpy(reply, "OK folder detached (still serving own fw)");
    } else {                                              // status + list served entries (* = our own fw)
      int n = snprintf(reply, 159, "folder=%s serving=%u:", c.folder_active ? "on" : "off",
                       (unsigned)c.manager.servedCount());
      for (uint8_t i = 0; i < c.manager.servedCount() && n < 148; i++) {
        const OtaManager::ServeEntry* e = c.manager.servedEntry(i);
        if (!e) break;
        char midhx[9]; mesh::Utils::toHex(midhx, e->mid, 4);
        n += snprintf(reply + n, 159 - n, " %s%s/%08X", e->is_self ? "*" : "", midhx, (unsigned)e->target_id);
      }
    }

  // ---- policy config (persisted via NodePrefs). conservative defaults: autofetch/autoinstall off ----
  } else if (is_cmd(a, "config|cfg|set", &rest)) {
    const char* p = rest;
    if (strncmp(p, "autofetch ", 10) == 0) {
      const char* v = p + 10;
      uint8_t pol = strncmp(v, "any", 3) == 0    ? OtaManager::AUTOFETCH_ANY
                  : strncmp(v, "signed", 6) == 0 ? OtaManager::AUTOFETCH_SIGNED
                  : strncmp(v, "off", 3) == 0    ? OtaManager::AUTOFETCH_OFF : 0xFF;
      if (pol == 0xFF) { strcpy(reply, "ERR usage: ota config autofetch <off|any|signed>"); return true; }
      c.manager.set_autofetch(pol); c.config_dirty = true; strcpy(reply, "OK autofetch updated (saved)");
    } else if (strncmp(p, "autoinstall ", 12) == 0) {
      const char* v = p + 12;
      uint8_t pol = strncmp(v, "trusted", 7) == 0 ? OtaContext::AUTOINSTALL_TRUSTED
                  : strncmp(v, "off", 3) == 0     ? OtaContext::AUTOINSTALL_OFF : 0xFF;
      if (pol == 0xFF) { strcpy(reply, "ERR usage: ota config autoinstall <off|trusted>"); return true; }
      c.autoinstall = pol; c.config_dirty = true; strcpy(reply, "OK autoinstall updated (saved)");
    } else if (strncmp(p, "checkpoint ", 11) == 0) {    // resume checkpoint cadence (blocks; 0=never)
      long n = atol(p + 11);
      if (n < 0 || n > 4096) { strcpy(reply, "ERR usage: ota config checkpoint <0..4096>  (blocks; 0=never)"); return true; }
      c.manager.set_checkpoint_blocks((uint16_t)n); c.config_dirty = true;
      sprintf(reply, "OK checkpoint every %ld blocks (saved)%s", n, n == 0 ? " — periodic resume disabled" : "");
    } else if (strncmp(p, "advert ", 7) == 0) {         // beacon re-advertise cadence (minutes; 0=disable)
      long m = atol(p + 7);
      if (m < 0 || m > 10080) { strcpy(reply, "ERR usage: ota config advert <0..10080>  (minutes; 0=disable)"); return true; }
      c.manager.set_advert_mins((uint16_t)m); c.config_dirty = true;
      sprintf(reply, "OK re-advertise every %ld min (saved)%s", m, m == 0 ? " — periodic advert disabled" : "");
    } else if (strncmp(p, "hops ", 5) == 0) {           // OTA flood reach in hops (0 = direct only)
      long h = atol(p + 5);
      if (h < 0 || h > 8) { strcpy(reply, "ERR usage: ota config hops <0..8>  (hops; 0 = direct only)"); return true; }
      if (c.lane.on_air) c.lane.saved_hops = (uint8_t)h;   // lane holds hops at 0; apply when it ends
      else c.manager.set_max_hops((uint8_t)h);
      c.config_dirty = true;
      sprintf(reply, "OK OTA reach = %ld hop%s (saved)%s", h, h == 1 ? "" : "s", h == 0 ? " — direct only" : "");
    } else if (strncmp(p, "autolane ", 9) == 0) {       // automatic fast lane on/off
      const char* v = p + 9;
      bool on = strncmp(v, "on", 2) == 0;
      if (!on && strncmp(v, "off", 3) != 0) { strcpy(reply, "ERR usage: ota config autolane <on|off>"); return true; }
      if (on && !c.lane_supported) { strcpy(reply, "ERR this firmware can't retune for OTA (repeater only)"); return true; }
      c.manager.set_autolane(on); c.config_dirty = true;
      if (on && c.manager.laneCount() == 0)
        strcpy(reply, "OK autolane on (saved) — no lanes approved yet: ota config lanes F,BW,SF,CR[,MIN][;...]");
      else
        sprintf(reply, "OK autolane %s (saved)", on ? "on" : "off");
    } else if (strncmp(p, "lanes ", 6) == 0) {          // approved lanes for autolane (all-or-nothing)
      const char* v = p + 6;
      if (strncmp(v, "off", 3) == 0 || strncmp(v, "none", 4) == 0) {
        c.manager.set_lanes(nullptr, 0); c.config_dirty = true; strcpy(reply, "OK no lanes approved (saved)");
        return true;
      }
      LaneSpec ls[OTA_MAX_LANES];
      int n = ota_parse_lane_list(v, ls, OTA_MAX_LANES);
      if (n < 1 || !c.manager.set_lanes(ls, (uint8_t)n)) {
        strcpy(reply, "ERR usage: ota config lanes F,BW,SF,CR[,MIN][;F,BW,SF,CR[,MIN]] (max 3) | off");
        return true;
      }
      c.config_dirty = true;
      sprintf(reply, "OK %d lane%s approved (saved)", n, n == 1 ? "" : "s");
    } else if (strncmp(p, "lanewin ", 8) == 0) {        // time window for AUTOMATIC lanes (local hours)
      const char* v = p + 8;
      if (strncmp(v, "off", 3) == 0) {
        c.manager.set_lane_window(false, 0, 0, 0); c.config_dirty = true;
        strcpy(reply, "OK lane window off: auto lanes any time (saved)");
        return true;
      }
      uint8_t a, b; int8_t o;
      if (!ota_parse_window(v, a, b, o)) {
        strcpy(reply, "ERR usage: ota config lanewin <start>-<end> [utc offset] | off   e.g. 2-5 -8");
        return true;
      }
      c.manager.set_lane_window(true, a, b, o); c.config_dirty = true;
      sprintf(reply, "OK auto lanes only %02u:00-%02u:00 UTC%+d (saved)%s", (unsigned)a, (unsigned)b, (int)o,
              c.manager.laneWindowOpen() ? " — open now" : " — closed now");
    } else {                                            // show current policy
      uint8_t af = c.manager.autofetch();
      sprintf(reply, "ota config: autofetch=%s autoinstall=%s checkpoint=%u advert=%umin hops=%u keys=%u  (persisted)",
              af == OtaManager::AUTOFETCH_ANY ? "any" : af == OtaManager::AUTOFETCH_SIGNED ? "signed" : "off",
              c.autoinstall == OtaContext::AUTOINSTALL_TRUSTED ? "trusted" : "off",
              (unsigned)c.manager.checkpoint_blocks(), (unsigned)c.manager.advert_mins(),
              (unsigned)(c.lane.on_air ? c.lane.saved_hops : c.manager.max_hops()),   // a lane holds hops at 0
              (unsigned)c.allow.count());
    }

  // ---- trusted signer allowlist (security config; persisted): `ota key add|rm <hex>` / `ota key` lists ----
  } else if (is_cmd(a, "key|keys", &rest)) {
    const char* p = rest;
    if (strncmp(p, "add ", 4) == 0) {
      uint8_t pub[32];
      if (mesh::Utils::fromHex(pub, 32, p + 4) && c.allow.add(pub)) { c.config_dirty = true; strcpy(reply, "OK key added (saved)"); }
      else strcpy(reply, "ERR key");
    } else if (strncmp(p, "rm ", 3) == 0 || strncmp(p, "remove ", 7) == 0) {
      uint8_t pub[32]; const char* h = p + (p[0] == 'r' && p[1] == 'm' ? 3 : 7);
      if (mesh::Utils::fromHex(pub, 32, h) && c.allow.remove(pub)) { c.config_dirty = true; strcpy(reply, "OK removed (saved)"); }
      else strcpy(reply, "ERR");
    } else {                                              // bare `ota key` (or `key list`) -> show them
      int n = snprintf(reply, 160, "trusted signer keys (%u):", (unsigned)c.allow.count());
      for (uint8_t i = 0; i < c.allow.count() && n < 140; i++) {
        char hx[17]; mesh::Utils::toHex(hx, c.allow.get(i), 8);
        n += snprintf(reply + n, 160 - n, " %s", hx);
      }
      if (c.allow.count() == 0) strcpy(reply, "no trusted signer keys yet (add one with `ota key add <hex>`)");
    }

  } else {
    strcpy(reply, "Unknown OTA command. Type `ota help`.");
  }
  return true;
}

// Raw / internal primitives (manual content load + low-level apply steps), under `ota dev ...`.
static bool handle_dev(const char* d, char* reply, OtaContext& c) {
  if (strncmp(d, "stage ", 6) == 0) {
    uint32_t sz = parse_u32(d + 6);
    if (sz == 0 || sz > OTA_SERVE_BUF_SIZE) { sprintf(reply, "ERR size 1..%u", OTA_SERVE_BUF_SIZE); }
    else { memset(c.serve_buf, 0xFF, sz); c.serve_expected = sz; c.serving = false;
           sprintf(reply, "OK stage %u bytes", (unsigned)sz); }

  } else if (strncmp(d, "recv ", 5) == 0) {
    const char* p = d + 5; uint32_t off = parse_u32(p);
    const char* hex = strchr(p, ' ');
    if (!hex) { strcpy(reply, "ERR usage: ota dev recv <off> <hex>"); return true; }
    hex++;
    int blen = (int)strlen(hex) / 2;
    uint8_t tmp[80];
    if (blen <= 0 || blen > (int)sizeof(tmp) || !mesh::Utils::fromHex(tmp, blen, hex)) strcpy(reply, "ERR hex");
    else if (off + blen > c.serve_expected) strcpy(reply, "ERR off>size (stage first)");
    else { memcpy(c.serve_buf + off, tmp, blen); sprintf(reply, "OK %d@%u", blen, (unsigned)off); }

  } else if (strncmp(d, "serve self", 10) == 0) {     // host our own running firmware, served from flash
    if (ota_serve_self(c, 0)) {
      c.serving = true;
      char midhx[9]; mesh::Utils::toHex(midhx, c.serve_self_manifest + 20, 4);
      uint32_t img = (uint32_t)c.serve_self_manifest[11] | ((uint32_t)c.serve_self_manifest[12] << 8)
                   | ((uint32_t)c.serve_self_manifest[13] << 16) | ((uint32_t)c.serve_self_manifest[14] << 24);
      sprintf(reply, "OK serving self fw mid=%s (%u B, flash-backed) — peers can pull it", midhx, (unsigned)img);
    } else strcpy(reply, "ERR serve self (no EndF / image too big / OOM)");
  } else if (strncmp(d, "serve", 5) == 0) {
    c.serving = c.manager.serve(c.serve_buf, c.serve_expected);
    if (!c.serving) { strcpy(reply, "ERR serve (bad .mota)"); return true; }
    VerifyResult r = ota_verify(c.serve_buf, c.serve_expected, c.allow);
    sprintf(reply, "OK serving | root=%d img=%d sig=%d trust=%d", r.root_ok, r.image_ok, r.sig_ok, r.trusted);

  } else if (strncmp(d, "resume", 6) == 0) {     // re-adopt a container already staged in flash (test/debug)
    bool ok = c.manager.resumeStaged(nullptr);
    sprintf(reply, "%s resume: sess=%c %u/%u", ok ? "OK" : "ERR", fstate_char(c.manager.fetchState()),
            (unsigned)c.manager.blocksHave(), (unsigned)c.manager.blocksTotal());

  } else if (strncmp(d, "announce", 8) == 0) {
    if (!c.serving) { strcpy(reply, "ERR not serving (ota dev serve first)"); return true; }
    c.manager.announce();
    strcpy(reply, "OK announced");

  } else if (strncmp(d, "verify", 6) == 0) {
    const uint8_t* buf; uint32_t len;
    if (c.manager.fetchState() == OtaManager::COMPLETE) { buf = c.fetch_store.data(); len = c.fetch_store.staged_size(); }
    else { buf = c.serve_buf; len = c.serve_expected; }
    if (len == 0 || !buf) { strcpy(reply, "ERR nothing to verify (flash-staged: applydelta verifies)"); return true; }
    VerifyResult r = ota_verify(buf, len, c.allow);
    sprintf(reply, "verify parsed=%d root=%d img=%d signed=%d sig=%d trust=%d | ok=%d auto=%d",
            r.parsed, r.root_ok, r.image_ok, r.is_signed, r.sig_ok, r.trusted, r.integrity_ok(), r.auto_appliable());

  } else if (strncmp(d, "want ", 5) == 0) {
    const char* p = d + 5; while (*p == ' ') p++;
    if (strncmp(p, "auto", 4) == 0) { c.manager.want(0); c.manager.want_mid(nullptr); strcpy(reply, "OK auto (own target only)"); }
    else { uint32_t t = (uint32_t)strtoul(p, nullptr, 16); c.manager.want(t); c.manager.want_mid(nullptr);
           sprintf(reply, "OK cross-target: will fetch %08X (you ensure HW compatible)", (unsigned)t); }

  } else if (strncmp(d, "apply", 5) == 0) {
    const char* sub = d + 5; while (*sub == ' ') sub++;
    if (strncmp(sub, "slot", 4) == 0) {
      uint32_t addr = 0, size = 0;
      if (ota_apply_slot_info(&addr, &size)) sprintf(reply, "inactive slot addr=0x%X size=%u", (unsigned)addr, (unsigned)size);
      else strcpy(reply, "ERR no A/B slot (apply unsupported on this build)");
    } else if (strncmp(sub, "manifest", 8) == 0) {
      if (ota_apply_set_manifest(c.serve_buf, c.serve_expected, c.allow, c.apply_st))
        sprintf(reply, "manifest ok img=%u sig=%d trust=%d", (unsigned)c.apply_st.image_size, c.apply_st.sig_ok, c.apply_st.trusted);
      else strcpy(reply, "ERR manifest parse / not full-image / unsupported");
    } else if (strncmp(sub, "verify", 6) == 0) {
      bool ok = ota_apply_verify_slot(c.apply_st);
      sprintf(reply, "slot image_hash %s (size=%u)", ok ? "MATCH" : "MISMATCH", (unsigned)c.apply_st.image_size);
    } else if (strncmp(sub, "commit", 6) == 0) {
      if (!c.apply_st.slot_ok) { strcpy(reply, "ERR run 'ota dev apply verify' first (slot must match)"); return true; }
      ota_apply_commit();                 // set boot partition + reboot; no return
      strcpy(reply, "ERR commit failed (no A/B slot?)");
    } else {
      strcpy(reply, "ERR ota dev apply (slot|manifest|verify|commit)");
    }

  } else if (strncmp(d, "clear", 5) == 0) {
    c.serve_expected = 0; c.serving = false; c.fetch_store.clear(); c.manager.reset_session();
    strcpy(reply, "OK cleared");

  } else {
    strcpy(reply, "ota dev: stage|recv|serve|announce|verify|want|apply slot|manifest|verify|commit|clear");
  }
  return true;
}

} // namespace ota
} // namespace mesh
