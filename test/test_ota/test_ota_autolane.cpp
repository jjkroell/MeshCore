// Automatic fast lane (autolane): the OTA_LANE handshake, the time window, one lane at a time, and hop-by-hop
// spread — driven by a small mesh simulator that models CHANNELS: a node on a lane only hears nodes on the same
// lane, and nodes on the home channel don't hear the lane. The lane driver below plays the part Mesh plays on a
// device (retune ~2 s after the handshake, start the fetch once on the lane, come home when the fetch ends or
// the lane goes quiet, beacon soon after completing).
#include <gtest/gtest.h>
#include <cstring>
#include <functional>
#include <memory>
#include <new>
#include <vector>

#include "helpers/ota/OtaStore.h"
#include "helpers/ota/OtaProtocol.h"
#include "helpers/ota/OtaManager.h"
#include "mota_vectors.h"

using namespace mesh::ota;

// ---------------- pure pieces ----------------

TEST(OtaAutolane, LaneMessageRoundTrip) {
  LaneMsg a;
  a.kind = LANE_OK;
  uint8_t to[4] = {1, 2, 3, 4}, from[4] = {5, 6, 7, 8}, mid[4] = {0xEB, 0x98, 0x2B, 0x22};
  memcpy(a.to, to, 4); memcpy(a.from, from, 4); memcpy(a.mid, mid, 4);
  a.lane = lane_spec_make(915.5f, 500, 5, 5, 20);
  a.reason = LANE_R_NONE;
  uint8_t b[64];
  uint16_t n = encode_lane(b, sizeof(b), a);
  ASSERT_EQ(n, 25);
  EXPECT_EQ(b[0], OTA_LANE);
  LaneMsg d;
  ASSERT_TRUE(decode_lane(b, n, d));
  EXPECT_EQ(d.kind, LANE_OK);
  EXPECT_EQ(0, memcmp(d.to, to, 4)); EXPECT_EQ(0, memcmp(d.from, from, 4)); EXPECT_EQ(0, memcmp(d.mid, mid, 4));
  EXPECT_EQ(d.lane.f_khz, 915500u); EXPECT_EQ(d.lane.bw10, 50000); EXPECT_EQ(d.lane.sf, 5); EXPECT_EQ(d.lane.mins, 20);
  EXPECT_FALSE(decode_lane(b, n - 1, d));                    // truncated
  b[1] = 9; EXPECT_FALSE(decode_lane(b, n, d));              // unknown kind
}

TEST(OtaAutolane, LaneListParsing) {
  LaneSpec l[OTA_MAX_LANES];
  ASSERT_EQ(ota_parse_lane_list("915.5,500,5,5,20; 920,500,7,5", l, OTA_MAX_LANES), 2);
  EXPECT_EQ(l[0].f_khz, 915500u); EXPECT_EQ(l[0].mins, 20);
  EXPECT_EQ(l[1].f_khz, 920000u); EXPECT_EQ(l[1].sf, 7); EXPECT_EQ(l[1].mins, 20);   // MIN defaults to 20
  EXPECT_EQ(ota_parse_lane_list("915.5,62.5,5,5", l, OTA_MAX_LANES), 1);
  EXPECT_EQ(l[0].bw10, 6250);
  EXPECT_TRUE(lane_valid(l[0]));
  EXPECT_EQ(ota_parse_lane_list("915.5,500,5,5;920,50,5,5", l, OTA_MAX_LANES), -1);   // bad BW: whole list refused
  EXPECT_EQ(ota_parse_lane_list("1,2;3,4;5,6;7,8", l, OTA_MAX_LANES), -1);
  EXPECT_EQ(ota_parse_lane_list("915,500,5,5;916,500,5,5;917,500,5,5;918,500,5,5", l, OTA_MAX_LANES), -1);  // > 3
  EXPECT_EQ(ota_parse_lane_list("", l, OTA_MAX_LANES), -1);
  // packed form survives a round trip
  uint8_t p[OTA_LANE_PACKED]; lane_pack(p, l[0]);
  LaneSpec u = lane_unpack(p);
  EXPECT_TRUE(lane_same(u, l[0])); EXPECT_EQ(u.mins, l[0].mins);
  LaneSpec bad = u; bad.bw10 = 5000; EXPECT_FALSE(lane_valid(bad));
}

TEST(OtaAutolane, TimeWindow) {
  const uint32_t T10UTC = 1795773600UL;                      // 2026-11-27 10:00:00 UTC
  uint8_t a, b; int8_t o;
  ASSERT_TRUE(ota_parse_window("2-5 -8", a, b, o)); EXPECT_EQ(a, 2); EXPECT_EQ(b, 5); EXPECT_EQ(o, -8);
  ASSERT_TRUE(ota_parse_window("23-4", a, b, o)); EXPECT_EQ(o, 0);
  EXPECT_FALSE(ota_parse_window("2", a, b, o));
  EXPECT_FALSE(ota_parse_window("2-25", a, b, o));
  EXPECT_FALSE(ota_parse_window("2-5 x", a, b, o));
  EXPECT_TRUE(ota_lane_window_open(0, false, 2, 5, 0));                     // window off: always
  EXPECT_FALSE(ota_lane_window_open(1000, true, 2, 5, -8));                 // clock never set: closed
  EXPECT_TRUE(ota_lane_window_open(T10UTC, true, 2, 5, -8));                // 10:00 UTC = 02:00 PST
  EXPECT_FALSE(ota_lane_window_open(T10UTC + 3 * 3600, true, 2, 5, -8));    // 05:00 PST: end is exclusive
  EXPECT_FALSE(ota_lane_window_open(T10UTC, true, 2, 5, 0));                // 10:00 UTC
  EXPECT_TRUE(ota_lane_window_open(T10UTC, true, 23, 11, 0));               // wraps midnight
  EXPECT_FALSE(ota_lane_window_open(T10UTC + 2 * 3600, true, 23, 11, 0));
  EXPECT_TRUE(ota_lane_window_open(T10UTC, true, 7, 7, 0));                 // start == end: all day
}

// ---------------- mesh simulator with channels ----------------

namespace {
const uint32_t WALL0 = 1795773600UL;                          // 10:00 UTC
const LaneSpec LANE_A = lane_spec_make(915.5f, 500, 5, 5, 20);
const LaneSpec LANE_B = lane_spec_make(920.0f, 500, 5, 5, 20);

struct LNode {
  int idx = 0;
  uint8_t id[4] = {0};
  OtaManager m;
  OtaStoreRam<8192> store;
  uint32_t ch = 0;                 // 0 = home channel, else the lane's f_khz
  // the "Mesh" side of a lane
  int pend_role = 0; LaneSpec pend{}; uint8_t pmid[4] = {0}; uint32_t ptarget = 0; uint32_t arm_at = 0;
  int role = 0; uint32_t on_at = 0, last_rx = 0; bool heard = false, bye = false;
  bool was_complete = false; uint32_t announce_at = 0;
  std::vector<uint32_t> lanes_used;
  std::vector<std::pair<uint32_t, uint32_t>> spans;   // [on lane, back home] times
};

struct QMsg { int from, to; std::vector<uint8_t> b; uint32_t ch; bool direct; };
std::vector<std::unique_ptr<LNode>> N;
std::vector<std::vector<int>> ADJ;
std::vector<std::vector<uint8_t>> HOPS;    // hop count a message from i is received with at j (default 0)
std::vector<QMsg> Q; size_t QH = 0;
uint32_t CLK = 0, WALL = WALL0;
int home_data = 0, lane_data = 0, max_on_lane = 0, invites = 0;
std::function<bool(const QMsg&)> DROP;

void enqueue(LNode* s, const uint8_t* msg, uint16_t len, bool direct) {
  if (len && msg[0] == OTA_DATA) { if (s->ch) lane_data++; else home_data++; }
  if (len > 1 && msg[0] == OTA_LANE && msg[1] == LANE_INVITE) invites++;
  for (int nb : ADJ[s->idx]) Q.push_back({s->idx, nb, std::vector<uint8_t>(msg, msg + len), s->ch, direct});
}
void send_fn(void* ctx, const uint8_t* msg, uint16_t len, bool) { enqueue((LNode*)ctx, msg, len, false); }
void direct_fn(void* ctx, const uint8_t* msg, uint16_t len, bool) { enqueue((LNode*)ctx, msg, len, true); }

bool starter(void* ctx, uint8_t role, const LaneSpec& l, const uint8_t* mid, uint32_t target) {
  LNode* s = (LNode*)ctx;
  if (s->role || s->pend_role) return false;
  s->pend_role = role; s->pend = l; memcpy(s->pmid, mid, 4); s->ptarget = target; s->arm_at = CLK + 2000;
  return true;
}

void lane_step(LNode& n) {
  if (n.pend_role && CLK >= n.arm_at) {          // retune
    n.role = n.pend_role; n.pend_role = 0;
    n.ch = n.pend.f_khz; n.on_at = CLK; n.last_rx = CLK; n.heard = false;
    n.lanes_used.push_back(n.ch);
    n.spans.push_back({CLK, 0});
    n.m.set_on_lane(true);
    if (n.role == OtaManager::LANE_ROLE_FETCH) { n.m.set_direct(true); n.m.set_clock(CLK); n.m.fetchNow(n.pmid, n.ptarget); }
  }
  if (n.role) {
    bool end;
    if (n.role == OtaManager::LANE_ROLE_FETCH) {
      auto fs = n.m.fetchState();
      bool fin = fs == OtaManager::COMPLETE || fs == OtaManager::FAILED || fs == OtaManager::IDLE
                 || CLK - n.last_rx > 60000 || (!n.heard && CLK - n.on_at > 30000);
      if (fin && !n.bye) { n.bye = true; n.m.set_clock(CLK); n.m.lane_bye(); return; }   // goodbye on the lane
      end = n.bye;
    } else {
      end = n.m.takeServePeerLeft() || (n.heard && CLK - n.last_rx > 15000) || (!n.heard && CLK - n.on_at > 30000);
    }
    if (end) {
      int r = n.role; n.role = 0; n.ch = 0; n.bye = false;
      if (!n.spans.empty()) n.spans.back().second = CLK;
      n.m.set_direct(false); n.m.set_clock(CLK);
      n.m.set_on_lane(false);
      if (r == OtaManager::LANE_ROLE_FETCH) n.m.lane_fetch_over();
      n.m.on_lane_end((uint8_t)r, n.m.fetchState() == OtaManager::COMPLETE);
    }
  }
  bool complete = n.m.fetchState() == OtaManager::COMPLETE;        // Mesh: beacon soon after completing
  if (complete && !n.was_complete) n.announce_at = CLK + 5000;
  n.was_complete = complete;
  if (n.announce_at && CLK >= n.announce_at && !n.role) { n.announce_at = 0; n.m.announce(); }
}

LNode* add_node(bool fetcher, bool autolane = true, std::vector<LaneSpec> lanes = {LANE_A}) {
  N.emplace_back(new LNode());
  LNode* n = N.back().get();
  n->idx = (int)N.size() - 1;
  n->id[0] = (uint8_t)(0x10 + n->idx); n->id[1] = 0xA1; n->id[2] = 0xB2; n->id[3] = 0xC3;
  n->m.begin(fetcher ? SIM_TARGET_ID : 0, send_fn, n);
  n->m.set_seeder_id(n->id);
  n->m.set_direct_sender(direct_fn);
  n->m.set_lane_starter(starter);
  n->m.set_fetch_store(&n->store);
  if (fetcher) n->m.set_autofetch(OtaManager::AUTOFETCH_ANY);
  n->m.set_lanes(lanes.data(), (uint8_t)lanes.size());
  n->m.set_autolane(autolane);
  return n;
}

void reset(std::vector<std::vector<int>> adj) {
  N.clear(); ADJ = adj; Q.clear(); QH = 0; CLK = 0; WALL = WALL0;
  HOPS.assign(adj.size(), std::vector<uint8_t>(adj.size(), 0));
  home_data = lane_data = max_on_lane = invites = 0; DROP = nullptr;
}

// Run until `done` or `max_ms` of simulated time. Deliver queued messages instantly; when the air is quiet,
// advance the clock 1 s and tick every node (loop + lane driver).
void run(uint32_t max_ms, std::function<bool()> done = nullptr) {
  uint32_t end = CLK + max_ms;
  long guard = 0;
  while (CLK < end && guard++ < 20000000L) {
    if (QH < Q.size()) {
      QMsg q = Q[QH++];
      if (QH > 4096) { Q.erase(Q.begin(), Q.begin() + (long)QH); QH = 0; }
      LNode* d = N[q.to].get();
      if (d->ch != q.ch) continue;                       // different channel: not heard
      if (DROP && DROP(q)) continue;
      if (d->role) { d->last_rx = CLK; d->heard = true; }
      d->m.set_clock(CLK); d->m.set_wallclock(WALL + CLK / 1000);
      d->m.set_rx_hops(HOPS[q.from][q.to]);
      d->m.on_message(q.b.data(), (uint16_t)q.b.size(), q.direct);
    } else {
      if (done && done()) return;
      CLK += 1000;
      int on_lane = 0;
      for (auto& n : N) {
        n->m.set_clock(CLK); n->m.set_wallclock(WALL + CLK / 1000);
        n->m.loop(); lane_step(*n);
        if (n->ch) on_lane++;
      }
      if (on_lane > max_on_lane) max_on_lane = on_lane;
    }
  }
}

bool has_update(LNode* n) {
  return n->m.fetchState() == OtaManager::COMPLETE && n->store.staged_size() == SIM_MOTA_2K_LEN
         && memcmp(n->store.data(), SIM_MOTA_2K, SIM_MOTA_2K_LEN) == 0;
}
}  // namespace

// A line A - B - C: the update reaches B over a lane with A, then C over a lane with B. No firmware data
// ever crosses the home channel, and C (which can't hear A) got it from B.
TEST(OtaAutolane, SpreadsHopByHopOnLanes) {
  reset({{1}, {0, 2}, {1}});
  LNode* a = add_node(false); LNode* b = add_node(true); LNode* c = add_node(true);
  ASSERT_TRUE(a->m.serve(SIM_MOTA_2K, SIM_MOTA_2K_LEN));
  a->m.announce();
  run(3600000, [&] { return has_update(b) && has_update(c) && !b->role && !c->role && !a->role; });
  EXPECT_TRUE(has_update(b));
  EXPECT_TRUE(has_update(c));
  EXPECT_EQ(home_data, 0) << "firmware data went over the home channel";
  EXPECT_GT(lane_data, 0);
  EXPECT_EQ(a->m.lanesServed(), 1); EXPECT_EQ(b->m.lanesFetched(), 1);
  EXPECT_EQ(b->m.lanesServed(), 1); EXPECT_EQ(c->m.lanesFetched(), 1);
  ASSERT_EQ(c->lanes_used.size(), 1u); EXPECT_EQ(c->lanes_used[0], LANE_A.f_khz);
  EXPECT_LE(max_on_lane, 2);
}

// A triangle: B and C both hear A (and each other) and both want the update. Only one pair is ever on a
// lane at once; both end up with it.
TEST(OtaAutolane, OneLaneAtATime) {
  reset({{1, 2}, {0, 2}, {0, 1}});
  LNode* a = add_node(false); LNode* b = add_node(true); LNode* c = add_node(true);
  ASSERT_TRUE(a->m.serve(SIM_MOTA_2K, SIM_MOTA_2K_LEN));
  a->m.announce();
  run(3600000, [&] { return has_update(b) && has_update(c) && !a->role && !b->role && !c->role; });
  EXPECT_TRUE(has_update(b));
  EXPECT_TRUE(has_update(c));
  EXPECT_EQ(max_on_lane, 2) << "more than one lane was active at the same time";
  EXPECT_EQ(home_data, 0);
  EXPECT_EQ(b->m.lanesFetched() + c->m.lanesFetched(), 2);
}

// Outside the window nobody asks for a lane (and nothing is fetched over the home channel either); once the
// window opens the transfer happens.
TEST(OtaAutolane, WaitsForTheTimeWindow) {
  reset({{1}, {0}});
  LNode* a = add_node(false); LNode* b = add_node(true);
  a->m.set_lane_window(true, 2, 5, -8); b->m.set_lane_window(true, 2, 5, -8);
  WALL = WALL0 + 4 * 3600;                                   // 14:00 UTC = 06:00 PST: closed
  ASSERT_TRUE(a->m.serve(SIM_MOTA_2K, SIM_MOTA_2K_LEN));
  a->m.announce();
  run(600000);
  EXPECT_EQ(b->m.alState(), OtaManager::AL_WAIT);
  EXPECT_EQ(b->m.alLastReason(), LANE_R_WINDOW);
  EXPECT_EQ(b->m.fetchState(), OtaManager::IDLE);
  EXPECT_EQ(home_data + lane_data, 0);
  EXPECT_EQ(a->m.lanesServed(), 0);
  WALL = WALL0 - CLK / 1000;                                 // now 10:00 UTC = 02:00 PST: open
  run(1800000, [&] { return has_update(b) && !b->role && !a->role; });
  EXPECT_TRUE(has_update(b));
  EXPECT_EQ(home_data, 0);
}

// The fetcher's first lane isn't on the holder's list: it's refused ("no shared lane") and the next one is
// tried. A node never retunes to a lane its own owner didn't approve.
TEST(OtaAutolane, TriesTheNextApprovedLane) {
  reset({{1}, {0}});
  LNode* a = add_node(false, true, {LANE_A});
  LNode* b = add_node(true, true, {LANE_B, LANE_A});
  ASSERT_TRUE(a->m.serve(SIM_MOTA_2K, SIM_MOTA_2K_LEN));
  a->m.announce();
  run(1800000, [&] { return has_update(b) && !b->role && !a->role; });
  EXPECT_TRUE(has_update(b));
  ASSERT_EQ(b->lanes_used.size(), 1u);
  EXPECT_EQ(b->lanes_used[0], LANE_A.f_khz);
  ASSERT_EQ(a->lanes_used.size(), 1u);
  EXPECT_EQ(a->lanes_used[0], LANE_A.f_khz);
}

// No lane in common (bench T9): nothing moves, and `ota autolane` says why - "no shared lane", not
// "autolane off" (the source's autolane IS on).
TEST(OtaAutolane, NoSharedLaneSaysSo) {
  reset({{1}, {0}});
  LNode* a = add_node(false, true, {LANE_A});
  LNode* b = add_node(true, true, {LANE_B});
  b->m.set_lane_only(true);
  ASSERT_TRUE(a->m.serve(SIM_MOTA_2K, SIM_MOTA_2K_LEN));
  a->m.announce();
  run(120000);
  EXPECT_FALSE(has_update(b));
  EXPECT_TRUE(a->lanes_used.empty() && b->lanes_used.empty());
  EXPECT_EQ(b->m.alState(), (uint8_t)OtaManager::AL_WAIT);
  EXPECT_EQ(b->m.alLastReason(), (uint8_t)LANE_R_NOLANE);
  run(3 * 3600000UL);                                      // hours later: still nothing, never on the air
  EXPECT_FALSE(has_update(b));
  EXPECT_TRUE(a->lanes_used.empty() && b->lanes_used.empty());
  EXPECT_EQ(home_data, 0);
}

// A neighbour with autolane off answers "off": fall back to the normal home-channel fetch at once.
TEST(OtaAutolane, FallsBackWhenNeighbourHasAutolaneOff) {
  reset({{1}, {0}});
  LNode* a = add_node(false, /*autolane*/ false);
  LNode* b = add_node(true);
  ASSERT_TRUE(a->m.serve(SIM_MOTA_2K, SIM_MOTA_2K_LEN));
  a->m.announce();
  run(1800000, [&] { return has_update(b); });
  EXPECT_TRUE(has_update(b));
  EXPECT_GT(home_data, 0);
  EXPECT_EQ(lane_data, 0);
  EXPECT_TRUE(a->lanes_used.empty());
}

// A neighbour that never answers lane requests at all (firmware without autolane): after several silent
// rounds, fetch from it normally.
TEST(OtaAutolane, FallsBackWhenNeighbourNeverAnswers) {
  reset({{1}, {0}});
  LNode* a = add_node(false); LNode* b = add_node(true);
  DROP = [](const QMsg& q) { return q.to == 0 && !q.b.empty() && q.b[0] == OTA_LANE; };   // A can't hear OTA_LANE
  ASSERT_TRUE(a->m.serve(SIM_MOTA_2K, SIM_MOTA_2K_LEN));
  a->m.announce();
  run(3 * 3600000, [&] { return has_update(b); });
  EXPECT_TRUE(has_update(b));
  EXPECT_GT(home_data, 0);
  EXPECT_TRUE(a->lanes_used.empty());
  EXPECT_GT(CLK, 10u * 60000u) << "fell back too early";
}

// The only holder is not a direct neighbour (its messages arrive relayed): autolane doesn't fetch from it
// and doesn't ask it — it waits for a neighbour to get the update.
TEST(OtaAutolane, IgnoresSourcesThatAreNotNeighbours) {
  reset({{1}, {0}});
  LNode* a = add_node(false); LNode* b = add_node(true);
  HOPS[0][1] = 1; HOPS[1][0] = 1;                            // everything between them is relayed
  ASSERT_TRUE(a->m.serve(SIM_MOTA_2K, SIM_MOTA_2K_LEN));
  a->m.announce();
  run(1800000);
  EXPECT_EQ(b->m.fetchState(), OtaManager::IDLE);
  EXPECT_EQ(b->m.alState(), OtaManager::AL_IDLE);
  EXPECT_EQ(home_data + lane_data, 0);
}

// Overhearing another pair's handshake holds a node off; their DONE releases it.
TEST(OtaAutolane, HoldOffUntilTheirDone) {
  reset({{1, 2}, {0, 2}, {0, 1}});
  LNode* a = add_node(false); LNode* b = add_node(true); LNode* c = add_node(false);
  ASSERT_TRUE(a->m.serve(SIM_MOTA_2K, SIM_MOTA_2K_LEN));
  a->m.announce();
  bool saw_hold = false;
  run(1800000, [&] { if (c->m.alHeld()) saw_hold = true; return has_update(b) && !a->role && !b->role; });
  EXPECT_TRUE(has_update(b));
  EXPECT_TRUE(saw_hold) << "C never held off while A and B were on their lane";
  run(5000);
  EXPECT_FALSE(c->m.alHeld()) << "C still holding after A and B said DONE";
}

// With autolane off nothing changes: a plain auto-fetch over the home channel, no handshake.
TEST(OtaAutolane, OffMeansTheOldBehaviour) {
  reset({{1}, {0}});
  LNode* a = add_node(false, false); LNode* b = add_node(true, false);
  ASSERT_TRUE(a->m.serve(SIM_MOTA_2K, SIM_MOTA_2K_LEN));
  a->m.announce();
  run(1800000, [&] { return has_update(b); });
  EXPECT_TRUE(has_update(b));
  EXPECT_GT(home_data, 0);
  EXPECT_EQ(b->m.alState(), OtaManager::AL_IDLE);
}

// The lane dies part-way (the link fades for 2 minutes): the fetcher gives up on that lane, goes home WITHOUT
// carrying on over the home channel, and finishes on a later lane, keeping the blocks it already had.
TEST(OtaAutolane, InterruptedLaneResumesOnTheNextOne) {
  reset({{1}, {0}});
  LNode* a = add_node(false); LNode* b = add_node(true);
  ASSERT_TRUE(a->m.serve(SIM_MOTA_2K, SIM_MOTA_2K_LEN));
  a->m.announce();
  uint32_t fade_from = 0;
  uint32_t had_at_fade = 0;
  DROP = [&](const QMsg& q) {
    if (q.ch == 0) return false;                              // only the lane fades
    if (!fade_from && b->m.blocksHave() >= 1) { fade_from = CLK; had_at_fade = b->m.blocksHave(); }
    return fade_from && CLK - fade_from < 120000;
  };
  run(3600000, [&] { return has_update(b) && !a->role && !b->role; });
  EXPECT_TRUE(has_update(b));
  EXPECT_GT(fade_from, 0u);
  EXPECT_GE(b->lanes_used.size(), 2u) << "should have needed a second lane";
  EXPECT_EQ(home_data, 0) << "the fetch crawled on over the home channel";
  EXPECT_LT(had_at_fade, b->m.blocksTotal());
  EXPECT_EQ(b->m.lanesFetched(), 1);
}

// A star: B, C and D can each hear only A, so they can't hold each other off and all ask A at once. A serves
// one and queues the other two; each time a lane ends A invites the next, so there is no long gap between
// lanes (without the queue, the losers sit out a 1-4 minute random back-off).
TEST(OtaAutolane, QueueInvitesTheNextNeighbour) {
  reset({{1, 2, 3}, {0}, {0}, {0}});
  LNode* a = add_node(false);
  LNode* b = add_node(true); LNode* c = add_node(true); LNode* d = add_node(true);
  ASSERT_TRUE(a->m.serve(SIM_MOTA_2K, SIM_MOTA_2K_LEN));
  a->m.announce();
  run(3600000, [&] { return has_update(b) && has_update(c) && has_update(d) && !a->role && !b->role && !c->role && !d->role; });
  EXPECT_TRUE(has_update(b)); EXPECT_TRUE(has_update(c)); EXPECT_TRUE(has_update(d));
  EXPECT_EQ(a->m.lanesServed(), 3);
  EXPECT_EQ(max_on_lane, 2);
  EXPECT_GE(invites, 2);
  EXPECT_EQ(a->m.laneQueueLen(), 0);
  ASSERT_EQ(a->spans.size(), 3u);
  for (size_t i = 1; i < a->spans.size(); i++) {
    uint32_t gap = a->spans[i].first - a->spans[i - 1].second;
    EXPECT_LT(gap, 10000u) << "gap of " << gap / 1000 << " s between lane " << i << " and " << i + 1;
  }
}

// The bench setup of 2026-11-28: desk radio D (autolane off) serves; repeater A pulls it by hand; repeater B
// (autolane on) hears D's beacon first. D answers B's lane request with "autolane off". B must not fall back
// to a slow home-channel fetch from D, nor keep waiting on D: once A has the update and beacons, B takes it
// from A over a lane.
TEST(OtaAutolane, DeskRadioSaysOffSoTakeItFromTheRepeaterThatHasIt) {
  reset({{1, 2}, {0, 2}, {0, 1}});
  LNode* d = add_node(false, /*autolane*/ false);
  LNode* a = add_node(true); LNode* b = add_node(true);
  a->m.want(SIM_TARGET_ID);                                  // A: `ota pull` by hand (no lane negotiation)
  ASSERT_TRUE(d->m.serve(SIM_MOTA_2K, SIM_MOTA_2K_LEN));
  d->m.announce();
  run(3600000, [&] { return has_update(a) && has_update(b) && !a->role && !b->role; });
  EXPECT_TRUE(has_update(a));
  EXPECT_TRUE(has_update(b));
  EXPECT_EQ(b->m.lanesFetched(), 1) << "B didn't get it over a lane";
  EXPECT_EQ(a->m.lanesServed(), 1) << "B didn't get it from A";
  EXPECT_TRUE(d->lanes_used.empty());
  EXPECT_LT(CLK, (uint32_t)OTA_AL_OFF_WAIT_MS) << "B sat out the whole no-lane wait instead of switching to A";
}

// Same, but the desk radio can't hear B at all while it's away on its own lane with A (here: it never hears
// lane requests). B's asks go unanswered; when A has the update B must switch to A instead of backing off
// and asking the desk radio again.
TEST(OtaAutolane, SourceAwayOnALaneSoTakeItFromTheRepeaterThatHasIt) {
  reset({{1, 2}, {0, 2}, {0, 1}});
  LNode* d = add_node(false); LNode* a = add_node(true); LNode* b = add_node(true);
  DROP = [](const QMsg& q) { return q.to == 0 && !q.b.empty() && q.b[0] == OTA_LANE; };   // D deaf to lane talk
  a->m.want(SIM_TARGET_ID);
  ASSERT_TRUE(d->m.serve(SIM_MOTA_2K, SIM_MOTA_2K_LEN));
  d->m.announce();
  run(3600000, [&] { return has_update(a) && has_update(b) && !a->role && !b->role; });
  EXPECT_TRUE(has_update(b));
  EXPECT_EQ(b->m.lanesFetched(), 1);
  EXPECT_EQ(a->m.lanesServed(), 1);
  EXPECT_LT(CLK, 5u * 60000u) << "B kept waiting on the silent source";
}

// Bench (2026-12-02): the desk radio stopped serving (autolane off) after a repeater had taken the update. A
// neighbour that heard both offers earlier, with autofetch off, is then switched on: its catalogue lists the
// desk first. The desk says "autolane off" - the neighbour must ask the repeater it already knows holds the
// update, not sit out the 10-min no-lane wait.
TEST(OtaAutolane, RefusedSoAskTheOtherSourceAlreadyInTheCatalogue) {
  reset({{1, 2}, {0, 2}, {0, 1}});
  LNode* d = add_node(false); LNode* a = add_node(true); LNode* c = add_node(true);
  a->m.set_lane_only(true); c->m.set_lane_only(true);
  c->m.set_autofetch(OtaManager::AUTOFETCH_OFF);
  ASSERT_TRUE(d->m.serve(SIM_MOTA_2K, SIM_MOTA_2K_LEN));
  d->m.announce();
  run(3600000, [&] { return has_update(a) && !a->role && !d->role; });
  ASSERT_TRUE(has_update(a));
  run(30000);                                                // A's "I have it" beacon reaches C
  d->m.set_autolane(false);
  c->m.set_autofetch(OtaManager::AUTOFETCH_ANY);
  uint32_t t0 = CLK;
  run(3600000, [&] { return has_update(c) && !c->role && !a->role; });
  EXPECT_TRUE(has_update(c));
  EXPECT_EQ(a->m.lanesServed(), 1) << "C didn't get it from A";
  EXPECT_LT(CLK - t0, (uint32_t)OTA_AL_OFF_WAIT_MS) << "C sat out the no-lane wait on the desk";
}

// Same, but C did fetch both lists (`ota ls`) before autofetch went on: the desk is first in the list. It says
// "autolane off" - C must go straight to A, the other source the catalogue already names.
TEST(OtaAutolane, RefusedSoAskTheNextSourceInTheSameRow) {
  reset({{1, 2}, {0, 2}, {0, 1}});
  LNode* d = add_node(false); LNode* a = add_node(true); LNode* c = add_node(true);
  a->m.set_lane_only(true); c->m.set_lane_only(true);
  c->m.set_autofetch(OtaManager::AUTOFETCH_OFF);
  ASSERT_TRUE(d->m.serve(SIM_MOTA_2K, SIM_MOTA_2K_LEN));
  d->m.announce();
  run(3600000, [&] { return has_update(a) && !a->role && !d->role; });
  run(30000);
  c->m.queryAll();
  run(30000);
  ASSERT_EQ(c->m.catalogCount(), 1);
  ASSERT_EQ(c->m.catalogRow(0)->n_seeders, 2);
  ASSERT_EQ(memcmp(c->m.catalogRow(0)->seeders[0], d->id, 4), 0) << "want the desk listed first";
  d->m.set_autolane(false);
  c->m.set_autofetch(OtaManager::AUTOFETCH_ANY);
  uint32_t t0 = CLK;
  run(3600000, [&] { return has_update(c) && !c->role && !a->role; });
  EXPECT_TRUE(has_update(c));
  EXPECT_EQ(a->m.lanesServed(), 1);
  EXPECT_LT(CLK - t0, 90000u) << "C waited instead of asking A";
}

// A store that silently loses a block's bytes after verifying it (the nRF52 staging store did, across a
// reboot): the fetcher must notice at the end, fetch that block again, and only then call the copy complete.
TEST(OtaAutolane, StoredBlockThatGoesBadIsFetchedAgain) {
  reset({{1}, {0}});
  LNode* a = add_node(false); LNode* b = add_node(true);
  ASSERT_TRUE(a->m.serve(SIM_MOTA_2K, SIM_MOTA_2K_LEN));
  a->m.announce();
  bool spoiled = false;
  // spoil the first stored block's bytes once, mid-transfer (its leaf stays "present")
  DROP = [&](const QMsg&) {
    if (spoiled || b->m.fetchState() != OtaManager::FETCHING) return false;
    for (uint32_t i = 0; i < SIM_MOTA_2K_BLOCKS; i++) {
      if (!b->m.blockPresentForTest(i)) continue;
      uint8_t junk[16]; memset(junk, 0xFF, sizeof(junk));
      b->store.write(b->m.payloadOffsetForTest() + i * 2048u, junk, sizeof(junk));
      spoiled = true; break;
    }
    return false;
  };
  run(3600000, [&] { return has_update(b) && !b->role && !a->role; });
  ASSERT_TRUE(spoiled) << "test never got to spoil a block";
  EXPECT_TRUE(has_update(b)) << "copy must end byte-identical to the source";
  EXPECT_EQ(b->m.badBlocks(), 1u);
}

// ---- Lane-only (what the firmware runs): no transfer ever crosses the home channel ----

// Source has autolane off: the fetcher keeps waiting and asking; it never falls back to the home channel.
// Once the source turns autolane on, the update goes over a lane.
TEST(OtaAutolane, LaneOnlyNeverFallsBackToHome) {
  reset({{1}, {0}});
  LNode* a = add_node(false, /*autolane*/ false);
  LNode* b = add_node(true);
  a->m.set_lane_only(true); b->m.set_lane_only(true);
  ASSERT_TRUE(a->m.serve(SIM_MOTA_2K, SIM_MOTA_2K_LEN));
  a->m.announce();
  run(2 * 3600000, [&] { return has_update(b); });
  EXPECT_FALSE(has_update(b));
  EXPECT_EQ(home_data + lane_data, 0) << "firmware data moved without a lane";
  a->m.set_autolane(true);
  a->m.announce();
  run(2 * 3600000, [&] { return has_update(b); });
  EXPECT_TRUE(has_update(b));
  EXPECT_EQ(home_data, 0);
  EXPECT_GT(lane_data, 0);
}

// Neither side has autolane: nothing moves at all (a manual lane pull is the only way).
TEST(OtaAutolane, LaneOnlyWithoutAutolaneMovesNothing) {
  reset({{1}, {0}});
  LNode* a = add_node(false, false); LNode* b = add_node(true, false);
  a->m.set_lane_only(true); b->m.set_lane_only(true);
  ASSERT_TRUE(a->m.serve(SIM_MOTA_2K, SIM_MOTA_2K_LEN));
  a->m.announce();
  run(1800000);
  EXPECT_EQ(b->m.fetchState(), OtaManager::IDLE);
  EXPECT_EQ(home_data + lane_data, 0);
}

// A lane-only server off its lane ignores block requests from a (non-lane-only) fetcher on the home channel.
TEST(OtaAutolane, LaneOnlyServerIgnoresHomeChannelRequests) {
  reset({{1}, {0}});
  LNode* a = add_node(false, false); LNode* b = add_node(true, false);
  a->m.set_lane_only(true);
  ASSERT_TRUE(a->m.serve(SIM_MOTA_2K, SIM_MOTA_2K_LEN));
  a->m.announce();
  run(1800000);
  EXPECT_FALSE(has_update(b));
  EXPECT_EQ(home_data, 0);
}

// ---- Carry: radios of other hardware pass an update along (lane-only firmware) ----
namespace {
const uint32_t OTHER_TARGET = 0x04D413FDu;   // "a RAK" next to the update's board
LNode* add_board(uint32_t target) {
  LNode* n = add_node(true);
  n->m.begin(target, send_fn, n);            // re-begin as another board (keeps the rest of add_node's setup)
  n->m.set_seeder_id(n->id);
  n->m.set_direct_sender(direct_fn);
  n->m.set_lane_starter(starter);
  n->m.set_fetch_store(&n->store);
  n->m.set_autofetch(OtaManager::AUTOFETCH_SIGNED);
  n->m.set_lanes(&LANE_A, 1);
  n->m.set_autolane(true);
  n->m.set_lane_only(true); n->m.set_carry(true);
  return n;
}
}  // namespace

// T114 -> RAK -> T114: the RAK carries it (never installs), the far T114 gets it from the RAK. Lanes only.
TEST(OtaAutolane, CarryAcrossOtherHardware) {
  reset({{1}, {0, 2}, {1}});
  LNode* a = add_board(0); LNode* r = add_board(OTHER_TARGET); LNode* c = add_board(SIM_TARGET_ID);
  ASSERT_TRUE(a->m.serve(SIM_MOTA_2K, SIM_MOTA_2K_LEN));
  a->m.announce();
  run(3 * 3600000, [&] { return has_update(c); });
  EXPECT_TRUE(has_update(c)) << "the update didn't cross the RAK";
  EXPECT_TRUE(r->m.carrying());
  EXPECT_EQ(r->m.carryDepth(), 1);
  EXPECT_EQ(home_data, 0);
  EXPECT_GT(lane_data, 0);
}

// Nobody asks: the carrier erases its copy 15 min after getting it.
TEST(OtaAutolane, CarrierErasesAfterTheHold) {
  reset({{1}, {0}});
  LNode* a = add_board(0); LNode* r = add_board(OTHER_TARGET);
  ASSERT_TRUE(a->m.serve(SIM_MOTA_2K, SIM_MOTA_2K_LEN));
  a->m.announce();
  run(3600000, [&] { return r->m.carrying(); });
  ASSERT_TRUE(r->m.carrying());
  a->m.set_autofetch(OtaManager::AUTOFETCH_OFF);
  run(OTA_CARRY_HOLD_MS - 120000);
  EXPECT_TRUE(r->m.carrying()) << "erased too early";
  run(240000);
  EXPECT_FALSE(r->m.carrying());
  EXPECT_EQ(r->m.fetchState(), OtaManager::IDLE);
  EXPECT_EQ(r->m.carryDropped(), 1);
}

// At most 3 carriers in a row: T114 - RAK - RAK - RAK - RAK - T114 stops at the 4th RAK.
TEST(OtaAutolane, CarryChainStopsAfterThree) {
  reset({{1}, {0, 2}, {1, 3}, {2, 4}, {3, 5}, {4}});
  LNode* a = add_board(0);
  LNode* r1 = add_board(OTHER_TARGET); LNode* r2 = add_board(OTHER_TARGET); LNode* r3 = add_board(OTHER_TARGET);
  LNode* r4 = add_board(OTHER_TARGET); LNode* c = add_board(SIM_TARGET_ID);
  ASSERT_TRUE(a->m.serve(SIM_MOTA_2K, SIM_MOTA_2K_LEN));
  a->m.announce();
  run(OTA_CARRY_HOLD_MS * 3, [&] { return r3->m.carrying() && !r1->role && !r2->role && !r3->role; });
  EXPECT_EQ(r1->m.carryDepth(), 1); EXPECT_EQ(r2->m.carryDepth(), 2); EXPECT_EQ(r3->m.carryDepth(), 3);
  run(OTA_CARRY_HOLD_MS / 2);
  EXPECT_EQ(r4->m.fetchState(), OtaManager::IDLE) << "a 4th carrier picked it up";
  EXPECT_FALSE(has_update(c));
  EXPECT_EQ(home_data, 0);
}

// Both DONEs lost (fetcher and server go home and send DONE at the same instant): the held neighbour lets go
// as soon as it hears either of them on the home channel (the fetcher's beacon once it has the update).
TEST(OtaAutolane, HoldEndsWhenThePairIsHeardHome) {
  reset({{1, 2}, {0, 2}, {0, 1}});
  LNode* a = add_node(false); LNode* b = add_node(true); LNode* c = add_node(false);
  DROP = [](const QMsg& q) { return q.to == 2 && q.b.size() > 1 && q.b[0] == OTA_LANE && q.b[1] == LANE_DONE; };
  ASSERT_TRUE(a->m.serve(SIM_MOTA_2K, SIM_MOTA_2K_LEN));
  a->m.announce();
  bool saw_hold = false;
  run(1800000, [&] { if (c->m.alHeld()) saw_hold = true; return has_update(b) && !a->role && !b->role; });
  ASSERT_TRUE(saw_hold);
  run(20000);   // B beacons ~5 s after completing
  EXPECT_FALSE(c->m.alHeld()) << "C still holding though B is back home";
}

// A catalog heard while not interested is looked at again later: B had autofetch off when A's catalog came
// in; once it is turned on, B fetches without A changing its offer or beaconing again.
TEST(OtaAutolane, RecheckCachedCatalogWhenIdle) {
  reset({{1}, {0}});
  LNode* a = add_board(0); LNode* b = add_board(SIM_TARGET_ID);
  b->m.set_autofetch(OtaManager::AUTOFETCH_OFF);
  ASSERT_TRUE(a->m.serve(SIM_MOTA_2K, SIM_MOTA_2K_LEN));
  a->m.announce();
  run(5000);
  b->m.queryAll();
  run(120000);
  ASSERT_GT(b->m.catalogCount(), 0) << "B never cached A's catalog";
  EXPECT_EQ(b->m.fetchState(), OtaManager::IDLE);
  b->m.set_autofetch(OtaManager::AUTOFETCH_SIGNED);
  run(1800000, [&] { return has_update(b); });
  EXPECT_TRUE(has_update(b));
  EXPECT_EQ(home_data, 0);
}

// A carrier that erased its copy does not carry the same update again, though the source still offers it.
TEST(OtaAutolane, ErasedCarryIsNotFetchedAgain) {
  reset({{1}, {0}});
  LNode* a = add_board(0); LNode* r = add_board(OTHER_TARGET);
  ASSERT_TRUE(a->m.serve(SIM_MOTA_2K, SIM_MOTA_2K_LEN));
  a->m.announce();
  run(3600000, [&] { return r->m.carrying(); });
  ASSERT_TRUE(r->m.carrying());
  run(OTA_CARRY_HOLD_MS + 120000);
  ASSERT_EQ(r->m.carryDropped(), 1);
  a->m.announce();
  run(2 * 3600000);
  EXPECT_FALSE(r->m.carrying()) << "carried the same update again";
  EXPECT_EQ(r->m.carryDropped(), 1);
}

// A carrier that reboots keeps carrying: its copy is still in flash, so boot re-adopts it, serves it again
// and restarts the hold. A T114 that only hears the carrier still gets the update after the reboot.
// (A complete update for the radio's OWN board is still not adopted at boot: no install just from a reboot.)
namespace {
void reboot(LNode* n, uint32_t target) {
  n->m.~OtaManager(); new (&n->m) OtaManager();
  n->m.begin(target, send_fn, n);
  n->m.set_seeder_id(n->id);
  n->m.set_direct_sender(direct_fn);
  n->m.set_lane_starter(starter);
  n->m.set_fetch_store(&n->store);
  n->m.set_autofetch(OtaManager::AUTOFETCH_SIGNED);
  n->m.set_lanes(&LANE_A, 1);
  n->m.set_autolane(true);
  n->m.set_lane_only(true); n->m.set_carry(true);
  n->m.set_clock(CLK);
  n->role = 0; n->pend_role = 0; n->ch = 0; n->was_complete = false; n->announce_at = 0;
  n->m.bootResume();                          // Mesh: first tick re-adopts what is staged...
  ASSERT_TRUE(n->m.serve(MOTA_VEC, MOTA_VEC_LEN));   // ...then the announce step serves our own firmware
}
}  // namespace

TEST(OtaAutolane, CarrierKeepsItsCopyAcrossAReboot) {
  reset({{1}, {0, 2}, {1}});
  LNode* a = add_board(0); LNode* r = add_board(OTHER_TARGET); LNode* c = add_board(SIM_TARGET_ID);
  c->m.set_autofetch(OtaManager::AUTOFETCH_OFF);
  ASSERT_TRUE(a->m.serve(SIM_MOTA_2K, SIM_MOTA_2K_LEN));
  a->m.announce();
  run(3600000, [&] { return r->m.carrying() && !r->role; });
  ASSERT_TRUE(r->m.carrying());
  a->m.set_autofetch(OtaManager::AUTOFETCH_OFF);
  run(600000);
  reboot(r, OTHER_TARGET);
  EXPECT_TRUE(r->m.carrying()) << "the carrier dropped its copy at boot";
  EXPECT_EQ(r->m.servedCount(), 2) << "own firmware + the carried copy should both be offered";
  EXPECT_GT(r->m.carryLeftMs(), OTA_CARRY_HOLD_MS - 60000) << "hold didn't restart";
  c->m.set_autofetch(OtaManager::AUTOFETCH_SIGNED);
  run(3600000, [&] { return has_update(c); });
  EXPECT_TRUE(has_update(c)) << "the far T114 never got it after the carrier rebooted";
  EXPECT_EQ(home_data, 0);
}

// A neighbour reboots and forgets what its neighbours offer. The carrier hears its boot beacon and answers with
// its own, so the rebooted radio asks for the list and fetches (it would otherwise wait for the daily beacon).
TEST(OtaAutolane, CarrierReoffersToANeighbourThatRebooted) {
  reset({{1}, {0, 2}, {1}});
  LNode* a = add_board(0); LNode* r = add_board(OTHER_TARGET); LNode* c = add_board(SIM_TARGET_ID);
  c->m.set_autofetch(OtaManager::AUTOFETCH_OFF);
  ASSERT_TRUE(a->m.serve(SIM_MOTA_2K, SIM_MOTA_2K_LEN));
  a->m.announce();
  run(3600000, [&] { return r->m.carrying() && !r->role; });
  ASSERT_TRUE(r->m.carrying());
  a->m.set_autofetch(OtaManager::AUTOFETCH_OFF);
  run(120000);
  reboot(c, SIM_TARGET_ID);                    // autofetch on now, but it knows no sources
  c->m.set_clock(CLK); c->m.announce();        // Mesh: the lane-only boot hello
  run(OTA_CARRY_HOLD_MS - 300000, [&] { return has_update(c); });
  EXPECT_TRUE(has_update(c)) << "the carrier never re-offered to the rebooted neighbour";
  EXPECT_EQ(home_data, 0);
}

// The first re-offer is lost in the boot traffic (bench: the rebooted radio heard none of it); the second
// beacon, sent once the air has quietened, still gets the update to it.
TEST(OtaAutolane, SecondReofferCoversALostFirst) {
  reset({{1}, {0, 2}, {1}});
  LNode* a = add_board(0); LNode* r = add_board(OTHER_TARGET); LNode* c = add_board(SIM_TARGET_ID);
  c->m.set_autofetch(OtaManager::AUTOFETCH_OFF);
  ASSERT_TRUE(a->m.serve(SIM_MOTA_2K, SIM_MOTA_2K_LEN));
  a->m.announce();
  run(3600000, [&] { return r->m.carrying() && !r->role; });
  ASSERT_TRUE(r->m.carrying());
  a->m.set_autofetch(OtaManager::AUTOFETCH_OFF);
  run(120000);
  reboot(c, SIM_TARGET_ID);
  int lost = 0;
  DROP = [&](const QMsg& q) { return q.from == 1 && q.to == 2 && !q.b.empty() && q.b[0] == OTA_ADV && lost++ == 0; };
  c->m.set_clock(CLK); c->m.announce();
  run(OTA_CARRY_HOLD_MS - 300000, [&] { return has_update(c); });
  EXPECT_EQ(lost, 2) << "the carrier didn't send a second re-offer";
  EXPECT_TRUE(has_update(c)) << "the second re-offer didn't get the update to the rebooted neighbour";
}

// Two carriers side by side answer each other's beacons once, not back and forth.
TEST(OtaAutolane, CarriersDontEchoBeacons) {
  reset({{1}, {0, 2}, {1}});
  LNode* a = add_board(0); LNode* r = add_board(OTHER_TARGET); LNode* r2 = add_board(OTHER_TARGET);
  ASSERT_TRUE(a->m.serve(SIM_MOTA_2K, SIM_MOTA_2K_LEN));
  a->m.announce();
  run(3600000, [&] { return r->m.carrying() && r2->m.carrying() && !r->role && !r2->role; });
  ASSERT_TRUE(r->m.carrying() && r2->m.carrying());
  run(60000);
  int beacons = 0;                             // beacon deliveries (one per neighbour that hears it)
  DROP = [&](const QMsg& q) { if (!q.b.empty() && q.b[0] == OTA_ADV) beacons++; return false; };
  r->m.set_clock(CLK); r->m.announce();
  run(240000);
  DROP = nullptr;
  EXPECT_LE(beacons, 10) << "carriers kept answering each other's beacons";
}

TEST(OtaAutolane, OwnUpdateNotAdoptedAtBoot) {
  reset({{1}, {0}});
  LNode* a = add_board(0); LNode* b = add_board(SIM_TARGET_ID);
  ASSERT_TRUE(a->m.serve(SIM_MOTA_2K, SIM_MOTA_2K_LEN));
  a->m.announce();
  run(3600000, [&] { return has_update(b) && !b->role; });
  ASSERT_TRUE(has_update(b));
  reboot(b, SIM_TARGET_ID);
  EXPECT_EQ(b->m.fetchState(), OtaManager::IDLE) << "a complete update for this board was adopted at boot";
}

// ---- a radio offered its own update AND another board's: its own comes first ----
namespace {
class RamFolder : public mesh::ota::MotaSource {
public:
  void add(const uint8_t* buf, uint32_t len) { if (_n < 4) { _buf[_n] = buf; _len[_n] = len; _n++; } }
  uint8_t count() override { return _n; }
  bool describe(uint8_t idx, mesh::ota::MotaDesc& d) override {
    if (idx >= _n) return false;
    MotaManifest m;
    if (!mota_parse(_buf[idx], _len[idx], m)) return false;
    memcpy(d.mid, m.merkle_root, 4);
    d.target_id = m.target_id; d.fw_version = m.fw_version; d.codec_id = m.codec_id; d.flags = m.flags;
    d.total_size = _len[idx]; d.leaves_off = (uint32_t)(m.leaves - _buf[idx]); d.block_count = m.block_count;
    d.payload_off = (uint32_t)(m.payload - _buf[idx]); d.payload_size = m.payload_size;
    return true;
  }
  bool read(uint8_t idx, uint32_t off, uint8_t* out, uint32_t len) override {
    if (idx >= _n || (uint64_t)off + len > _len[idx]) return false;
    memcpy(out, _buf[idx] + off, len);
    return true;
  }
private:
  const uint8_t* _buf[4] = {nullptr}; uint32_t _len[4] = {0}; uint8_t _n = 0;
};
}  // namespace

// The desk lists a RAK update ahead of the T114's own: the T114 fetches its own, not a copy to carry.
TEST(OtaAutolane, OwnUpdateBeforeCarryInTheSameList) {
  reset({{1}, {0}});
  LNode* a = add_board(0); LNode* c = add_board(SIM_TARGET_ID);
  static RamFolder f; f = RamFolder();
  f.add(SIM_MOTA_2K_OTHER, SIM_MOTA_2K_OTHER_LEN); f.add(SIM_MOTA_2K, SIM_MOTA_2K_LEN);
  ASSERT_TRUE(a->m.add_source(&f));
  a->m.announce();
  bool ever = false;
  run(3600000, [&] { ever |= c->m.carrying(); return has_update(c) && !c->role; });
  EXPECT_TRUE(has_update(c));
  EXPECT_FALSE(ever) << "took the other board's update to carry before its own";
  EXPECT_LT(CLK, (uint32_t)(OTA_CARRY_HOLD_MS / 2)) << "own update only after a carry hold ran out";
  EXPECT_EQ(home_data, 0);
}

// Busy carrying a RAK update when its own update is offered: once the carry is done it goes for its own
// at once, not after the carried copy's 15-min hold runs out.
TEST(OtaAutolane, CarrierTakesItsOwnUpdateWithoutWaitingOutTheHold) {
  reset({{2}, {2}, {0, 1}});
  LNode* r = add_board(0); LNode* a = add_board(0); LNode* c = add_board(SIM_TARGET_ID);
  ASSERT_TRUE(r->m.serve(SIM_MOTA_2K_OTHER, SIM_MOTA_2K_OTHER_LEN));
  ASSERT_TRUE(a->m.serve(SIM_MOTA_2K, SIM_MOTA_2K_LEN));
  r->m.announce();
  run(3000);
  a->m.announce();                       // heard while c is already busy with the carry
  run(3600000, [&] { return c->m.carrying(); });
  ASSERT_TRUE(c->m.carrying()) << "setup: c should be carrying the RAK update first";
  uint32_t t0 = CLK;
  run(3600000, [&] { return has_update(c) && !c->role; });
  EXPECT_TRUE(has_update(c));
  EXPECT_LT(CLK - t0, (uint32_t)(OTA_CARRY_HOLD_MS / 2)) << "waited for the carried copy to expire first";
  EXPECT_EQ(home_data, 0);
}
