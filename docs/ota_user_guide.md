# Updating your node over the air (OTA) — user guide

This guide is for **node operators**: how to update your MeshCore device's firmware over the radio, in
plain language. No cables, no programmer — your node can download a new firmware from a neighbour and
install it. (For the technical wire format, see [the OTA protocol spec](ota_protocol.md).)

> **Is my node supported?** OTA works on **ESP32** boards (e.g. Heltec V3) and on the **RAK4631** (nRF52,
> which needs the special MeshCore bootloader). Other boards build fine but can't self-update yet.

---

## The important part first: it's safe

- **Nothing installs by itself.** Your node can *discover* and *download* an update in the background, but
  it only **installs** when you say so (unless you deliberately turn on auto-install — see below).
- **Bad downloads can't sneak in.** Every piece of the firmware is checked against a cryptographic
  fingerprint as it arrives, and the whole image is verified again before install. A corrupt or tampered
  download is rejected, not installed.
- **You choose who to trust.** Updates can be *signed* by their author. You can tell your node to only
  auto-install firmware signed by keys you've added.
- **It won't disrupt your mesh.** OTA traffic is always the **lowest priority** — your node only spends
  spare airtime on it. Messages and routing always come first; a busy node simply updates later. Think of
  it as *"eventually upgradable."*
- **It can recover.** If an install ever fails, the node falls back to a safe recovery mode (you can
  re-flash a known-good firmware over USB) — it won't be left bricked.

---

## How to talk to your node

Connect to your node's **console** — usually a USB serial terminal at **115200 baud** (or whatever tool
you already use to manage the node). You type `ota ...` commands and the node replies in plain words.

The commands have short, friendly names (and most accept aliases, so you don't have to remember exact
spelling): type **`ota help`** any time to see the list, or just **`ota`** for a status summary.

---

## Common tasks

### 1. See what I'm running and whether anything is going on

```
ota status
```

Shows your current firmware version, your node's update "target" (its hardware/role id), and whether a
download is in progress.

For a denser admin view — your firmware's content id (`mid`) **and** its body hash, the fingerprint of the
set you're serving, live download progress, and the current policy — use:

```
ota stats
```

On a remote node this is **admin-only** (the remote command console requires the admin password) — send it
from the app's repeater command screen, or the WiFi/serial OTA console.

### 2. Find updates available near me

```
ota ls
```

Your node asks around and lists the firmware updates other nodes nearby are offering, in plain words —
each with a **number**, its version, whether it's a full image or a small delta, how many nodes have it,
and how recently it was seen. For example:

```
Updates nearby (2 src) — `ota get <#>` to download:
 1) v1.2.3 delta [yours] 3n 5s
 2) v1.2.0 full [other hw] 1n 12s [downloading]
```

Each row shows the version, full-vs-delta, **whether it fits your node**, how many nodes have it, and how
long ago it was seen. The fit marker:

- **[yours]** — built for your exact hardware **and** role; safe to install.
- **[other hw]** — a different board or role (e.g. a companion image, or another board). Don't install it.
- **[?]** — can't tell (a build with no target id set, e.g. a bare IDE build rather than a release build).

Run it again after a few seconds — discovery happens in the background, so the list fills in. Nothing is
downloaded yet; this is just looking around. (`ota neighbors` / `ota updates` also work.)

### 3. Download an update

Pick one from the list by its **number**, and say **where** to put it:

```
ota pull 1 flash            # stage it in this node's flash, to install here
ota pull 1 folder           # capture it onto a connected motatool folder as <id>.mota (don't install here)
ota pull 1 folder validate  # same capture, warm-started from a motatool --seed build (much faster; below)
```

The destination is required — `ota pull 1` on its own just shows the choices. **`flash`** is always
available (stage here, then `ota install`). **`folder`** appears only while a `motatool serve` link is
attached (it shows the link, e.g. `folder: tcp 192.168.4.5`); it streams the firmware straight onto the
host folder — nothing is staged on this node. That's how you grab an **exact copy of another device's
firmware** off the mesh (to a `.mota` file) so you can later build a *delta* against firmware you don't
otherwise have. (`ota get` is an alias.)

**`validate` (warm-start, advanced).** Capturing a full image over the radio is slow. If you have a
*similar* build on the computer (e.g. a fresh recompile of the same firmware), run motatool with
`--seed <that.mota>` and add **`validate`**: the node fetches just the target's block fingerprints, keeps
every block your seed already matches, and pulls over the radio only the handful that actually differ —
turning a ~30-minute capture into seconds. The result is still a byte-exact, verified copy of the target.

*Where the seed comes from:* it is the **`--seed <file>` you pass to `motatool serve`** — **not** a file you
drop into the capture (`--dir`) folder, which is only the destination and starts empty. There is exactly one
configured seed. When you run `... folder validate`, the node asks motatool to begin the capture and motatool
stamps that seed's payload into the fresh `.part` in the same step — so it is always the file you named, with
no guessing. **`validate` is the switch:** a plain `folder` pull ignores any seed and fetches from scratch;
re-running a `validate` pull re-begins fresh (it never resumes a stale partial). Nothing about the seed is
trusted — every kept block is checked against the target's own fingerprints, so a mismatched or missing seed
just means those blocks are fetched over the radio (correct result, only slower).

The node fetches in the background, **at low priority**, a piece at a time — possibly from several
neighbours at once. Check progress with `ota status`. You can keep using your node normally meanwhile.

If a `folder` pull loses its link mid-transfer, `ota status` shows **paused** — the host keeps the
partial and the pull resumes (filling only what's missing) the moment you reconnect motatool; it never
falls back to flash. To **stop** a download you no longer want:

```
ota cancel
```

### 3b. Faster: move the transfer to a clear channel (repeaters)

On a busy or narrow home channel a transfer can take 15–20 minutes, and every node in range shares that
airtime. If the seeder and the node being updated can hear each other **directly**, you can move just the
two of them to a clear, wider channel for the transfer and have them come back on their own:

```
# 1. On the SEEDER (the node serving the .mota, usually on your desk over USB):
ota lane 915.5,500,5,5,20          # freq MHz, bandwidth kHz, SF, CR, minutes (max time on the lane)

# 2. On the TARGET (often remote-admin over the home channel), by the update's 8-hex id:
ota pull 503FC5B3 flash 915.5,500,5,5,20
```

The order is the same as `tempradio`: **frequency, bandwidth, spreading factor, coding rate**, then an
optional time limit in minutes (default 20). Both nodes must use the same settings.

**Use SF5 for a short or line-of-sight hop** — it sends about 4× faster than SF7 at the same bandwidth.
Step up to SF7 (or narrower bandwidth) only if the two nodes struggle to hear each other on the lane.

**Build the update with 2 KB blocks** for lane transfers — half as many "block done, prove it" round trips:

```
motatool build --fw new.hex --base running.hex --patch-type in-place --block-size 2048 --sign KEY --out-dir DIR
```

Nodes running firmware older than this change can't fetch a 2 KB-block file (they refuse it at the
manifest step, before any data is sent); use the default 1 KB for those.

On the lane the data also goes as **direct frames**: raw 255-byte LoRa frames carrying 228–244 bytes of
update each, instead of 160 inside a normal mesh packet. Only the two nodes on the lane use them; every
other MeshCore node ignores them. If the seeder runs older firmware it answers with normal packets and the
target simply switches back to those (`ota lane` then shows "seeder sent packets").

- The target replies first on the home channel, then retunes about 2 s later and starts the download there.
- **It comes home by itself** — as soon as the download is complete or fails, if it hears nothing on the
  lane for a minute, or at the time limit, whichever is first. A reboot also always comes up on the saved
  settings, so a typo can't strand a node. (With auto-install on, it installs and reboots straight away.)
- The seeder stays on the lane until the time limit, or 2 minutes after it last served a request.
  `ota lane off` ends a lane early; `ota lane` shows its state, how many stall retries the transfer
  needed (`retries:`) and how many direct frames arrived (`direct:`).
- While on a lane OTA is **direct only** (no relaying) — repeaters on the home channel can't hear it anyway.
- The target is **off the home mesh** (not repeating) for the length of the transfer. Pick a channel that
  is actually clear — a 500 kHz channel spans ±250 kHz around its centre frequency.
- Pulling **by id** works even when `ota ls` is empty (the seeder is already waiting on the lane, so the
  target never heard it advertise). Get the id from `motatool inspect <file>.mota`. A wrong id simply finds
  nothing; signature, hardware and base checks still apply.

### 4. Install a downloaded update

Once `ota status` shows the download is **ready to install**:

```
ota install
```

The node verifies the firmware one last time, and if everything checks out it installs it and **reboots
into the new version**. If the check fails, it tells you why and does **not** install. (If you haven't
added the signer's key, an unsigned/untrusted image will only install with this explicit command — never
automatically.)

After it reboots, run `ota status` to confirm the new version.

### 5. If something goes wrong

- A download that stalls or gets interrupted just **resumes** later, or you can `ota cancel` and try again.
- If an **install** fails, the node won't boot a broken image — it lands in **recovery mode**:
  - **RAK4631 / nRF52:** it appears as a USB drive; drag a known-good firmware `.uf2` onto it to recover.
  - **ESP32:** it keeps the previous firmware in the other slot and rolls back.
- When in doubt, you can always re-flash over USB the normal way.

---

## Optional: let it update automatically

By default your node only *discovers* updates — it won't download or install on its own. If you want more
automation (e.g. for a remote node you can't easily reach), you can opt in. These settings are saved.

```
ota config autofetch any        # auto-DOWNLOAD any compatible update for this node (still won't install)
ota config autofetch signed     # auto-download only signed updates
ota config autofetch off        # back to manual (default)

ota config autoinstall trusted  # auto-INSTALL a downloaded update IF it's signed by a key you trust
ota config autoinstall off      # never auto-install (default)

ota config advert 1440          # re-advertise this node every N minutes (default 1440 = 24h)
ota config advert 0             # disable periodic re-advertise (still advertises briefly at boot)

ota config hops 3               # how far OTA travels: accept from / relay up to N repeater hops (default 3)
ota config hops 0               # only exchange OTA with directly-connected nodes (never relay)

ota config                      # show the current settings
```

Recommended for most people: leave both **off** and update by hand. Use `autoinstall trusted` only once
you've added the signer's key (next section) and you trust them to push updates unattended.

---

## Optional: spread updates automatically on fast lanes (repeaters)

For repeaters in hard-to-reach places. With **autolane** on, a repeater that wants an update doesn't trickle
it in over your mesh channel. It asks the **neighbouring repeater that has it** to meet it on a clear lane
(see 3b), they transfer at full speed, and both come back by themselves. Then that repeater offers the
update to *its* neighbours the same way, so the update walks outward one hop at a time.

```
ota config autolane on                               # take part (repeaters only)
ota config lanes 915.5,500,5,5,20; 920,500,5,5,20    # lanes this repeater may use (up to 3), F,BW,SF,CR,MIN
ota config lanewin 2-5 -8                            # only between 02:00 and 05:00, at UTC-8 (PST)
ota config lanewin off                               # any time of day
ota autolane                                         # what it's doing now
ota autolane lanes                                   # the approved lanes
```

Turn it on together with `ota config autofetch signed` (it only changes **how** an auto-download travels).

How it behaves:

- **Only direct neighbours.** A repeater only asks a neighbour it hears directly. If the update is further
  away, it waits until one of its neighbours has it.
- **One at a time.** A repeater serves one neighbour at a time. Every repeater that overhears another pair
  arranging a lane holds off until that pair says it's done, so only one lane runs per neighbourhood.
  A repeater that had to turn neighbours away remembers up to four of them and, as soon as its lane ends,
  invites the next one in line, so they're served back to back. `ota autolane` shows `q:N` for the line.
- **Only your lanes.** A repeater only ever moves to a lane on **its own** list. Give all your repeaters the
  same list. If two lists share no lane, they fall back to the normal slow download.
- **The time window.** Outside the window no automatic lanes start (a lane already running finishes). The
  repeater's clock must be set: with a window and no clock, it never starts a lane. Manual `ota lane` and
  `ota get ... F,BW,SF,CR` ignore the window. The UTC offset is fixed, so change it when the clocks change.
- **While on a lane the repeater is not repeating your mesh.** A typical delta takes well under a minute
  at SF5, but use the window to keep it to quiet hours.
- **Pass it on before installing.** With autolane and `autoinstall trusted` both on, a repeater that just
  finished keeps the update and offers it for 15 minutes after the last neighbour asked for it (or until
  the window closes) before installing. Once installed it can no longer hand that update on.
- **Older firmware.** A neighbour without autolane answers nothing. After about 20 minutes of trying, the
  repeater downloads from it the normal way.

---

## Signing with your desk radio (`ota sign`)

The update page (ota.ve7kod.ca) has the radio plugged into your computer sign updates with the radio's own
key. The private key never leaves the radio, and there is no key file to keep or lose.

```
ota sign key        # this radio's public key: add it to every repeater with `ota key add <hex>`
```

`ota sign begin` / `ota sign add <hex>` / `ota sign end` are what the page uses. They only work over USB
on the radio itself (never by remote admin), and the radio only signs an update header that names it as the
signer. The desk radio can be any board on your band: it only signs and passes the file along.

Add the key to your repeaters **before** you need it: a repeater refuses to install an update signed by a
key it doesn't trust, even by hand.

---

## Optional: only trust updates from specific people

If you'll use auto-install, tell your node which signing keys to trust. The firmware author shares their
**public** key (a hex string); you add it:

```
ota key add <public-key-hex>    # trust this signer
ota key list                    # show trusted signers
ota key rm <public-key-hex>     # stop trusting one
```

Only updates signed by a trusted key are eligible for auto-install. Manual `ota install` still lets you
install anything yourself, on your own responsibility.

---

## Sharing updates with others (advanced)

### Relay a folder of firmware from a computer

If your node is connected to a computer (e.g. a gateway on a Raspberry Pi), it can **hand out** a whole
folder of firmware files to the mesh — without storing them itself. Useful for seeding a new release to a
remote area.

1. Put the firmware files (`.mota` files — see below) in a folder on the computer.
2. Install the helper tool once — the standalone `motatool` CLI (<https://github.com/vk496/motatool>) —
   then point it at your node and the folder — over the node's **USB serial**, or over **WiFi** if it's
   an ESP32 companion on your network:
   ```
   git clone https://github.com/vk496/motatool && cargo install --path ./motatool
   # over USB serial:
   motatool serve --dir ./my_firmware/ --serial /dev/ttyACM0 -v
   # …or over WiFi (ESP32 companion): the seeder is on a DEDICATED port (5001), separate from the
   # phone-app port (5000), so a phone can stay connected while you serve:
   motatool serve --dir ./my_firmware/ --tcp 192.168.1.50:5001 -v
   ```
   It answers the node's requests; your node then advertises those updates to neighbours, who can
   `ota get` them like any other. (A WiFi node prints its IP + seeder port to the serial log on connect.
   Details: <https://github.com/vk496/motatool>.)

To stop, just stop the daemon — over WiFi the node auto-detaches when the connection closes; over USB you
can also run `ota folder off` on the node. `ota folder` on its own lists what your node is offering.

### Everyone helps share

You don't have to be a gateway to help. Once **any** node finishes downloading an update, it automatically
offers it to *its* neighbours too. So a new firmware spreads outward node-to-node, instead of everyone
hammering the one node that had it first — and no node is ever overloaded, because all of this stays
lowest-priority.

---

## Where firmware files come from

OTA distributes **`.mota`** files — a packaged, verifiable firmware image (full image or a small "delta"
that only contains what changed). You get them by:

- **Downloading a build.** This fork publishes a rolling **`dev-latest`** release on GitHub with the
  current firmware for many boards, each accompanied by a `.full.mota` and a tiny `.delta.mota`. Grab the
  one for your board to test.
- **Building your own** with the `mota` packaging tool — see [tools/mota/README.md](../tools/mota/README.md)
  (this is for people distributing updates, not everyday operators).

---

## Quick reference

| I want to… | Command |
|---|---|
| List all commands | `ota help` |
| See my firmware + any download | `ota status` (or just `ota`) |
| Admin: ids/hashes + serving + policy | `ota stats` (admin-only remotely) |
| Find updates nearby | `ota ls` |
| Download update #1 | `ota get 1` |
| Cancel a download | `ota cancel` |
| Install a finished download | `ota install` |
| Turn on auto-download | `ota config autofetch any` |
| Turn on auto-install (trusted only) | `ota config autoinstall trusted` |
| Spread updates on lanes automatically (repeaters) | `ota config autolane on` + `ota config lanes …` |
| Only allow automatic lanes at night | `ota config lanewin 2-5 -8` |
| What is autolane doing? | `ota autolane` |
| Trust a signer | `ota key add <hex>` |
| Relay a folder (gateway) | `ota folder on` + the seeder daemon |
| List what I'm offering | `ota folder` |

(Older names still work too: `neighbors`/`updates` = `ls`, `pull` = `get`, `applydelta`/`apply` = `install`, `drop`/`stop` = `cancel`.)

---

## A few terms

- **Firmware** — the software running your node. Updating it can add features or fix bugs.
- **`.mota`** — a packaged firmware update file, with built-in integrity checks.
- **Target** — your node's hardware + role identity. Your node only auto-fetches updates built for the
  same target, so it won't grab firmware meant for a different board.
- **Delta** — a small update containing only the changes from your current firmware (faster to send than a
  full image). Your node rebuilds the complete firmware from it and verifies the result before installing.
- **Signed** — the update carries the author's cryptographic signature, so you can verify who made it.

For the full technical details (the file format and the radio protocol), see
[the OTA protocol spec](ota_protocol.md).
