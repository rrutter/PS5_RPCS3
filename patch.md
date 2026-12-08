# Heavenly Sword — mid-action freeze fix (SPURS collision "memserv" race)

**One-instruction guest patch, baked into this fork's embedded-SPU loader.**
Commit `4081ff08e` · file `rpcs3/Emu/Cell/PPUModule.cpp`

---

## The symptom

Heavenly Sword (BCUS98132) deadlocks **mid-action** — after thrown props, XP
jars, big end-of-chapter stat screens, or heavy fights. The picture freezes;
the main thread never advances. It is **not** random: it is a genuine race in
the **game's own code**, faithfully reproduced by any accurate-enough emulator
(including upstream RPCS3 — see issues **#4395** and **#15220**).

Every emulation layer involved — SPU/PPU events, reservations, wakes, the SPURS
kernel, queue delivery — was audited and is **correct**. So this cannot be
fixed by changing emulation behavior; it is fixed by patching the **guest
code**, exactly as RPCS3 already does for other games' race bugs.

## The mechanism (the race)

Havok's narrow-phase collision workers run on the SPUs as SPURS tasks
(`physics_collide_spu_ps3`, an SPU program embedded in the EBOOT at file offset
`0x10076900`). Each worker keeps a tiny private cache of collision memory
blocks per size class and refills it from a **shared "supply slot."**

- A worker that finds its slot **empty** asks the PPU "memserv" helper for a
  refill **once** — it sets a local flag (`r18`) — then **sleeps** on the
  slot's reservation line until the slot changes.
- The PPU helper (event queue `memserv`, command `0xA`) fills an **empty** slot
  with blocks. If the slot already has items, the helper does **nothing**.

The race window:

1. Workers **X** and **Y** both find the slot empty; both send a refill request,
   both set `r18 = 1`, both sleep.
2. The helper serves **X**: the slot now holds items.
3. The helper serves **Y**: items present → it does nothing. **Y's ask is gone.**
4. X (or a third worker Z) takes the items **before Y looks again**; the slot is
   empty once more.
5. Y wakes on that change, sees an empty slot but `r18 == 1` ("I already
   asked"), so it does **not** ask again — and goes back to sleep.
6. At the end of the physics step nobody touches that slot again; **Y sleeps
   forever.** The main thread waits for every worker to finish, so it
   **waits forever.** Game frozen.

**Why hardware almost never hits it:** the refill lands and both waiters wake
within a few hundred cycles, so each takes an item. An emulator runs SPUs as
deschedulable host threads and the PPU helper more slowly, stretching the
step-2→5 window by orders of magnitude — a third party slips in.

## The fix (one SPU instruction)

In the claim loop, the "ask for a refill" guard is at **LS `0x1A3AC`**:

| | encoding | instruction | meaning |
|---|---|---|---|
| **original** | `0x20005592` | `brz  $r18, 0x1A658` | ask **only if not asked yet** |
| **patched**  | `0x21005588` | `brnz $r8,  0x1A658` | ask **whenever the slot is empty & not busy** |

(`$r8` is the "slot empty AND not busy" test computed just above at `0x1A348`
via `ceqi $r8, $r3, 0`; nothing between there and `0x1A3AC` writes it. The
branch target `0x1A658` — the "send memserv refill" path — is unchanged.)

**Why it's safe:** the helper only refills an *empty* slot. A spare re-ask
either finds items and does nothing (the game's own rule), or puts one more
refill into a genuinely empty slot. Nothing is lost, nothing grows without
bound; the only cost is a few extra port-10 events. The program is
byte-identical except for this one word.

## How it's applied here

In `rpcs3/Emu/Cell/PPUModule.cpp`, the embedded-SPU hook computes each SPU
program's content hash. When it matches the collide program
(`SPU-5a40e927095145ed96e9dcae443a9e0daf1cef59`), we write `0x21005588` at LS
`0x1A3AC` — **after verifying the original `0x20005592` is there** (if it
isn't, we log a warning and touch nothing). It's baked in (not a `patch.yml`)
because the PS5 build has no patch-manager UI.

## Evidence

- The equivalent source-level change in a **native recompile** of the game
  (ps3recomp) eliminated the freeze over extended hard play (chapter 2-2
  fights, thrown shields/tables, XP jars), with the re-ask firing thousands of
  times per session.
- An SPU census during an emulated freeze showed one collide task stuck at
  `0x1A2DC`/`0x1A3B0` holding a reservation on the empty slot, the main thread
  parked with its "active workers" counter at 1, all job channels drained.

## Caveats / for upstream

- **Hash key** is for the BCUS98132 (US) build. Other regions/patches may ship a
  different build → a different `SPU-<sha1>`; recompute from the
  `SPU executable hash` line `ppu_loader` prints at load.
- **Queue depth:** the fix makes the game ask more often (~25/s in heavy
  scenes). The `memserv` queue holds 10 events and the game ignores `EBUSY`
  from `sys_spu_thread_send_event`, so a full queue could (rarely) drop an ask
  and re-wedge a waiter. Ship-quality companion: make that send wait for room.
- A `patch.yml` version of this same fix (for the upstream patch manager,
  desktop RPCS3) accompanies this work and is the form intended for
  `rpcs3/rpcs3`.

*This patch changes only the game's own SPU code and no emulation behavior; no
game data or assets are involved.*
