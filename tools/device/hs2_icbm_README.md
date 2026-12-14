# Standalone HS2 CAN ICBM — 2025 Ford Maverick on BluePilot `bp-7.1-tron`

A zero-patch implementation of intelligent cruise-button management (ICBM) for a 2025 Maverick
XLT running BluePilot `bp-7.1-tron`. The truck ships ACC with no curve slow-down and no automated
follow-distance change. This daemon adds both **without editing `/data/openpilot`**: it presses the
steering column's own cruise buttons on the HS2 CAN bus, so stock Ford ACC and AEB stay 100% in
control of the throttle and brakes.

Nothing here is endorsed by, affiliated with, or supported by BluePilot, sunnypilot, or comma.ai.
It transmits frames on a safety-relevant bus. Read the whole page before running it live.

## What it does

| feature | mechanism |
|---|---|
| Curve slow-down | reads `smartCruiseControl.map/vision.vTarget`, converts a target below the saved set speed into `Set-` clicks |
| Curve exit | 3.0 s hold + < 0.75 m/s² lateral-g gate, then `Set+` recovery to the saved speed |
| Lead pre-braking | `radarState` closing-rate estimate → early `Set-` steps before a real stop |
| Standstill resume | forwards `carControl.cruiseControl.resume` / lead-departure onto the `Res+` button |
| Dynamic follow gap | cycles the `Gap` button from speed bands + rain (wiper status) + same-speed close cut-in. Bands split at 35 / 55 mph; default bars city 1, suburban 2, highway 2 (`--gap-band-edges`, `--gap-band-bars`); rain adds 1, so a wet highway is 3 bars |
| Anti-chatter | one downward ratchet per event, min drop / entry persistence / flicker-gap filters, monotonic recovery |
| Speed memory after a brake (opt-in, `--enable-saved-restore`) | if you brake while the daemon has lowered the set speed, the Ford remembers the lowered value; a `Res` within 180 s climbs back to the speed you had set. A `Set+` engage still means "set my current speed". Off by default; not road-validated |

## Hardware

* Tap **SCCM `C226A` pins 5/6** (`VDB25 GN-OG` / `VDB26 GY-BU`) — HS2 CAN, 500 kbps. Back-probe or
  Posi-Tap; the connector sits behind the lower steering-column shroud and contains no airbag wiring.
* Any **isolated `slcan` USB-CAN adapter** (CANable 2.0 class) with the 120 Ω terminator switch OFF.
* On AGNOS 19.9 the adapter enumerates as `/dev/ttyACM0` via `cdc_acm`; the `comma` user is in
  `dialout`, so no `sudo` is needed.
* `0x083` `Steering_Data_FD1` is received at a stable 10.0 Hz — the daemon phase-locks its
  transmissions to that cadence.

## Params required

The planners only publish a target speed when these are enabled. Set them with `Params().put(..., block=True)`;
there is no portal UI for the JSON-valued ones.

| param | value | why |
|---|---|---|
| `IntelligentCruiseButtonManagement` | `1` | enables the in-tree ICBM gate |
| `SmartCruiseControlMap` | `1` | map-based curve targets |
| `SmartCruiseControlVision` | `1` | camera/VTSC curve targets |

The daemon itself needs no other param and writes none.

## `0x083` button bit map (2025 Maverick SCCM)

Idle frame is `00e0000002980000`, 10.0 Hz, 100 ms median period.

| button | byte | mask | notes |
|---|---|---|---|
| Cruise On/Off | 4 | `0x40` | `CcButtnOnOffPress` |
| Set+ | 3 | `0x08` | `CcAslButtnSetIncPress` |
| Set− | 3 | `0x10` | `CcAslButtnSetDecPress` |
| Res+ | 3 | `0x02` | `CcAsllButtnResPress` (not `res_inc`) |
| Cancel | 1 | `0x01` | `CcAslButtnCnclPress` |
| Follow Gap | 4 | `0x01` | `AccButtnGapTogglePress`, single button that cycles 4→3→2→1 |
| Lane Centering | 5 | `0x01` | `TjaButtnOnOffPress` |

## Decision pipeline

1. `Set+`/`Set−` are the only actuators; target = `min(saved speed, active vTarget)`, floored at 15 mph.
2. Curve slowdowns are capped to a 30% drop of the saved speed, so map noise cannot command 15 mph.
3. A curve entry must exceed a minimum drop, persist, and tolerate a short flicker gap; a downward
   ratchet keeps one speed through the bend.
4. Recovery is blocked while lateral acceleration is above the gate, at standstill, while a lead
   is limiting, or while closing on a lead inside 25 s time-to-contact (pre-braking starts at 18 s, so the
   two never meet), and for 3 s after the daemon's last `Set−` or closing-lead reading. While a slower lead
   is closing, recovery climbs only to the lead's speed + 3 mph. It steps back to the saved speed only, and
   none of this ever delays a `Set−`.
5. Every physical button press seen on the bus wins instantly: TX is yielded for 2 s.

## Transport: why a click is not just a frame

The SCCM re-sends its own `0x083` every 100 ms and stomps a synthetic frame that lands too close to
its idle slot. The daemon therefore waits for a fresh SCCM frame and transmits in the `[12 ms, 35 ms]`
window after it, guaranteeing ~65–88 ms of clean hold. Measured: frames with ≥39 ms until the next
idle were acknowledged 36/36; frames within 32 ms of it were dropped 9/9.

Clicks are counted, not assumed: a `Set−` stays owed until `carState.cruiseState.speedCluster`
actually moves. Timeouts retry, and a dead bus latches instead of silently spinning.

## Safety properties

* `--dry-run` is the default: the adapter is put in hardware listen-only mode, so TX is impossible.
* Live TX requires **both** `--live-tx` and `--confirm-tx`.
* Any physical steering-wheel button on the bus aborts TX immediately.
* Brake or gas pedal, disengagement, or a cluster speed below 15 mph resets state.
* The daemon never touches throttle, brakes, steering, or the panda firmware.

## Known limits

* It can only move the **ACC set speed**. It cannot brake; a real deceleration still has to come
  from stock ACC reacting to a lead vehicle.
* 15 mph floor. Below that the buttons do nothing useful.
* Requires ACC engaged and a saved set speed; `cruiseState` must be valid.
* Phantom radar returns, map errors, and the curve-target quality come from the upstream planners,
  not from this daemon — it trusts their targets, with only the drop cap and lateral-g gate as guards.
* Follow-gap changes are audible/visible on the cluster; each press pops the gap menu.
* Not validated on any vehicle other than the author's 2025 Maverick XLT.

## Install and run

```bash
scp hs2_icbm_daemon.py comma@<device>:~/
# listen-only smoke test first — zero TX possible
ssh comma@<device> '/usr/local/venv/bin/python /data/hs2_icbm_daemon.py --dry-run --seconds 30'

# live, all phases, logged to /data
ssh comma@<device> 'tmux new -d -s hs2_icbm "/usr/local/venv/bin/python /data/hs2_icbm_daemon.py \
  --live-tx --confirm-tx --no-mtsc --no-alpha-hint \
  --enable-lead-prebrake --enable-auto-resume --enable-dynamic-gap \
  --log-jsonl /data/hs2_icbm_live.jsonl 2>&1 | tee /data/hs2_icbm_live.log"'
```

Live debug view (optional, read-only): add `--live-state /dev/shm/hs2_icbm_state.json` to the daemon and run
`hs2_icbm_dash.py --state /dev/shm/hs2_icbm_state.json` beside it, then open `http://<device>:8099/` on a phone
on the same network. The daemon writes the file at 4 Hz from values it already computed; a failed write is
counted and ignored, never raised. The page server only reads that file, with one optional exception: given
`--control FILE --pin-file FILE` (daemon: `--control FILE`), a PIN-protected `POST /control` can pause ICBM
or switch a feature. The daemon decides: off any time (if that feature was holding the speed down, the
speed the cluster lands on becomes your set speed, so nothing climbs back), on only with cruise off or
stopped, refused requests are never retried, and a daemon restart returns to the start-up flags.

Host unit tests (no device needed):

```bash
python3 -m unittest tools/host/test_hs2_icbm_daemon.py -v
```

## Dashcam lock

BluePilot's own **Settings → Toggles → "enable sunnypilot"** switch (param `OpenpilotEnabledToggle`)
puts openpilot in dashcam mode, but it does not stop this daemon: the daemon transmits through the HS2
adapter, not through the panda. So the daemon reads the same param once a second (`--op-enabled-param`,
default the param name `OpenpilotEnabledToggle`, located through openpilot's own `Params`; a value with a
`/` is used as a file path; empty string disables the lock). While it reads `0` the
daemon sends nothing at all: no speed presses, no gap presses, no auto-resume, no saved-speed restore. A
change of the switch takes effect only with cruise off or at a standstill; until then the phone page shows
it as waiting. Entering or leaving the lock clears the daemon's hold, credits and saved-speed memory. A
missing param counts as on, as it does for openpilot.

## Status of this copy

- This branch carries batches **B1–B4**, none of them road-validated and none externally reviewed in this form:
  - **B1:** time-to-contact gate on lead pre-braking (18 s), a debounced downward ratchet, and no gap presses
    below 15 mph (3 mph hysteresis). Review fixes included: a one-tick dip can no longer latch, gas inside the
    latch window overrides the slowdown, and floor crossings cannot bypass the 6-press cap. A dip shorter than
    0.5 s costs one 1 mph `Set−`/`Set+` round trip; the owner accepts that.
  - **B2/B3:** speed-band table (`--gap-band-edges`, `--gap-band-bars`), highway default now 2 bars.
  - **B4 (off by default):** `--enable-saved-restore`, see the feature table.
  - **Run-10 fixes:** no `Set+` recovery while closing on a lead inside 18 s time-to-contact; one
    `saved_capture` record per brake press.
  - **Runs 11–12 fixes (hysteresis):** the recovery hold widened to 25 s, a 3 s wait before any `Set+`
    after the daemon's last `Set−`, and recovery capped at a closing lead's speed + 3 mph. On the truck
    since 2026-12-13 (md5 `888449a2…`; then `f7ed2e94…`, which adds the live debug feed and the anti-surge
    fixes with anti-surge still off; then `127f4ab0…`, which adds PIN-gated runtime feature switches for
    the phone page; since 2026-12-14 `a59ae3d4…` with the dashcam lock, `hs2_icbm_dash.py` `41a1d9c3…`),
    not yet driven. The lock was checked on the truck while parked: switch off → "DASHCAM lock ON" within
    a second, switch back on → lock off. A replay of runs 11–12 through this code (96 %
    of the real presses reproduced) gave 0 reversals vs 9 under the run-10 rules.
- One drive on B1–B4 (daemon md5 `c8ec0e2e…`, B4 on, 2026-12-13): 3/3 restores, the `Res` premise held, no
  pedal after any suppressed far lead; 4 fast reversals in one lead-following stretch, which the run-10 fixes
  address. The run-10 fixes (md5 `642acd96…`) run on the truck since 2026-12-13 with B4 on; two drives on
  them (runs 11–12) still logged 11 fast reversals, all at the single 18 s hold edge.
- Do not treat the branch tip as validated. The validated base remains upstream `bp-7.1-tron @ e158897fb`.

## Validation

Measured on the author's truck over several daytime drives, stock BluePilot `bp-7.1-tron` with only
the three Params above:

* 621 button pulses in one 57-minute two-drive sample, 0 transport stalls, 0 dropped-click latches.
* 4/4 standstill auto-resumes without touching the pedals.
* Curve slow-downs of 2–7 mph on open-road bends, with no oscillation and no map-triggered dive to the floor.
* Follow-gap changes tracked speed bands and rain, with the known cosmetic issue that a change can fire
  while rolling to a stop.

## License

Provided as-is, no warranty, for research use on your own vehicle. The surrounding repo is MIT;
treat this file the same way. Ford module programming, airbag wiring, and any change to the ACC
radar or IPMA are out of scope and were never attempted.
