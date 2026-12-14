#!/usr/bin/env python3
"""Zero-patch standalone HS2 CAN (/dev/ttyACM0) ICBM daemon for 2025 Ford Maverick TRON.

Runs alongside stock BluePilot bp-7.1-tron (zero /data/openpilot edits) on comma four:
  - Subscribes to Cereal (carState, carControl, longitudinalPlanSP, radarState, modelV2)
  - Reads live SCCM 0x083 frames on /dev/ttyACM0 (Jhoinrch RH02 PRO / CANable 2.0 slcan)
  - Drives stock Ford ACC set speed via post-RX synced 0x083 pulses down to 15 mph
    while keeping stock Ford ACC + AEB 100% ON and preserving instant physical driver priority.

Safety defaults:
  - Runs in --dry-run (hardware listen-only M1+O, zero TX possible) unless BOTH
    --live-tx and --confirm-tx are explicitly passed.
  - Any physical steering-wheel cruise/gap button observed on /dev/ttyACM0 RX
    (never echoed from our own TX) immediately yields TX for 2.0 s.
  - Conserved pulse-credit transport clears owed Set+/Set- debt ONLY on real
    carState.cruiseState.speedCluster ACK (never forgiven on timeout).

Usage:
  # Dry-run on comma four (listen-only M1+O, logs intended clicks to /tmp/hs2_icbm.jsonl):
  /usr/local/venv/bin/python /data/hs2_icbm_daemon.py --dry-run

  # Live Phase 2 (MTSC + VTSC + AlphaEarlyHint, 15 mph floor):
  /usr/local/venv/bin/python /data/hs2_icbm_daemon.py --live-tx --confirm-tx

  # Live Phase 2 + Phase 3 (add smooth lead pre-braking & lane-change anti-surge):
  /usr/local/venv/bin/python /data/hs2_icbm_daemon.py --live-tx --confirm-tx \
      --enable-lead-prebrake --enable-antisurge
"""

from __future__ import annotations

import argparse
import collections
import dataclasses
import glob
import json
import math
import os
import select
import signal
import sys
import termios
import time
from typing import Any

ADDR_083 = 0x083
ADDR_18A = 0x18A
MS_TO_MPH = 2.2369362920544
MPH_TO_MS = 1.0 / MS_TO_MPH
V_UNSET_MS = 90.0  # > ~201 mph; sunnypilot V_CRUISE_UNSET is 255.0

# Verified in ford_lincoln_base_pt.dbc BO_ 131 Steering_Data_FD1 (WiprFront_D_Stat, byte 0 bits 3..0 [C][V]):
# 4=MAN_INT_ON, 5=MAN_LOW, 6=MAN_HIGH, 9=AUTO_LOW, 10=AUTO_HIGH (ignores 0..3 off, 7 mist, 8 wash, 15 nodata)
ACTIVE_RAIN_WIPER_STATES = frozenset({4, 5, 6, 9, 10})

# Verified live on 2025 Maverick XLT Hybrid HS2 CAN (SCCM C226A, 2026-12-12 [V]):
BUTTON_BITS: dict[str, tuple[int, int]] = {
    "cancel":     (1, 0x01),  # CcAslButtnCnclPress
    "res":        (3, 0x02),  # CcAsllButtnResPress
    "set_inc":    (3, 0x08),  # CcAslButtnSetIncPress
    "set_dec":    (3, 0x10),  # CcAslButtnSetDecPress
    "gap_toggle": (4, 0x01),  # AccButtnGapTogglePress
    "btn_on_off": (4, 0x40),  # CcButtnOnOffPress
    "tja_toggle": (5, 0x01),  # TjaButtnOnOffPress
}

# Physical cruise/gap/lane button abort mask per byte in SCCM 0x083 RX
PHYSICAL_ABORT_MASK: dict[int, int] = {
    1: 0x1F,
    2: 0x3F,
    3: 0xFF,
    4: 0xE1,
    5: 0x01,
}


def detect_physical_buttons(data: bytes) -> list[str]:
    """Return active physical cruise/gap/lane button names in an 8-byte SCCM 0x083 frame."""
    if len(data) != 8:
        return []
    hits: list[str] = []
    for name, (bi, mask) in BUTTON_BITS.items():
        if data[bi] & mask:
            hits.append(name)
    if not hits:
        for bi, mask in PHYSICAL_ABORT_MASK.items():
            if data[bi] & mask:
                hits.append(f"raw_b{bi}_0x{data[bi] & mask:02x}")
    return hits


def build_083_tx_payload(base_data: bytes, button: str) -> bytes:
    """Mirror live 8-byte SCCM 0x083 frame and set exactly one requested button bit."""
    if len(base_data) != 8:
        raise ValueError(f"Expected 8-byte 0x083 base frame, got {len(base_data)}")
    if button not in BUTTON_BITS:
        raise ValueError(f"Unknown button {button!r}")
    bi, mask = BUTTON_BITS[button]
    out = bytearray(base_data)
    out[bi] |= mask
    return bytes(out)


def format_slcan_tx(arb_id: int, payload: bytes) -> bytes:
    return f"t{arb_id:03X}{len(payload)}{payload.hex().upper()}\r".encode("ascii")


def parse_slcan_line(line: bytes) -> tuple[int, bytes] | None:
    if not line or line[0:1] != b"t" or len(line) < 5:
        return None
    try:
        arb_id = int(line[1:4], 16)
        dlc = int(line[4:5], 16)
        if dlc > 8 or len(line) < 5 + 2 * dlc:
            return None
        return arb_id, bytes.fromhex(line[5:5 + 2 * dlc].decode("ascii"))
    except ValueError:
        return None


class SlcanHs2Link:
    """Non-blocking CANable 2.0 (canable2-fw) 500 kbps slcan link on /dev/ttyACM0.

    Uses M1+O (silent/listen-only) in dry_run mode and M0+O (normal) in live mode.
    """

    def __init__(self, port: str, dry_run: bool = True, delay_ms: float = 12.0):
        self.port = port
        self.dry_run = dry_run
        self.delay_ms = delay_ms
        self.fd: int | None = None
        self._buf = bytearray()
        self.last_083: bytes | None = None
        self.last_083_time: float = 0.0
        self.last_wiper_stat: int = 0
        self.rx_083_count: int = 0
        self.tx_count: int = 0

    def open(self) -> None:
        self.fd = os.open(self.port, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
        attrs = termios.tcgetattr(self.fd)
        attrs[0] = 0
        attrs[1] = 0
        attrs[2] = termios.CS8 | termios.CREAD | termios.CLOCAL
        attrs[3] = 0
        attrs[4] = termios.B115200
        attrs[5] = termios.B115200
        attrs[6][termios.VMIN] = 0
        attrs[6][termios.VTIME] = 0
        termios.tcsetattr(self.fd, termios.TCSANOW, attrs)
        termios.tcflush(self.fd, termios.TCIOFLUSH)

        # CANable 2.0 (normaldotcom/canable2-fw): M1=silent, M0=normal, then O=open
        for cmd in (b"C\r", b"S6\r", b"M1\r" if self.dry_run else b"M0\r", b"O\r"):
            os.write(self.fd, cmd)
            time.sleep(0.05)
        termios.tcflush(self.fd, termios.TCIFLUSH)

    def close(self) -> None:
        if self.fd is not None:
            try:
                os.write(self.fd, b"C\r")
                time.sleep(0.02)
            except OSError:
                pass
            try:
                os.close(self.fd)
            except OSError:
                pass
            self.fd = None

    def poll(self, timeout_s: float = 0.01) -> list[str]:
        """Drain incoming slcan frames; return any physical cruise/gap buttons seen on 0x083."""
        if self.fd is None:
            return []
        r, _, _ = select.select([self.fd], [], [], max(0.0, timeout_s))
        if r:
            try:
                chunk = os.read(self.fd, 8192)
                if chunk:
                    self._buf.extend(chunk)
            except BlockingIOError:
                pass

        physical_hits: list[str] = []
        now = time.monotonic()
        while True:
            idx_r = self._buf.find(b"\r")
            idx_n = self._buf.find(b"\n")
            idxs = [i for i in (idx_r, idx_n) if i != -1]
            if not idxs:
                break
            cut = min(idxs)
            line = bytes(self._buf[:cut])
            del self._buf[:cut + 1]
            parsed = parse_slcan_line(line)
            if parsed and parsed[0] == ADDR_083 and len(parsed[1]) == 8:
                data = parsed[1]
                self.rx_083_count += 1
                self.last_083_time = now
                self.last_wiper_stat = data[0] & 0x0F
                hits = detect_physical_buttons(data)
                if hits:
                    physical_hits.extend(hits)
                else:
                    self.last_083 = data
        return physical_hits

    def send_button(
        self,
        button: str,
        now: float,
        dual_hold: bool = False,
        max_since_rx_ms: float = 35.0,
    ) -> tuple[bool, str, list[str]]:
        """Transmit one phase-locked post-RX 0x083 pulse (or log-only if dry_run).

        Measured on 2025 Maverick (route 00000056 [V]): 36/36 pulses with >=39 ms
        before the next 100 ms SCCM idle frame ACKed cleanly, while 9/9 dropped
        pulses landed <=32 ms before SCCM idle. Waiting for a fresh SCCM RX when
        since_rx_ms > max_since_rx_ms guarantees >=65 ms clean pulse width.
        """
        if self.last_083 is None or (now - self.last_083_time) > 0.25:
            return False, "stale_or_missing_083", []
        if self.dry_run:
            tx_payload = build_083_tx_payload(self.last_083, button)
            self.tx_count += 1
            return True, f"dry_run:{tx_payload.hex()}", []
        if self.fd is None:
            return False, "port_closed", []

        # Phase-lock to [delay_ms, max_since_rx_ms] after a fresh SCCM 0x083 RX
        cur = time.monotonic()
        since_rx_ms = (cur - self.last_083_time) * 1000.0
        if since_rx_ms > max_since_rx_ms:
            prev_rx_count = self.rx_083_count
            deadline = cur + 0.13
            while time.monotonic() < deadline:
                hits = self.poll(timeout_s=0.005)
                if hits:
                    return False, f"aborted_physical_rx:{','.join(hits)}", hits
                if self.rx_083_count != prev_rx_count:
                    break
            cur = time.monotonic()
            since_rx_ms = (cur - self.last_083_time) * 1000.0
            if since_rx_ms > max_since_rx_ms:
                return False, "missed_sccm_rx_window", []

        if since_rx_ms < self.delay_ms:
            time.sleep((self.delay_ms - since_rx_ms) / 1000.0)
            # Re-check RX right before firing so we never collide with a physical press
            hits = self.poll(timeout_s=0.0)
            if hits:
                return False, f"aborted_physical_rx:{','.join(hits)}", hits

        tx_payload = build_083_tx_payload(self.last_083, button)
        wire = format_slcan_tx(ADDR_083, tx_payload)
        os.write(self.fd, wire)
        if dual_hold:
            # Second frame at +38 ms stays well inside the same 100 ms SCCM slot (~50 ms margin)
            time.sleep(0.038)
            os.write(self.fd, wire)
        self.tx_count += 1
        return True, f"tx:{tx_payload.hex()}", []


@dataclasses.dataclass
class VehicleSnapshot:
    """Clean, Cereal-independent snapshot fed into TargetArbitrator & BoundedButtonTransport."""
    now: float
    v_ego_ms: float
    cluster_mph: int
    cruise_enabled: bool
    cruise_available: bool
    standstill: bool
    gas_pressed: bool
    brake_pressed: bool
    left_blinker: bool
    right_blinker: bool
    cruise_standstill: bool = False
    cc_resume: bool = False
    lat_accel_ms2: float = 0.0
    # BluePilot longitudinalPlanSP sub-targets (m/s, >= V_UNSET_MS when inactive)
    scc_map_enabled: bool = False
    scc_map_active: bool = False
    scc_map_v_target_ms: float = 255.0
    scc_vision_enabled: bool = False
    scc_vision_active: bool = False
    scc_vision_v_target_ms: float = 255.0
    sla_active: bool = False
    sla_v_target_ms: float = 255.0
    # Optional Phase 2 AlphaEarlyHint inputs (modelV2)
    model_desired_accel: float = 0.0
    model_v_3_10s_p20_ms: float | None = None
    # Optional Phase 3 lead inputs (radarState.leadOne)
    lead_status: bool = False
    lead_d_rel_m: float = 255.0
    lead_v_ms: float = 0.0
    # Optional Phase 4 dynamic follow-gap inputs (0x18A ACCDATA_3 + 0x083 wiper stat)
    gap_bars: int = 0  # 1..4 live bar setting (0 = unknown)
    gap_popup_open: bool = False
    wiper_stat: int = 0
    # Physical steering-wheel buttons observed on /dev/ttyACM0 RX this tick
    physical_rx_buttons: tuple[str, ...] = ()


@dataclasses.dataclass
class DaemonConfig:
    floor_mph: int = 15
    curve_max_drop_frac: float = 0.30
    curve_min_drop_mph: int = 2
    curve_entry_persist_s: float = 0.15
    curve_entry_gap_tol_s: float = 0.25
    max_burst: int = 3
    set_minus_interval_s: float = 0.20
    set_plus_interval_s: float = 0.38
    ack_timeout_s: float = 1.2
    max_ack_timeout_retries: int = 3
    driver_yield_s: float = 2.0
    recovery_max_lat_accel_ms2: float = 0.75
    # Run 10 (t = 941.2): a one-tick drop in the leadPrebrake demand let a Set+ toward saved go out while the
    # car ahead was 14 s away and closing; Set- resumed 0.2 s later. No Set+ while closing on a lead inside
    # this time-to-contact. 0 disables.
    # Runs 11-12 (C1, hysteresis): at 18 s, the same number as the prebrake gate, a TTC jittering +-2 s
    # crossed it both ways and Set-/Set+ alternated every 0.3-0.8 s (11 fast reversals). Prebrake still
    # fires at <= 18 s; recovery now waits until the lead is past 25 s (legit prebrakes max 15.7 s, false
    # highway ones start 23.6 s, section 14.33).
    recovery_hold_lead_ttc_s: float = 25.0
    # C2 (dwell): no Set+ until this long after the daemon's last Set- AND after the last closing-lead
    # reading inside recovery_hold_lead_ttc_s. Covers a lead that stops closing for a moment (TTC reads 0)
    # and a curve demand that lifts right after its last click. Only Set+ waits; Set- is never delayed. 0 disables.
    recovery_dwell_s: float = 3.0
    # C3 (lead-speed cap): while a slower lead within lead_follow_cap_max_d_m is closing, recovery may climb
    # to the lead's speed + lead_follow_cap_margin_mph only. The old cap took the higher of that and
    # (own speed + margin), so at 55 mph behind a 48 mph car it still allowed 57.
    recovery_cap_to_closing_lead: bool = True
    hold_release_delay_s: float = 1.8
    curve_hold_release_delay_s: float = 3.0
    # B1: a downward ratchet must be demanded for this long before it is retained. The click itself
    # is never delayed; only the retained recovery target lags.
    hold_latch_persist_s: float = 0.5
    hold_latch_gap_tol_s: float = 0.4
    # Feature toggles
    enable_mtsc: bool = True
    enable_vtsc: bool = True
    enable_sla: bool = False
    enable_alpha_hint: bool = True
    enable_lead_prebrake: bool = False
    enable_antisurge: bool = False
    enable_auto_resume: bool = False
    enable_dynamic_gap: bool = False
    # B4 (opt-in): after a brake while the daemon had lowered the Ford's set speed, a Res engage climbs
    # back to the driver's pre-slowdown speed instead of the lowered one the Ford remembers.
    enable_saved_restore: bool = False
    saved_restore_min_gap_mph: int = 2       # capture only if the daemon had lowered the set speed this much
    saved_restore_expiry_s: float = 180.0
    saved_restore_res_window_s: float = 1.0  # the engage must follow a physical Res within this
    saved_restore_cluster_tol_mph: int = 1   # ...and land on the set speed the Ford showed while disengaged
    # AlphaEarlyHint tuning
    alpha_hint_min_v_mph: float = 25.0
    alpha_hint_drop_mph: float = 4.0
    alpha_hint_persist_s: float = 0.6
    alpha_hint_cooldown_s: float = 2.5
    alpha_hint_max_steps: int = 2
    # Lead pre-brake & traffic-speed recovery cap tuning
    lead_prebrake_max_d_m: float = 145.0
    lead_prebrake_max_ttc_s: float = 18.0  # B0: label only; B1 enforces it
    lead_prebrake_min_v_rel_ms: float = 3.0
    lead_prebrake_a_req_thresh: float = 0.95
    lead_prebrake_comfort_decel: float = 0.95
    lead_prebrake_persist_s: float = 0.20
    lead_follow_cap_max_d_m: float = 70.0
    lead_follow_cap_margin_mph: int = 3
    # Anti-surge tuning
    antisurge_min_gap_mph: float = 3.5
    antisurge_ramp_interval_s: float = 1.0
    antisurge_lead_max_d_m: float = 100.0  # a lead this close that holds us >= min_gap under saved "limits" us
    antisurge_lead_jump_m: float = 8.0     # dRel this much farther than the limiting lead = the lead changed
    antisurge_lead_left_persist_s: float = 0.25  # ...for this long: one-tick radar dropouts are not a lane change
    # Auto-resume tuning
    auto_resume_standstill_s: float = 2.5
    auto_resume_lead_v_ms: float = 0.7
    auto_resume_lead_d_open_m: float = 1.0
    auto_resume_cooldown_s: float = 1.5
    # Dynamic follow-gap tuning (Phase 4)
    # B2: band edges (city|suburban, suburban|highway) and the bar for each of the three bands. This is
    # the durable interface a later Param would write. Exactly two edges: the band machine below is a
    # two-edge, three-band implementation.
    gap_band_edges_mph: tuple[float, float] = (35.0, 55.0)
    gap_band_bars: tuple[int, int, int] = (1, 2, 2)  # B3: highway 3 -> 2 bars (owner: "too large on the highway")
    gap_hysteresis_mph: float = 5.0
    gap_min_change_mph: float = 15.0  # B1: no gap presses while crawling to a stop
    gap_min_change_hyst_mph: float = 3.0  # B1 fix: resume only at >= floor + this after a dip below it
    gap_band_persist_s: float = 8.0
    gap_change_cooldown_s: float = 10.0
    gap_press_interval_s: float = 0.45
    gap_max_presses_per_change: int = 6
    gap_fail_cooldown_s: float = 30.0
    gap_driver_yield_s: float = 60.0
    gap_rain_hold_s: float = 45.0
    gap_cutin_min_v_mph: float = 50.0
    gap_cutin_max_d_m: float = 22.0
    gap_cutin_max_dv_mph: float = 3.0
    gap_cutin_hold_s: float = 8.0


@dataclasses.dataclass
class TargetDecision:
    target_mph: int
    source: str
    reduction_active: bool
    reason: str = ""
    # B0 instrumentation: per-tick lead evaluation. Read-only; the emitter must never
    # re-derive these (that would duplicate the predicate and could drift from it).
    v_rel_ms: float = 0.0
    ttc_s: float = 0.0
    candidate: dict[str, Any] | None = None


class TargetArbitrator:
    """Computes desired ACC cluster setpoint from MTSC/VTSC/AlphaHint/LeadPrebrake/AntiSurge."""

    def __init__(self, cfg: DaemonConfig):
        self.cfg = cfg
        self._curve_start_t: float | None = None
        self._curve_last_seen_t: float = -1e9
        self._curve_active: bool = False
        self._alpha_start_t: float | None = None
        self._alpha_active: bool = False
        self._alpha_cooldown_until: float = -1e9
        self._lead_prebrake_start_t: float | None = None
        self._antisurge_active: bool = False
        self._antisurge_cap_mph: float = 255.0
        self._antisurge_last_step_t: float = 0.0
        self._prev_lead_limited: bool = False
        self._prev_lead_d_m: float = 0.0
        self._antisurge_saved_mph: int = 0
        self._limit_ref_t: float = -1e9
        self._lead_left_since: float | None = None

    def reset(self) -> None:
        self._curve_start_t = None
        self._curve_last_seen_t = -1e9
        self._curve_active = False
        self._alpha_start_t = None
        self._alpha_active = False
        self._alpha_cooldown_until = -1e9
        self._lead_prebrake_start_t = None
        self._antisurge_active = False
        self._antisurge_cap_mph = 255.0
        self._antisurge_last_step_t = 0.0
        self._prev_lead_limited = False
        self._prev_lead_d_m = 0.0
        self._antisurge_saved_mph = 0
        self._limit_ref_t = -1e9
        self._lead_left_since = None

    def compute(self, snap: VehicleSnapshot, saved_mph: int) -> TargetDecision:
        v_ego_mph = snap.v_ego_ms * MS_TO_MPH
        candidates: list[tuple[int, str, str]] = [(saved_mph, "cruise", "saved")]

        # Curve slowdowns (MTSC/VTSC) keep 15 mph floor (e.g. 20->15 in neighborhoods)
        # while capping max drop to 30% of saved_mph (e.g. 46->32 max), requiring >=3 mph
        # drop + 0.35 s persistence to start so 1-2 mph vision jitter never chatters.
        curve_min_mph = max(self.cfg.floor_mph, int(round(saved_mph * (1.0 - self.cfg.curve_max_drop_frac))))
        curve_raw: list[tuple[int, str, str]] = []

        # 1. BluePilot MTSC (Map Turn Speed Control)
        if self.cfg.enable_mtsc and snap.scc_map_enabled and snap.scc_map_v_target_ms < V_UNSET_MS:
            tgt = max(curve_min_mph, int(round(snap.scc_map_v_target_ms * MS_TO_MPH)))
            if tgt < saved_mph:
                curve_raw.append((tgt, "sccMap", f"mtsc={tgt}mph"))

        # 2. BluePilot VTSC (Vision Turn Speed Control)
        if self.cfg.enable_vtsc and snap.scc_vision_enabled and snap.scc_vision_v_target_ms < V_UNSET_MS:
            tgt = max(curve_min_mph, int(round(snap.scc_vision_v_target_ms * MS_TO_MPH)))
            if tgt < saved_mph:
                curve_raw.append((tgt, "sccVision", f"vtsc={tgt}mph"))

        if curve_raw:
            c_tgt, c_src, c_rsn = min(curve_raw, key=lambda item: item[0])
            drop_mph = saved_mph - c_tgt
            if self._curve_active:
                # Already committed to a curve slowdown -> track updates immediately
                self._curve_last_seen_t = snap.now
                candidates.append((c_tgt, c_src, c_rsn))
            elif drop_mph >= self.cfg.curve_min_drop_mph:
                if self._curve_start_t is None:
                    self._curve_start_t = snap.now
                self._curve_last_seen_t = snap.now
                if (snap.now - self._curve_start_t) >= self.cfg.curve_entry_persist_s:
                    self._curve_active = True
                    candidates.append((c_tgt, c_src, c_rsn))
            elif (snap.now - self._curve_last_seen_t) > self.cfg.curve_entry_gap_tol_s:
                self._curve_start_t = None
        elif (snap.now - self._curve_last_seen_t) > self.cfg.curve_entry_gap_tol_s:
            self._curve_start_t = None
            self._curve_active = False

        # 3. Optional SLA (Speed Limit Assist)
        if self.cfg.enable_sla and snap.sla_active and snap.sla_v_target_ms < V_UNSET_MS:
            tgt = max(self.cfg.floor_mph, int(round(snap.sla_v_target_ms * MS_TO_MPH)))
            if tgt < saved_mph:
                candidates.append((tgt, "sla", f"sla={tgt}mph"))

        # 4. Bounded AlphaEarlyHint (1-2 mph early vision curve precursor when no lead)
        if self.cfg.enable_alpha_hint:
            no_close_lead = (not snap.lead_status) or (snap.lead_d_rel_m > 45.0)
            drop_ok = (
                snap.model_v_3_10s_p20_ms is not None
                and (v_ego_mph - snap.model_v_3_10s_p20_ms * MS_TO_MPH) >= self.cfg.alpha_hint_drop_mph
            )
            cond = (
                v_ego_mph >= self.cfg.alpha_hint_min_v_mph
                and snap.cluster_mph >= saved_mph - self.cfg.alpha_hint_max_steps
                and no_close_lead
                and snap.model_desired_accel <= -0.1
                and drop_ok
            )
            if cond and snap.now >= self._alpha_cooldown_until:
                if self._alpha_start_t is None:
                    self._alpha_start_t = snap.now
                if (snap.now - self._alpha_start_t) >= self.cfg.alpha_hint_persist_s:
                    self._alpha_active = True
                    hint_mph = max(self.cfg.floor_mph, saved_mph - self.cfg.alpha_hint_max_steps)
                    candidates.append((hint_mph, "alphaHint", f"early_hint={hint_mph}mph"))
            else:
                if self._alpha_active:
                    self._alpha_active = False
                    self._alpha_cooldown_until = snap.now + self.cfg.alpha_hint_cooldown_s
                self._alpha_start_t = None

        # 5. Phase 3: Smooth lead pre-braking (only for real slowdowns/stops; hands-off in steady car-following)
        lead_probe: dict[str, Any] | None = None
        lead_ttc_s: float = 0.0
        lead_v_rel_ms: float = 0.0
        if self.cfg.enable_lead_prebrake and snap.lead_status and 0.5 < snap.lead_d_rel_m < self.cfg.lead_prebrake_max_d_m:
            v_lead_clamped = max(0.0, snap.lead_v_ms)
            v_lead_mph = v_lead_clamped * MS_TO_MPH
            v_rel_closing = snap.v_ego_ms - v_lead_clamped
            stop_dist = max(snap.lead_d_rel_m - 8.0, 4.0)
            a_req = (snap.v_ego_ms * snap.v_ego_ms - v_lead_clamped * v_lead_clamped) / (2.0 * stop_dist) if v_rel_closing > 0 else 0.0
            closing_fast_raw = v_rel_closing >= self.cfg.lead_prebrake_min_v_rel_ms and a_req >= self.cfg.lead_prebrake_a_req_thresh
            close_slowing_raw = (
                snap.lead_d_rel_m < 45.0
                and v_rel_closing >= 2.5
                and a_req >= self.cfg.lead_prebrake_a_req_thresh
                and (saved_mph - v_lead_mph) >= 6.0
            )
            # B1: a far lead is not an approaching stop. Time-to-contact separates the two populations
            # measured on the truck: legit pre-brake events max 15.7 s, false highway ones start 23.6 s.
            ttc_s = snap.lead_d_rel_m / v_rel_closing if v_rel_closing > 0.5 else 1e9
            lead_v_rel_ms = max(0.0, v_rel_closing)
            lead_ttc_s = ttc_s if ttc_s < 1e8 else 0.0
            ttc_ok = bool(lead_ttc_s) and lead_ttc_s <= self.cfg.lead_prebrake_max_ttc_s
            closing_fast = closing_fast_raw and ttc_ok
            close_slowing_lead = close_slowing_raw and ttc_ok
            # Candidate record = every non-TTC term held; `suppressed` names the gate that blocked it.
            v_safe_probe_mph = math.sqrt(max(0.0, v_lead_clamped * v_lead_clamped + 2.0 * self.cfg.lead_prebrake_comfort_decel * max(0.0, stop_dist - 10.0))) * MS_TO_MPH
            if close_slowing_raw:
                v_safe_probe_mph = min(v_safe_probe_mph, v_lead_mph)
            if (
                (closing_fast_raw or close_slowing_raw)
                and snap.v_ego_ms > self.cfg.floor_mph * MPH_TO_MS
                and v_safe_probe_mph <= v_ego_mph + 1.0
            ):
                lead_probe = {
                    "d_m": round(snap.lead_d_rel_m, 1),
                    "a_req": round(a_req, 2),
                    "v_ego_mph": round(v_ego_mph, 1),
                    "v_lead_mph": round(v_lead_mph, 1),
                    "v_rel_ms": round(lead_v_rel_ms, 2),
                    "ttc_s": round(lead_ttc_s, 1) if lead_ttc_s else None,
                    "suppressed": None if ttc_ok else "ttc_gate",
                }
            if snap.v_ego_ms > self.cfg.floor_mph * MPH_TO_MS and (closing_fast or close_slowing_lead):
                if self._lead_prebrake_start_t is None:
                    self._lead_prebrake_start_t = snap.now
                if (snap.now - self._lead_prebrake_start_t) >= self.cfg.lead_prebrake_persist_s:
                    # Smooth comfort regen target toward lead speed; never drag below lead's own speed
                    v_safe_sq = v_lead_clamped * v_lead_clamped + 2.0 * self.cfg.lead_prebrake_comfort_decel * max(0.0, stop_dist - 10.0)
                    v_safe_mph = math.sqrt(max(0.0, v_safe_sq)) * MS_TO_MPH
                    if close_slowing_lead:
                        v_safe_mph = min(v_safe_mph, v_lead_mph)
                    lead_floor_mph = max(self.cfg.floor_mph, int(round(v_lead_mph)))
                    if v_safe_mph <= v_ego_mph + 1.0:
                        tgt = max(lead_floor_mph, int(math.floor(v_safe_mph)))
                        if tgt < saved_mph:
                            candidates.append((tgt, "leadPrebrake", f"d={snap.lead_d_rel_m:.0f}m a_req={a_req:.2f}"))
            else:
                self._lead_prebrake_start_t = None
        else:
            self._lead_prebrake_start_t = None

        # 6. Phase 3B: Lane-change / lead-clear anti-surge. Held behind a slower car with the set speed
        # well above ours, the Ford takes the whole gap back as soon as that car leaves (runs 11-12: +10..17
        # mph at up to 1.4 m/s^2). Signalling, or the lead vanishing / changing to a farther one, caps the
        # set speed at v+2 and climbs it 1 mph per ramp interval back to saved.
        if self.cfg.enable_antisurge:
            lead_limited = (
                snap.lead_status
                and snap.lead_d_rel_m < self.cfg.antisurge_lead_max_d_m
                and (saved_mph - v_ego_mph) >= self.cfg.antisurge_min_gap_mph
            )
            blinker = snap.left_blinker or snap.right_blinker
            # The limiting lead is gone, or replaced by one >= jump farther, measured against the last tick it
            # limited us, and still so after persist_s (runs 11-12 replay: two one-tick dropouts each pressed
            # Set- 15-19 times under a per-tick rule).
            left_now = (snap.now - self._limit_ref_t) <= 1.0 + self.cfg.antisurge_lead_left_persist_s and (
                (not snap.lead_status)
                or (snap.lead_d_rel_m - self._prev_lead_d_m) >= self.cfg.antisurge_lead_jump_m
            )
            if left_now:
                if self._lead_left_since is None:
                    self._lead_left_since = snap.now
            else:
                self._lead_left_since = None
                if lead_limited:
                    self._limit_ref_t = snap.now
                    self._prev_lead_d_m = snap.lead_d_rel_m
            lead_left = (
                self._lead_left_since is not None
                and (snap.now - self._lead_left_since) >= self.cfg.antisurge_lead_left_persist_s
            )
            if (blinker and lead_limited) or lead_left:
                if not self._antisurge_active:
                    self._antisurge_active = True
                    self._antisurge_cap_mph = max(self.cfg.floor_mph, math.ceil(v_ego_mph) + 2)
                    if snap.cluster_mph < saved_mph:
                        # The daemon already holds the set speed down (prebrake hold or a recovery climbing back):
                        # cap from there, never press it lower -- a Set+ just sent would reverse within 0.2 s
                        # (runs 11-12 replay, t 18480 / 18657). +1 covers a Set+ already in flight.
                        self._antisurge_cap_mph = max(self._antisurge_cap_mph, float(snap.cluster_mph + 1))
                    self._antisurge_last_step_t = snap.now
                    self._antisurge_saved_mph = saved_mph
            self._prev_lead_limited = lead_limited
            if self._antisurge_active and saved_mph != self._antisurge_saved_mph:
                # The driver chose a new set speed: theirs wins (guard; the transport's driver yield already
                # covers the tested case).
                self._antisurge_active = False

            if self._antisurge_active:
                # Climb unless signalling, or a near lead in the new lane is slower than the cap allows
                # (cap stops at its speed + lead_follow_cap_margin, like C3). The old rule froze on ANY
                # lead, so a car 90 m ahead kept the set speed low indefinitely.
                catching = (
                    snap.lead_status
                    and snap.lead_d_rel_m < self.cfg.lead_follow_cap_max_d_m
                    and self._antisurge_cap_mph
                    >= max(0.0, snap.lead_v_ms) * MS_TO_MPH + self.cfg.lead_follow_cap_margin_mph
                )
                if blinker or catching:
                    self._antisurge_last_step_t = snap.now
                elif self._antisurge_cap_mph > snap.cluster_mph:
                    # Wait for the set speed to reach the cap (recovery dwell, pacing); the next step is a full
                    # interval after it does, or the cap runs ahead and the Set+ come in a burst.
                    self._antisurge_last_step_t = snap.now
                elif (snap.now - self._antisurge_last_step_t) >= self.cfg.antisurge_ramp_interval_s:
                    self._antisurge_cap_mph += 1.0
                    self._antisurge_last_step_t = snap.now
                cap_int = int(self._antisurge_cap_mph)
                if cap_int >= saved_mph:
                    self._antisurge_active = False
                else:
                    candidates.append((max(self.cfg.floor_mph, cap_int), "antiSurge", f"ramp={cap_int}mph"))

        best_mph, best_src, best_reason = min(candidates, key=lambda item: item[0])
        best_mph = max(self.cfg.floor_mph, min(saved_mph, best_mph))
        return TargetDecision(
            target_mph=best_mph,
            source=best_src,
            reduction_active=(best_src != "cruise" and best_mph < saved_mph),
            reason=best_reason,
            v_rel_ms=lead_v_rel_ms,
            ttc_s=lead_ttc_s,
            candidate=lead_probe,
        )


@dataclasses.dataclass
class ActionCommand:
    button: str | None  # "set_dec" | "set_inc" | "res" | None
    dual_hold: bool = False
    reason: str = ""
    target_mph: int = 0
    saved_mph: int = 0
    source: str = "cruise"
    pending_dec: int = 0
    pending_inc: int = 0


class BoundedButtonTransport:
    """Conserved pulse-credit / cluster-ACK cruise button scheduler with instant driver yield."""

    def __init__(self, cfg: DaemonConfig, arbitrator: TargetArbitrator | None = None):
        self.cfg = cfg
        self.arbitrator = arbitrator or TargetArbitrator(cfg)
        self.v_cruise_saved_mph: int | None = None
        self.last_cluster_mph: int | None = None
        self.pending_dec: int = 0
        self.pending_inc: int = 0
        self.last_tx_t: float = -1e9
        self.oldest_pending_t: float | None = None
        self.driver_yield_until: float = -1e9
        self.override_slowdown_event: bool = False
        self.hold_target_mph: int | None = None
        self.hold_source: str = ""
        self._lower_candidate_target: int | None = None
        self._lower_candidate_since: float = 0.0
        self._lower_candidate_last_t: float = -1e9
        self.last_reduction_t: float = -1e9
        self.ack_stalled: bool = False
        self.consecutive_ack_timeouts: int = 0
        self._sync_saved_mode: str | None = None  # "inc" | "dec" after physical RX tap
        self._standstill_since: float | None = None
        self._standstill_lead_d_m: float | None = None
        self._last_resume_t: float = -1e9
        # C2: time of the daemon's last Set- and of the last closing-lead reading inside the hold band.
        # Time-based, so not cleared by reset(): a re-engage seconds after a slowdown still waits.
        self._last_auto_dec_t: float = -1e9
        self._last_hold_band_t: float = -1e9
        # B0 instrumentation: per-tick decision snapshot for the emitter. None means "no decision was
        # computed this tick" (an early return above compute()), which the JSONL records as null rather
        # than a stale value from the previous tick.
        self.last_decision: TargetDecision | None = None
        self._saved_src: str = "none"
        # B4 memory. Survives reset(): it exists only between a captured brake and the next engage.
        self._mem_mph: int | None = None
        self._mem_cluster_mph: int | None = None
        self._mem_t: float = -1e9
        self._last_res_rx_t: float = -1e9
        # One-shot records for the JSONL emitter, rebuilt every step(); never read back by control code.
        self.events: list[dict[str, Any]] = []

    def _clear_credits(self) -> None:
        self.pending_dec = 0
        self.pending_inc = 0
        self.oldest_pending_t = None
        self.ack_stalled = False
        self.consecutive_ack_timeouts = 0

    def reset(self) -> None:
        self.v_cruise_saved_mph = None
        self._saved_src = "none"
        self.last_cluster_mph = None
        self._clear_credits()
        self.override_slowdown_event = False
        self.hold_target_mph = None
        self.hold_source = ""
        self._lower_candidate_target = None
        self._lower_candidate_since = 0.0
        self._lower_candidate_last_t = -1e9
        self._sync_saved_mode = None
        self._standstill_since = None
        self._standstill_lead_d_m = None
        self.arbitrator.reset()

    def _clear_memory(self, reason: str) -> None:
        if self._mem_mph is not None:
            self.events.append({"event": "saved_memory_cleared", "reason": reason, "mem_mph": self._mem_mph})
        self._mem_mph = None
        self._mem_cluster_mph = None
        self._mem_t = -1e9

    def _maybe_capture_memory(self, snap: VehicleSnapshot) -> None:
        """On a brake while engaged: remember the driver's speed if the daemon had lowered the set speed.

        cluster below saved can only be the daemon's doing -- a driver Set- moves saved with it -- so the
        Ford's own memory now holds the lowered value (E4a, t = 1052.72: 38 -> 22). No capture when the
        cluster is at saved (E4c): the Ford already remembers the right speed and Res restores it.
        """
        if not self.cfg.enable_saved_restore or not snap.brake_pressed or self.v_cruise_saved_mph is None:
            return
        if self.v_cruise_saved_mph - snap.cluster_mph < self.cfg.saved_restore_min_gap_mph:
            return
        # Run 10: the brake bit is set on every CAN frame of a press; record one capture, not 11-26.
        if (self._mem_mph, self._mem_cluster_mph) == (self.v_cruise_saved_mph, snap.cluster_mph):
            return
        self._mem_mph = self.v_cruise_saved_mph
        self._mem_cluster_mph = snap.cluster_mph
        self._mem_t = snap.now
        self.events.append({"event": "saved_capture", "mem_mph": self._mem_mph,
                            "cluster_mph": snap.cluster_mph, "v_mph": round(snap.v_ego_ms * MS_TO_MPH, 1)})

    def _consume_memory_on_engage(self, snap: VehicleSnapshot) -> None:
        """First engaged tick after a capture: restore only on a Res engage that landed where expected."""
        mem, mem_cluster = self._mem_mph, self._mem_cluster_mph
        res_engage = (snap.now - self._last_res_rx_t) <= self.cfg.saved_restore_res_window_s
        landed = mem_cluster is not None and abs(snap.cluster_mph - mem_cluster) <= self.cfg.saved_restore_cluster_tol_mph
        worth_it = mem is not None and mem >= snap.cluster_mph + self.cfg.saved_restore_min_gap_mph
        if res_engage and landed and worth_it:
            self.v_cruise_saved_mph = mem
            self._saved_src = "memory"
            # Prime the ACK baseline so the engage jump is never read as a driver drop/raise.
            self.last_cluster_mph = snap.cluster_mph
            self.events.append({"event": "saved_restore", "mem_mph": mem, "cluster_mph": snap.cluster_mph,
                                "engage_button": "res"})
            self._mem_mph = None
            self._mem_cluster_mph = None
            self._mem_t = -1e9
            return
        why = "set_engage" if not res_engage else ("res_landed_elsewhere" if not landed else "nothing_to_restore")
        self._clear_memory(f"engage_without_restore:{why}")

    def _reduction_pending(self, now: float) -> bool:
        """True while a slowdown is in progress, including before the ratchet has latched.

        B1 debounces the latch by `hold_latch_persist_s`, so "a hold exists" is the wrong test for a
        driver override: an active *or recent* reduction is the slowdown the driver is overriding.
        Used by both driver-override sites (physical Set+ and gas) so they cannot drift apart.
        """
        return self.hold_target_mph is not None or (
            now - self.last_reduction_t
        ) <= (self.cfg.hold_latch_persist_s + self.cfg.hold_latch_gap_tol_s)

    def _reconcile_cluster_ack(self, cluster_mph: int, now: float) -> None:
        """Clear owed credits ONLY on observed cluster speed movement."""
        if self.last_cluster_mph is None:
            self.last_cluster_mph = cluster_mph
            return
        delta = cluster_mph - self.last_cluster_mph
        if delta == 0:
            return
        self.last_cluster_mph = cluster_mph

        if delta < 0:
            steps = -delta
            if self.pending_dec > 0:
                acked = min(self.pending_dec, steps)
                self.pending_dec -= acked
                self.consecutive_ack_timeouts = 0
                unexplained = steps - acked
                if self.pending_dec == 0 and self.pending_inc == 0:
                    self.oldest_pending_t = None
                    self.ack_stalled = False
                if unexplained > 0:
                    # Driver pressed Set- or car dropped cluster speed beyond our credit
                    self.v_cruise_saved_mph = cluster_mph
                    self._saved_src = "driver"
                    self._clear_credits()
                    self.driver_yield_until = max(self.driver_yield_until, now + self.cfg.driver_yield_s)
            else:
                # Unsolicited drop -> treat as driver lowering desired speed
                self.v_cruise_saved_mph = cluster_mph
                self._saved_src = "driver"
                self._clear_credits()
                self.driver_yield_until = max(self.driver_yield_until, now + self.cfg.driver_yield_s)
        elif delta > 0:
            steps = delta
            if self.pending_inc > 0:
                acked = min(self.pending_inc, steps)
                self.pending_inc -= acked
                self.consecutive_ack_timeouts = 0
                unexplained = steps - acked
                if self.pending_dec == 0 and self.pending_inc == 0:
                    self.oldest_pending_t = None
                    self.ack_stalled = False
                if unexplained > 0:
                    self.v_cruise_saved_mph = max(self.v_cruise_saved_mph or cluster_mph, cluster_mph)
                    self._saved_src = "driver"
                    self._clear_credits()
                    self.driver_yield_until = max(self.driver_yield_until, now + self.cfg.driver_yield_s)
            else:
                # Unsolicited increase -> driver raised speed
                self.v_cruise_saved_mph = max(self.v_cruise_saved_mph or cluster_mph, cluster_mph)
                self._saved_src = "driver"
                if self.hold_target_mph is not None and cluster_mph > self.hold_target_mph:
                    self.override_slowdown_event = True
                self._clear_credits()
                self.driver_yield_until = max(self.driver_yield_until, now + self.cfg.driver_yield_s)

    def step(self, snap: VehicleSnapshot) -> ActionCommand:
        self.last_decision = None
        self.events = []
        if self._mem_mph is not None and (snap.now - self._mem_t) > self.cfg.saved_restore_expiry_s:
            self._clear_memory("expired")
        # 0. Hardware-clean physical steering-wheel button override on /dev/ttyACM0 RX
        if snap.physical_rx_buttons:
            self._clear_credits()
            self.driver_yield_until = max(self.driver_yield_until, snap.now + self.cfg.driver_yield_s)
            if "set_inc" in snap.physical_rx_buttons:
                if self._reduction_pending(snap.now):
                    self.override_slowdown_event = True
                self._sync_saved_mode = "inc"
                # Only while engaged: disengaged, the cluster shows the Ford's remembered set speed, and a
                # Set+ there engages at *current* speed (E4c: cluster read 45, engaged at 21). Writing the
                # remembered value into saved would make the daemon click back up to it if the engage tick
                # arrived before a disengaged tick reset saved.
                if snap.cruise_enabled and snap.cluster_mph >= self.cfg.floor_mph:
                    self.v_cruise_saved_mph = max(self.v_cruise_saved_mph or snap.cluster_mph, snap.cluster_mph)
                    self._saved_src = "driver"
            elif "set_dec" in snap.physical_rx_buttons:
                self._sync_saved_mode = "dec"
                if snap.cruise_enabled and snap.cluster_mph >= self.cfg.floor_mph:
                    self.v_cruise_saved_mph = snap.cluster_mph
                    self._saved_src = "driver"
            elif "cancel" in snap.physical_rx_buttons or "btn_on_off" in snap.physical_rx_buttons:
                # Cancel / cruise off is the driver discarding the speed: a later Res must not resurrect it.
                self._clear_memory("cancel" if "cancel" in snap.physical_rx_buttons else "cruise_off")
                self.reset()
            if "res" in snap.physical_rx_buttons:
                self._last_res_rx_t = snap.now
            return ActionCommand(
                button=None,
                reason=f"physical_rx_yield:{','.join(snap.physical_rx_buttons)}",
                target_mph=snap.cluster_mph,
                saved_mph=self.v_cruise_saved_mph or snap.cluster_mph,
            )

        # 1. Disengaged or invalid cluster speed -> reset cleanly
        if not snap.cruise_enabled or snap.cluster_mph < self.cfg.floor_mph:
            if snap.cruise_enabled is False and self.v_cruise_saved_mph is not None:
                self._maybe_capture_memory(snap)  # brake and disengage seen on the same tick
            elif self._mem_mph is not None and snap.cluster_mph >= self.cfg.floor_mph:
                # While disengaged the cluster shows the set speed the Ford remembers; Res resumes to it.
                self._mem_cluster_mph = snap.cluster_mph
            self.reset()
            return ActionCommand(button=None, reason="cruise_not_engaged", target_mph=snap.cluster_mph)

        # 2. Brake or gas pedal override -> immediate driver priority
        if snap.brake_pressed or snap.gas_pressed:
            self._maybe_capture_memory(snap)
            self._clear_credits()
            self.driver_yield_until = max(self.driver_yield_until, snap.now + self.cfg.driver_yield_s)
            # Same predicate as physical Set+: gas inside the 0.5 s latch window must also win, or the
            # slowdown resumes Set- once the yield expires (audit AUDIT-20261213-ICBM-B1B4-01 finding 2).
            if snap.gas_pressed and self._reduction_pending(snap.now):
                self.override_slowdown_event = True
                self.hold_target_mph = None
                self._lower_candidate_target = None
                self._lower_candidate_since = 0.0
            self.last_cluster_mph = snap.cluster_mph
            return ActionCommand(
                button=None,
                reason="pedal_override",
                target_mph=snap.cluster_mph,
                saved_mph=self.v_cruise_saved_mph or snap.cluster_mph,
            )

        # 3. Latch initial saved speed on fresh engage. Memory only exists between a capture and the next
        # engage, so its presence marks this as the first engaged tick (a disengaged physical Set+ can
        # pre-fill v_cruise_saved_mph, so "saved is None" alone would miss that engage).
        if self._mem_mph is not None:
            if self.v_cruise_saved_mph is None:
                self.v_cruise_saved_mph = snap.cluster_mph
                self._saved_src = "cluster"
                self.last_cluster_mph = snap.cluster_mph
            self._consume_memory_on_engage(snap)
        if self.v_cruise_saved_mph is None:
            self.v_cruise_saved_mph = snap.cluster_mph
            self._saved_src = "cluster"
            self.last_cluster_mph = snap.cluster_mph

        # 4. Reconcile cluster ACKs BEFORE computing new TX
        self._reconcile_cluster_ack(snap.cluster_mph, snap.now)

        # Settle saved speed cleanly to exact cluster_mph after a physical Set+/Set- tap
        if self._sync_saved_mode is not None:
            if self._sync_saved_mode == "inc":
                self.v_cruise_saved_mph = max(self.v_cruise_saved_mph, snap.cluster_mph)
                self._saved_src = "driver"
            elif self._sync_saved_mode == "dec":
                self.v_cruise_saved_mph = snap.cluster_mph
                self._saved_src = "driver"
            if snap.now >= self.driver_yield_until:
                self._sync_saved_mode = None

        # 5. Optional Phase 4 standstill Res+ auto-resume
        if self.cfg.enable_auto_resume:
            if snap.standstill:
                if self._standstill_since is None:
                    self._standstill_since = snap.now
                if snap.lead_status and snap.lead_d_rel_m < 30.0:
                    if self._standstill_lead_d_m is None:
                        self._standstill_lead_d_m = snap.lead_d_rel_m
                    else:
                        self._standstill_lead_d_m = min(self._standstill_lead_d_m, snap.lead_d_rel_m)

                hold_engaged = snap.cruise_standstill or (snap.now - self._standstill_since) >= self.cfg.auto_resume_standstill_s
                lead_d_opened = (
                    snap.lead_status
                    and self._standstill_lead_d_m is not None
                    and (snap.lead_d_rel_m - self._standstill_lead_d_m) >= self.cfg.auto_resume_lead_d_open_m
                    and snap.lead_v_ms >= 0.3
                )
                lead_moving = snap.lead_status and (snap.lead_v_ms >= self.cfg.auto_resume_lead_v_ms or lead_d_opened)
                trigger_resume = snap.cc_resume or (hold_engaged and lead_moving)
                if (
                    trigger_resume
                    and (snap.now - self._last_resume_t) >= self.cfg.auto_resume_cooldown_s
                    and snap.now >= self.driver_yield_until
                ):
                    self._last_resume_t = snap.now
                    src_rsn = "cc_resume" if snap.cc_resume else "lead_departed"
                    return ActionCommand(
                        button="res",
                        dual_hold=True,
                        reason=f"standstill_auto_resume:{src_rsn}",
                        target_mph=snap.cluster_mph,
                        saved_mph=self.v_cruise_saved_mph,
                        source="autoResume",
                    )
            else:
                self._standstill_since = None
                self._standstill_lead_d_m = None

        # 6. Respect driver yield cooldown
        if snap.now < self.driver_yield_until:
            return ActionCommand(
                button=None,
                reason="driver_yield_cooldown",
                target_mph=snap.cluster_mph,
                saved_mph=self.v_cruise_saved_mph,
            )

        # 7. Arbitrate target speed with downward curve ratchet (holds one solid speed through the bend)
        decision = self.arbitrator.compute(snap, self.v_cruise_saved_mph)
        self.last_decision = decision
        if 0.0 < decision.ttc_s <= self.cfg.recovery_hold_lead_ttc_s:
            self._last_hold_band_t = snap.now
        if decision.reduction_active and decision.source == "antiSurge" and self.hold_source in ("", "antiSurge"):
            # Anti-surge is its own smooth ramp: track it both ways. Through the latch below, the hold
            # would stay at the ramp's lowest value until demand rose 6 mph, then Set+ 6 at once -- the
            # surge it exists to prevent.
            self.last_reduction_t = snap.now
            self.hold_target_mph = decision.target_mph
            self.hold_source = "antiSurge"
            self._lower_candidate_target = None
            self._lower_candidate_since = 0.0
        elif decision.reduction_active:
            self.last_reduction_t = snap.now
            below = self.hold_target_mph is None or decision.target_mph < self.hold_target_mph
            if below:
                if self._lower_candidate_target is None:
                    self._lower_candidate_target = decision.target_mph
                    self._lower_candidate_since = snap.now
                elif decision.target_mph < self._lower_candidate_target:
                    # A falling ramp keeps its window, so a continuous 45 -> 15 step-down still
                    # ratchets instead of waiting for the ramp to pause.
                    self._lower_candidate_target = decision.target_mph
                elif decision.target_mph > self._lower_candidate_target:
                    # A rise discards the deeper value: a one-tick dip must not survive into the latch.
                    self._lower_candidate_target = decision.target_mph
                    self._lower_candidate_since = snap.now
                self._lower_candidate_last_t = snap.now
                if (snap.now - self._lower_candidate_since) >= self.cfg.hold_latch_persist_s:
                    self.hold_target_mph = self._lower_candidate_target
                    self.hold_source = decision.source
                    # Re-open the window at the value just latched, so a further step must earn its
                    # own 0.5 s. Without this, once the window matured any one-tick dip latched at once;
                    # with it, a ramp ratchets in <= 0.5 s steps and a dip still needs to persist.
                    self._lower_candidate_target = self.hold_target_mph
                    self._lower_candidate_since = snap.now
            else:
                # Demand is at or above the hold: no deeper value is pending. Discard the window, or it
                # ages while demand sits at the hold and a later one-tick dip latches at once (audit
                # AUDIT-20261213-ICBM-B1B4-01 finding 1).
                self._lower_candidate_target = None
                self._lower_candidate_since = 0.0
                if self.hold_target_mph is not None and decision.target_mph >= self.hold_target_mph + 6 and (snap.now - self.last_tx_t) >= 2.0:
                    # Only relax mid-event if demand genuinely rises >= 6 mph and settled for >= 2 s
                    self.hold_target_mph = decision.target_mph
        else:
            # Clear driver slowdown override once the underlying slowdown event finishes
            self.override_slowdown_event = False
            if (snap.now - self._lower_candidate_last_t) > self.cfg.hold_latch_gap_tol_s:
                self._lower_candidate_target = None
                self._lower_candidate_since = 0.0
            release_delay = (
                self.cfg.curve_hold_release_delay_s
                if self.hold_source in ("sccMap", "sccVision")
                else self.cfg.hold_release_delay_s
            )
            if self.hold_target_mph is not None and (snap.now - self.last_reduction_t) >= release_delay:
                self.hold_target_mph = None
                self.hold_source = ""

        # Retain ratcheted hold_target through active curve & brief dropout so VTSC jitter never chatters Set+/Set-
        if self.override_slowdown_event:
            # Driver overrode this slowdown via gas/Set+: block Set- but still allow Set+ recovery to saved_mph
            effective_target = self.v_cruise_saved_mph
            if snap.cluster_mph >= self.v_cruise_saved_mph and self.pending_inc == 0:
                return ActionCommand(
                    button=None,
                    reason="driver_overrode_slowdown",
                    target_mph=self.v_cruise_saved_mph,
                    saved_mph=self.v_cruise_saved_mph,
                    source=decision.source,
                    pending_dec=self.pending_dec,
                    pending_inc=self.pending_inc,
                )
        else:
            effective_target = decision.target_mph
            if self.hold_target_mph is not None:
                effective_target = min(effective_target, self.hold_target_mph)

        # 8. Conserved credit safety check with bounded self-healing on transient single-frame drop
        if self.ack_stalled:
            return ActionCommand(
                button=None,
                reason="ack_timeout_stalled",
                target_mph=effective_target,
                saved_mph=self.v_cruise_saved_mph,
                source=decision.source,
                pending_dec=self.pending_dec,
                pending_inc=self.pending_inc,
            )
        if self.oldest_pending_t is not None and (snap.now - self.oldest_pending_t) > self.cfg.ack_timeout_s:
            self.consecutive_ack_timeouts += 1
            if self.consecutive_ack_timeouts >= self.cfg.max_ack_timeout_retries:
                self.ack_stalled = True
                return ActionCommand(
                    button=None,
                    reason="ack_timeout_stalled",
                    target_mph=effective_target,
                    saved_mph=self.v_cruise_saved_mph,
                    source=decision.source,
                    pending_dec=self.pending_dec,
                    pending_inc=self.pending_inc,
                )
            # Clear stale credit after bounded timeout and impose brief backoff before retrying
            self.pending_dec = 0
            self.pending_inc = 0
            self.oldest_pending_t = None
            self.last_tx_t = snap.now
            return ActionCommand(
                button=None,
                reason=f"ack_timeout_retry_{self.consecutive_ack_timeouts}",
                target_mph=effective_target,
                saved_mph=self.v_cruise_saved_mph,
                source=decision.source,
            )

        # Never step cluster speed up while stopped at standstill
        if snap.standstill and effective_target > snap.cluster_mph:
            return ActionCommand(
                button=None,
                reason="hold_at_standstill",
                target_mph=snap.cluster_mph,
                saved_mph=self.v_cruise_saved_mph,
                source=decision.source,
                pending_dec=self.pending_dec,
                pending_inc=self.pending_inc,
            )

        # Cap Set+ recovery while lead-limited or crawling below floor_mph:
        # prevents cluster pumping 15 -> 48 while coming to a stop or yo-yoing 23 <-> 44 behind slow traffic.
        v_ego_mph = snap.v_ego_ms * MS_TO_MPH
        lead_limiting = (
            self.cfg.enable_lead_prebrake
            and snap.lead_status
            and snap.lead_d_rel_m < self.cfg.lead_follow_cap_max_d_m
            and (v_ego_mph < self.v_cruise_saved_mph - 3.0 or snap.lead_v_ms * MS_TO_MPH < self.v_cruise_saved_mph - 3.0)
        )
        if effective_target > snap.cluster_mph and (lead_limiting or v_ego_mph < self.cfg.floor_mph):
            traffic_cap_mph = max(self.cfg.floor_mph, int(math.floor(v_ego_mph)) + self.cfg.lead_follow_cap_margin_mph)
            if snap.lead_status and snap.lead_d_rel_m < self.cfg.lead_follow_cap_max_d_m:
                lead_cap_mph = max(self.cfg.floor_mph, int(math.ceil(max(0.0, snap.lead_v_ms) * MS_TO_MPH)) + self.cfg.lead_follow_cap_margin_mph)
                closing = (snap.v_ego_ms - max(0.0, snap.lead_v_ms)) > 0.5
                if self.cfg.recovery_cap_to_closing_lead and closing:
                    traffic_cap_mph = lead_cap_mph  # C3: a closing lead sets the cap, not our own speed
                else:
                    traffic_cap_mph = max(traffic_cap_mph, lead_cap_mph)
            if v_ego_mph < self.cfg.floor_mph and snap.lead_status and snap.lead_v_ms < 2.0:
                traffic_cap_mph = self.cfg.floor_mph
            capped = min(effective_target, max(snap.cluster_mph, traffic_cap_mph))
            if capped <= snap.cluster_mph:
                return ActionCommand(
                    button=None,
                    reason="recovery_capped_to_traffic",
                    target_mph=capped,
                    saved_mph=self.v_cruise_saved_mph,
                    source=decision.source,
                    pending_dec=self.pending_dec,
                    pending_inc=self.pending_inc,
                )
            effective_target = capped

        # Effective cluster speed including already-in-flight conserved credits
        projected_mph = snap.cluster_mph - self.pending_dec + self.pending_inc
        err = effective_target - projected_mph

        if err < 0:
            # Need Set-
            if self.pending_inc > 0:
                return ActionCommand(
                    button=None, reason="wait_inc_ack_before_dec", target_mph=effective_target,
                    saved_mph=self.v_cruise_saved_mph, source=decision.source,
                    pending_dec=self.pending_dec, pending_inc=self.pending_inc,
                )
            if self.pending_dec >= self.cfg.max_burst:
                return ActionCommand(
                    button=None, reason="dec_burst_full", target_mph=effective_target,
                    saved_mph=self.v_cruise_saved_mph, source=decision.source,
                    pending_dec=self.pending_dec, pending_inc=self.pending_inc,
                )
            if (snap.now - self.last_tx_t) < self.cfg.set_minus_interval_s:
                return ActionCommand(
                    button=None, reason="dec_pacing", target_mph=effective_target,
                    saved_mph=self.v_cruise_saved_mph, source=decision.source,
                    pending_dec=self.pending_dec, pending_inc=self.pending_inc,
                )
            self.pending_dec += 1
            self.last_tx_t = snap.now
            self._last_auto_dec_t = snap.now
            if self.oldest_pending_t is None:
                self.oldest_pending_t = snap.now
            return ActionCommand(
                button="set_dec",
                reason=decision.reason or "step_down",
                target_mph=effective_target,
                saved_mph=self.v_cruise_saved_mph,
                source=decision.source,
                pending_dec=self.pending_dec,
                pending_inc=self.pending_inc,
            )

        if err > 0:
            # Need Set+ recovery: gate on lateral G so we never accelerate mid-apex
            if abs(snap.lat_accel_ms2) > self.cfg.recovery_max_lat_accel_ms2:
                return ActionCommand(
                    button=None, reason="recovery_gated_lat_accel", target_mph=effective_target,
                    saved_mph=self.v_cruise_saved_mph, source=decision.source,
                    pending_dec=self.pending_dec, pending_inc=self.pending_inc,
                )
            if 0.0 < decision.ttc_s <= self.cfg.recovery_hold_lead_ttc_s:
                return ActionCommand(
                    button=None, reason="recovery_held_closing_lead", target_mph=effective_target,
                    saved_mph=self.v_cruise_saved_mph, source=decision.source,
                    pending_dec=self.pending_dec, pending_inc=self.pending_inc,
                )
            if self.cfg.recovery_dwell_s > 0.0 and (
                snap.now - max(self._last_auto_dec_t, self._last_hold_band_t)
            ) < self.cfg.recovery_dwell_s:
                return ActionCommand(
                    button=None, reason="recovery_dwell", target_mph=effective_target,
                    saved_mph=self.v_cruise_saved_mph, source=decision.source,
                    pending_dec=self.pending_dec, pending_inc=self.pending_inc,
                )
            if self.pending_dec > 0:
                return ActionCommand(
                    button=None, reason="wait_dec_ack_before_inc", target_mph=effective_target,
                    saved_mph=self.v_cruise_saved_mph, source=decision.source,
                    pending_dec=self.pending_dec, pending_inc=self.pending_inc,
                )
            if self.pending_inc >= self.cfg.max_burst:
                return ActionCommand(
                    button=None, reason="inc_burst_full", target_mph=effective_target,
                    saved_mph=self.v_cruise_saved_mph, source=decision.source,
                    pending_dec=self.pending_dec, pending_inc=self.pending_inc,
                )
            if (snap.now - self.last_tx_t) < self.cfg.set_plus_interval_s:
                return ActionCommand(
                    button=None, reason="inc_pacing", target_mph=effective_target,
                    saved_mph=self.v_cruise_saved_mph, source=decision.source,
                    pending_dec=self.pending_dec, pending_inc=self.pending_inc,
                )
            self.pending_inc += 1
            self.last_tx_t = snap.now
            if self.oldest_pending_t is None:
                self.oldest_pending_t = snap.now
            return ActionCommand(
                button="set_inc",
                reason="recover_to_saved",
                target_mph=effective_target,
                saved_mph=self.v_cruise_saved_mph,
                source=decision.source,
                pending_dec=self.pending_dec,
                pending_inc=self.pending_inc,
            )

        return ActionCommand(
            button=None,
            reason="on_target",
            target_mph=effective_target,
            saved_mph=self.v_cruise_saved_mph,
            source=decision.source,
            pending_dec=self.pending_dec,
            pending_inc=self.pending_inc,
        )


def decode_18a_gap(data: bytes) -> tuple[bool, int]:
    """Decode (AccTGap_B_Dsply popup_open, AccTGap_D_Dsply bars 1..4) from 0x18A ACCDATA_3."""
    if len(data) < 5:
        return False, 0
    b4 = data[4]
    popup_open = bool((b4 >> 3) & 0x01)
    bars = b4 & 0x07
    return popup_open, (bars if 1 <= bars <= 4 else 0)


def validate_gap_bands(edges: tuple[float, ...], bars: tuple[int, ...], hysteresis_mph: float) -> None:
    """Raise ValueError unless (edges, bars) is a table the two-edge band machine can run."""
    if len(edges) != 2:
        raise ValueError(f"gap band edges: need exactly 2, got {len(edges)}")
    if len(bars) != 3:
        raise ValueError(f"gap band bars: need exactly 3, got {len(bars)}")
    if not all(1 <= int(b) <= 4 and int(b) == b for b in bars):
        raise ValueError(f"gap band bars must be integers 1..4, got {bars}")
    lo, hi = edges
    if not 0.0 < lo < hi:
        raise ValueError(f"gap band edges must be positive and ascending, got {edges}")
    # Closer than 2x hysteresis and the 1->3 / 3->1 branches can skip the middle band entirely.
    if hi - lo < 2.0 * hysteresis_mph:
        raise ValueError(f"gap band edges {edges} must be >= 2 x hysteresis ({hysteresis_mph:g} mph) apart")


def parse_gap_band_arg(text: str, kind: type) -> tuple:
    try:
        return tuple(kind(x) for x in text.split(","))
    except ValueError as exc:
        raise argparse.ArgumentTypeError(f"expected comma-separated {kind.__name__}s, got {text!r}") from exc


class DynamicGapController:
    """Closed-loop Phase 4 dynamic ACC follow-gap controller via 0x083 gap_toggle + 0x18A readout.

    - Three speed bands split at `gap_band_edges_mph` (default 35 / 55 mph), each mapped to a bar by
      `gap_band_bars` (default city 1, suburban 2, highway 3)
      with +-5 mph hysteresis and 8 s persistence to keep the cluster popup quiet.
    - Rain (active front wipers): +1 bar (capped at Bar 4), held for 45 s between wipes.
    - Highway same-speed close cut-in (>=50 mph, d<22 m, |vEgo-vLead|<=3 mph):
      temporarily drops to Bar 1 for 8 s to avoid gap-rebuilding brake checks.
    - Any physical steering-wheel gap_toggle press pauses automatic changes for 60 s.
    """

    def __init__(self, cfg: DaemonConfig):
        validate_gap_bands(cfg.gap_band_edges_mph, cfg.gap_band_bars, cfg.gap_hysteresis_mph)
        self.cfg = cfg
        self.speed_band: int | None = None
        self.desired_bar: int | None = None
        self._pending_band: int | None = None
        self._pending_band_since: float | None = None
        self._rain_until: float = -1e9
        self._cutin_until: float = -1e9
        self._driver_pause_until: float = -1e9
        self._next_change_allowed_t: float = -1e9
        self._active_target_bar: int | None = None
        self._presses_in_transition: int = 0
        self._last_press_t: float = -1e9
        self._below_gap_floor: bool = False

    def reset(self) -> None:
        self.speed_band = None
        self.desired_bar = None
        self._pending_band = None
        self._pending_band_since = None
        self._cutin_until = -1e9
        self._driver_pause_until = -1e9
        self._active_target_bar = None
        self._presses_in_transition = 0
        self._below_gap_floor = False

    def _update_speed_band(self, v_mph: float, now: float) -> int:
        c_max, h_min = self.cfg.gap_band_edges_mph
        hyst = self.cfg.gap_hysteresis_mph

        if self.speed_band is None:
            if v_mph <= c_max:
                self.speed_band = 1
            elif v_mph >= h_min:
                self.speed_band = 3
            else:
                self.speed_band = 2
            return self.speed_band

        cand = self.speed_band
        if self.speed_band == 1:
            if v_mph >= h_min + hyst:
                cand = 3
            elif v_mph >= c_max + hyst:
                cand = 2
        elif self.speed_band == 2:
            if v_mph <= c_max - hyst:
                cand = 1
            elif v_mph >= h_min + hyst:
                cand = 3
        elif self.speed_band == 3:
            if v_mph <= c_max - hyst:
                cand = 1
            elif v_mph <= h_min - hyst:
                cand = 2

        if cand != self.speed_band:
            if self._pending_band != cand:
                self._pending_band = cand
                self._pending_band_since = now
            elif self._pending_band_since is not None and (now - self._pending_band_since) >= self.cfg.gap_band_persist_s:
                self.speed_band = cand
                self._pending_band = None
                self._pending_band_since = None
        else:
            self._pending_band = None
            self._pending_band_since = None
        return self.speed_band

    def step(self, snap: VehicleSnapshot, busy_with_speed: bool = False) -> ActionCommand | None:
        if not self.cfg.enable_dynamic_gap:
            return None

        # Track rain continuously even while disengaged or paused
        if snap.wiper_stat in ACTIVE_RAIN_WIPER_STATES:
            self._rain_until = max(self._rain_until, snap.now + self.cfg.gap_rain_hold_s)

        # Instant driver priority on physical steering-wheel gap_toggle
        if "gap_toggle" in snap.physical_rx_buttons:
            self._driver_pause_until = max(self._driver_pause_until, snap.now + self.cfg.gap_driver_yield_s)
            self._active_target_bar = None
            self._presses_in_transition = 0
            return None

        if not snap.cruise_enabled:
            self.reset()
            return None

        if snap.brake_pressed or snap.gas_pressed or snap.standstill:
            self._active_target_bar = None
            self._presses_in_transition = 0
            return None

        if snap.gap_bars not in (1, 2, 3, 4):
            return None

        v_mph = snap.v_ego_ms * MS_TO_MPH
        band = self._update_speed_band(v_mph, snap.now)
        rain_active = snap.now < self._rain_until
        # B1: no follow-gap changes while rolling to a stop. Band and rain tracking above keep
        # running, so re-accelerating resumes with a correct band and no stale transition.
        # Hysteresis: once below the floor, stay out until floor + hyst, so 14-16 mph traffic does not
        # flap. An abandoned transition starts the normal quiet cooldown; resetting the press count
        # without one let every floor crossing restart it and bypassed the 6-press cap (audit
        # AUDIT-20261213-ICBM-B1B4-01 finding 5).
        if v_mph < self.cfg.gap_min_change_mph:
            self._below_gap_floor = True
        elif v_mph >= self.cfg.gap_min_change_mph + self.cfg.gap_min_change_hyst_mph:
            self._below_gap_floor = False
        if self._below_gap_floor:
            if self._presses_in_transition > 0:
                self._next_change_allowed_t = max(self._next_change_allowed_t,
                                                  snap.now + self.cfg.gap_change_cooldown_s)
            self._active_target_bar = None
            self._presses_in_transition = 0
            self.desired_bar = None
            return None
        band_bar = self.cfg.gap_band_bars[band - 1]
        base_target = min(4, band_bar + (1 if rain_active else 0))

        # Check highway same-speed close cut-in trigger
        lead_mph = snap.lead_v_ms * MS_TO_MPH
        cutin_now = (
            v_mph >= self.cfg.gap_cutin_min_v_mph
            and snap.lead_status
            and 1.0 < snap.lead_d_rel_m < self.cfg.gap_cutin_max_d_m
            and abs(v_mph - lead_mph) <= self.cfg.gap_cutin_max_dv_mph
        )
        if cutin_now and snap.gap_bars > 1:
            self._cutin_until = max(self._cutin_until, snap.now + self.cfg.gap_cutin_hold_s)

        cutin_active = snap.now < self._cutin_until
        desired = 1 if cutin_active else base_target
        self.desired_bar = desired

        if snap.now < self._driver_pause_until:
            self._active_target_bar = None
            self._presses_in_transition = 0
            return None

        if snap.gap_bars == desired:
            if self._active_target_bar is not None:
                # Reached target bar cleanly -> enter quiet cooldown
                self._active_target_bar = None
                self._presses_in_transition = 0
                self._next_change_allowed_t = snap.now + self.cfg.gap_change_cooldown_s
            return None

        if busy_with_speed:
            return None

        # Start a new transition (cut-in drop bypasses normal 10 s quiet cooldown)
        if self._active_target_bar != desired:
            if not cutin_active and snap.now < self._next_change_allowed_t:
                return None
            self._active_target_bar = desired
            self._presses_in_transition = 0

        if self._presses_in_transition >= self.cfg.gap_max_presses_per_change:
            # Safety cap: never loop if truck ignores gap_toggle
            self._active_target_bar = None
            self._presses_in_transition = 0
            self._next_change_allowed_t = snap.now + self.cfg.gap_fail_cooldown_s
            return None

        if (snap.now - self._last_press_t) < self.cfg.gap_press_interval_s:
            return None

        self._last_press_t = snap.now
        self._presses_in_transition += 1
        why = "cutin_drop" if cutin_active else ("rain_boost" if rain_active else f"band_{band}_bar_{band_bar}")
        return ActionCommand(
            button="gap_toggle",
            reason=f"gap_{snap.gap_bars}_to_{desired}:{why}",
            target_mph=snap.cluster_mph,
            saved_mph=snap.cluster_mph,
            source="dynamicGap",
        )


def compute_model_v_3_10s_p20(model_v2: Any) -> float | None:
    """Compute 20th-percentile predicted longitudinal speed over 3..10 s from modelV2."""
    try:
        t_list = list(model_v2.velocity.t)
        x_list = list(model_v2.velocity.x)
        vals = sorted(x for t, x in zip(t_list, x_list) if 3.0 <= t <= 10.0)
        if not vals:
            return None
        return float(vals[max(0, int(0.2 * (len(vals) - 1)))])
    except Exception:
        return None


def autodetect_acm_port() -> str:
    candidates = sorted(glob.glob("/dev/ttyACM*")) + sorted(glob.glob("/dev/cu.usbmodem*"))
    if not candidates:
        raise SystemExit("No /dev/ttyACM* or /dev/cu.usbmodem* adapter found. Check RH02 PRO USB-C connection.")
    return candidates[0]


# ---------------------------------------------------------------------------------------------------
# Live debug state (read-only side channel for tools/device/hs2_icbm_dash.py)
# ---------------------------------------------------------------------------------------------------
# Built from values the control loop already computed, after step() has returned; nothing here is read
# back by control code. The writer swallows every error: a full disk or a missing directory must never
# stop the daemon pressing buttons.

LIVE_STATE_RECENT = 8


def _r(x: float | None, nd: int = 1) -> float | None:
    if x is None:
        return None
    try:
        xf = float(x)
    except (TypeError, ValueError):
        return None
    return round(xf, nd) if math.isfinite(xf) else None


def build_live_state(
    t: float,
    snap: "VehicleSnapshot",
    cmd: "ActionCommand",
    dec: "TargetDecision | None",
    transport: "BoundedButtonTransport",
    gap_desired_bar: int | None,
    recent: list[dict[str, Any]],
    tx_count: int,
    mode: str,
    features: dict[str, bool],
    sense: dict[str, Any] | None = None,
    a_ego: float | None = None,
    control: dict[str, Any] | None = None,
) -> dict[str, Any]:
    lead = snap.lead_status and snap.lead_d_rel_m < 250.0
    cand = dec.candidate if dec is not None else None
    return {
        "t": round(t, 2),
        "wall": round(time.time(), 2),
        "mode": mode,
        "features": features,
        "engaged": snap.cruise_enabled,
        "available": snap.cruise_available,
        "v_mph": _r(snap.v_ego_ms * MS_TO_MPH),
        "cluster_mph": snap.cluster_mph,
        "saved_mph": cmd.saved_mph,
        "saved_src": transport._saved_src,
        "target_mph": cmd.target_mph,
        "source": cmd.source,
        "reason": cmd.reason,
        "decision": None if dec is None else {
            "target_mph": dec.target_mph, "source": dec.source, "reduction_active": dec.reduction_active,
            "reason": dec.reason, "ttc_s": _r(dec.ttc_s), "v_rel_ms": _r(dec.v_rel_ms, 2),
        },
        "lead": None if not lead else {
            "d_m": _r(snap.lead_d_rel_m), "v_mph": _r(snap.lead_v_ms * MS_TO_MPH),
        },
        "hold_target_mph": transport.hold_target_mph,
        "hold_source": transport.hold_source,
        "pending_dec": transport.pending_dec,
        "pending_inc": transport.pending_inc,
        "ack_stalled": transport.ack_stalled,
        "driver_yield_s": _r(max(0.0, transport.driver_yield_until - snap.now)),
        "blinker": "L" if snap.left_blinker else ("R" if snap.right_blinker else ""),
        "gas": snap.gas_pressed,
        "brake": snap.brake_pressed,
        "standstill": snap.standstill,
        "lat_accel": _r(snap.lat_accel_ms2, 2),
        "gap_bars": snap.gap_bars,
        "gap_desired": gap_desired_bar,
        "driver_buttons": list(snap.physical_rx_buttons),
        "tx_count": tx_count,
        "recent": list(recent),
        # Sense view: what openpilot perceives (model) and what BluePilot's curve controllers want.
        "a_ego": _r(a_ego, 2),
        "model": sense,
        "curve": {
            "vision_on": snap.scc_vision_enabled, "vision_active": snap.scc_vision_active,
            "vision_mph": _r(snap.scc_vision_v_target_ms * MS_TO_MPH) if snap.scc_vision_v_target_ms < 250 else None,
            "map_on": snap.scc_map_enabled, "map_active": snap.scc_map_active,
            "map_mph": _r(snap.scc_map_v_target_ms * MS_TO_MPH) if snap.scc_map_v_target_ms < 250 else None,
        },
        "prebrake": None if not cand else {"a_req": cand.get("a_req"), "suppressed": cand.get("suppressed")},
        "control": control,
    }


def _pts(xs: Any, ys: Any, max_x: float, step: int) -> list[list[float]]:
    xs, ys = list(xs), list(ys)
    out = [[round(float(x), 1), round(float(y), 2)] for i, (x, y) in enumerate(zip(xs, ys))
           if i % step == 0 and x <= max_x]
    return out


def extract_model_sense(m: Any, max_x_m: float = 100.0, horizon_s: float = 6.0) -> dict[str, Any] | None:
    """What the driving model perceives, for the debug page's Sense view. Never raises; None if unreadable.

    path/lanes/edges are [x forward m, y right m] points in openpilot's model frame (x forward, y right, z down;
    laneLines run left to right with y increasing). curve_lat is the largest |yaw rate x speed| over the next
    `horizon_s` along the model's plan, signed like the frame (+ = right, - = left), in m/s^2. Verified on
    run 11, t 4615: steering -15.3 deg (right turn) with path y +10 m and yaw rate +.
    """
    try:
        path = _pts(m.position.x, m.position.y, max_x_m, 3)
        lanes = [{"p": round(float(p), 2), "pts": _pts(ln.x, ln.y, max_x_m, 2)}
                 for ln, p in zip(m.laneLines, m.laneLineProbs)]
        edges = [_pts(e.x, e.y, max_x_m, 2) for e in m.roadEdges]
        leads = [{"d_m": _r(ld.x[0]), "v_mph": _r(ld.v[0] * MS_TO_MPH), "p": _r(ld.prob, 2)}
                 for ld in list(m.leadsV3)[:2] if len(ld.x) and len(ld.v)]
        t, v, yr = list(m.velocity.t), list(m.velocity.x), list(m.orientationRate.z)
        lat = [float(w) * float(vv) for tt, vv, w in zip(t, v, yr) if tt <= horizon_s]
        curve_lat = max(lat, key=abs) if lat else 0.0
        return {
            "path": path, "lanes": lanes, "edges": edges, "leads": leads,
            "desired_accel": _r(m.action.desiredAcceleration, 2),
            "curve_lat": _r(curve_lat, 2),
        }
    except Exception:  # noqa: BLE001 -- debug output must never stop control
        return None


# ---------------------------------------------------------------------------------------------------
# Runtime feature control (the debug page's Features view)
# ---------------------------------------------------------------------------------------------------
# The page server writes one request at a time to a JSON file: {"seq": n, "paused": bool?, "features":
# {name: bool}?}. The daemon polls it once a second and applies each new seq once. Rules, enforced here and
# nowhere else:
#   * turning a feature OFF (or pausing) is accepted at any time. The feature stops at once; if it was the
#     one holding the set speed down, the speed the cluster will land on becomes the driver's set speed, so
#     nothing climbs back on its own. Presses already sent keep their ACK credit.
#   * turning a feature ON (or resuming) is accepted only with cruise off or at a standstill; otherwise it is
#     rejected and reported, never queued for later.
#   * nothing is persisted: a daemon (re)start ignores the file and uses the boot flags.
#
# Dashcam lock (separate from the page): BluePilot's own "enable sunnypilot" switch (Settings -> Toggles,
# param OpenpilotEnabledToggle) puts openpilot in dashcam mode, but it does not reach this daemon, which
# transmits through the HS2 adapter and not through the panda. So the daemon reads the same param once a
# second and, while it is off, sends nothing at all (same quiet path as Pause). A change of the switch is
# applied only with cruise off or at a standstill; until then it is shown as waiting. An unreadable or
# missing param counts as on, as it does for openpilot.

# page name -> (DaemonConfig attribute, TargetDecision.source it produces, or None)
RUNTIME_FEATURES: dict[str, tuple[str, str | None]] = {
    "leadPrebrake": ("enable_lead_prebrake", "leadPrebrake"),
    "antiSurge": ("enable_antisurge", "antiSurge"),
    "vtsc": ("enable_vtsc", "sccVision"),
    "mtsc": ("enable_mtsc", "sccMap"),
    "sla": ("enable_sla", "sla"),
    "alphaHint": ("enable_alpha_hint", "alphaHint"),
    "autoResume": ("enable_auto_resume", None),
    "savedRestore": ("enable_saved_restore", None),
    "dynamicGap": ("enable_dynamic_gap", None),
}
CONTROL_POLL_S = 1.0
OP_ENABLED_PARAM = "OpenpilotEnabledToggle"


def resolve_param_path(name_or_path: str) -> str | None:
    """A param name -> its file, as openpilot's own Params reports it; a value with a "/" is used as a path."""
    if not name_or_path:
        return None
    if "/" in name_or_path:
        return name_or_path
    from openpilot.common.params import Params  # device only; sys.path is set up by run_daemon
    return str(Params().get_param_path(name_or_path))


class RuntimeControl:
    def __init__(self, cfg: DaemonConfig, transport: "BoundedButtonTransport",
                 gap_ctrl: "DynamicGapController | None" = None, path: str | None = None,
                 op_param_path: str | None = None):
        self.cfg = cfg
        self.op_param_path = op_param_path
        self.transport = transport
        self.gap_ctrl = gap_ctrl
        self.path = path
        self.boot = {k: bool(getattr(cfg, attr)) for k, (attr, _) in RUNTIME_FEATURES.items()}
        # Dynamic gap needs the `can` subscription, which is chosen at start-up.
        self.available = {k: True for k in RUNTIME_FEATURES}
        self.available["dynamicGap"] = self.boot["dynamicGap"]
        self.paused = False
        self.seq = 0
        self.last: dict[str, Any] | None = None
        self.errors = 0
        self._next_poll_t = -1e9
        self._last_reduction_src = ""
        # Dashcam lock: what the switch says now, and whether the daemon is currently quiet because of it.
        self.op_switch_on = self._read_op_switch(True)
        self.dashcam = not self.op_switch_on
        # A request left over from before this start is history, not an instruction.
        req = self._read()
        if req is not None:
            self.seq = int(req.get("seq", 0) or 0)

    # -- helpers ------------------------------------------------------------------------------------
    def effective(self) -> dict[str, bool]:
        return {k: bool(getattr(self.cfg, attr)) for k, (attr, _) in RUNTIME_FEATURES.items()}

    @staticmethod
    def can_enable(snap: "VehicleSnapshot") -> bool:
        return (not snap.cruise_enabled) or snap.standstill

    @property
    def quiet(self) -> bool:
        """True while nothing may be sent: paused from the page, or locked by the dashcam switch."""
        return self.paused or self.dashcam

    def step(self, snap: "VehicleSnapshot") -> "ActionCommand":
        """The transport step, or nothing at all while quiet (the transport is reset on leaving quiet)."""
        if self.quiet:
            self.transport.events = []
            self.transport.last_decision = None
            return ActionCommand(button=None, reason="dashcam" if self.dashcam else "paused",
                                 target_mph=snap.cluster_mph,
                                 saved_mph=self.transport.v_cruise_saved_mph or snap.cluster_mph)
        cmd = self.transport.step(snap)
        self.observe(self.transport.last_decision)
        return cmd

    def observe(self, dec: "TargetDecision | None") -> None:
        """Called every tick with the transport's decision: remembers which rule last held the speed down."""
        if dec is not None and dec.reduction_active:
            self._last_reduction_src = dec.source

    def state(self, snap: "VehicleSnapshot") -> dict[str, Any]:
        eff = self.effective()
        return {
            "enabled": bool(self.path),
            "paused": self.paused,
            "dashcam": self.dashcam,
            "dashcam_waiting": self.dashcam == self.op_switch_on,
            "seq": self.seq,
            "can_enable": self.can_enable(snap),
            "features": {k: {"on": eff[k], "boot": self.boot[k], "available": self.available[k]} for k in eff},
            "last": self.last,
        }

    def _read_op_switch(self, default: bool) -> bool:
        """BluePilot's "enable sunnypilot" param; missing file = on (openpilot's default), other errors keep
        `default` (the last value read)."""
        if not self.op_param_path:
            return True
        try:
            with open(self.op_param_path, "rb") as fp:
                raw = fp.read().strip()
        except FileNotFoundError:
            return True
        except OSError:
            return default
        return raw != b"0"

    def _poll_dashcam(self, snap: "VehicleSnapshot") -> list[dict[str, Any]]:
        self.op_switch_on = self._read_op_switch(self.op_switch_on)
        want_dashcam = not self.op_switch_on
        if want_dashcam == self.dashcam or not self.can_enable(snap):
            return []
        self.dashcam = want_dashcam
        # Start clean both ways: no hold, credit or saved speed carries across the lock.
        self.transport.reset()
        self.transport._clear_memory("dashcam")
        if self.gap_ctrl is not None:
            self.gap_ctrl.reset()
        return [{"event": "dashcam", "on": self.dashcam, "cruise": snap.cruise_enabled,
                 "standstill": snap.standstill, "v_mph": round(snap.v_ego_ms * MS_TO_MPH, 1)}]

    def _read(self) -> dict[str, Any] | None:
        if not self.path:
            return None
        try:
            with open(self.path, encoding="utf-8") as fp:
                req = json.load(fp)
            return req if isinstance(req, dict) else None
        except (OSError, ValueError):
            return None

    # -- polling --------------------------------------------------------------------------------------
    def poll(self, snap: "VehicleSnapshot") -> list[dict[str, Any]]:
        """Once a second: the dashcam switch, then the request file. Never raises."""
        if snap.now < self._next_poll_t or not (self.path or self.op_param_path):
            return []
        self._next_poll_t = snap.now + CONTROL_POLL_S
        out: list[dict[str, Any]] = []
        try:
            out = self._poll_dashcam(snap)
        except Exception:  # noqa: BLE001 -- see above
            self.errors += 1
        if not self.path:
            return out
        try:
            req = self._read()
            if req is None or int(req.get("seq", 0) or 0) <= self.seq:
                return out
            return out + self.apply(req, snap)
        except Exception:  # noqa: BLE001 -- a malformed request must never stop control
            self.errors += 1
            return out

    def apply(self, req: dict[str, Any], snap: "VehicleSnapshot") -> list[dict[str, Any]]:
        seq = int(req.get("seq", 0) or 0)
        accepted: list[str] = []
        rejected: list[dict[str, str]] = []
        if "paused" in req and bool(req["paused"]) != self.paused:
            if req["paused"]:
                self.paused = True
                accepted.append("pause")
            elif self.can_enable(snap):
                self.paused = False
                self.transport.reset()
                if self.gap_ctrl is not None:
                    self.gap_ctrl.reset()
                accepted.append("resume")
            else:
                rejected.append({"name": "resume", "why": "cruise is on: resume with cruise off or stopped"})
        feats = req.get("features") or {}
        if not isinstance(feats, dict):
            feats = {}
        for name, want in feats.items():
            if name not in RUNTIME_FEATURES:
                rejected.append({"name": str(name)[:40], "why": "unknown feature"})
                continue
            attr = RUNTIME_FEATURES[name][0]
            if bool(want) == bool(getattr(self.cfg, attr)):
                continue
            if not want:
                self._disable(name, snap)
                accepted.append(f"{name}:off")
            elif not self.available[name]:
                rejected.append({"name": name, "why": "needs a daemon restart with it on"})
            elif not self.can_enable(snap):
                rejected.append({"name": name, "why": "cruise is on: turn on with cruise off or stopped"})
            else:
                self._clean_arbitrator(name)
                setattr(self.cfg, attr, True)
                accepted.append(f"{name}:on")
        self.seq = seq
        self.last = {"seq": seq, "accepted": accepted, "rejected": rejected}
        return [{"event": "control", "seq": seq, "accepted": accepted, "rejected": rejected,
                 "paused": self.paused, "features": self.effective(),
                 "cruise": snap.cruise_enabled, "v_mph": round(snap.v_ego_ms * MS_TO_MPH, 1),
                 "saved_mph": self.transport.v_cruise_saved_mph, "cluster_mph": snap.cluster_mph}]

    # -- clean exits ----------------------------------------------------------------------------------
    def _clean_arbitrator(self, name: str) -> None:
        arb = self.transport.arbitrator
        if name in ("vtsc", "mtsc"):
            arb._curve_start_t, arb._curve_last_seen_t, arb._curve_active = None, -1e9, False
        elif name == "alphaHint":
            arb._alpha_start_t, arb._alpha_active = None, False
        elif name == "leadPrebrake":
            arb._lead_prebrake_start_t = None
        elif name == "antiSurge":
            arb._antisurge_active, arb._antisurge_cap_mph, arb._antisurge_saved_mph = False, 255.0, 0
            arb._lead_left_since = None

    def _disable(self, name: str, snap: "VehicleSnapshot") -> None:
        attr, src = RUNTIME_FEATURES[name]
        setattr(self.cfg, attr, False)
        tp = self.transport
        if src is not None:
            self._clean_arbitrator(name)
            holding = tp.hold_source == src or self._last_reduction_src == src
            if holding:
                tp.hold_target_mph = None
                tp.hold_source = ""
                tp._lower_candidate_target = None
                tp._lower_candidate_since = 0.0
                if snap.cruise_enabled and tp.v_cruise_saved_mph is not None:
                    landing = snap.cluster_mph - tp.pending_dec + tp.pending_inc
                    if landing < tp.v_cruise_saved_mph:
                        tp.v_cruise_saved_mph = max(self.cfg.floor_mph, landing)
                        tp._saved_src = "feature_off"
                self._last_reduction_src = ""
        elif name == "savedRestore":
            tp._clear_memory("feature_off")
        elif name == "autoResume":
            tp._standstill_since = None
            tp._standstill_lead_d_m = None
        elif name == "dynamicGap" and self.gap_ctrl is not None:
            self.gap_ctrl.reset()


class LiveStateWriter:
    """Writes the live state as one JSON file, atomically, at most `hz` times a second."""

    def __init__(self, path: str | None, hz: float = 4.0):
        self.path = path
        self.interval = 1.0 / hz if hz > 0 else 0.0
        self.last_t = -1e9
        self.errors = 0

    def due(self, now: float) -> bool:
        return bool(self.path) and (now - self.last_t) >= self.interval

    def write(self, now: float, state: dict[str, Any]) -> bool:
        if not self.path:
            return False
        self.last_t = now
        try:
            tmp = f"{self.path}.tmp"
            with open(tmp, "w", encoding="utf-8") as fp:
                json.dump(state, fp, separators=(",", ":"))
            os.replace(tmp, self.path)
            return True
        except Exception:  # noqa: BLE001 -- see block comment: debug output must never stop control
            self.errors += 1
            return False


def run_daemon(args: argparse.Namespace) -> int:
    sys.path[:0] = ["/data/openpilot", "/data/openpilot/openpilot"]
    import cereal.messaging as messaging

    dry_run = not (args.live_tx and args.confirm_tx)
    if args.live_tx and not args.confirm_tx:
        raise SystemExit("Refusing live TX without BOTH --live-tx and --confirm-tx.")

    port = args.port or autodetect_acm_port()
    cfg = DaemonConfig(
        floor_mph=args.floor_mph,
        enable_mtsc=not args.no_mtsc,
        enable_vtsc=not args.no_vtsc,
        enable_sla=args.enable_sla,
        enable_alpha_hint=not args.no_alpha_hint,
        enable_lead_prebrake=args.enable_lead_prebrake,
        enable_antisurge=args.enable_antisurge,
        enable_auto_resume=args.enable_auto_resume,
        enable_saved_restore=args.enable_saved_restore,
        enable_dynamic_gap=args.enable_dynamic_gap,
        gap_band_edges_mph=args.gap_band_edges,
        gap_band_bars=args.gap_band_bars,
    )
    transport = BoundedButtonTransport(cfg)
    try:
        gap_ctrl = DynamicGapController(cfg)
    except ValueError as exc:
        raise SystemExit(f"Refusing to start: {exc}")
    link = SlcanHs2Link(port=port, dry_run=dry_run, delay_ms=args.delay_ms)

    running = True
    def _stop(_sig, _frame):
        nonlocal running
        running = False
    signal.signal(signal.SIGINT, _stop)
    signal.signal(signal.SIGTERM, _stop)

    mode_str = "DRY-RUN (M1+O listen-only, ZERO TX)" if dry_run else "LIVE-TX (M0+O active HS2 injection)"
    print(f"[HS2-ICBM] Starting on {port} | {mode_str} | floor={cfg.floor_mph} mph", flush=True)
    print(f"[HS2-ICBM] Features: mtsc={cfg.enable_mtsc} vtsc={cfg.enable_vtsc} sla={cfg.enable_sla} "
          f"alphaHint={cfg.enable_alpha_hint} leadPrebrake={cfg.enable_lead_prebrake} "
          f"antiSurge={cfg.enable_antisurge} autoResume={cfg.enable_auto_resume} "
          f"dynamicGap={cfg.enable_dynamic_gap}", flush=True)

    services = ["carState", "carControl", "longitudinalPlanSP", "radarState", "modelV2"]
    if cfg.enable_dynamic_gap:
        services.append("can")
    sm = messaging.SubMaster(services)
    log_fp = open(args.log_jsonl, "a", encoding="utf-8") if args.log_jsonl else None

    try:
        op_param_path = resolve_param_path(getattr(args, "op_enabled_param", "") or "")
    except Exception as e:  # noqa: BLE001
        op_param_path = None
        print(f"[hs2-icbm] WARNING: dashcam lock unavailable, cannot locate the param: {e}", flush=True)
    control = RuntimeControl(cfg, transport, gap_ctrl, getattr(args, "control", None), op_param_path)
    if control.dashcam:
        print("[hs2-icbm] dashcam lock: \"enable sunnypilot\" is off -- sending nothing", flush=True)
    live = LiveStateWriter(getattr(args, "live_state", None), getattr(args, "live_state_hz", 4.0))
    live_recent: collections.deque[dict[str, Any]] = collections.deque(maxlen=LIVE_STATE_RECENT)
    live_mode = "dry-run" if dry_run else "live-tx"
    live_features = {
        "leadPrebrake": cfg.enable_lead_prebrake, "antiSurge": cfg.enable_antisurge,
        "autoResume": cfg.enable_auto_resume, "savedRestore": cfg.enable_saved_restore,
        "dynamicGap": cfg.enable_dynamic_gap, "mtsc": cfg.enable_mtsc, "vtsc": cfg.enable_vtsc,
        "alphaHint": cfg.enable_alpha_hint,
    }

    link.open()
    t_start = time.monotonic()
    last_status_t = t_start
    last_reason = ""
    sim_cluster_mph: int | None = None
    last_real_cluster_mph: int | None = None
    live_gap_bars: int = 0
    live_gap_popup: bool = False
    sim_gap_bars: int = 0
    sim_gap_popup: bool = False
    try:
        while running:
            now = time.monotonic()
            if args.seconds > 0 and (now - t_start) >= args.seconds:
                break

            phys_hits = link.poll(timeout_s=0.02)
            sm.update(0)

            if cfg.enable_dynamic_gap and sm.updated["can"]:
                for frame in sm["can"]:
                    if frame.src == 2 and frame.address == ADDR_18A and len(frame.dat) >= 5:
                        live_gap_popup, live_gap_bars = decode_18a_gap(bytes(frame.dat))
                        if dry_run and sim_gap_bars == 0 and live_gap_bars > 0:
                            sim_gap_bars = live_gap_bars
                            sim_gap_popup = live_gap_popup

            cs = sm["carState"]
            cc = sm["carControl"]
            lp_sp = sm["longitudinalPlanSP"]
            rs = sm["radarState"]
            mv2 = sm["modelV2"]

            scc_map = lp_sp.smartCruiseControl.map
            scc_vis = lp_sp.smartCruiseControl.vision
            sla_ast = lp_sp.speedLimit.assist

            real_cluster_mph = int(round(cs.cruiseState.speedCluster * MS_TO_MPH)) if cs.cruiseState.speedCluster > 0 else 0
            if dry_run:
                if not cs.cruiseState.enabled or real_cluster_mph != last_real_cluster_mph or sim_cluster_mph is None:
                    sim_cluster_mph = real_cluster_mph
                    last_real_cluster_mph = real_cluster_mph
                cluster_mph = sim_cluster_mph
            else:
                cluster_mph = real_cluster_mph
            model_accel = float(getattr(mv2.action, "desiredAcceleration", 0.0)) if sm.valid["modelV2"] else 0.0
            model_p20 = compute_model_v_3_10s_p20(mv2) if sm.valid["modelV2"] else None

            snap = VehicleSnapshot(
                now=now,
                v_ego_ms=float(cs.vEgo),
                cluster_mph=cluster_mph,
                cruise_enabled=bool(cs.cruiseState.enabled),
                cruise_available=bool(cs.cruiseState.available),
                standstill=bool(cs.standstill),
                cruise_standstill=bool(cs.cruiseState.standstill),
                cc_resume=bool(cc.cruiseControl.resume),
                gas_pressed=bool(cs.gasPressed),
                brake_pressed=bool(cs.brakePressed),
                left_blinker=bool(cs.leftBlinker),
                right_blinker=bool(cs.rightBlinker),
                lat_accel_ms2=float(scc_vis.currentLateralAccel),
                scc_map_enabled=bool(scc_map.enabled),
                scc_map_active=bool(scc_map.active),
                scc_map_v_target_ms=float(scc_map.vTarget) if scc_map.vTarget > 0 else 255.0,
                scc_vision_enabled=bool(scc_vis.enabled),
                scc_vision_active=bool(scc_vis.active),
                scc_vision_v_target_ms=float(scc_vis.vTarget) if scc_vis.vTarget > 0 else 255.0,
                sla_active=bool(sla_ast.vTarget > 0 and sla_ast.vTarget < V_UNSET_MS),
                sla_v_target_ms=float(sla_ast.vTarget) if sla_ast.vTarget > 0 else 255.0,
                model_desired_accel=model_accel,
                model_v_3_10s_p20_ms=model_p20,
                lead_status=bool(rs.leadOne.present),
                lead_d_rel_m=float(rs.leadOne.dRel) if rs.leadOne.present else 255.0,
                lead_v_ms=float(rs.leadOne.vLead) if rs.leadOne.present else 0.0,
                gap_bars=sim_gap_bars if (dry_run and sim_gap_bars > 0) else live_gap_bars,
                gap_popup_open=sim_gap_popup if (dry_run and sim_gap_bars > 0) else live_gap_popup,
                wiper_stat=link.last_wiper_stat,
                physical_rx_buttons=tuple(phys_hits),
            )

            ctl_events = control.poll(snap)
            if ctl_events:
                for ev in ctl_events:
                    if ev.get("event") == "dashcam":
                        print(f"[HS2-ICBM] DASHCAM lock {'ON -- sending nothing' if ev['on'] else 'off'}", flush=True)
                    else:
                        print(f"[HS2-ICBM] CONTROL seq={ev.get('seq')} accepted={ev.get('accepted')} "
                              f"rejected={ev.get('rejected')}", flush=True)
                if log_fp:
                    for ev in ctl_events:
                        log_fp.write(json.dumps({"t": round(now - t_start, 3), **ev}) + "\n")
                    log_fp.flush()
            cmd = control.step(snap)
            if log_fp and transport.events:
                for ev in transport.events:
                    log_fp.write(json.dumps({"t": round(now - t_start, 3), **ev}) + "\n")
                log_fp.flush()
            dec = transport.last_decision
            # B0: per-tick candidate observation. Deliberately NOT re-derived here — the payload comes
            # from the single compute() call inside step(), so the emitter cannot drift from the predicate.
            if log_fp and dec is not None and dec.candidate is not None:
                cand = {
                    "t": round(now - t_start, 3),
                    "event": "prebrake_candidate",
                    "saved_mph": transport.v_cruise_saved_mph,
                }
                cand.update(dec.candidate)
                log_fp.write(json.dumps(cand) + "\n")
                log_fp.flush()
            busy_speed = (
                cmd.button is not None
                or transport.pending_dec > 0
                or transport.pending_inc > 0
                or now < transport.driver_yield_until
            )
            gap_cmd = None if control.quiet else gap_ctrl.step(snap, busy_with_speed=busy_speed)
            if cmd.button is None and gap_cmd is not None:
                cmd = gap_cmd
            tx_info = ""
            if cmd.button is not None:
                ok, tx_info, abort_hits = link.send_button(cmd.button, now, dual_hold=cmd.dual_hold)
                if ok and dry_run:
                    if sim_cluster_mph is not None:
                        if cmd.button == "set_dec":
                            sim_cluster_mph = max(cfg.floor_mph, sim_cluster_mph - 1)
                        elif cmd.button == "set_inc":
                            sim_cluster_mph += 1
                    if cmd.button == "gap_toggle" and sim_gap_bars in (1, 2, 3, 4):
                        if not sim_gap_popup:
                            sim_gap_popup = True
                        else:
                            sim_gap_bars = 4 if sim_gap_bars == 1 else (sim_gap_bars - 1)
                if not ok:
                    # Failed to send -> roll back credit so we don't leak debt
                    if cmd.button == "set_dec" and transport.pending_dec > 0:
                        transport.pending_dec -= 1
                    elif cmd.button == "set_inc" and transport.pending_inc > 0:
                        transport.pending_inc -= 1
                    if transport.pending_dec == 0 and transport.pending_inc == 0:
                        transport.oldest_pending_t = None
                    if abort_hits:
                        transport.driver_yield_until = max(transport.driver_yield_until, time.monotonic() + cfg.driver_yield_s)
                        if "gap_toggle" in abort_hits:
                            gap_ctrl._driver_pause_until = max(gap_ctrl._driver_pause_until, time.monotonic() + cfg.gap_driver_yield_s)
                print(
                    f"[t={now - t_start:6.1f}s] {cmd.button.upper():7s} ({tx_info}) | "
                    f"v={snap.v_ego_ms * MS_TO_MPH:4.1f} clus={snap.cluster_mph} saved={cmd.saved_mph} "
                    f"tgt={cmd.target_mph} src={cmd.source} ({cmd.reason}) "
                    f"debt=-{transport.pending_dec}/+{transport.pending_inc}",
                    flush=True,
                )
                if log_fp:
                    log_fp.write(json.dumps({
                        "t": round(now - t_start, 3), "event": "tx", "button": cmd.button,
                        "tx_info": tx_info, "v_mph": round(snap.v_ego_ms * MS_TO_MPH, 1),
                        "cluster_mph": snap.cluster_mph, "saved_mph": cmd.saved_mph,
                        "target_mph": cmd.target_mph, "source": cmd.source, "reason": cmd.reason,
                        "pending_dec": transport.pending_dec, "pending_inc": transport.pending_inc,
                        "decision_target_mph": dec.target_mph if dec else None,
                        "v_rel_ms": dec.v_rel_ms if dec else None,
                        "ttc_s": dec.ttc_s if dec else None,
                        "hold_target_mph": transport.hold_target_mph,
                        "hold_source": transport.hold_source,
                        "saved_src": transport._saved_src,
                    }) + "\n")
                    log_fp.flush()
            elif cmd.reason != last_reason and cmd.reason not in ("dec_pacing", "inc_pacing", "on_target"):
                last_reason = cmd.reason
                if log_fp:
                    log_fp.write(json.dumps({
                        "t": round(now - t_start, 3), "event": "state", "reason": cmd.reason,
                        "v_mph": round(snap.v_ego_ms * MS_TO_MPH, 1), "cluster_mph": snap.cluster_mph,
                        "saved_mph": cmd.saved_mph, "target_mph": cmd.target_mph, "source": cmd.source,
                        "decision_target_mph": dec.target_mph if dec else None,
                        "v_rel_ms": dec.v_rel_ms if dec else None,
                        "ttc_s": dec.ttc_s if dec else None,
                        "hold_target_mph": transport.hold_target_mph,
                        "hold_source": transport.hold_source,
                        "saved_src": transport._saved_src,
                    }) + "\n")
                    log_fp.flush()

            if cmd.button is not None:
                live_recent.appendleft({
                    "t": round(now - t_start, 1), "button": cmd.button,
                    "ok": tx_info.startswith(("tx:", "dry_run:")), "info": tx_info.split(":")[0],
                    "source": cmd.source, "reason": cmd.reason, "target_mph": cmd.target_mph,
                    "cluster_mph": snap.cluster_mph,
                })
            if live.due(now):
                try:
                    live.write(now, build_live_state(
                        now - t_start, snap, cmd, dec, transport, gap_ctrl.desired_bar, list(live_recent),
                        link.tx_count, live_mode, {**live_features, **control.effective()},
                        sense=extract_model_sense(mv2) if sm.valid["modelV2"] else None,
                        a_ego=float(cs.aEgo), control=control.state(snap)))
                except Exception:  # noqa: BLE001 -- debug output must never stop control
                    live.errors += 1

            if (now - last_status_t) >= args.status_interval_s:
                last_status_t = now
                gap_str = f" gap={snap.gap_bars}->{gap_ctrl.desired_bar or '-'}(w={snap.wiper_stat})" if cfg.enable_dynamic_gap else ""
                print(
                    f"[STAT t={now - t_start:6.1f}s] 0x083_rx={link.rx_083_count} tx={link.tx_count} "
                    f"acc={int(snap.cruise_enabled)} v={snap.v_ego_ms * MS_TO_MPH:4.1f}mph "
                    f"clus={snap.cluster_mph} saved={cmd.saved_mph} tgt={cmd.target_mph}({cmd.source}) "
                    f"mtsc={int(snap.scc_map_enabled)}/{snap.scc_map_v_target_ms * MS_TO_MPH:.0f} "
                    f"vtsc={int(snap.scc_vision_enabled)}/{snap.scc_vision_v_target_ms * MS_TO_MPH:.0f}"
                    f"{gap_str} reason={cmd.reason}",
                    flush=True,
                )
    finally:
        link.close()
        if log_fp:
            log_fp.close()
        print(f"[HS2-ICBM] Stopped cleanly. 0x083_rx={link.rx_083_count}, tx={link.tx_count}", flush=True)
    return 0


def build_arg_parser() -> argparse.ArgumentParser:
    p = argparse.ArgumentParser(description="Standalone zero-patch HS2 CAN ICBM daemon for 2025 Maverick")
    p.add_argument("--port", default=None, help="Serial device path (default: auto-detect /dev/ttyACM*)")
    p.add_argument("--dry-run", action="store_true", help="Listen-only M1+O (default when --live-tx not set)")
    p.add_argument("--live-tx", action="store_true", help="Enable active HS2 CAN TX (requires --confirm-tx)")
    p.add_argument("--confirm-tx", action="store_true", help="Required safety confirmation with --live-tx")
    p.add_argument("--floor-mph", type=int, default=15, help="Minimum ACC set speed in mph (default: 15)")
    p.add_argument("--delay-ms", type=float, default=12.0, help="Post-RX TX delay in ms (default: 12)")
    p.add_argument("--seconds", type=float, default=0.0, help="Run for N seconds then exit (0 = indefinite)")
    p.add_argument("--status-interval-s", type=float, default=5.0, help="Heartbeat status print interval (s)")
    p.add_argument("--log-jsonl", default="/tmp/hs2_icbm.jsonl", help="JSONL event log path")
    p.add_argument("--live-state", default=None,
                   help="Write a read-only live debug state JSON here (e.g. /dev/shm/hs2_icbm_state.json)")
    p.add_argument("--control", default=None,
                   help="Runtime feature-control request file written by hs2_icbm_dash.py (off when unset)")
    p.add_argument("--op-enabled-param", default=OP_ENABLED_PARAM,
                   help="BluePilot's \"enable sunnypilot\" param (name, or a file path); while it is 0 the daemon sends nothing "
                        "(changes apply with cruise off or stopped). Empty string disables the lock.")
    p.add_argument("--live-state-hz", type=float, default=4.0, help="Live debug state write rate (default: 4)")
    p.add_argument("--no-mtsc", action="store_true", help="Disable BluePilot MTSC target")
    p.add_argument("--no-vtsc", action="store_true", help="Disable BluePilot VTSC target")
    p.add_argument("--enable-sla", action="store_true", help="Enable Speed Limit Assist target")
    p.add_argument("--no-alpha-hint", action="store_true", help="Disable bounded 1-2 mph AlphaEarlyHint")
    p.add_argument("--enable-lead-prebrake", action="store_true", help="Enable Phase 3 smooth lead pre-braking")
    p.add_argument("--enable-antisurge", action="store_true", help="Enable Phase 3B lane-change anti-surge")
    p.add_argument("--enable-auto-resume", action="store_true", help="Enable Phase 4 standstill Res+ auto-resume")
    p.add_argument("--enable-saved-restore", action="store_true",
                   help="B4: after braking during a daemon slowdown, Res climbs back to the pre-slowdown speed")
    p.add_argument("--enable-dynamic-gap", action="store_true", help="Enable Phase 4 dynamic ACC follow-gap switching")
    p.add_argument("--gap-band-edges", type=lambda s: parse_gap_band_arg(s, float),
                   default=DaemonConfig.gap_band_edges_mph,
                   help="city|suburban and suburban|highway edges in mph (default: 35,55)")
    p.add_argument("--gap-band-bars", type=lambda s: parse_gap_band_arg(s, int),
                   default=DaemonConfig.gap_band_bars,
                   help="follow-gap bar for city,suburban,highway, each 1..4 (default: 1,2,3)")
    return p


if __name__ == "__main__":
    raise SystemExit(run_daemon(build_arg_parser().parse_args()))
