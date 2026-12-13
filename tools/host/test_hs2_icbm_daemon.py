#!/usr/bin/env python3
"""Host unit tests for tools/device/hs2_icbm_daemon.py.

Run:
  python3 -m unittest tools/host/test_hs2_icbm_daemon.py -v
"""

from __future__ import annotations

import pathlib
import sys
import unittest

REPO_ROOT = pathlib.Path(__file__).resolve().parents[2]
sys.path.insert(0, str(REPO_ROOT / "tools" / "device"))

import hs2_icbm_daemon as d  # noqa: E402


def make_snap(
    now: float = 10.0,
    v_mph: float = 45.0,
    cluster_mph: int = 45,
    cruise_enabled: bool = True,
    **kwargs,
) -> d.VehicleSnapshot:
    return d.VehicleSnapshot(
        now=now,
        v_ego_ms=v_mph * d.MPH_TO_MS,
        cluster_mph=cluster_mph,
        cruise_enabled=cruise_enabled,
        cruise_available=True,
        standstill=kwargs.pop("standstill", v_mph < 0.2),
        gas_pressed=kwargs.pop("gas_pressed", False),
        brake_pressed=kwargs.pop("brake_pressed", False),
        left_blinker=kwargs.pop("left_blinker", False),
        right_blinker=kwargs.pop("right_blinker", False),
        **kwargs,
    )


class TestMaverick083Encoding(unittest.TestCase):
    def test_verified_2025_maverick_button_frames(self) -> None:
        idle = bytes.fromhex("00e0000002980000")
        self.assertEqual(d.detect_physical_buttons(idle), [])
        expected = {
            "set_inc":    "00e0000802980000",
            "set_dec":    "00e0001002980000",
            "res":        "00e0000202980000",
            "cancel":     "00e1000002980000",
            "gap_toggle": "00e0000003980000",
            "btn_on_off": "00e0000042980000",
            "tja_toggle": "00e0000002990000",
        }
        for name, hex_str in expected.items():
            built = d.build_083_tx_payload(idle, name)
            self.assertEqual(built.hex(), hex_str, name)
            self.assertIn(name, d.detect_physical_buttons(built))
            wire = d.format_slcan_tx(d.ADDR_083, built)
            self.assertEqual(d.parse_slcan_line(wire.strip()), (d.ADDR_083, built))


class TestBoundedButtonTransport(unittest.TestCase):
    def test_mtsc_curve_slowdown_and_recovery_with_lat_g_gate(self) -> None:
        cfg = d.DaemonConfig(enable_alpha_hint=False)
        tr = d.BoundedButtonTransport(cfg)
        cluster = 45
        t = 10.0

        # Engage at 45 mph
        cmd = tr.step(make_snap(now=t, v_mph=45, cluster_mph=cluster))
        self.assertIsNone(cmd.button)
        self.assertEqual(tr.v_cruise_saved_mph, 45)

        # Curve approaches: MTSC demands 35 mph -> simulate 1-tick delayed cluster ACK
        in_flight: list[tuple[float, int]] = []
        sent_dec = 0
        for _ in range(80):
            t += 0.1
            while in_flight and in_flight[0][0] <= t:
                _, delta = in_flight.pop(0)
                cluster += delta
            cmd = tr.step(make_snap(
                now=t, v_mph=max(35, cluster), cluster_mph=cluster,
                scc_map_enabled=True, scc_map_active=True, scc_map_v_target_ms=35.0 * d.MPH_TO_MS,
            ))
            if cmd.button == "set_dec":
                sent_dec += 1
                in_flight.append((t + 0.12, -1))
        while in_flight:
            t += 0.1
            if in_flight[0][0] <= t:
                cluster += in_flight.pop(0)[1]
            tr.step(make_snap(
                now=t, v_mph=35, cluster_mph=cluster,
                scc_map_enabled=True, scc_map_active=True, scc_map_v_target_ms=35.0 * d.MPH_TO_MS,
            ))

        self.assertEqual(cluster, 35)
        self.assertEqual(sent_dec, 10)
        self.assertEqual(tr.pending_dec, 0)
        self.assertEqual(tr.v_cruise_saved_mph, 45)

        # Curve clears, but still mid-apex (lat_accel = 2.1 m/s^2) -> MUST NOT Set+
        for _ in range(15):
            t += 0.1
            cmd = tr.step(make_snap(
                now=t, v_mph=35, cluster_mph=cluster, lat_accel_ms2=2.1,
                scc_map_enabled=True, scc_map_active=False, scc_map_v_target_ms=255.0,
            ))
            self.assertIsNone(cmd.button)

        # Straightened out (lat_accel = 0.4 m/s^2) -> smoothly recovers to 45 mph
        sent_inc = 0
        for _ in range(80):
            t += 0.1
            while in_flight and in_flight[0][0] <= t:
                cluster += in_flight.pop(0)[1]
            cmd = tr.step(make_snap(
                now=t, v_mph=cluster, cluster_mph=cluster, lat_accel_ms2=0.4,
                scc_map_enabled=True, scc_map_active=False, scc_map_v_target_ms=255.0,
            ))
            if cmd.button == "set_inc":
                sent_inc += 1
                in_flight.append((t + 0.12, +1))
        self.assertEqual(cluster, 45)
        self.assertEqual(sent_inc, 10)
        self.assertEqual(tr.pending_inc, 0)

    def test_15_mph_floor_and_30pct_curve_drop_cap(self) -> None:
        cfg = d.DaemonConfig(floor_mph=15, curve_max_drop_frac=0.30, enable_alpha_hint=False, enable_lead_prebrake=True)
        arb = d.TargetArbitrator(cfg)
        # Neighborhood 20 mph curve -> allowed all the way down to 15 mph floor after 0.35 s persistence
        arb.compute(make_snap(
            now=1.0, v_mph=20, cluster_mph=20,
            scc_map_enabled=True, scc_map_active=True, scc_map_v_target_ms=10.0 * d.MPH_TO_MS,
        ), saved_mph=20)
        dec_nbhd = arb.compute(make_snap(
            now=1.4, v_mph=20, cluster_mph=20,
            scc_map_enabled=True, scc_map_active=True, scc_map_v_target_ms=10.0 * d.MPH_TO_MS,
        ), saved_mph=20)
        self.assertEqual(dec_nbhd.target_mph, 15)
        self.assertEqual(dec_nbhd.source, "sccMap")

        # 46 mph road OSM kink demanding 10 mph -> capped at 30% drop (32 mph), never 15 mph
        arb.reset()
        arb.compute(make_snap(
            now=2.0, v_mph=46, cluster_mph=46,
            scc_map_enabled=True, scc_map_active=True, scc_map_v_target_ms=10.0 * d.MPH_TO_MS,
        ), saved_mph=46)
        dec_kink = arb.compute(make_snap(
            now=2.4, v_mph=46, cluster_mph=46,
            scc_map_enabled=True, scc_map_active=True, scc_map_v_target_ms=10.0 * d.MPH_TO_MS,
        ), saved_mph=46)
        self.assertEqual(dec_kink.target_mph, 32)
        self.assertEqual(dec_kink.source, "sccMap")

        # Stopped car ahead from 46 mph -> leadPrebrake still goes all the way down to 15 mph
        arb.reset()
        arb.compute(make_snap(now=3.0, v_mph=46, cluster_mph=46, lead_status=True, lead_d_rel_m=30.0, lead_v_ms=0.0), saved_mph=46)
        dec_stop = arb.compute(make_snap(now=3.3, v_mph=46, cluster_mph=46, lead_status=True, lead_d_rel_m=28.0, lead_v_ms=0.0), saved_mph=46)
        self.assertEqual(dec_stop.target_mph, 15)
        self.assertEqual(dec_stop.source, "leadPrebrake")

    def test_conserved_credits_stall_without_ack(self) -> None:
        cfg = d.DaemonConfig(
            max_burst=3, set_minus_interval_s=0.25, ack_timeout_s=1.2,
            max_ack_timeout_retries=1, enable_alpha_hint=False,
        )
        tr = d.BoundedButtonTransport(cfg)
        tr.step(make_snap(now=0.0, cluster_mph=45))
        sent = 0
        t = 0.0
        for _ in range(60):
            t += 0.1
            cmd = tr.step(make_snap(
                now=t, cluster_mph=45,  # cluster never ACKs!
                scc_map_enabled=True, scc_map_active=True, scc_map_v_target_ms=30.0 * d.MPH_TO_MS,
            ))
            if cmd.button == "set_dec":
                sent += 1
        self.assertEqual(sent, 3)  # Strictly capped at max_burst=3 on dead bus
        self.assertTrue(tr.ack_stalled)

    def test_transient_drop_recovers_while_dead_bus_still_stalls(self) -> None:
        cfg = d.DaemonConfig(
            max_burst=2, set_minus_interval_s=0.20, ack_timeout_s=1.0,
            max_ack_timeout_retries=3, enable_alpha_hint=False,
        )
        tr = d.BoundedButtonTransport(cfg)
        tr.step(make_snap(now=0.0, cluster_mph=45))
        # First burst drops (cluster stays 45) -> clears & retries after 1.0s
        t = 0.0
        saw_retry = False
        for _ in range(15):
            t += 0.1
            cmd = tr.step(make_snap(
                now=t, cluster_mph=45,
                scc_map_enabled=True, scc_map_active=True, scc_map_v_target_ms=35.0 * d.MPH_TO_MS,
            ))
            if cmd.reason == "ack_timeout_retry_1":
                saw_retry = True
        self.assertTrue(saw_retry)
        self.assertFalse(tr.ack_stalled)
        # Next pulse ACKs -> resets consecutive_ack_timeouts to 0
        t += 0.25
        cmd = tr.step(make_snap(
            now=t, cluster_mph=45,
            scc_map_enabled=True, scc_map_active=True, scc_map_v_target_ms=35.0 * d.MPH_TO_MS,
        ))
        self.assertEqual(cmd.button, "set_dec")
        t += 0.1
        tr.step(make_snap(
            now=t, cluster_mph=44,
            scc_map_enabled=True, scc_map_active=True, scc_map_v_target_ms=35.0 * d.MPH_TO_MS,
        ))
        self.assertEqual(tr.consecutive_ack_timeouts, 0)

        # Now bus truly dies (cluster frozen at 44 forever) -> MUST stall after 3 timeouts
        for _ in range(60):
            t += 0.1
            tr.step(make_snap(
                now=t, cluster_mph=44,
                scc_map_enabled=True, scc_map_active=True, scc_map_v_target_ms=35.0 * d.MPH_TO_MS,
            ))
        self.assertTrue(tr.ack_stalled)

    def test_physical_set_inc_multi_frame_does_not_overshoot_saved(self) -> None:
        cfg = d.DaemonConfig(driver_yield_s=1.0, enable_alpha_hint=False)
        tr = d.BoundedButtonTransport(cfg)
        tr.step(make_snap(now=1.0, v_mph=40, cluster_mph=45))
        # Physical Set+ lasts 2 RX frames while cluster updates 45 -> 46
        tr.step(make_snap(now=2.0, v_mph=40, cluster_mph=45, physical_rx_buttons=("set_inc",)))
        tr.step(make_snap(now=2.1, v_mph=40, cluster_mph=46, physical_rx_buttons=("set_inc",)))
        # After cooldown expires, saved_mph must settle to 46 (NOT 47!)
        cmd = tr.step(make_snap(now=3.5, v_mph=40, cluster_mph=46))
        self.assertIsNone(cmd.button)
        self.assertEqual(tr.v_cruise_saved_mph, 46)

    def test_physical_set_inc_yields_and_prevents_tug_of_war(self) -> None:
        cfg = d.DaemonConfig(driver_yield_s=2.0, enable_alpha_hint=False)
        tr = d.BoundedButtonTransport(cfg)
        tr.step(make_snap(now=1.0, cluster_mph=45))
        # Enter curve slowdown (persists 0.35 s)
        tr.step(make_snap(
            now=1.1, cluster_mph=45,
            scc_map_enabled=True, scc_map_active=True, scc_map_v_target_ms=35.0 * d.MPH_TO_MS,
        ))
        cmd = tr.step(make_snap(
            now=1.5, cluster_mph=45,
            scc_map_enabled=True, scc_map_active=True, scc_map_v_target_ms=35.0 * d.MPH_TO_MS,
        ))
        self.assertEqual(cmd.button, "set_dec")
        # Driver physically taps Set+ on steering wheel -> immediate yield & override
        cmd = tr.step(make_snap(
            now=1.6, cluster_mph=45, physical_rx_buttons=("set_inc",),
            scc_map_enabled=True, scc_map_active=True, scc_map_v_target_ms=35.0 * d.MPH_TO_MS,
        ))
        self.assertIsNone(cmd.button)
        self.assertIn("physical_rx_yield", cmd.reason)
        # Cluster updates 45 -> 46 ~100 ms after physical Set+
        tr.step(make_snap(
            now=1.7, cluster_mph=46,
            scc_map_enabled=True, scc_map_active=True, scc_map_v_target_ms=35.0 * d.MPH_TO_MS,
        ))
        # Even after 2.0 s cooldown expires, still MUST NOT fight driver down during same curve
        cmd = tr.step(make_snap(
            now=4.0, cluster_mph=46,
            scc_map_enabled=True, scc_map_active=True, scc_map_v_target_ms=35.0 * d.MPH_TO_MS,
        ))
        self.assertIsNone(cmd.button)
        self.assertEqual(cmd.reason, "driver_overrode_slowdown")
        # Once curve ends, override clears cleanly
        cmd = tr.step(make_snap(
            now=5.0, cluster_mph=46,
            scc_map_enabled=True, scc_map_active=False, scc_map_v_target_ms=255.0,
        ))
        self.assertFalse(tr.override_slowdown_event)

    def test_alpha_early_hint_bounded_to_2_mph(self) -> None:
        cfg = d.DaemonConfig(enable_mtsc=False, enable_vtsc=False, enable_alpha_hint=True)
        arb = d.TargetArbitrator(cfg)
        # Before 0.6s persistence -> no reduction
        dec = arb.compute(make_snap(
            now=10.0, v_mph=45, cluster_mph=45,
            model_desired_accel=-0.25, model_v_3_10s_p20_ms=38.0 * d.MPH_TO_MS,
        ), saved_mph=45)
        self.assertEqual(dec.target_mph, 45)
        # At 0.65s persistence -> drops exactly 2 mph (45 -> 43)
        dec = arb.compute(make_snap(
            now=10.65, v_mph=45, cluster_mph=45,
            model_desired_accel=-0.25, model_v_3_10s_p20_ms=38.0 * d.MPH_TO_MS,
        ), saved_mph=45)
        self.assertEqual(dec.target_mph, 43)
        self.assertEqual(dec.source, "alphaHint")

    def test_phase3_lead_prebrake_and_antisurge(self) -> None:
        cfg = d.DaemonConfig(
            enable_mtsc=False, enable_vtsc=False, enable_alpha_hint=False,
            enable_lead_prebrake=True, enable_antisurge=True,
        )
        arb = d.TargetArbitrator(cfg)
        # Single-frame radar blip at t=1.0 -> filtered by 0.20s persistence
        dec0 = arb.compute(make_snap(
            now=1.0, v_mph=45, cluster_mph=45,
            lead_status=True, lead_d_rel_m=120.0, lead_v_ms=0.0,
        ), saved_mph=45)
        self.assertEqual(dec0.source, "cruise")
        # Real stopped car 120m ahead persisted -> triggers early smooth pre-brake
        dec = arb.compute(make_snap(
            now=1.25, v_mph=45, cluster_mph=45,
            lead_status=True, lead_d_rel_m=115.0, lead_v_ms=0.0,
        ), saved_mph=45)
        self.assertEqual(dec.source, "leadPrebrake")
        self.assertLess(dec.target_mph, 45)
        self.assertGreaterEqual(dec.target_mph, 15)

        # Steady car-following (saved=48, v=40, vLead=36, d=52m) -> MUST stay hands-off (no oscillation!)
        arb.reset()
        arb.compute(make_snap(
            now=3.0, v_mph=40, cluster_mph=48,
            lead_status=True, lead_d_rel_m=52.0, lead_v_ms=36.0 * d.MPH_TO_MS,
        ), saved_mph=48)
        dec_steady = arb.compute(make_snap(
            now=3.3, v_mph=40, cluster_mph=48,
            lead_status=True, lead_d_rel_m=51.0, lead_v_ms=36.0 * d.MPH_TO_MS,
        ), saved_mph=48)
        self.assertEqual(dec_steady.source, "cruise")

        # Hard-braking close lead (v=38, vLead=28, d=22m, saved=48) -> tracks lead down, never below lead speed
        arb.reset()
        arb.compute(make_snap(
            now=5.0, v_mph=38, cluster_mph=48,
            lead_status=True, lead_d_rel_m=22.0, lead_v_ms=28.0 * d.MPH_TO_MS,
        ), saved_mph=48)
        dec_slow = arb.compute(make_snap(
            now=5.25, v_mph=38, cluster_mph=48,
            lead_status=True, lead_d_rel_m=21.0, lead_v_ms=28.0 * d.MPH_TO_MS,
        ), saved_mph=48)
        self.assertEqual(dec_slow.source, "leadPrebrake")
        self.assertEqual(dec_slow.target_mph, 28)

        # Anti-surge: cruising 69 behind lead with set=76, turns on left blinker
        arb.reset()
        dec = arb.compute(make_snap(
            now=10.0, v_mph=69, cluster_mph=76, left_blinker=True,
            lead_status=True, lead_d_rel_m=30.0, lead_v_ms=69.0 * d.MPH_TO_MS,
        ), saved_mph=76)
        self.assertEqual(dec.source, "antiSurge")
        self.assertEqual(dec.target_mph, 71)
        # Lead clears, blinker off -> steps gently +1 mph per second
        dec2 = arb.compute(make_snap(now=11.1, v_mph=69, cluster_mph=71, lead_status=False), saved_mph=76)
        self.assertEqual(dec2.target_mph, 72)

    def test_phase4_standstill_auto_resume(self) -> None:
        cfg = d.DaemonConfig(enable_auto_resume=True, enable_alpha_hint=False)
        tr = d.BoundedButtonTransport(cfg)
        # Stopped behind stationary lead -> does NOT resume or step Set+ up
        cmd0 = tr.step(make_snap(
            now=1.0, v_mph=0.0, cluster_mph=30, standstill=True, cruise_standstill=True,
            lead_status=True, lead_d_rel_m=2.8, lead_v_ms=0.0,
        ))
        self.assertIsNone(cmd0.button)
        tr.v_cruise_saved_mph = 45
        cmd_hold = tr.step(make_snap(
            now=2.0, v_mph=0.0, cluster_mph=30, standstill=True, cruise_standstill=True,
            lead_status=True, lead_d_rel_m=2.8, lead_v_ms=0.0,
        ))
        self.assertIsNone(cmd_hold.button)
        self.assertEqual(cmd_hold.reason, "hold_at_standstill")

        # Stock openpilot cc_resume flips True when lead starts rolling -> immediate Res+ dual_hold!
        cmd = tr.step(make_snap(
            now=4.0, v_mph=0.0, cluster_mph=30, standstill=True, cruise_standstill=True,
            cc_resume=True, lead_status=True, lead_d_rel_m=3.1, lead_v_ms=0.4,
        ))
        self.assertEqual(cmd.button, "res")
        self.assertTrue(cmd.dual_hold)
        self.assertEqual(cmd.reason, "standstill_auto_resume:cc_resume")
        # Immediate next tick respects cooldown
        cmd2 = tr.step(make_snap(
            now=4.5, v_mph=0.0, cluster_mph=30, standstill=True, cruise_standstill=True,
            cc_resume=True, lead_status=True, lead_d_rel_m=4.0, lead_v_ms=1.5,
        ))
        self.assertIsNone(cmd2.button)

        # Fallback path: even without cc_resume, cruise_standstill + lead moving triggers Res+
        cmd3 = tr.step(make_snap(
            now=6.0, v_mph=0.0, cluster_mph=30, standstill=True, cruise_standstill=True,
            cc_resume=False, lead_status=True, lead_d_rel_m=5.0, lead_v_ms=1.0,
        ))
        self.assertEqual(cmd3.button, "res")
        self.assertEqual(cmd3.reason, "standstill_auto_resume:lead_departed")

    def test_vtsc_mid_curve_jitter_does_not_chatter_set_inc(self) -> None:
        cfg = d.DaemonConfig(enable_mtsc=False, enable_alpha_hint=False)
        tr = d.BoundedButtonTransport(cfg)
        tr.step(make_snap(now=1.0, v_mph=28, cluster_mph=28))
        # VTSC drops to 21, cluster steps down to 21, then VTSC jitters 21 -> 24 -> 22 -> 24
        tr.hold_target_mph = 21
        tr.last_reduction_t = 2.0
        tr.last_tx_t = 2.0
        tr.last_cluster_mph = 21
        for t, vt in [(2.3, 24.0), (2.6, 22.0), (2.9, 24.0)]:
            cmd = tr.step(make_snap(
                now=t, v_mph=21, cluster_mph=21,
                scc_vision_enabled=True, scc_vision_active=True, scc_vision_v_target_ms=vt * d.MPH_TO_MS,
            ))
            self.assertNotEqual(cmd.button, "set_inc", f"Chattered Set+ at t={t} on vtsc={vt}")

    def test_recovery_capped_behind_slow_traffic_and_during_low_speed_stop(self) -> None:
        cfg = d.DaemonConfig(enable_mtsc=False, enable_vtsc=False, enable_alpha_hint=False, enable_lead_prebrake=True)
        tr = d.BoundedButtonTransport(cfg)
        tr.step(make_snap(now=1.0, v_mph=47, cluster_mph=47))
        # Simulate already stepped down to 15 mph while crawling to a stop behind stopped lead
        tr.last_cluster_mph = 15
        cmd = tr.step(make_snap(
            now=5.0, v_mph=8.0, cluster_mph=15,
            lead_status=True, lead_d_rel_m=12.0, lead_v_ms=0.0,
        ))
        self.assertIsNone(cmd.button)
        self.assertEqual(cmd.reason, "recovery_capped_to_traffic")

        # Stuck behind a 26 mph lead with saved=47 -> cap recovery around 29 mph (never pump to 47)
        tr.last_cluster_mph = 29
        cmd2 = tr.step(make_snap(
            now=10.0, v_mph=26.0, cluster_mph=29,
            lead_status=True, lead_d_rel_m=22.0, lead_v_ms=26.0 * d.MPH_TO_MS,
        ))
        self.assertIsNone(cmd2.button)
        self.assertEqual(cmd2.reason, "recovery_capped_to_traffic")

        # Once lead clears -> immediately resumes recovering toward saved=47
        cmd3 = tr.step(make_snap(
            now=12.0, v_mph=26.0, cluster_mph=29,
            lead_status=False,
        ))
        self.assertEqual(cmd3.button, "set_inc")
        self.assertEqual(cmd3.target_mph, 47)

    def test_alpha_hint_cooldown_prevents_1s_bounce(self) -> None:
        cfg = d.DaemonConfig(enable_mtsc=False, enable_vtsc=False, enable_alpha_hint=True, alpha_hint_cooldown_s=2.5)
        arb = d.TargetArbitrator(cfg)
        # Trigger alphaHint
        arb.compute(make_snap(now=10.0, v_mph=45, cluster_mph=45, model_desired_accel=-0.2, model_v_3_10s_p20_ms=38 * d.MPH_TO_MS), 45)
        dec1 = arb.compute(make_snap(now=10.7, v_mph=45, cluster_mph=45, model_desired_accel=-0.2, model_v_3_10s_p20_ms=38 * d.MPH_TO_MS), 45)
        self.assertEqual(dec1.source, "alphaHint")
        # Release at t=11.0 -> starts 2.5s cooldown until 13.5
        arb.compute(make_snap(now=11.0, v_mph=45, cluster_mph=45, model_desired_accel=0.0, model_v_3_10s_p20_ms=45 * d.MPH_TO_MS), 45)
        # Re-asserting at t=11.5..12.5 must NOT bounce back into alphaHint
        arb.compute(make_snap(now=11.5, v_mph=45, cluster_mph=45, model_desired_accel=-0.2, model_v_3_10s_p20_ms=38 * d.MPH_TO_MS), 45)
        dec2 = arb.compute(make_snap(now=12.5, v_mph=45, cluster_mph=45, model_desired_accel=-0.2, model_v_3_10s_p20_ms=38 * d.MPH_TO_MS), 45)
        self.assertEqual(dec2.source, "cruise")

    def test_curve_exit_recovers_fully_to_42_without_38_trap(self) -> None:
        cfg = d.DaemonConfig(enable_mtsc=False, enable_vtsc=True, enable_alpha_hint=True, hold_release_delay_s=1.8)
        tr = d.BoundedButtonTransport(cfg)
        tr.step(make_snap(now=1.0, v_mph=42, cluster_mph=42))
        # VTSC slows 42 -> 35
        tr.hold_target_mph = 35
        tr.last_reduction_t = 5.0
        tr.last_tx_t = 5.0
        tr.last_cluster_mph = 35
        # Curve exits (VTSC off) while modelV2 still reports alphaHint conditions -> must recover all the way to 42!
        clus = 35
        t = 7.0  # > 1.8 s after last VTSC reduction
        for _ in range(30):
            cmd = tr.step(make_snap(
                now=t, v_mph=36, cluster_mph=clus,
                scc_vision_enabled=True, scc_vision_active=False, scc_vision_v_target_ms=255.0,
                model_desired_accel=-0.25, model_v_3_10s_p20_ms=30.0 * d.MPH_TO_MS,
            ))
            if cmd.button == "set_inc":
                clus += 1
            t += 0.45
        self.assertEqual(clus, 42)

    def test_gas_pedal_override_mid_curve_recovers_to_saved(self) -> None:
        cfg = d.DaemonConfig(driver_yield_s=2.0, enable_alpha_hint=False)
        tr = d.BoundedButtonTransport(cfg)
        tr.step(make_snap(now=1.0, v_mph=46, cluster_mph=46))
        tr.hold_target_mph = 32
        tr.last_cluster_mph = 32
        # Driver presses gas to override curve slowdown
        tr.step(make_snap(
            now=2.0, v_mph=32, cluster_mph=32, gas_pressed=True,
            scc_map_enabled=True, scc_map_active=True, scc_map_v_target_ms=15.0 * d.MPH_TO_MS,
        ))
        # After 2 s yield cooldown, even while sccMap is still demanding 15, Set+ recovers toward 46 (never Set-)
        cmd = tr.step(make_snap(
            now=4.5, v_mph=38, cluster_mph=32, gas_pressed=False,
            scc_map_enabled=True, scc_map_active=True, scc_map_v_target_ms=15.0 * d.MPH_TO_MS,
        ))
        self.assertEqual(cmd.button, "set_inc")
        self.assertEqual(cmd.target_mph, 46)

    def test_vtsc_finicky_curve_holds_one_solid_target_and_ignores_1mph_noise(self) -> None:
        cfg = d.DaemonConfig(enable_mtsc=False, enable_vtsc=True, enable_alpha_hint=False)
        tr = d.BoundedButtonTransport(cfg)
        tr.step(make_snap(now=1.0, v_mph=42, cluster_mph=42))

        # 1 mph VTSC noise (41) -> MUST be completely ignored
        for i in range(6):
            cmd = tr.step(make_snap(
                now=2.0 + i * 0.1, v_mph=42, cluster_mph=42,
                scc_vision_enabled=True, scc_vision_active=True, scc_vision_v_target_ms=41.0 * d.MPH_TO_MS,
            ))
            self.assertIsNone(cmd.button)

        # Pulsing 2 mph curve (42 -> 40 with 0.1 s flicker gap, like 0000005b Curve #2) -> triggers cleanly!
        tr.step(make_snap(
            now=3.0, v_mph=42, cluster_mph=42,
            scc_vision_enabled=True, scc_vision_active=True, scc_vision_v_target_ms=40.0 * d.MPH_TO_MS,
        ))
        tr.step(make_snap(
            now=3.1, v_mph=42, cluster_mph=42,
            scc_vision_enabled=True, scc_vision_active=False, scc_vision_v_target_ms=255.0,
        ))
        cmd_2mph = tr.step(make_snap(
            now=3.2, v_mph=42, cluster_mph=42,
            scc_vision_enabled=True, scc_vision_active=True, scc_vision_v_target_ms=40.0 * d.MPH_TO_MS,
        ))
        self.assertEqual(cmd_2mph.button, "set_dec")

        # Real curve: VTSC asks 38 mph -> steps down cleanly 42 -> 38
        tr.reset()
        tr.step(make_snap(now=4.5, v_mph=42, cluster_mph=42))
        clus = 42
        t = 5.0
        for _ in range(25):
            cmd = tr.step(make_snap(
                now=t, v_mph=40, cluster_mph=clus, lat_accel_ms2=0.85,
                scc_vision_enabled=True, scc_vision_active=True, scc_vision_v_target_ms=38.0 * d.MPH_TO_MS,
            ))
            if cmd.button == "set_dec":
                clus -= 1
            t += 0.1
        self.assertEqual(clus, 38)

        # Brief 2.0 s VTSC dropout mid-bend (lat_accel = 0.9 > 0.75) -> holds 38 solidly, ZERO Set+ bounce
        for _ in range(20):
            cmd = tr.step(make_snap(
                now=t, v_mph=38, cluster_mph=clus, lat_accel_ms2=0.90,
                scc_vision_enabled=True, scc_vision_active=False, scc_vision_v_target_ms=255.0,
            ))
            self.assertIsNone(cmd.button)
            t += 0.1

        # Straighten out (lat_accel = 0.25) -> after 3.0 s curve hold, glides all the way back to 42
        for _ in range(60):
            cmd = tr.step(make_snap(
                now=t, v_mph=38, cluster_mph=clus, lat_accel_ms2=0.25,
                scc_vision_enabled=True, scc_vision_active=False, scc_vision_v_target_ms=255.0,
            ))
            if cmd.button == "set_inc":
                clus += 1
            t += 0.1
        self.assertEqual(clus, 42)


class TestDynamicGapController(unittest.TestCase):
    def test_decode_18a_gap(self) -> None:
        self.assertEqual(d.decode_18a_gap(bytes([0, 0, 0, 0, 0x02])), (False, 2))
        self.assertEqual(d.decode_18a_gap(bytes([0, 0, 0, 0, 0x0B])), (True, 3))
        self.assertEqual(d.decode_18a_gap(bytes([0, 0, 0, 0, 0x00])), (False, 0))
        self.assertEqual(d.decode_18a_gap(bytes([0, 0, 0, 0, 0x05])), (False, 0))

    def test_speed_bands_hysteresis_and_closed_loop_cycle(self) -> None:
        cfg = d.DaemonConfig(enable_dynamic_gap=True)
        gc = d.DynamicGapController(cfg)

        # Start in suburban (45 mph) at Bar 2 -> already on target, zero presses
        cmd = gc.step(make_snap(now=1.0, v_mph=45, cluster_mph=45, gap_bars=2))
        self.assertIsNone(cmd)
        self.assertEqual(gc.desired_bar, 2)

        # Speed up to 58 mph (inside +5 mph hysteresis below 60) -> MUST NOT change band
        for t in range(2, 15):
            cmd = gc.step(make_snap(now=float(t), v_mph=58, cluster_mph=60, gap_bars=2))
            self.assertIsNone(cmd)

        # Speed up to 65 mph -> needs 8 s persistence before switching 2 -> 3
        cmd = gc.step(make_snap(now=20.0, v_mph=65, cluster_mph=65, gap_bars=2))
        self.assertIsNone(cmd)
        cmd = gc.step(make_snap(now=27.5, v_mph=65, cluster_mph=65, gap_bars=2))
        self.assertIsNone(cmd)

        # At t=28.5 (>=8 s), commits transition 2 -> 3; simulate Maverick popup-then-cycle 2->1->4->3
        bar = 2
        popup = False
        presses = 0
        t = 28.5
        for _ in range(12):
            cmd = gc.step(make_snap(now=t, v_mph=65, cluster_mph=65, gap_bars=bar, gap_popup_open=popup))
            if cmd is not None:
                self.assertEqual(cmd.button, "gap_toggle")
                presses += 1
                if not popup:
                    popup = True
                else:
                    bar = 4 if bar == 1 else (bar - 1)
            t += 0.5
        self.assertEqual(bar, 3)
        self.assertEqual(presses, 4)  # 1 popup + 3 steps (2->1->4->3)

    def test_rain_boost_and_wash_ignored(self) -> None:
        cfg = d.DaemonConfig(enable_dynamic_gap=True)
        gc = d.DynamicGapController(cfg)
        # Windshield wash (8) does NOT trigger rain boost
        gc.step(make_snap(now=1.0, v_mph=45, cluster_mph=45, gap_bars=2, wiper_stat=8))
        self.assertEqual(gc.desired_bar, 2)
        # Active wiper (5 = MAN_LOW) bumps Bar 2 -> Bar 3 and holds through intermittent pause
        cmd = gc.step(make_snap(now=2.0, v_mph=45, cluster_mph=45, gap_bars=2, wiper_stat=5))
        self.assertIsNotNone(cmd)
        self.assertEqual(cmd.button, "gap_toggle")
        self.assertEqual(gc.desired_bar, 3)
        # Still held at t=20 s even when wiper is in MAN_INT_OFF (3)
        gc.step(make_snap(now=20.0, v_mph=45, cluster_mph=45, gap_bars=3, wiper_stat=3))
        self.assertEqual(gc.desired_bar, 3)

    def test_highway_same_speed_cutin_drops_to_bar_1_immediately(self) -> None:
        cfg = d.DaemonConfig(enable_dynamic_gap=True)
        gc = d.DynamicGapController(cfg)
        # Cruising 65 mph at Bar 3
        gc.step(make_snap(now=1.0, v_mph=65, cluster_mph=65, gap_bars=3))
        self.assertEqual(gc.desired_bar, 3)
        # Car cuts in 16 m ahead at 64 mph -> immediate drop to Bar 1
        cmd = gc.step(make_snap(
            now=2.0, v_mph=65, cluster_mph=65, gap_bars=3,
            lead_status=True, lead_d_rel_m=16.0, lead_v_ms=64.0 * d.MPH_TO_MS,
        ))
        self.assertIsNotNone(cmd)
        self.assertEqual(cmd.button, "gap_toggle")
        self.assertEqual(gc.desired_bar, 1)
        self.assertIn("cutin_drop", cmd.reason)

    def test_physical_gap_press_pauses_auto_for_60s_and_max_press_safety_cap(self) -> None:
        cfg = d.DaemonConfig(enable_dynamic_gap=True)
        gc = d.DynamicGapController(cfg)
        gc.step(make_snap(now=1.0, v_mph=25, cluster_mph=25, gap_bars=3))
        # Physical gap press pauses auto gap for 60 s
        gc.step(make_snap(now=2.0, v_mph=25, cluster_mph=25, gap_bars=2, physical_rx_buttons=("gap_toggle",)))
        self.assertIsNone(gc.step(make_snap(now=30.0, v_mph=25, cluster_mph=25, gap_bars=2)))
        # After 60 s pause expires, if bar is stuck and never changes, stops after max 6 presses
        sent = 0
        t = 65.0
        for _ in range(20):
            cmd = gc.step(make_snap(now=t, v_mph=25, cluster_mph=25, gap_bars=2))
            if cmd is not None:
                sent += 1
            t += 0.5
        self.assertEqual(sent, 6)


class TestB0Instrumentation(unittest.TestCase):
    """Batch B0: observation only. These tests must pass without changing any TX decision."""

    def test_last_decision_none_before_compute(self) -> None:
        cfg = d.DaemonConfig(enable_alpha_hint=False)
        tr = d.BoundedButtonTransport(cfg)
        # Disengaged: returns before compute() -> the emitter must see null, not a stale tick.
        cmd = tr.step(make_snap(now=1.0, cluster_mph=0, cruise_enabled=False))
        self.assertIsNone(cmd.button)
        self.assertIsNone(tr.last_decision)
        # Physical button: also returns before compute().
        tr.step(make_snap(now=2.0, cluster_mph=45))
        cmd = tr.step(make_snap(now=2.1, cluster_mph=45, physical_rx_buttons=("set_inc",)))
        self.assertEqual(cmd.reason, "physical_rx_yield:set_inc")
        self.assertIsNone(tr.last_decision)

    def test_last_decision_populated_after_compute(self) -> None:
        cfg = d.DaemonConfig(enable_alpha_hint=False)
        tr = d.BoundedButtonTransport(cfg)
        tr.step(make_snap(now=1.0, cluster_mph=45))
        cmd = tr.step(make_snap(
            now=1.2, cluster_mph=45,
            scc_map_enabled=True, scc_map_active=True, scc_map_v_target_ms=35.0 * d.MPH_TO_MS,
        ))
        self.assertIsNotNone(tr.last_decision)
        self.assertEqual(tr.last_decision.target_mph, cmd.target_mph)
        self.assertEqual(tr.last_decision.source, cmd.source)

    def test_candidate_units_mps(self) -> None:
        """The t = 3076.6 shape: 73.9 mph behind a 64.8 mph lead at 99 m -> 4.07 m/s, 24.4 s."""
        cfg = d.DaemonConfig(enable_lead_prebrake=True, enable_alpha_hint=False)
        arb = d.TargetArbitrator(cfg)

        def snap(now: float) -> d.VehicleSnapshot:
            return make_snap(now=now, v_mph=73.9, cluster_mph=75, lead_status=True,
                             lead_d_rel_m=99.0, lead_v_ms=64.8 * d.MPH_TO_MS)

        first = arb.compute(snap(1.0), saved_mph=75)
        self.assertIsNotNone(first.candidate)          # recorded before the persistence filter
        self.assertEqual(first.source, "cruise")       # 0.20 s persistence not yet satisfied
        dec = arb.compute(snap(1.25), saved_mph=75)
        self.assertIsNotNone(dec.candidate)
        self.assertAlmostEqual(dec.candidate["v_rel_ms"], 4.07, delta=0.05)  # m/s, not mph
        self.assertAlmostEqual(dec.candidate["ttc_s"], 24.4, delta=0.5)
        self.assertEqual(dec.candidate["suppressed"], "ttc_gate")  # B1 enforces what B0 only labelled
        self.assertNotEqual(dec.source, "leadPrebrake")            # the far lead must not pre-brake

    def test_saved_src_covers_all_assignment_sites(self) -> None:
        cfg = d.DaemonConfig(enable_alpha_hint=False)
        tr = d.BoundedButtonTransport(cfg)
        tr.step(make_snap(now=1.0, cluster_mph=45))
        self.assertEqual(tr._saved_src, "cluster")          # fresh engage latch
        tr.step(make_snap(now=1.1, cluster_mph=44, physical_rx_buttons=("set_dec",)))
        self.assertEqual(tr._saved_src, "driver")           # physical selection
        self.assertEqual(tr.v_cruise_saved_mph, 44)
        tr.step(make_snap(now=1.2, cluster_mph=39))          # unsolicited cluster drop
        self.assertEqual(tr._saved_src, "driver")
        self.assertEqual(tr.v_cruise_saved_mph, 39)
        tr.step(make_snap(now=1.3, cluster_mph=39, cruise_enabled=False))
        self.assertEqual(tr._saved_src, "none")             # reset() blanks the source
        self.assertIsNone(tr.v_cruise_saved_mph)


class TestB1Behaviour(unittest.TestCase):
    """Batch B1: TTC gate, ratchet persistence, gap floor. Each test encodes a measured failure."""

    @staticmethod
    def _arb() -> d.TargetArbitrator:
        return d.TargetArbitrator(d.DaemonConfig(enable_lead_prebrake=True, enable_alpha_hint=False))

    @staticmethod
    def _lead_snap(now: float, v_mph: float, d_m: float, lead_mph: float) -> d.VehicleSnapshot:
        return make_snap(now=now, v_mph=v_mph, cluster_mph=int(v_mph) + 1, lead_status=True,
                         lead_d_rel_m=d_m, lead_v_ms=lead_mph * d.MPH_TO_MS)

    def _after_persist(self, arb: d.TargetArbitrator, **kw) -> d.TargetDecision:
        arb.compute(self._lead_snap(1.0, **kw), saved_mph=75)
        return arb.compute(self._lead_snap(1.3, **kw), saved_mph=75)

    def test_ttc_gate_rejects_far_lead(self) -> None:
        """E1: 74 mph behind 65 mph at 99 m -> TTC 24 s, must not pre-brake."""
        dec = self._after_persist(self._arb(), v_mph=73.9, d_m=99.0, lead_mph=64.8)
        self.assertNotEqual(dec.source, "leadPrebrake")
        self.assertIsNotNone(dec.candidate)
        self.assertEqual(dec.candidate["suppressed"], "ttc_gate")

    def test_ttc_gate_accepts_real_stop(self) -> None:
        dec = self._after_persist(self._arb(), v_mph=30.0, d_m=50.0, lead_mph=0.0)
        self.assertEqual(dec.source, "leadPrebrake")
        self.assertIsNone(dec.candidate["suppressed"])

    def test_ttc_gate_accepts_1264_shape(self) -> None:
        """Legit maximum in the log: 44.1 mph, d 69 m, lead 34.3 mph -> TTC 15.7 s."""
        dec = self._after_persist(self._arb(), v_mph=44.1, d_m=69.0, lead_mph=34.3)
        self.assertEqual(dec.source, "leadPrebrake")

    def test_single_tick_does_not_ratchet(self) -> None:
        """E2: one 0.2 s tick at a lower target must not become the retained speed."""
        cfg = d.DaemonConfig(enable_alpha_hint=False, max_burst=99, set_minus_interval_s=0.05)
        tr = d.BoundedButtonTransport(cfg)
        tr.step(make_snap(now=0.1, cluster_mph=45))
        for i in range(10):  # sustain 35 for 1.0 s -> latches
            tr.step(make_snap(now=0.2 + i * 0.1, cluster_mph=45, scc_map_enabled=True,
                              scc_map_active=True, scc_map_v_target_ms=35.0 * d.MPH_TO_MS))
        self.assertEqual(tr.hold_target_mph, 35)
        tr.step(make_snap(now=1.3, cluster_mph=45, scc_map_enabled=True,
                          scc_map_active=True, scc_map_v_target_ms=33.0 * d.MPH_TO_MS))
        self.assertEqual(tr.hold_target_mph, 35)  # the dip is not retained

    def test_rising_target_discards_deeper_dip(self) -> None:
        # Targets stay above the 30% curve cap for saved=45 (31 mph), so the cap cannot mask the test.
        cfg = d.DaemonConfig(enable_alpha_hint=False, max_burst=99, set_minus_interval_s=0.05)
        tr = d.BoundedButtonTransport(cfg)
        tr.step(make_snap(now=0.1, cluster_mph=45))
        for i in range(10):
            tr.step(make_snap(now=0.2 + i * 0.1, cluster_mph=45, scc_map_enabled=True,
                              scc_map_active=True, scc_map_v_target_ms=40.0 * d.MPH_TO_MS))
        self.assertEqual(tr.hold_target_mph, 40)
        tr.step(make_snap(now=1.3, cluster_mph=45, scc_map_enabled=True,
                          scc_map_active=True, scc_map_v_target_ms=34.0 * d.MPH_TO_MS))
        for i in range(8):  # demand rises to 36 (still below the 40 hold) and persists
            tr.step(make_snap(now=1.4 + i * 0.1, cluster_mph=45, scc_map_enabled=True,
                              scc_map_active=True, scc_map_v_target_ms=36.0 * d.MPH_TO_MS))
        self.assertEqual(tr.hold_target_mph, 36)  # 36 latched; the 34 dip was discarded

    def test_physical_set_plus_inside_window_sets_override(self) -> None:
        """The regression that would have shipped broken in Revision 1 of the plan."""
        cfg = d.DaemonConfig(enable_alpha_hint=False, max_burst=99, set_minus_interval_s=0.05)
        tr = d.BoundedButtonTransport(cfg)
        tr.step(make_snap(now=0.1, cluster_mph=45))
        for i in range(4):  # reduction active, hold not yet latched (0.5 s window)
            tr.step(make_snap(now=0.2 + i * 0.1, cluster_mph=45, scc_map_enabled=True,
                              scc_map_active=True, scc_map_v_target_ms=35.0 * d.MPH_TO_MS))
        self.assertIsNone(tr.hold_target_mph)
        tr.step(make_snap(now=0.7, cluster_mph=45, physical_rx_buttons=("set_inc",)))
        self.assertTrue(tr.override_slowdown_event)  # driver wins even before the latch

    def test_gap_no_press_below_floor(self) -> None:
        """E3: rain boost wanted a bar change at 10 mph; it must be refused."""
        gc = d.DynamicGapController(d.DaemonConfig(enable_dynamic_gap=True))
        cmd = gc.step(make_snap(now=1.0, v_mph=10.0, cluster_mph=10, gap_bars=3, wiper_stat=4))
        self.assertIsNone(cmd)

    def test_gap_press_above_floor(self) -> None:
        gc = d.DynamicGapController(d.DaemonConfig(enable_dynamic_gap=True))
        cmd = gc.step(make_snap(now=1.0, v_mph=20.0, cluster_mph=20, gap_bars=3, wiper_stat=4))
        self.assertIsNotNone(cmd)
        self.assertEqual(cmd.button, "gap_toggle")


class TestB1AuditFixes(unittest.TestCase):
    """Regressions for AUDIT-20261213-ICBM-B1B4-01 findings 1, 2, 3 and 5."""

    @staticmethod
    def _mtsc(now: float, tgt_mph: float | None, cluster_mph: int = 45, **kw) -> d.VehicleSnapshot:
        if tgt_mph is None:
            return make_snap(now=now, cluster_mph=cluster_mph, **kw)
        return make_snap(now=now, cluster_mph=cluster_mph, scc_map_enabled=True, scc_map_active=True,
                         scc_map_v_target_ms=tgt_mph * d.MPH_TO_MS, **kw)

    def test_single_tick_after_latch_never_ratchets(self) -> None:
        """Findings 1 + 3: a one-tick dip must not latch however long the hold has been sitting.

        The original test dipped 0.4 s after the latch, inside the re-opened window, so it could not see
        the window aging while demand sat at the hold. Sweep the delay across and well past 0.5 s.
        """
        for delay in (0.2, 0.4, 0.6, 1.0, 2.0, 5.0):
            with self.subTest(delay_after_latch_s=delay):
                cfg = d.DaemonConfig(enable_alpha_hint=False, max_burst=99, set_minus_interval_s=0.05)
                tr = d.BoundedButtonTransport(cfg)
                tr.step(self._mtsc(0.0, None))
                t, latch_t = 0.0, None
                while latch_t is None:
                    t = round(t + 0.05, 2)
                    tr.step(self._mtsc(t, 38))
                    if tr.hold_target_mph == 38:
                        latch_t = t
                while t < round(latch_t + delay - 0.05, 2):
                    t = round(t + 0.05, 2)
                    tr.step(self._mtsc(t, 38))
                tr.step(self._mtsc(round(t + 0.05, 2), 34))   # one 50 ms tick, above the 31 mph curve cap
                self.assertEqual(tr.hold_target_mph, 38)

    def test_sustained_dip_after_long_hold_still_latches(self) -> None:
        """The fix must not stop a real second step from latching."""
        cfg = d.DaemonConfig(enable_alpha_hint=False, max_burst=99, set_minus_interval_s=0.05)
        tr = d.BoundedButtonTransport(cfg)
        tr.step(self._mtsc(0.0, None))
        t = 0.0
        while t < 4.0:
            t = round(t + 0.05, 2)
            tr.step(self._mtsc(t, 38))
        self.assertEqual(tr.hold_target_mph, 38)
        for _ in range(12):   # 0.6 s at 34
            t = round(t + 0.05, 2)
            tr.step(self._mtsc(t, 34))
        self.assertEqual(tr.hold_target_mph, 34)

    def test_gas_inside_window_sets_override(self) -> None:
        """Finding 2: the gas twin of test_physical_set_plus_inside_window_sets_override."""
        cfg = d.DaemonConfig(enable_alpha_hint=False, max_burst=99, set_minus_interval_s=0.05)
        tr = d.BoundedButtonTransport(cfg)
        tr.step(self._mtsc(0.1, None))
        for i in range(4):  # reduction active, hold not yet latched (0.5 s window)
            tr.step(self._mtsc(0.2 + i * 0.1, 35))
        self.assertIsNone(tr.hold_target_mph)
        tr.step(self._mtsc(0.7, 35, gas_pressed=True))
        self.assertTrue(tr.override_slowdown_event)

    def test_gas_inside_window_never_resumes_set_minus(self) -> None:
        """Finding 2, end to end: after the gas yield expires, recover to saved; never pull back down."""
        cfg = d.DaemonConfig(enable_alpha_hint=False)
        tr = d.BoundedButtonTransport(cfg)
        tr.step(self._mtsc(0.0, None))
        clus, t, acks = 45, 0.0, []
        buttons = []
        while t < 6.0:
            t = round(t + 0.05, 2)
            for a in [a for a in acks if a[0] <= t]:
                clus += a[1]
                acks.remove(a)
            cmd = tr.step(self._mtsc(t, 36, cluster_mph=clus, gas_pressed=0.45 <= t < 0.9))
            if cmd.button in ("set_dec", "set_inc"):
                buttons.append((t, cmd.button))
                acks.append((t + 0.25, -1 if cmd.button == "set_dec" else 1))
        self.assertNotIn("set_dec", [b for tt, b in buttons if tt >= 0.9])
        self.assertEqual(clus, 45)

    def test_gap_floor_crossings_cannot_bypass_press_cap(self) -> None:
        """Finding 5: 14.5 <-> 15.5 mph every second with a truck that ignores presses.

        Before the fix every crossing restarted the transition: 78 presses in 60 s against 12 for the
        same truck at a steady 15.5 mph, where the 6-press cap and its 30 s cooldown engage.
        """
        gc = d.DynamicGapController(d.DaemonConfig(enable_dynamic_gap=True))
        presses, t = 0, 0.0
        while t < 60.0:
            v = 15.5 if int(t) % 2 == 0 else 14.5
            if gc.step(make_snap(now=t, v_mph=v, cluster_mph=20, gap_bars=1, wiper_stat=4)) is not None:
                presses += 1
            t = round(t + 0.05, 2)
        self.assertLessEqual(presses, 6)

    def test_gap_floor_hysteresis(self) -> None:
        """Below 15 mph stops presses; they resume only at >= 18 mph (15 + 3)."""
        gc = d.DynamicGapController(d.DaemonConfig(enable_dynamic_gap=True, gap_change_cooldown_s=0.0))
        self.assertIsNone(gc.step(make_snap(now=1.0, v_mph=12.0, cluster_mph=20, gap_bars=3, wiper_stat=4)))
        self.assertIsNone(gc.step(make_snap(now=2.0, v_mph=17.0, cluster_mph=20, gap_bars=3, wiper_stat=4)))
        cmd = gc.step(make_snap(now=3.0, v_mph=18.0, cluster_mph=20, gap_bars=3, wiper_stat=4))
        self.assertIsNotNone(cmd)
        self.assertEqual(cmd.button, "gap_toggle")


if __name__ == "__main__":
    unittest.main()
