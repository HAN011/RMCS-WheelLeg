"""Check locked exchange and passive runs produced by the offline board."""

import csv
import math
import sys
from pathlib import Path


def check(mode):
    passive = mode == "passive"
    log = Path(mode + ".log").read_text()
    assert "Synthetic retry" in log and log.count("OfflineBoard opened") >= 2
    staggered = mode == "staggered"
    signals = 84 if staggered else 82
    assert f"resolved {signals} of {signals} signals" in log
    last_right = 0
    legs = ["left_hip_joint", "left_knee_joint", "right_hip_joint", "right_knee_joint"]
    motors = legs + ["left_wheel", "right_wheel"]
    with open(mode + ".csv") as stream:
        rows = list(csv.DictReader(stream))
    assert len(rows) > 1500
    baseline = 0x780 | (0x200f if passive else 0)
    tx = leg_tx = 0
    acc = 0
    sessions = 0
    masks = set()
    last_link = False
    counts = dict.fromkeys(legs, 0)
    for row in rows:
        def value(key):
            return int(row["/wheel_leg/" + key])

        link = value("ethercat/connected")
        mask = value("control_ready_blockers")
        masks.add(mask)
        if staggered:
            assert not value("remote_fresh")
            assert int(row["/r4_classical/flat/state"]) == 4  # Remote loss, calibration confirmed.
            left, right = (value(f"ethercat/{side}_tx_ns") for side in ("left", "right"))
            if last_link:
                assert last_right < left < right
            else:
                assert right == last_right
            last_right = right
        assert value("heading/request_sequence") == tx
        assert value("ethercat/tx_sequence") == tx
        assert value("ethercat/leg_tx_sequence") == leg_tx
        assert not any(value(k) for k in ["control_ready", "dm_control_ready", "rl/action_applied"])
        assert all(float(row["/r4_classical/flat/" + k]) == 0 for k in
                   ["drive_active", "engage", "rl_requested", "rl_blend"])
        for name in motors:
            torque = float(row["/wheel_leg/" + name + "/control_torque"])
            assert math.isnan(torque) if name in legs else torque == 0
        if not link:
            assert mask & (1 << 11)
            assert mask & (1 << 12) and not value("heading/feedback_steady_ns")
            assert all(value(name + "/feedback_steady_ns") == 0 for name in motors)
            assert not value("feedback_available") and not value("feedback_fresh")
            last_link = False
            continue
        if not last_link:
            tick = 0
            sessions += 1
        last_link = True
        tick += 1
        acc += 1
        replies = acc if passive else tx
        accepted = value("heading/feedback_sequence")
        assert value("heading/can3_sequence") == replies * 3 + accepted
        assert value("heading/id_sequence") == replies * 2 + accepted
        if tick == 1 and not passive:
            assert mask & (1 << 12) and not value("heading/feedback_steady_ns")
        else:
            assert int(row["/gimbal/yaw/raw_angle"]) == 0x1234
            assert math.isclose(float(row["/gimbal/yaw/angle"]), ((0x1234 - 58379) % 65536) * math.tau / 65536)
        assert value("imu/acceleration_sequence") == acc
        assert value("imu/sequence") == 2 * acc + sessions
        assert value("imu/filtered_sequence") == 2 * acc
        assert value("ethercat/reconnect_count") == sessions - 1
        assert value("feedback_available") == (tick > 1 and not passive)
        assert value("feedback_fresh") == (mask & 0x3f == 0)
        due = not passive and (mode != "sync500" or tick % 2 == 1)
        leg_tx += int(due)
        for name, index in zip(legs, [1, 3, 2, 4]):
            assert value(name + "/feedback_sequence") == counts[name], (name, tick)
            if not passive and tick > 1:
                expected = math.pi * (1 - 2 * ((120 + index) << 8) / 65535)
                assert math.isclose(float(row["/wheel_leg/" + name + "/angle"]), expected)
            if due and not 100 * index <= tick < 100 * index + 60:
                counts[name] += 1
        tx += int(not passive)
    assert sessions >= 2 and baseline in masks
    for bit in ([5, 12] if passive else [0, 1, 2, 3, 5, 12]):
        assert baseline | (1 << bit) in masks, (bit, masks)
    assert all(bool(m & (1 << 13)) == passive for m in masks)
    print(f"PASS {mode}: {len(rows)} ticks, {tx} wheel batches, {leg_tx} leg batches, {sessions} sessions")
    print("Accepted leg feedback (LH, LK, RH, RK):", list(counts.values()), "(last batch pending)")


for arg in sys.argv[1:]:
    check(arg)
