"""Check timestamps and slot counts for the disabled-only alternating probe."""
import csv
from pathlib import Path

log = Path("alternate.log").read_text()
assert "resolved 58 of 58 signals" in log and "Synthetic retry" in log
with open("alternate.csv") as f:
    rows = list(csv.DictReader(f))
assert len(rows) > 4000
previous = (0, 0)
slots = 0
previous_link = False
for row in rows:
    def val(key):
        return int(row["/wheel_leg/" + key])

    assert not val("control_ready") and val("control_ready_blockers") & (1 << 13)
    assert val("ethercat/leg_tx_sequence") == slots
    assert val("ethercat/tx_sequence") == (slots + 1) // 2
    assert val("heading/request_sequence") == slots // 2
    replies = val("heading/feedback_sequence")
    # On disconnect Feedback::publish clears time and holds the previous sequence.
    # Raw counters may include the reply from the very last transmitted slot.
    pending = val("heading/id_sequence") - 2 * (slots // 2) - replies
    assert pending == 0 or (not val("ethercat/connected") and pending == 1)
    assert val("heading/can3_sequence") == 3 * (slots // 2) + replies + pending
    if val("heading/feedback_steady_ns"):
        assert int(row["/gimbal/yaw/raw_angle"]) == 0x1234
    else:
        assert val("control_ready_blockers") & (1 << 12)
    times = tuple(val("ethercat/" + side + "_tx_ns") for side in ("left", "right"))
    if previous_link:
        i = (slots - 1) % 2
        assert times[i] > max(previous)
        assert times[1 - i] == previous[1 - i]
    else:
        assert times == previous
    previous = times
    previous_link = val("ethercat/connected")
    slots += previous_link
assert val("ethercat/reconnect_count") >= 1 and 0 < replies < slots // 2
print(f"PASS {len(rows)} ticks, {slots} alternating slots, disabled commands only")
