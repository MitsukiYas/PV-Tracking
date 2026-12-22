"""Live tests of plc/solar_tracker_plc, one behaviour at a time (Tasks E3.2 to E3.4).

They use a separate PLC (tests/plc_pool.py) if TEST_PLC_HOST is set, and the main one otherwise. The pytest run
below starts and removes that PLC by itself:

    python -m pytest tests/test_plc_live.py
"""

from __future__ import annotations

import os
from pathlib import Path
import sys
import time

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parent))

import plc_pool
from sil_loop import Plc, at_rest, clean_start

START, NIGHT, TRACKING, WIND, MANUAL, FAULT = range(6)
AUTO, SET_MANUAL, GOTO, STOP, STOW_ON, STOW_OFF, RESET, ACK, ESCAPE = range(1, 10)
MIDNIGHT, NOON = 60.0, 720.0


@pytest.fixture(scope="module")
def plc():
    host = os.environ.get("TEST_PLC_HOST")
    if host is None:
        print(plc_pool.start(9))
    p = Plc(host or plc_pool.host(9))
    yield p
    p.close()
    if host is None:
        plc_pool.down([9])


def reaches(loop, state, seconds):
    return loop.run(seconds, until=lambda rx: rx["state"] == state) is not None


# ------------------------------------------------------------------ states


@pytest.mark.parametrize("t_min, state", [(MIDNIGHT, NIGHT), (NOON, TRACKING)])
def test_normal_state_goes_to_wind_manual_and_fault_and_back(plc, t_min, state):
    loop = clean_start(plc, t_min=t_min)
    assert loop.rx["state"] == state

    loop.wind = 19.0
    assert reaches(loop, WIND, 0.5)
    loop.wind, loop.accel = 5.0, 60
    assert reaches(loop, state, 700.0)
    loop.accel = 1

    assert loop.command(SET_MANUAL)["state"] == MANUAL
    assert loop.command(AUTO)["state"] == state

    loop.incl_reading = 99.99
    assert reaches(loop, FAULT, 0.5) and loop.rx["cmd"] == 0.0
    loop.incl_reading = None
    loop.run(0.2)
    assert loop.command(RESET)["state"] == START
    assert reaches(loop, state, 2.2)


def test_sunrise_and_sunset(plc):
    loop = clean_start(plc, t_min=355.0)
    assert loop.rx["state"] == NIGHT
    loop.t_min = 365.0
    loop.step(); loop.step()
    assert loop.rx["state"] == TRACKING
    loop.t_min = 1100.0
    loop.step(); loop.step()
    assert loop.rx["state"] == NIGHT and loop.rx["target"] == 0.0


def test_manual_is_left_for_wind_and_for_fault(plc):
    loop = clean_start(plc)
    loop.command(SET_MANUAL)
    loop.wind = 19.0
    assert reaches(loop, WIND, 0.5)
    assert loop.command(SET_MANUAL)["reject"] == 2 and loop.rx["state"] == WIND
    loop = clean_start(plc)
    loop.command(SET_MANUAL)
    loop.limits = 2
    assert reaches(loop, FAULT, 0.2)


def test_fault_has_priority_over_wind_and_returns_to_wind(plc):
    loop = clean_start(plc)
    loop.wind = 19.0
    assert reaches(loop, WIND, 0.5)
    loop.incl_reading = 99.99
    assert reaches(loop, FAULT, 0.5)
    loop.incl_reading = None
    loop.run(0.2)
    loop.command(RESET)
    assert reaches(loop, WIND, 2.2), "after START, high wind goes to WIND_PROTECTION"


def test_set_auto_does_not_shorten_the_start_check(plc):
    """REQ-14. SET_AUTO in START used to go straight to TRACKING, even with a bad inclinometer."""
    loop = clean_start(plc)
    loop.limits = 1
    reaches(loop, FAULT, 0.2)
    loop.limits = 0
    loop.run(0.1)
    assert loop.command(RESET)["state"] == START
    assert loop.command(AUTO)["state"] == START
    t = loop.run(3.0, until=lambda rx: rx["state"] != START)
    assert loop.rx["state"] == TRACKING and 1.8 <= t <= 2.05

    loop.limits = 1
    reaches(loop, FAULT, 0.2)
    loop.limits = 0
    loop.run(0.1)
    loop.command(RESET)
    loop.incl_reading = 99.99
    loop.command(AUTO)
    assert loop.run(1.0, until=lambda rx: rx["state"] == TRACKING) is None
    assert loop.rx["state"] == FAULT


# ------------------------------------------------------------------ tables, motor control and settings


def test_flat_and_sloped_tables(plc):
    for slope, expected in ((1, -5.33), (0, -37.1)):
        loop = clean_start(plc, t_min=435.0, slope=slope)
        assert abs(loop.rx["table"] - expected) < 0.35


def test_target_uses_the_seconds_of_the_clock(plc):
    """REQ-02. Between two 6 s steps of %MW4 the target must move with the 0.1 s register, %MW9."""
    loop = clean_start(plc, t_min=489.0)  # 08:09, slope: the fastest target of the morning, about 2.9 deg/min
    seen = []
    for second in range(0, 60, 2):
        loop.t_min = 489.0 + second / 60.0
        seen.append(loop.step(move=False)["table"])
    steps = np.diff(seen)
    assert abs(seen[-1] - seen[0]) > 2.0 and np.abs(steps).max() <= 0.12, steps
    loop.t_min = 489.0
    exact = loop.step(move=False)["table"]
    for bad in (-1, 60, 999):  # an impossible value is ignored
        plc.mb.write_registers(9, [bad & 0xFFFF])
        time.sleep(0.12)
        assert plc.read()["table"] == exact, bad


def test_synchronised_simulation(plc):
    """REQ-17. With %MW40 = 1 the simulated time advances once per message, however long the message takes."""
    def message(loop, accel, wait_s=0.0):
        loop.heartbeat = loop.heartbeat % 29000 + 1
        plc.mb.write_registers(0, [int(loop.rx["incl_filt"] * 100) & 0xFFFF, 150, 0, 0, 7200, 0, accel, loop.heartbeat, 1, 0])
        t0 = time.perf_counter()
        while plc.mb.read_holding_registers(38, count=1).registers[0] != loop.heartbeat:
            assert time.perf_counter() - t0 < 1.0, "message not processed"
        time.sleep(wait_s)
        return plc.read()["state"]

    for accel, messages, wait_s in ((1, 60, 0.12), (20, 3, 0.8), (60, 1, 0.8)):  # 3 s of 15 m/s wind, in slow messages
        loop = clean_start(plc)
        plc.mb.write_registers(40, [1])
        states = [message(loop, accel, wait_s) for _ in range(messages)]
        assert states[:-1] == [TRACKING] * (messages - 1) and states[-1] == WIND, (accel, states)
        plc.mb.write_registers(40, [0])

    loop = clean_start(plc)  # the communication watchdog stays in real time
    plc.mb.write_registers(40, [1])
    message(loop, 1)
    t0 = time.perf_counter()
    while plc.read()["state"] != FAULT:
        assert time.perf_counter() - t0 < 4.0
    assert 2.8 <= time.perf_counter() - t0 <= 3.3 and plc.read()["cmd"] == 0.0
    plc.mb.write_registers(40, [0])


def test_start_threshold_soft_start_and_counter(plc):
    loop = clean_start(plc, t_min=600.0)
    starts, target = loop.rx["starts"], loop.rx["target"]
    loop.y = at_rest(target - 0.1 - 0.7)  # the row can still settle 0.2 deg inside the backlash
    loop.run(1.5)
    assert loop.rx["cmd"] == 0.0 and loop.rx["starts"] == starts
    loop.y = at_rest(target - 0.1 - 2.5)
    seen = []
    loop.run(3.0, until=lambda rx: seen.append(rx["cmd"]) or rx["cmd"] == 1.0)
    ramp = [c for c in seen if 0.0 < c <= 1.0]
    assert loop.rx["starts"] == starts + 1 and len(ramp) == 10, "0.5 s ramp at 50 ms per scan"
    loop.run(12.0, until=lambda rx: rx["cmd"] == 0.0)
    assert 0.60 <= loop.theta + 0.1 - target <= 0.90, "0.50 deg of lead, plus sensor and filter lag, plus the ramp"


@pytest.mark.parametrize("threshold", [103, 105, 110])
def test_no_hunting_at_any_allowed_threshold(plc, threshold):
    """A threshold below the lead, which used to be fixed, made the motor hunt: about 200 starts in 20 minutes."""
    loop = clean_start(plc, t_min=600.0)
    plc.settings(start=threshold)
    starts = loop.rx["starts"]
    loop.clock_runs = True
    loop.choose_accel = lambda rx: 5 if abs(rx["cmd"]) > 0.001 else 60
    loop.run(1200.0)
    plc.settings()
    assert loop.rx["starts"] - starts <= 4 and loop.rx["cfg_status"] == 0


@pytest.mark.parametrize("slope, t_min", [(1, 660.0), (0, 660.0)])
def test_no_hunting_where_gravity_changes_side(plc, slope, t_min):
    """From 11:00 to 12:20 the row crosses -14 to +5 deg. When stopped there it slides across the backlash,
    and the motor used to answer with about 50 starts in that hour."""
    loop = clean_start(plc, t_min=t_min, slope=slope)
    starts = loop.rx["starts"]
    loop.clock_runs = True
    loop.choose_accel = lambda rx: 5 if abs(rx["cmd"]) > 0.001 else 120
    worst = 0.0
    while loop.t < 4800.0:
        worst = max(worst, abs(loop.step()["target"] - loop.theta))
    assert loop.rx["starts"] - starts <= 12 and worst <= 1.5, (loop.rx["starts"] - starts, worst)


def test_tracking_reverses_when_the_target_does(plc):
    """The rule above must not delay the end of the travel: the target stops at -55 deg and comes back."""
    loop = clean_start(plc, t_min=480.0)
    loop.clock_runs = True
    loop.choose_accel = lambda rx: 5 if abs(rx["cmd"]) > 0.001 else 120
    worst = 0.0
    while loop.t_min < 560.0:
        worst = max(worst, abs(loop.step()["target"] - loop.theta))
    assert loop.theta > -46.0 and worst <= 1.8, (loop.theta, worst)


@pytest.mark.parametrize("change, code", [({"start": 40}, 2), ({"start": 100}, 2), ({"start": 120}, 2), ({"enter": 250}, 3), ({"leave": 130}, 4),
                                          ({"gust": 300}, 5), ({"wait": 10}, 6), ({"stow": 4000}, 1)])
def test_settings_cannot_weaken_the_protection(plc, change, code):
    loop = clean_start(plc)
    plc.settings(**change)
    loop.run(0.2)
    assert loop.rx["cfg_status"] == code
    loop.wind = 18.6
    assert reaches(loop, WIND, 0.5), "the default gust limit is still in use"
    plc.settings()


def test_stow_reaches_one_degree(plc):
    """REQ-06, REQ-07. At 1.15 deg the row used to stay where it was, because the motor started at 1.20 deg then."""
    loop = clean_start(plc, t_min=MIDNIGHT)
    loop.y = at_rest(1.15)
    loop.wind = 19.0
    loop.run(8.0)
    assert loop.rx["state"] == WIND and abs(loop.theta) <= 1.0


def test_manual_orders(plc):
    loop = clean_start(plc)
    assert loop.command(GOTO, 10.0)["reject"] == 4
    loop.command(SET_MANUAL)
    assert loop.command(GOTO, 70.0)["reject"] == 1 and abs(loop.rx["target"]) <= 55.0
    assert loop.command(GOTO, 25.0)["reject"] == 0 and loop.rx["target"] == 25.0
    loop.run(2.5)
    assert loop.rx["cmd"] == 1.0
    loop.command(STOP)
    loop.run(0.6)
    assert loop.rx["cmd"] == 0.0
    assert loop.command(0x7F)["reject"] == 6


# ------------------------------------------------------------------ wind


def test_wind_needs_three_seconds_below_the_gust_limit(plc):
    loop = clean_start(plc)
    loop.wind = 15.5
    t = loop.run(4.0, until=lambda rx: rx["state"] == WIND)
    assert 3.0 <= t <= 3.1


def test_wait_after_anemometer_fault(plc):
    """REQ-08. The stow used to end one scan after the sensor recovered, even at 13.5 m/s."""
    loop = clean_start(plc)
    loop.wind_reading = 99.9
    assert reaches(loop, WIND, 0.7) and loop.rx["alarms"] == 64
    loop.wind_reading, loop.wind, loop.accel = None, 13.5, 60
    assert loop.run(900.0, until=lambda rx: rx["state"] != WIND) is None
    loop.wind = 6.0
    assert 600.0 <= loop.run(700.0, until=lambda rx: rx["state"] == TRACKING) <= 606.0


def test_frozen_anemometer_needs_new_data(plc):
    """The same reading for 600 s is a fault, but a reading that is simply not being updated is not."""
    loop = clean_start(plc)
    loop.wind_reading, loop.accel = 6.3, 120
    loop.run(60.0)
    time.sleep(8.0)            # nobody writes: the register keeps its value for 960 s at 120x
    assert plc.read()["alarms"] & 64 == 0
    loop = clean_start(plc)
    loop.wind_reading, loop.accel = 6.3, 60
    assert 600.0 <= loop.run(700.0, until=lambda rx: rx["state"] == WIND) <= 606.0


def test_operator_stow(plc):
    loop = clean_start(plc)
    loop.command(STOW_ON)
    assert reaches(loop, WIND, 0.2)
    loop.command(STOW_OFF)
    assert reaches(loop, TRACKING, 0.2)


# ------------------------------------------------------------------ faults


@pytest.mark.parametrize("seed", range(4))
def test_blocked_row_is_detected_with_sensor_noise(plc, seed):
    """REQ-11. Noise of 0.05 deg used to look like movement, and the fault never came."""
    loop = clean_start(plc, seed=seed)
    loop.t_min, loop.current_reading = 900.0, 1.3
    loop.run(3.0, until=lambda rx: abs(rx["cmd"]) >= 0.5, move=False)
    assert loop.run(7.0, until=lambda rx: rx["state"] == FAULT, move=False) is not None
    assert loop.rx["latched"] & 4 and loop.rx["cause"] == 3


def test_cause_of_the_fault_is_kept(plc):
    """A rejected reset used to replace the cause, and two alarms at once kept the less important one."""
    loop = clean_start(plc)
    loop.current_reading, loop.wind = 16.0, 19.0
    assert reaches(loop, FAULT, 2.5)
    assert loop.rx["cause"] == 1
    assert loop.command(RESET)["reject"] == 5
    assert loop.command(SET_MANUAL)["reject"] == 3
    assert loop.rx["cause"] == 1

    loop = clean_start(plc)
    loop.limits, loop.wind = 2, 19.0      # limit switch and gust in the same scan
    loop.step()
    assert loop.rx["cause"] == 5


def test_acknowledge_is_not_undone_by_another_alarm(plc):
    loop = clean_start(plc)
    loop.limits = 2
    reaches(loop, FAULT, 0.2)
    loop.command(ACK)
    loop.wind = 19.0
    loop.run(0.3)
    assert loop.rx["unack"] & 16 == 0 and loop.rx["unack"] & 128


def test_limit_escape_rules(plc):
    for side, switch in ((1, 2), (-1, 1)):
        loop = clean_start(plc)
        assert loop.command(ESCAPE)["reject"] == 7, "only in FAULT"
        loop.y, loop.limits = at_rest(side * 60.1), switch
        assert reaches(loop, FAULT, 0.2)
        assert loop.command(RESET)["reject"] == 5
        assert loop.command(ESCAPE)["reject"] == 7, "only after the alarm is acknowledged"
        loop.command(ACK)
        assert loop.command(ESCAPE)["reject"] == 0
        loop.run(0.4)
        assert loop.rx["cmd"] == -0.3 * side and loop.rx["flags"] & 128 and loop.rx["state"] == FAULT
        loop.command(STOP)
        assert loop.rx["cmd"] == 0.0 and not loop.rx["flags"] & 128


def test_scada_loss_is_only_a_warning(plc):
    """This PLC has no FUXA, so the test plays its heartbeat (%MW13)."""
    loop = clean_start(plc)
    for k in range(20):
        plc.mb.write_register(13, k + 1)
        loop.step()
    t = loop.run(7.0, until=lambda rx: rx["alarms"] & 256)
    assert 4.9 <= t <= 5.1 and loop.rx["state"] == TRACKING
    loop.wind = 19.0
    assert reaches(loop, WIND, 0.5)


def test_plant_loss_is_a_fault(plc):
    loop = clean_start(plc)
    loop.on = False
    t = loop.run(4.0, until=lambda rx: rx["state"] == FAULT)
    assert 3.0 <= t <= 3.1 and loop.rx["cmd"] == 0.0 and loop.rx["cause"] == 6
