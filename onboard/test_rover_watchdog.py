import math

from rover_watchdog import (BOARD_SILENT_S, CONSUMER_STALE_S, GRACE_S, GYRO_RELOG_S, GYRO_WINDOW_S, MAX_RESTARTS,
                            STACK, WINDOW_S, GyroWatch, State, allowed, decide)

UP = GRACE_S + 60


def state(**kw):
    base = dict(stack_up=UP, board_age=0.2, port_present=True,
                topic_age={"/battery_guard": 0.2, "/imu_cal": 0.05},
                consumer_up={"battery-watch": UP, "rover-display": UP},
                consumer_age={"battery-watch": 0.5, "rover-display": 0.5})
    base.update(kw)
    return State(**base)


def test_all_well_does_nothing():
    assert decide(state()) == []


def test_board_silent_on_usb_restarts_the_stack():
    acts = decide(state(board_age=BOARD_SILENT_S + 1))
    assert [t for t, _ in acts] == [STACK]


def test_board_silent_off_usb_is_the_battery_watchs_call():
    assert decide(state(board_age=BOARD_SILENT_S + 1, port_present=False)) == []


def test_nothing_during_the_stacks_grace_time():
    assert decide(state(stack_up=GRACE_S - 1, board_age=BOARD_SILENT_S + 30)) == []
    assert decide(state(stack_up=None, board_age=999)) == []


def test_deaf_consumer_restarts_only_that_service():
    acts = decide(state(consumer_age={"battery-watch": CONSUMER_STALE_S + 1, "rover-display": 0.5}))
    assert [t for t, _ in acts] == ["battery-watch"]


def test_consumer_not_blamed_when_its_topic_is_missing_here_too():
    s = state(topic_age={"/battery_guard": 0.2, "/imu_cal": 30.0},
              consumer_age={"battery-watch": 0.5, "rover-display": 30.0})
    assert decide(s) == []


def test_consumer_just_restarted_gets_its_grace_time():
    s = state(consumer_up={"battery-watch": 5.0, "rover-display": UP},
              consumer_age={"battery-watch": 5.0, "rover-display": 0.5})
    assert decide(s) == []


def test_board_silence_wins_over_consumers():
    s = state(board_age=BOARD_SILENT_S + 1, consumer_age={"battery-watch": 60.0, "rover-display": 60.0})
    assert [t for t, _ in decide(s)] == [STACK]


def test_restart_limit_per_target_in_the_window():
    now = 10_000.0
    h = [(now - 100, STACK)] * (MAX_RESTARTS - 1)
    assert allowed(h, STACK, now)
    h.append((now - 50, STACK))
    assert not allowed(h, STACK, now)
    assert allowed(h, "battery-watch", now)
    assert allowed([(now - WINDOW_S - 1, STACK)] * MAX_RESTARTS, STACK, now)   # old ones don't count


def parked(gw, t0, secs, dps, v=0.0):
    t = t0
    while t < t0 + secs:
        gw.wheels(t, v, 0.0)
        gw.gyro(t, math.radians(dps))
        t += 0.02
    return t


def test_gyro_drifting_while_parked_warns_once():
    gw = GyroWatch()
    t = parked(gw, 0.0, GYRO_WINDOW_S + 1, 4.0)
    msg = gw.check(t)
    assert msg and "+4.00 deg/s" in msg
    t = parked(gw, t, 30, 4.0)
    assert gw.check(t) is None                      # not again in the same spell...
    t = parked(gw, t, GYRO_RELOG_S, 4.0)
    assert gw.check(t)                              # ...until the re-log time


def test_gyro_quiet_while_parked_is_fine():
    gw = GyroWatch()
    assert gw.check(parked(gw, 0.0, 60, 0.1)) is None


def test_gyro_not_judged_while_driving_or_too_soon():
    gw = GyroWatch()
    assert gw.check(parked(gw, 0.0, 60, 30.0, v=0.15)) is None      # turning: the gyro should read
    gw = GyroWatch()
    assert gw.check(parked(gw, 0.0, GYRO_WINDOW_S - 1, 4.0)) is None


def test_gyro_settle_time_ignores_the_stop():
    gw = GyroWatch()
    t = parked(gw, 0.0, 1.5, 40.0)                  # still turning as the wheels stop (coast)
    t = parked(gw, t, GYRO_WINDOW_S, 0.0)
    assert gw.check(t) is None
