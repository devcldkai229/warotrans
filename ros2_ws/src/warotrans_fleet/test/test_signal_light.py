"""Signal tower (operator 2026-12-15): GREEN drives / blinks idle-ready, YELLOW slows or waits / blinks for a person,
RED fault / blinks fast on an emergency stop; Host hints expire; no flicker from one odometry sample."""

from warotrans_fleet.signal_light import (
    FAST, GREEN, HINT_FAULT, HINT_WAITING_FOR_PEOPLE, OFF, RED, SLOW, YELLOW, HostHint, LgpioSignalTower, LightInputs,
    Signal, SignalLightController, SignalLightLogic,
)


def _i(driving=False, v=0.0, **kw):
    return LightInputs(driving=driving, speed_mps=v, **kw)


def test_green_drives_and_blinks_slowly_when_idle_and_ready():
    logic = SignalLightLogic(slow_below_mps=0.15)
    assert logic.target(_i(driving=True, v=0.25)) == Signal(GREEN)
    assert logic.target(_i()) == Signal(GREEN, SLOW)


def test_yellow_solid_slows_waits_for_a_zone_or_is_paused():
    logic = SignalLightLogic(slow_below_mps=0.15)
    assert logic.target(_i(driving=True, v=0.08)) == Signal(YELLOW)
    assert logic.target(_i(driving=True, v=-0.08)) == Signal(YELLOW)  # backing slowly (STEP_BACK)
    assert logic.target(_i(driving=True, waiting_for_robot=True)) == Signal(YELLOW)  # zone / giving way
    assert logic.target(_i(paused=True)) == Signal(YELLOW)


def test_yellow_blinks_while_a_person_must_act():
    logic = SignalLightLogic()
    assert logic.target(_i(waiting_for_person=True, host_hint=HINT_WAITING_FOR_PEOPLE)) == Signal(YELLOW, SLOW)  # button armed
    # A button left armed after the step was confirmed by phone / web (no hint from the Host): idle, green.
    assert logic.target(_i(waiting_for_person=True)) == Signal(GREEN, SLOW)
    assert logic.target(_i(host_hint=HINT_WAITING_FOR_PEOPLE)) == Signal(YELLOW, SLOW)  # load / unload / inspect
    # A stale hint never shows over driving.
    assert logic.target(_i(driving=True, v=0.3, host_hint=HINT_WAITING_FOR_PEOPLE)) == Signal(GREEN)


def test_red_solid_on_a_fault_and_fast_on_an_emergency_stop():
    logic = SignalLightLogic()
    for fault in (dict(host_hint=HINT_FAULT), dict(traffic_fault=True), dict(nav_failed=True), dict(link_up=False),
                  dict(localized=False)):
        assert logic.target(_i(**fault)) == Signal(RED), fault
    assert logic.target(_i(localized=False, mapping=True)) == Signal(GREEN, SLOW)  # building a map: no pose expected
    assert logic.target(_i(emergency_stop=True)) == Signal(RED, FAST)
    assert logic.target(_i(serious_fault=True, waiting_for_person=True)) == Signal(RED, FAST)
    assert logic.target(_i(host_hint=HINT_FAULT, waiting_for_person=True)) == Signal(RED)  # red wins


def test_driving_without_moving_and_without_a_traffic_reason_is_blocked():
    logic = SignalLightLogic(stuck_after_sec=10.0)
    assert logic.target(_i(driving=True, v=0.0), 0.0) == Signal(YELLOW)
    assert logic.target(_i(driving=True, v=0.0), 9.0) == Signal(YELLOW)
    assert logic.target(_i(driving=True, v=0.0), 10.5) == Signal(RED)
    assert logic.target(_i(driving=True, v=0.0, turn_radps=0.4), 11.0) == Signal(YELLOW)  # turning in place
    assert logic.target(_i(driving=True, v=0.0, waiting_for_robot=True), 30.0) == Signal(YELLOW)  # a normal wait


def test_changes_show_at_once_except_the_speed_reading():
    logic = SignalLightLogic(slow_below_mps=0.15, dwell_sec=0.5)
    assert logic.update(_i(driving=True, v=0.3), 0.0) == Signal(GREEN)
    assert logic.update(_i(driving=True, v=0.05), 0.1) == Signal(GREEN)  # one slow sample
    assert logic.update(_i(driving=True, v=0.3), 0.2) == Signal(GREEN)
    assert logic.update(_i(driving=True, v=0.05), 0.3) == Signal(GREEN)
    assert logic.update(_i(driving=True, v=0.05), 0.9) == Signal(YELLOW)  # slow for 0.6 s
    assert logic.update(_i(driving=True, v=0.3, waiting_for_robot=True), 1.0) == Signal(YELLOW)
    assert logic.update(_i(emergency_stop=True), 1.1) == Signal(RED, FAST)
    assert logic.update(_i(), 1.2) == Signal(GREEN, SLOW)


def test_blinking_lights_the_lamp_for_half_of_each_period():
    assert Signal(GREEN, SLOW).lit(0.2) == GREEN and Signal(GREEN, SLOW).lit(0.7) == OFF
    assert Signal(RED, FAST).lit(0.1) == RED and Signal(RED, FAST).lit(0.2) == OFF
    assert Signal(YELLOW).lit(0.7) == YELLOW


def test_a_host_hint_expires_on_its_own():
    clock = {"t": 0.0}
    hint = HostHint(lambda: clock["t"])
    hint.update(HINT_WAITING_FOR_PEOPLE, 15)
    assert hint.state == HINT_WAITING_FOR_PEOPLE
    clock["t"] = 14.0
    assert hint.state == HINT_WAITING_FOR_PEOPLE
    clock["t"] = 15.5
    assert hint.state is None
    hint.update("SOMETHING_ELSE", 15)
    assert hint.state is None
    hint.update(HINT_FAULT, 15)
    hint.update(None, 15)  # cleared by the Host
    assert hint.state is None


class FakeLgpio:
    def __init__(self, fail_open=False):
        self.levels, self.closed, self.fail_open = {}, False, fail_open

    def gpiochip_open(self, chip):
        if self.fail_open:
            raise OSError("no gpiochip")
        return 7

    def gpio_claim_output(self, h, pin, level):
        self.levels[pin] = level

    def gpio_write(self, h, pin, level):
        self.levels[pin] = level

    def gpiochip_close(self, h):
        self.closed = True


def test_tower_lights_exactly_one_lamp_and_respects_active_low():
    lg = FakeLgpio()
    tower = LgpioSignalTower(gpiochip=4, pins={GREEN: 17, YELLOW: 27, RED: 22}, active_high=False, lgpio_module=lg)
    assert lg.levels == {17: 1, 27: 1, 22: 1}  # claimed off (active low)
    tower.show(RED)
    assert lg.levels == {17: 1, 27: 1, 22: 0}
    tower.show(OFF)
    assert lg.levels == {17: 1, 27: 1, 22: 1}
    tower.close()
    assert lg.closed


def test_unset_pins_are_skipped_and_a_missing_gpiochip_disables_the_tower_quietly():
    lg = FakeLgpio()
    tower = LgpioSignalTower(gpiochip=4, pins={GREEN: 17, YELLOW: -1, RED: 22}, lgpio_module=lg)
    tower.show(YELLOW)
    assert lg.levels == {17: 0, 22: 0}
    dead = LgpioSignalTower(gpiochip=4, pins={GREEN: 17}, lgpio_module=FakeLgpio(fail_open=True))
    assert not dead.available
    dead.show(GREEN)  # no exception


def test_controller_drives_the_tower_from_the_inputs():
    lg = FakeLgpio()
    tower = LgpioSignalTower(gpiochip=4, pins={GREEN: 17, YELLOW: 27, RED: 22}, lgpio_module=lg)
    state = {"i": _i(driving=True, v=0.3)}
    ctl = SignalLightController(SignalLightLogic(), tower, lambda: state["i"], lambda: 0.0)
    ctl.tick()
    assert lg.levels == {17: 1, 27: 0, 22: 0}
