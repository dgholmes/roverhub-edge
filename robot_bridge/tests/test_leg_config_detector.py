from types import SimpleNamespace

from leg_config_detector import LEG_SUSTAIN_S, REAR_KNEE_INDICES, LegConfigDetector

# Rear knee angles measured on rover-pi 2026-11-06
# (docs/research-notes/_inbox/2026-11-06-leg-config-rear-knee-flips-rover-pi.csv).
NORMAL_STANDING = -2.40
NORMAL_LYING = -3.66
X_STANDING = 0.05
X_LYING = 1.35
MID_SWITCH = -1.2


class FakeClock:
    def __init__(self): self.t = 0.0
    def __call__(self): return self.t
    def advance(self, dt): self.t += dt


def motors(left, right=None, offline=()):
    """16 motors with the two rear knees set; everything else at 0."""
    right = left if right is None else right
    out = [SimpleNamespace(q=0.0, mode=3) for _ in range(16)]
    out[REAR_KNEE_INDICES[0]].q = left
    out[REAR_KNEE_INDICES[1]].q = right
    for i in offline:
        out[i].mode = 2
    return out


def feed(detector, sample, clock, seconds, step=0.1):
    changed = False
    elapsed = 0.0
    while elapsed < seconds:
        changed = detector.update(sample) or changed
        clock.advance(step)
        elapsed += step
    return changed


def detector(robot_type="quad"):
    clock = FakeClock()
    d = LegConfigDetector(clock=clock)
    d.robot_type = robot_type
    return d, clock


def test_unknown_before_any_sample():
    assert LegConfigDetector().leg_config == "unknown"


def test_rear_knees_are_motors_10_and_14():
    # legs 2 and 3, joint 2 (knee), in rt/lower/state's 4-per-leg layout
    assert REAR_KNEE_INDICES == (10, 14)


def test_normal_standing_and_lying():
    for knee in (NORMAL_STANDING, NORMAL_LYING):
        d, clock = detector()
        assert feed(d, motors(knee), clock, LEG_SUSTAIN_S + 0.5) is True
        assert d.leg_config == "normal"


def test_x_standing_and_lying():
    for knee in (X_STANDING, X_LYING):
        d, clock = detector()
        assert feed(d, motors(knee), clock, LEG_SUSTAIN_S + 0.5) is True
        assert d.leg_config == "x"


def test_not_committed_before_sustain():
    d, clock = detector()
    assert feed(d, motors(X_STANDING), clock, LEG_SUSTAIN_S - 0.3) is False
    assert d.leg_config == "unknown"


def test_brief_excursion_does_not_change_reading():
    d, clock = detector()
    feed(d, motors(NORMAL_STANDING), clock, 2.0)
    feed(d, motors(MID_SWITCH), clock, LEG_SUSTAIN_S - 0.3)
    feed(d, motors(NORMAL_STANDING), clock, 0.5)
    assert d.leg_config == "normal"


def test_switch_in_progress_reads_unknown_then_the_new_config():
    d, clock = detector()
    feed(d, motors(NORMAL_STANDING), clock, 2.0)
    assert feed(d, motors(MID_SWITCH), clock, LEG_SUSTAIN_S + 0.5) is True
    assert d.leg_config == "unknown"
    feed(d, motors(X_STANDING), clock, LEG_SUSTAIN_S + 0.5)
    assert d.leg_config == "x"


def test_rear_knees_disagreeing_is_unknown():
    d, clock = detector()
    feed(d, motors(NORMAL_STANDING), clock, 2.0)
    feed(d, motors(NORMAL_STANDING, X_STANDING), clock, LEG_SUSTAIN_S + 0.5)
    assert d.leg_config == "unknown"


def test_offline_rear_knee_is_unknown():
    d, clock = detector()
    feed(d, motors(NORMAL_STANDING), clock, 2.0)
    feed(d, motors(NORMAL_STANDING, offline=(REAR_KNEE_INDICES[1],)), clock, LEG_SUSTAIN_S + 0.5)
    assert d.leg_config == "unknown"


def test_short_motor_list_is_unknown():
    d, clock = detector()
    feed(d, motors(NORMAL_STANDING), clock, 2.0)
    feed(d, motors(NORMAL_STANDING)[:12], clock, LEG_SUSTAIN_S + 0.5)
    assert d.leg_config == "unknown"


def test_wheel_robot_is_never_classified():
    # Wheel joint angles have not been measured; reading them with quad
    # thresholds would be a guess presented as a fact.
    d, clock = detector("wheel")
    assert feed(d, motors(NORMAL_STANDING), clock, LEG_SUSTAIN_S + 0.5) is False
    assert d.leg_config == "unknown"


def test_unset_robot_type_is_never_classified():
    d, clock = detector(None)
    feed(d, motors(NORMAL_STANDING), clock, LEG_SUSTAIN_S + 0.5)
    assert d.leg_config == "unknown"


def test_reports_change_only_on_the_transition_sample():
    d, clock = detector()
    feed(d, motors(NORMAL_STANDING), clock, 2.0)
    assert feed(d, motors(NORMAL_STANDING), clock, 2.0) is False
