import pytest

from config import BridgeConfig


def test_from_env_uses_defaults_when_unset(monkeypatch):
    for key in [
        "ROBOT_IP", "CLOUD_MQTT_URL", "BRIDGE_ID", "SITE_ID", "ROBOT_ID",
        "TELEMETRY_POLL_HZ", "HEARTBEAT_INTERVAL_S",
        "SAFETY_MAX_SPEED_RATIO", "SAFETY_MIN_BATTERY_PCT",
        "STALE_TELEMETRY_THRESHOLD_S", "CMD_TIMEOUT_S",
    ]:
        monkeypatch.delenv(key, raising=False)

    config = BridgeConfig.from_env()

    assert config.robot_ip == "192.168.5.2:50051"
    assert config.cloud_mqtt_url == "mqtt://localhost:1883"
    assert config.bridge_id == "bridge-dev-01"
    assert config.site_id == "site-dev"
    assert config.robot_id == "robot-dev-01"
    assert config.telemetry_poll_hz == 10
    assert config.heartbeat_interval_s == 5.0
    assert config.safety_max_speed_ratio == 80
    assert config.safety_min_battery_pct == 15.0
    assert config.stale_telemetry_threshold_s == 3.0
    # 30.0, not the original 10.0 -- see config.py for why the grace margin was
    # widened when cmd_timeout_s stopped being dead config (2026-08-12 audit F4).
    assert config.cmd_timeout_s == 30.0


def test_dead_settings_are_not_config(monkeypatch):
    # DDS_INTERFACE named a NIC nothing used (CycloneDDS takes it from
    # CYCLONEDDS_URI, detected by route). Setting it must not look like it
    # does something. (RECONNECT_BACKOFF_MAX_S was dead too, until the
    # reconnect loops it tunes were written: tracker 2-02.)
    monkeypatch.setenv("DDS_INTERFACE", "eth0")

    config = BridgeConfig.from_env()

    assert not hasattr(config, "dds_interface")


def test_reconnect_settings_default_and_read_from_env(monkeypatch):
    config = BridgeConfig.from_env()
    assert (config.reconnect_backoff_min_s, config.reconnect_backoff_max_s) == (1.0, 10.0)
    assert config.mqtt_keepalive_s == 15
    assert (config.robot_link_failures, config.robot_read_stuck_s, config.robot_connect_timeout_s) == (
        3, 6.0, 10.0)

    for name, value in (("RECONNECT_BACKOFF_MIN_S", "2"), ("RECONNECT_BACKOFF_MAX_S", "60"),
                        ("MQTT_KEEPALIVE_S", "30"), ("ROBOT_LINK_FAILURES", "5"),
                        ("ROBOT_READ_STUCK_S", "8"), ("ROBOT_CONNECT_TIMEOUT_S", "4")):
        monkeypatch.setenv(name, value)
    config = BridgeConfig.from_env()
    assert (config.reconnect_backoff_min_s, config.reconnect_backoff_max_s) == (2.0, 60.0)
    assert config.mqtt_keepalive_s == 30
    assert (config.robot_link_failures, config.robot_read_stuck_s, config.robot_connect_timeout_s) == (
        5, 8.0, 4.0)


@pytest.mark.parametrize("overrides, named", [
    (dict(reconnect_backoff_min_s=0.0), "RECONNECT_BACKOFF"),
    (dict(reconnect_backoff_min_s=20.0, reconnect_backoff_max_s=10.0), "RECONNECT_BACKOFF"),
    (dict(reconnect_backoff_max_s=float("inf")), "RECONNECT_BACKOFF"),
    (dict(mqtt_keepalive_s=0), "MQTT_KEEPALIVE_S"),
    (dict(robot_link_failures=0), "ROBOT_LINK_FAILURES"),
    (dict(robot_read_stuck_s=0.0), "ROBOT_READ_STUCK_S"),
    (dict(robot_connect_timeout_s=float("nan")), "ROBOT_CONNECT_TIMEOUT_S"),
])
def test_a_reconnect_setting_that_would_spin_or_never_decide_fails_at_startup(make_config, overrides, named):
    with pytest.raises(ValueError, match=named):
        make_config(**overrides)


def test_from_env_reads_overrides(monkeypatch):
    monkeypatch.setenv("TELEMETRY_POLL_HZ", "5")
    monkeypatch.setenv("SITE_ID", "site-test")

    config = BridgeConfig.from_env()

    assert config.telemetry_poll_hz == 5
    assert config.site_id == "site-test"


def test_video_source_defaults_to_dds_and_go2rtc_to_loopback(monkeypatch):
    monkeypatch.delenv("VIDEO_SOURCE", raising=False)
    monkeypatch.delenv("GO2RTC_API_URL", raising=False)
    monkeypatch.delenv("STATUS_LIGHTS_ENABLED", raising=False)

    config = BridgeConfig.from_env()

    assert config.video_source == "dds"
    assert config.go2rtc_api_url == "http://127.0.0.1:1984"
    assert config.status_lights_enabled is True


def test_video_source_rtsp_and_status_lights_off_from_env(monkeypatch):
    monkeypatch.setenv("VIDEO_SOURCE", " RTSP ")
    monkeypatch.setenv("STATUS_LIGHTS_ENABLED", "false")

    config = BridgeConfig.from_env()

    assert config.video_source == "rtsp"
    assert config.status_lights_enabled is False


def test_video_stabilise_is_off_by_default(monkeypatch):
    monkeypatch.delenv("VIDEO_STABILISE", raising=False)

    assert BridgeConfig.from_env().video_stabilise == ()


@pytest.mark.parametrize("raw, expected", [
    ("front", ("front",)),
    (" Back , FRONT ", ("front", "back")),
    ("front,front,", ("front",)),
    ("", ()),
])
def test_video_stabilise_names_cameras_from_env(monkeypatch, raw, expected):
    monkeypatch.setenv("VIDEO_STABILISE", raw)

    assert BridgeConfig.from_env().video_stabilise == expected


def test_video_stabilise_ignores_unknown_cameras_and_says_so(monkeypatch, caplog):
    monkeypatch.setenv("VIDEO_STABILISE", "front,left,exec:rm")

    with caplog.at_level("WARNING", logger="robot_bridge.config"):
        config = BridgeConfig.from_env()

    assert config.video_stabilise == ("front",)
    assert "left" in caplog.text and "VIDEO_STABILISE" in caplog.text


def test_drive_floor_defaults_to_five_percent(monkeypatch):
    monkeypatch.delenv("SAFETY_DRIVE_FLOOR_BATTERY_PCT", raising=False)

    assert BridgeConfig.from_env().safety_drive_floor_battery_pct == 5.0


def test_drive_floor_from_env(monkeypatch):
    monkeypatch.setenv("SAFETY_DRIVE_FLOOR_BATTERY_PCT", "0")

    assert BridgeConfig.from_env().safety_drive_floor_battery_pct == 0.0


def test_drive_channel_defaults_to_grpc_and_rejects_typos(monkeypatch):
    """grpc until Task 6 signs /joy off on hardware (final review I4)."""
    monkeypatch.delenv("DRIVE_CHANNEL", raising=False)
    monkeypatch.delenv("JOY_CYCLONEDDS_HOME", raising=False)
    config = BridgeConfig.from_env()
    assert config.drive_channel == "grpc"
    assert BridgeConfig.__dataclass_fields__["drive_channel"].default == "grpc"
    assert config.joy_cyclonedds_home == "/dobot_algs/middleware"

    for value, expected in (("joy", "joy"), (" GRPC ", "grpc"), ("auto", "auto")):
        monkeypatch.setenv("DRIVE_CHANNEL", value)
        assert BridgeConfig.from_env().drive_channel == expected

    monkeypatch.setenv("DRIVE_CHANNEL", "jyo")
    with pytest.raises(ValueError, match="DRIVE_CHANNEL"):
        BridgeConfig.from_env()


def test_joy_cyclonedds_home_from_env(monkeypatch):
    monkeypatch.setenv("JOY_CYCLONEDDS_HOME", "/opt/cyclonedds")
    assert BridgeConfig.from_env().joy_cyclonedds_home == "/opt/cyclonedds"


def test_nav_is_off_by_default_with_the_planned_limits(monkeypatch):
    import sys

    for key in ("NAV_ENABLED", "NAV_PYTHON", "NAV_CMD_VEL_STALE_MS", "NAV_MAX_SPEED_MPS", "NAV_MAP_ID",
                "NAV_SILENT_GOAL_S", "NAV_SCAN_STALE_MS", "NAV_ZONES_FILE", "NAV_ZONE_MARGIN_M",
                "NAV_LOCATE_CHECK"):
        monkeypatch.delenv(key, raising=False)
    config = BridgeConfig.from_env()
    assert config.nav_enabled is False
    # The /joy child runs on the bridge's own interpreter; so does nav's, unless told.
    assert config.nav_python == sys.executable
    assert config.nav_cmd_vel_stale_ms == 300
    assert config.nav_max_speed_mps == 0.5
    # No map named: nav fails closed rather than guess the frame (Task 8).
    assert config.nav_map_id == ""
    # Longer than Nav2's own wait/recovery behaviours (Task 8 fix round 1).
    assert config.nav_silent_goal_s == 45.0
    # Twice the child's 5 Hz report period plus the lidar's own slack.
    assert config.nav_scan_stale_ms == 500
    # No zones file: the bridge still starts, and every nav goal is refused.
    assert config.nav_zones_file == ""
    # The body reaches 0.37 m from its centre.
    assert config.nav_zone_margin_m == 0.4
    # The pre-walk scan check is a safety gate: on unless turned off.
    assert config.nav_locate_check is True


@pytest.mark.parametrize("value,expected", [
    ("false", False), (" FALSE ", False), ("true", True), ("", True), ("no", True), ("0", True),
])
def test_nav_locate_check_is_off_only_when_explicitly_false(monkeypatch, value, expected):
    """A typo must not turn a safety gate off: only "false" does."""
    monkeypatch.setenv("NAV_LOCATE_CHECK", value)
    assert BridgeConfig.from_env().nav_locate_check is expected


def test_nav_idle_relocalise_is_on_by_default(monkeypatch):
    monkeypatch.delenv("NAV_IDLE_RELOCALISE", raising=False)
    assert BridgeConfig.from_env().nav_idle_relocalise is True


@pytest.mark.parametrize("value,expected", [
    ("false", False), (" FALSE ", False), ("true", True), ("", True), ("no", True), ("0", True),
    ("off", True),
])
def test_nav_idle_relocalise_is_off_only_when_explicitly_false(monkeypatch, value, expected):
    """Like NAV_LOCATE_CHECK: only the exact word "false" turns it off."""
    monkeypatch.setenv("NAV_IDLE_RELOCALISE", value)
    assert BridgeConfig.from_env().nav_idle_relocalise is expected


def test_nav_zone_settings_from_env(monkeypatch):
    monkeypatch.setenv("NAV_ZONES_FILE", " /home/rover/maps/venue/zones.json ")
    monkeypatch.setenv("NAV_ZONE_MARGIN_M", "0.6")
    config = BridgeConfig.from_env()
    assert config.nav_zones_file == "/home/rover/maps/venue/zones.json"
    assert config.nav_zone_margin_m == 0.6


@pytest.mark.parametrize("value", [-0.01, 2.01, float("nan"), float("inf"), True, "0.4"])
def test_nav_zone_margin_m_out_of_range_fails_at_startup(value):
    with pytest.raises(ValueError, match="nav_zone_margin_m"):
        BridgeConfig(**_base(nav_zone_margin_m=value))


@pytest.mark.parametrize("value", [0.0, 0, 0.4, 2.0, 2])
def test_nav_zone_margin_m_in_range_is_accepted(value):
    assert BridgeConfig(**_base(nav_zone_margin_m=value)).nav_zone_margin_m == value


def test_a_bad_nav_zone_margin_from_the_environment_fails_from_env(monkeypatch):
    monkeypatch.setenv("NAV_ZONE_MARGIN_M", "3")
    with pytest.raises(ValueError, match="NAV_ZONE_MARGIN_M"):
        BridgeConfig.from_env()


def test_nav_settings_from_env(monkeypatch):
    monkeypatch.setenv("NAV_ENABLED", "TRUE")
    monkeypatch.setenv("NAV_PYTHON", " /usr/bin/python3 ")
    monkeypatch.setenv("NAV_CMD_VEL_STALE_MS", "250")
    monkeypatch.setenv("NAV_MAX_SPEED_MPS", "0.3")
    monkeypatch.setenv("NAV_MAP_ID", " map-venue ")
    monkeypatch.setenv("NAV_SILENT_GOAL_S", "60")
    monkeypatch.setenv("NAV_SCAN_STALE_MS", "800")
    config = BridgeConfig.from_env()
    assert config.nav_scan_stale_ms == 800
    assert config.nav_silent_goal_s == 60.0
    assert config.nav_map_id == "map-venue"
    assert config.nav_enabled is True
    assert config.nav_python == "/usr/bin/python3"
    assert config.nav_cmd_vel_stale_ms == 250
    assert config.nav_max_speed_mps == 0.3


# --- final review M1: nav limits are range-checked at startup ------------------


def _base(**overrides):
    base = dict(
        robot_ip="192.168.5.2:50051", cloud_mqtt_url="mqtt://localhost:1883",
        bridge_id="bridge-dev-01", site_id="site-dev", robot_id="robot-dev-01",
        telemetry_poll_hz=10, heartbeat_interval_s=5.0,
        safety_max_speed_ratio=80, safety_min_battery_pct=15.0,
        stale_telemetry_threshold_s=3.0, cmd_timeout_s=10.0,
    )
    base.update(overrides)
    return base


@pytest.mark.parametrize("value", [0, -1, 1001, 5000])
def test_nav_cmd_vel_stale_ms_out_of_range_fails_at_startup(value):
    with pytest.raises(ValueError, match="nav_cmd_vel_stale_ms"):
        BridgeConfig(**_base(nav_cmd_vel_stale_ms=value))


@pytest.mark.parametrize("value", [1, 300, 1000])
def test_nav_cmd_vel_stale_ms_in_range_is_accepted(value):
    assert BridgeConfig(**_base(nav_cmd_vel_stale_ms=value)).nav_cmd_vel_stale_ms == value


@pytest.mark.parametrize("value", [0, 199, 2001, -500, 500.0, True, "500"])
def test_nav_scan_stale_ms_out_of_range_fails_at_startup(value):
    # Under 200 ms the child's 5 Hz report gap alone would refuse every walk.
    with pytest.raises(ValueError, match="nav_scan_stale_ms"):
        BridgeConfig(**_base(nav_scan_stale_ms=value))


@pytest.mark.parametrize("value", [200, 500, 2000])
def test_nav_scan_stale_ms_in_range_is_accepted(value):
    assert BridgeConfig(**_base(nav_scan_stale_ms=value)).nav_scan_stale_ms == value


def test_a_bad_nav_scan_stale_ms_from_the_environment_fails_from_env(monkeypatch):
    monkeypatch.setenv("NAV_SCAN_STALE_MS", "100")
    with pytest.raises(ValueError, match="NAV_SCAN_STALE_MS"):
        BridgeConfig.from_env()


@pytest.mark.parametrize("value", [0.0, -5.0, float("nan"), float("inf")])
def test_nav_silent_goal_s_must_be_a_positive_finite_number(value):
    with pytest.raises(ValueError, match="nav_silent_goal_s"):
        BridgeConfig(**_base(nav_silent_goal_s=value))


def test_nav_resume_wait_s_defaults_to_15_and_reads_the_environment(monkeypatch):
    monkeypatch.delenv("NAV_RESUME_WAIT_S", raising=False)
    assert BridgeConfig.from_env().nav_resume_wait_s == 15.0
    monkeypatch.setenv("NAV_RESUME_WAIT_S", "20")
    assert BridgeConfig.from_env().nav_resume_wait_s == 20.0
    monkeypatch.setenv("NAV_RESUME_WAIT_S", "0")   # off
    assert BridgeConfig.from_env().nav_resume_wait_s == 0.0


@pytest.mark.parametrize("value", [0, 0.0, 15.0, 60.0])
def test_nav_resume_wait_s_in_range_is_accepted(value):
    assert BridgeConfig(**_base(nav_resume_wait_s=value)).nav_resume_wait_s == value


@pytest.mark.parametrize("value", [-1.0, 60.5, float("nan"), float("inf"), True, "15"])
def test_nav_resume_wait_s_out_of_range_is_refused(value):
    with pytest.raises(ValueError, match="nav_resume_wait_s"):
        BridgeConfig(**_base(nav_resume_wait_s=value))


def test_a_bad_nav_resume_wait_s_from_the_environment_fails_from_env(monkeypatch):
    monkeypatch.setenv("NAV_RESUME_WAIT_S", "120")
    with pytest.raises(ValueError, match="NAV_RESUME_WAIT_S"):
        BridgeConfig.from_env()


def test_nav_max_speed_mps_may_not_exceed_the_top_of_the_forward_curve():
    from joy_mapping import FORWARD_CURVE

    top = FORWARD_CURVE[-1][1]
    assert BridgeConfig(**_base(nav_max_speed_mps=top)).nav_max_speed_mps == top
    with pytest.raises(ValueError, match="nav_max_speed_mps"):
        BridgeConfig(**_base(nav_max_speed_mps=top + 0.01))


@pytest.mark.parametrize("value", [0.0, -0.3, float("nan")])
def test_nav_max_speed_mps_must_be_positive(value):
    with pytest.raises(ValueError, match="nav_max_speed_mps"):
        BridgeConfig(**_base(nav_max_speed_mps=value))


def test_a_bad_nav_limit_from_the_environment_fails_from_env(monkeypatch):
    monkeypatch.setenv("NAV_MAX_SPEED_MPS", "2.0")
    with pytest.raises(ValueError, match="NAV_MAX_SPEED_MPS"):
        BridgeConfig.from_env()


# --- the lidar scan feed (scan_feed.py) ------------------------------------------


def test_nav_scan_hz_defaults_to_twice_a_second(monkeypatch):
    monkeypatch.delenv("NAV_SCAN_HZ", raising=False)
    assert BridgeConfig.from_env().nav_scan_hz == 2.0


def test_nav_scan_hz_from_env(monkeypatch):
    monkeypatch.setenv("NAV_SCAN_HZ", "0")
    assert BridgeConfig.from_env().nav_scan_hz == 0.0
    monkeypatch.setenv("NAV_SCAN_HZ", "5")
    assert BridgeConfig.from_env().nav_scan_hz == 5.0


@pytest.mark.parametrize("value", [-0.5, 10.5, float("nan"), float("inf"), True, "2"])
def test_nav_scan_hz_out_of_range_fails_at_startup(value):
    with pytest.raises(ValueError, match="nav_scan_hz"):
        BridgeConfig(**_base(nav_scan_hz=value))


@pytest.mark.parametrize("value", [0, 0.0, 0.5, 2.0, 10])
def test_nav_scan_hz_in_range_is_accepted(value):
    assert BridgeConfig(**_base(nav_scan_hz=value)).nav_scan_hz == value


def test_a_bad_nav_scan_hz_from_the_environment_fails_from_env(monkeypatch):
    monkeypatch.setenv("NAV_SCAN_HZ", "20")
    with pytest.raises(ValueError, match="NAV_SCAN_HZ"):
        BridgeConfig.from_env()


# --- JOY_CLOSED_LOOP (joy_trim.py, 2026-11-11) -----------------------------------


def test_joy_closed_loop_is_on_for_nav_by_default(monkeypatch):
    monkeypatch.delenv("JOY_CLOSED_LOOP", raising=False)
    assert BridgeConfig.from_env().joy_closed_loop == "nav"


def test_joy_closed_loop_can_be_turned_off(monkeypatch):
    monkeypatch.setenv("JOY_CLOSED_LOOP", " Off ")
    assert BridgeConfig.from_env().joy_closed_loop == "off"


def test_an_unknown_joy_closed_loop_fails_at_startup(monkeypatch):
    monkeypatch.setenv("JOY_CLOSED_LOOP", "always")
    with pytest.raises(ValueError, match="JOY_CLOSED_LOOP"):
        BridgeConfig.from_env()


def test_fault_recovery_settings_default_and_from_env(monkeypatch):
    for key in ("BRIDGE_STATE_DIR", "CHILD_RESTART_BACKOFF_MIN_S", "CHILD_RESTART_BACKOFF_MAX_S"):
        monkeypatch.delenv(key, raising=False)
    config = BridgeConfig.from_env()
    assert config.bridge_state_dir == ""  # bridge_state.default_state_dir()
    assert (config.child_restart_backoff_min_s, config.child_restart_backoff_max_s) == (1.0, 60.0)
    monkeypatch.setenv("BRIDGE_STATE_DIR", " /var/lib/roverhub ")
    monkeypatch.setenv("CHILD_RESTART_BACKOFF_MIN_S", "2")
    monkeypatch.setenv("CHILD_RESTART_BACKOFF_MAX_S", "30")
    config = BridgeConfig.from_env()
    assert config.bridge_state_dir == "/var/lib/roverhub"
    assert (config.child_restart_backoff_min_s, config.child_restart_backoff_max_s) == (2.0, 30.0)


@pytest.mark.parametrize("low, high", [(0.0, 60.0), (-1.0, 60.0), (10.0, 5.0), (float("nan"), 60.0),
                                       (1.0, float("inf"))])
def test_a_bad_child_restart_backoff_fails_at_startup(make_config, low, high):
    with pytest.raises(ValueError, match="CHILD_RESTART_BACKOFF"):
        make_config(child_restart_backoff_min_s=low, child_restart_backoff_max_s=high)
