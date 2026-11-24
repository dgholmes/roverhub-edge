"""scripts/nav_check.sh and scripts/measure_nav_load.sh, without a device.

Neither can run against ROS here. What can be checked: that bash parses them,
that they are LF and read-only by construction (no pkill -f, no ros2 verb that
changes anything), their argument handling, and every parsing function against
canned `ros2` / `/proc` output in the formats Humble and Linux print. Each
script loads only its functions when NAV_CHECK_LIB=1 / MEASURE_LIB=1.

Skipped where there is no bash (the CI runner and Git Bash both have one).
"""
import re
import shutil
import subprocess
from pathlib import Path

import pytest

SCRIPTS = Path(__file__).resolve().parents[2] / "scripts"
NAV_CHECK = SCRIPTS / "nav_check.sh"
MEASURE = SCRIPTS / "measure_nav_load.sh"
BASH = shutil.which("bash")

pytestmark = pytest.mark.skipif(BASH is None, reason="no bash")


def _posix(path: Path) -> str:
    return path.as_posix()


def _lib(script: Path, flag: str, snippet: str, stdin: str = "") -> subprocess.CompletedProcess:
    cmd = f'{flag}=1 source "{_posix(script)}"\n{snippet}'
    return subprocess.run([BASH, "-c", cmd], input=stdin, capture_output=True, text=True,
                          timeout=30)


def check(snippet, stdin=""):
    return _lib(NAV_CHECK, "NAV_CHECK_LIB", snippet, stdin)


def measure(snippet, stdin=""):
    return _lib(MEASURE, "MEASURE_LIB", snippet, stdin)


@pytest.mark.parametrize("script", [NAV_CHECK, MEASURE], ids=lambda p: p.name)
def test_bash_parses_it(script):
    r = subprocess.run([BASH, "-n", _posix(script)], capture_output=True, text=True)
    assert r.returncode == 0, r.stderr


@pytest.mark.parametrize("script", [NAV_CHECK, MEASURE], ids=lambda p: p.name)
def test_lf_set_u_and_no_pkill_f(script):
    raw = script.read_bytes()
    assert b"\r\n" not in raw
    text = raw.decode("utf-8")
    assert text.startswith("#!/usr/bin/env bash\n")
    assert re.search(r"^set -u$", text, re.M)
    code = "\n".join(line for line in text.splitlines() if not line.lstrip().startswith("#"))
    assert not re.search(r"pkill\s+(-\w*\s+)*-\w*f", code)
    assert "pkill" not in code and "kill " not in code


def test_nav_check_only_queries_ros():
    text = NAV_CHECK.read_text(encoding="utf-8")
    code = "\n".join(line for line in text.splitlines() if not line.lstrip().startswith("#"))
    verbs = set(re.findall(r"ros2(?:q|_for)\s+\S+\s+(\w+(?:\s+\w+)?)", code))
    allowed = {"node list", "topic info", "topic hz", "topic delay", "topic list",
               "param get", "lifecycle get", "run tf2_ros"}
    assert verbs and verbs <= allowed, verbs - allowed

@pytest.mark.parametrize("script", [NAV_CHECK, MEASURE], ids=lambda p: p.name)
def test_every_ros2_call_is_bounded(script):
    code = "\n".join(line for line in script.read_text(encoding="utf-8").splitlines()
                     if not line.lstrip().startswith("#"))
    calls = [line for line in code.splitlines()
             if re.search(r"\bros2\s+(\"\$@\"|(topic|node|param|lifecycle|run|service|action"
                          r"|launch|bag|daemon)\b)", line)]
    assert calls and all("timeout" in line for line in calls), calls
    assert not re.search(r"\bros2\s+(launch|bag|service call|action send_goal|daemon stop)\b", code)


# ---- argument handling -------------------------------------------------------

@pytest.mark.parametrize("args", [["--window"], ["--window", "0"], ["--window", "x"], ["--bogus"]])
def test_nav_check_refuses_bad_arguments(args):
    r = subprocess.run([BASH, _posix(NAV_CHECK), *args], capture_output=True, text=True)
    assert r.returncode == 2 and "usage" in r.stderr


def test_nav_check_help():
    r = subprocess.run([BASH, _posix(NAV_CHECK), "--help"], capture_output=True, text=True)
    assert r.returncode == 0 and "usage" in r.stdout


@pytest.mark.parametrize("args", [["0"], ["-5"], ["3.5"], ["ten"], ["10", "20"]])
def test_measure_refuses_bad_arguments(args):
    r = subprocess.run([BASH, _posix(MEASURE), *args], capture_output=True, text=True)
    assert r.returncode == 2 and "usage" in r.stderr


def test_measure_help():
    r = subprocess.run([BASH, _posix(MEASURE), "-h"], capture_output=True, text=True)
    assert r.returncode == 0 and "usage" in r.stdout


# ---- nav_check's parsers, on Humble's output ---------------------------------

HZ = """\
average rate: 9.874
\tmin: 0.091s max: 0.112s std dev: 0.00412s window: 10
average rate: 10.012
\tmin: 0.091s max: 0.112s std dev: 0.00398s window: 21
"""


def test_hz_rate_takes_the_last_average():
    assert check("hz_rate", HZ).stdout.strip() == "10.012"


def test_hz_rate_of_nothing_is_empty():
    assert check("hz_rate", "WARNING: topic [/scan] does not appear to be published yet\n").stdout == ""


def test_delay_avg():
    out = "average delay: 7.012\n\tmin: 6.9s max: 7.1s std dev: 0.01s window: 10\naverage delay: -0.004\n"
    assert check("delay_avg", out).stdout.strip() == "-0.004"


INFO_V = """\
Type: nav_msgs/msg/OccupancyGrid

Publisher count: 1

Node name: planning_map_server
Node namespace: /
Topic type: nav_msgs/msg/OccupancyGrid

Subscription count: 2

Node name: global_costmap
Node namespace: /global_costmap
Topic type: nav_msgs/msg/OccupancyGrid

Node name: roverhub_nav_relay
Node namespace: /
"""


def test_publisher_count():
    assert check("publisher_count", INFO_V).stdout.strip() == "1"
    assert check("publisher_count", "Unknown topic '/nope'\n").stdout == ""


def test_subscribed_by_counts_only_subscriptions():
    assert check("subscribed_by global_costmap", INFO_V).stdout.strip() == "1"
    assert check("subscribed_by planning_map_server", INFO_V).stdout.strip() == "0"


def test_lifecycle_state():
    assert check("lifecycle_state", "active [3]\n").stdout.strip() == "active"
    assert check("lifecycle_state", "inactive [2]\n").stdout.strip() == "inactive"
    assert check("lifecycle_state", "Node not found\n").stdout == ""


@pytest.mark.parametrize("line,value", [
    ("Boolean value is: True", "True"),
    ("Double value is: 0.0", "0.0"),
    ("String array value is: ['obstacle_layer', 'low_obstacle_layer', 'inflation_layer']",
     "['obstacle_layer', 'low_obstacle_layer', 'inflation_layer']"),
    # What Humble's `ros2 param get` really prints for a string array (rover-jetson,
    # 2026-11-19). Unparsed, the costmap plugin check read an empty list and
    # FAILed both costmaps while low_obstacle_layer was loaded.
    ("String values are: ['static_layer', 'scan_obstacle_layer', 'low_obstacle_layer', 'inflation_layer']",
     "['static_layer', 'scan_obstacle_layer', 'low_obstacle_layer', 'inflation_layer']"),
    ("Double values are: [0.5, 0.0, 1.0]", "[0.5, 0.0, 1.0]"),
    # What it really prints for a double array (rover-jetson, 2026-11-24).
    # Unwrapped, or the reverse and strafe checks match nothing.
    ("Double values are: array('d', [0.5, 0.0, 1.0])", "[0.5, 0.0, 1.0]"),
    ("Double values are: array('d', [-0.12, -0.25, -1.0])", "[-0.12, -0.25, -1.0]"),
    ("String value is: Omni", "Omni"),
])
def test_param_value(line, value):
    assert check("param_value", line + "\n").stdout.strip() == value


@pytest.mark.parametrize("item,stdin,value", [
    (1, "[0.5, 0.25, 1.0]", "0.5"),
    (2, "[0.5, 0.25, 1.0]", "0.25"),
    (3, "[0.0, -0.25, -1.0]", "-1.0"),
    (4, "[0.5, 0.25, 1.0]", ""),
    (3, "['front', 'back', 'side']", "side"),
    (2, "", ""),
])
def test_array_item(item, stdin, value):
    assert check(f"array_item {item}", stdin + "\n").stdout.strip() == value


def test_the_reverse_check_reads_the_unwrapped_array():
    """The reverse check's patterns, on what the device prints."""
    for raw, want in (("Double values are: array('d', [-0.12, 0.0, -1.0])", "ON"),
                      ("Double values are: array('d', [0.0, -0.25, -1.0])", "off")):
        snippet = ('v="$(param_value)"; case "$v" in "[0.0,"*|"[0,"*) echo off ;; '
                   '"[-"*) echo ON ;; *) echo unread ;; esac')
        assert check(snippet, raw + "\n").stdout.strip() == want


def test_nav_check_reports_strafe_and_the_side_source():
    """Strafe on is three things (guide 15 §7.7): the tight controller's Omni
    model, a y in the smoother's ceiling, and the collision monitor reading
    /obstacle_cloud -- its only view beside the robot."""
    text = NAV_CHECK.read_text(encoding="utf-8")
    assert "param get /controller_server FollowPath.motion_model" in text
    assert "param get /controller_server FollowPathTight.motion_model" in text
    assert "param get /velocity_smoother max_velocity" in text
    assert "param get /collision_monitor observation_sources" in text
    assert "param get /collision_monitor side.topic" in text
    assert "topic info -v /obstacle_cloud | subscribed_by collision_monitor" in text
    assert 'say PASS "strafe" "off' in text and 'say PASS "strafe" "ON' in text


def test_param_value_of_an_unset_parameter_is_empty():
    assert check("param_value", "Parameter not set.\n").stdout == ""


def test_tf_resolved():
    good = "At time 1762900000.123\n- Translation: [0.1, 0.0, 0.0]\n- Rotation: in Quaternion [0,0,0,1]\n"
    bad = ('[INFO] [tf2_echo]: Waiting for transform map ->  odom: Invalid frame ID "map" '
           "passed to canTransform argument target_frame - frame does not exist\n")
    assert check("tf_resolved && echo yes || echo no", good).stdout.strip() == "yes"
    assert check("tf_resolved && echo yes || echo no", bad).stdout.strip() == "no"


def test_tf_translation():
    out = ("At time 1762900000.123\n- Translation: [0.234, 0.015, 0.250]\n"
           "- Rotation: in Quaternion [0.000, 0.000, 0.000, 1.000]\n"
           "At time 1762900001.123\n- Translation: [9.0, 9.0, 9.0]\n")
    assert check("tf_translation", out).stdout.strip() == "0.234 0.015 0.250"
    assert check("tf_translation", "Waiting for transform\n").stdout.strip() == ""


def test_nav_check_reads_the_odometry_distance_scale():
    """1.0 is the raw foot odometry, ~10 % short (2026-11-13): it must show."""
    text = NAV_CHECK.read_text(encoding="utf-8")
    assert "param get /odom_tf distance_scale" in text


def test_nav_check_runs_the_ghost_check_bounded_and_by_path():
    """2026-11-19: ghost marks drove every walk off its route. nav_check runs
    the read-only ghost check from this checkout (no rebuild needed), under a
    timeout, and turns its first word into the verdict."""
    text = NAV_CHECK.read_text(encoding="utf-8")
    assert "nav_stack/nav_stack/ghost_check.py" in text
    (call,) = [line for line in text.splitlines() if "python3 \"$GHOST_CHECK\"" in line]
    assert "timeout" in call
    assert (NAV_CHECK.parents[1] / "nav_stack" / "nav_stack" / "ghost_check.py").is_file()
    # And it says whether the running costmap's marks expire.
    assert "param get /local_costmap/local_costmap low_obstacle_layer.voxel_decay" in text


def test_nav_check_reads_where_the_lidar_sits():
    """The bridge refuses every lidar match without base_link -> livox_level,
    and x/y at 0 are the old placeholders: both must show here."""
    text = NAV_CHECK.read_text(encoding="utf-8")
    assert "tf2_echo base_link livox_level" in text
    assert "0.234 0.015" in text


LOG = """\
[INFO] [launch]: All log files can be found below /home/rover/.ros/log/x
[controller_server-5] [INFO] [controller_server]: Created controller : FollowPath
[controller_server-5] [ERROR] [local_costmap.local_costmap]: Failed to create plugin low_obstacle_layer of type nav2_costmap_2d::VoxelLayer
[collision_monitor-12] terminate called after throwing an instance of 'rclcpp::exceptions::InvalidParameterTypeException'
[cloud_to_scan-1] [ERROR] [cloud_to_scan]: obstacle cloud NOT published: base_link_height is not set (it comes from config/obstacle_cloud.yaml / nav.launch.py)
[ERROR] [cloud_to_scan-1]: process has died [pid 4242, exit code 1, cmd '...'].
[cloud_to_scan-1] [ERROR] [cloud_to_scan]: no /livox/lidar for 3 s -- exiting so the launch file respawns this node
[lifecycle_manager-9] [INFO] [lifecycle_manager_navigation]: Managed nodes are active
"""


def test_load_errors_find_parameter_and_plugin_failures_only():
    lines = check("load_errors", LOG).stdout.splitlines()
    assert len(lines) == 3
    assert "Failed to create plugin" in lines[0]
    assert "InvalidParameterTypeException" in lines[1]
    assert "base_link_height" in lines[2]


def test_load_errors_on_a_clean_log_is_empty():
    clean = "\n".join(line for line in LOG.splitlines()
                      if "ERROR" not in line and "terminate" not in line)
    assert check("load_errors", clean).stdout == ""


@pytest.mark.parametrize("rate,lo,hi,verdict", [
    ("10.0", "", "", "PASS"), ("5.73", "5", "", "PASS"), ("4.9", "5", "", "WARN"),
    ("49.8", "40", "60", "PASS"), ("39.9", "40", "60", "WARN"), ("61", "40", "60", "WARN"),
])
def test_rate_verdict(rate, lo, hi, verdict):
    assert check(f'rate_verdict "{rate}" "{lo}" "{hi}"').stdout.strip() == verdict


# ---- measure_nav_load's parsers, on Linux's /proc ------------------------------

def test_stat_ticks_survives_a_name_with_spaces_and_parens():
    # pid (comm) state ppid ... utime(14) stime(15) ...
    line = "4242 (odd (name) x) S 1 4242 4242 0 -1 4194560 100 0 0 0 1234 567 0 0 20 0 9 0 999\n"
    assert measure("stat_ticks", line).stdout.strip() == str(1234 + 567)


def test_status_rss():
    status = "Name:\tamcl\nVmPeak:\t 900 kB\nVmRSS:\t   51234 kB\nThreads:\t9\n"
    assert measure("status_rss_kb", status).stdout.strip() == "51234"
    assert measure("status_rss_kb", "Name:\tkthreadd\n").stdout.strip() == "0"


def test_cpu_busy_total():
    stat = "cpu  100 5 50 800 20 1 2 3 0 0\ncpu0 50 2 25 400 10 0 1 1 0 0\n"
    busy, total = measure("cpu_busy_total", stat).stdout.split()
    assert (int(busy), int(total)) == (161, 981)    # idle = idle + iowait


def test_meminfo_mb():
    info = ("MemTotal:        7803264 kB\nMemFree:  100 kB\nMemAvailable:    2097152 kB\n"
            "SwapTotal:       3901632 kB\nSwapFree:        3901632 kB\n")
    assert measure("meminfo_mb", info).stdout.split() == ["7620", "2048", "0"]


def test_meminfo_without_memavailable_falls_back_to_memfree():
    info = "MemTotal: 2048000 kB\nMemFree: 1024000 kB\nSwapTotal: 0 kB\nSwapFree: 0 kB\n"
    assert measure("meminfo_mb", info).stdout.split() == ["2000", "1000", "0"]


def test_delta_per_pid_and_gone_pids(tmp_path):
    t0 = tmp_path / "t0"
    t1 = tmp_path / "t1"
    # bytes: LF as on Linux (write_text would write CRLF on Windows)
    t0.write_bytes(b"amcl 300 1000\ncloud_to_scan 400 50\nodom_tf 500 -\n")
    t1.write_bytes(b"amcl 300 1450\ncloud_to_scan 400 -\nodom_tf 500 80\n")
    out = measure(f'delta "{t0.as_posix()}" "{t1.as_posix()}"').stdout.splitlines()
    assert out == ["amcl 300 450", "cloud_to_scan 400 -", "odom_tf 500 -"]


def test_cpu_pct_is_per_core():
    assert measure("cpu_pct 3000 30 100").stdout.strip() == "100.0"
    assert measure("cpu_pct 450 30 100").stdout.strip() == "15.0"


def test_without_pids_drops_this_scripts_own_processes():
    lines = "ros2 100\nros2 2001\namcl 300\n"
    out = measure('without_pids " 2000 2001 "', lines).stdout.split("\n")
    assert out[:2] == ["ros2 100", "amcl 300"]


def test_the_tracked_names_are_kernel_names():
    # comm is truncated to 15 characters: a longer name would never match pgrep -x
    text = MEASURE.read_text(encoding="utf-8")
    names = re.search(r"NAV_NAMES=\(([^)]*)\)", text).group(1).split()
    assert names and all(len(n) <= 15 for n in names)
    for must in ("livox_ros_drive", "cloud_to_scan", "amcl", "controller_serv", "collision_monit"):
        assert must in names


@pytest.mark.parametrize("rate,flooding", [("10.02", False), ("49.9", False), ("1866.23", True)])
def test_lidar_flooding(rate, flooding):
    # 2026-11-12: a driver started before the clock was set sent every packet
    # as a cloud, ~1,870 Hz, and AMCL dropped every scan.
    r = check(f"lidar_flooding {rate} && echo yes || echo no")
    assert r.stdout.strip() == ("yes" if flooding else "no")


def test_a_flooding_lidar_fails_with_the_fix():
    text = NAV_CHECK.read_text(encoding="utf-8")
    assert "check_rate /livox/lidar 5 15" in text
    assert re.search(r'lidar_flooding "\$rate".*?say FAIL.*?restart roverhub-nav', text, re.S)


# ---- 2026-11-24: two controllers, and the selector ----------------------------------------

# `ros2 topic info -v /controller_selector` as Humble prints it (the format of
# /speed_limit's on rover-jetson, 2026-11-24): the bridge's publisher, then
# the two navigators' ControllerSelector subscriptions.
SELECTOR_INFO = """Type: std_msgs/msg/String

Publisher count: 1

Node name: roverhub_nav_relay
Node namespace: /
Topic type: std_msgs/msg/String
Endpoint type: PUBLISHER
GID: 01.10.e1.af.dd.d4.37.d4.eb.0f.00.b5.00.00.14.03.00.00.00.00.00.00.00.00
QoS profile:
  Reliability: RELIABLE
  History (Depth): KEEP_LAST (1)
  Durability: TRANSIENT_LOCAL
  Lifespan: Infinite
  Deadline: Infinite
  Liveliness: AUTOMATIC
  Liveliness lease duration: Infinite

Subscription count: 2

Node name: bt_navigator_navigate_to_pose_rclcpp_node
Node namespace: /
Topic type: std_msgs/msg/String
Endpoint type: SUBSCRIPTION
GID: 01.10.d3.fe.26.3c.64.9a.e4.c3.c3.35.00.00.5f.04.00.00.00.00.00.00.00.00
QoS profile:
  Reliability: RELIABLE
  History (Depth): KEEP_LAST (1)
  Durability: TRANSIENT_LOCAL
  Lifespan: Infinite
  Deadline: Infinite
  Liveliness: AUTOMATIC
  Liveliness lease duration: Infinite

Node name: bt_navigator_navigate_through_poses_rclcpp_node
Node namespace: /
Topic type: std_msgs/msg/String
Endpoint type: SUBSCRIPTION
GID: 01.10.d3.fe.26.3c.64.9a.e4.c3.c3.35.00.00.60.04.00.00.00.00.00.00.00.00
QoS profile:
  Reliability: RELIABLE
  History (Depth): KEEP_LAST (1)
  Durability: TRANSIENT_LOCAL
  Lifespan: Infinite
  Deadline: Infinite
  Liveliness: AUTOMATIC
  Liveliness lease duration: Infinite
"""


def test_publisher_qos_reads_each_publisher_and_no_subscriber():
    assert check("publisher_qos", SELECTOR_INFO).stdout == "RELIABLE TRANSIENT_LOCAL\n"
    volatile = SELECTOR_INFO.replace("Durability: TRANSIENT_LOCAL", "Durability: VOLATILE", 1)
    assert check("publisher_qos", volatile).stdout == "RELIABLE VOLATILE\n"
    assert check("publisher_qos", "Unknown topic '/controller_selector'\n").stdout == ""


def test_the_selector_subscription_is_the_navigators():
    assert check("subscribed_by bt_navigator_navigate_to_pose_rclcpp_node",
                 SELECTOR_INFO).stdout.strip() == "1"


def test_nav_check_reports_both_controllers_and_the_selector():
    """FollowPath must stay forwards-only whatever the switches (the 19:34
    Pictlab run crabbed when it was not); FollowPathTight is reported when
    loaded, with the selector its switch depends on, and a publisher whose
    QoS the ControllerSelector cannot hear (it needs RELIABLE TRANSIENT_LOCAL)
    is a FAIL, not a silence."""
    text = NAV_CHECK.read_text(encoding="utf-8")
    assert "param get /controller_server controller_plugins" in text
    assert "param get /controller_server FollowPath.vx_min" in text
    assert "param get /controller_server FollowPathTight.vx_min" in text
    assert "param get /controller_server FollowPathTight.vy_max" in text
    assert "topic info -v /controller_selector" in text
    assert "subscribed_by bt_navigator_navigate_to_pose_rclcpp_node" in text
    assert "grep -v '^RELIABLE TRANSIENT_LOCAL$'" in text
    assert 'say FAIL "FollowPath"' in text and 'say PASS "FollowPath"' in text
    assert 'say PASS "tight controller"' in text
    assert 'say FAIL "/controller_selector"' in text

