import pytest







import asyncio

from dobot_adapter import DobotAdapter, SdkExecutionError



from fake_robot_client import FakeRobotClient











@pytest.mark.asyncio



async def test_connect_detects_quad_type():



    adapter = DobotAdapter(lambda: FakeRobotClient(robot_type="quad"))



    await adapter.connect()



    assert await adapter.get_robot_config() == "quad"











@pytest.mark.asyncio



async def test_dds_connected_false_until_first_lower_state_message():



    from fake_dds_middleware import FakePyDDSMiddleware, FakeLowerStateData







    middleware = FakePyDDSMiddleware(0)



    adapter = DobotAdapter(lambda: FakeRobotClient(), dds_middleware_factory=lambda: middleware)



    await adapter.connect()







    assert adapter.dds_connected is False







    await adapter.subscribe_lower_state(lambda imu, motors, battery_level: None)



    assert adapter.dds_connected is False  # subscribed, but no message has arrived yet







    middleware.subscriptions["rt/lower/state"](FakeLowerStateData(battery_level=80))



    assert adapter.dds_connected is True











@pytest.mark.asyncio



async def test_connect_detects_wheel_type():



    adapter = DobotAdapter(lambda: FakeRobotClient(robot_type="wheel"))



    await adapter.connect()



    assert await adapter.get_robot_config() == "wheel"











@pytest.mark.asyncio



async def test_connect_calls_enable_safety_ready():



    client = FakeRobotClient()



    adapter = DobotAdapter(lambda: client)



    await adapter.connect()



    assert client.safety_ready_called is True











@pytest.mark.asyncio



async def test_get_sdk_state_before_connect_raises():



    adapter = DobotAdapter(lambda: FakeRobotClient())



    with pytest.raises(RuntimeError):



        await adapter.get_sdk_state()











@pytest.mark.asyncio



async def test_set_state_updates_sdk_state():



    adapter = DobotAdapter(lambda: FakeRobotClient())



    await adapter.connect()



    await adapter.set_state("balance_stand")



    assert await adapter.get_sdk_state() == "balance_stand"











@pytest.mark.asyncio



async def test_enable_obstacle_avoidance_toggles():



    client = FakeRobotClient()



    adapter = DobotAdapter(lambda: client)



    await adapter.connect()



    await adapter.enable_obstacle_avoidance(False)



    assert client.get_obstacle_avoidance() is False











@pytest.mark.asyncio



async def test_get_telemetry_snapshot_reflects_client_state():



    adapter = DobotAdapter(lambda: FakeRobotClient(robot_type="quad", battery_percent=55.0))



    await adapter.connect()



    snapshot = await adapter.get_telemetry_snapshot()



    assert snapshot.robot_type == "quad"



    assert snapshot.battery_percent == 55.0



    assert snapshot.pos_body == (0.0, 0.0, 0.0)











@pytest.mark.asyncio



async def test_get_sdk_state_lowercases_real_sdk_uppercase_response():



    """The real dobot_quad SDK's get_current_state_name() returns uppercase



    (e.g. "WALK"), but every downstream comparison (state_machine.py,



    command_sender.py's RESET_ESTOP check) expects lowercase."""







    class _UppercaseStateClient:



        def enable_safety_ready(self):



            pass







        def is_quad_wheel(self):



            return False







        def get_current_state_name(self):



            return "WALK"







    adapter = DobotAdapter(lambda: _UppercaseStateClient())



    await adapter.connect()



    assert await adapter.get_sdk_state() == "walk"











@pytest.mark.asyncio



async def test_get_telemetry_snapshot_lowercases_real_sdk_uppercase_current_state():



    class _RealShapedRobotState:



        pos_body = (0.0, 0.0, 0.0)



        vel_body = (0.0, 0.0, 0.0)



        acc_body = (0.0, 0.0, 0.0)



        omega_body = (0.0, 0.0, 0.0)



        ori_body = (0.0, 0.0, 0.0)



        jpos_leg = [0.0] * 12



        jvel_leg = [0.0] * 12



        jtau_leg = [0.0] * 12



        grf_left = (0.0, 0.0, 0.0)



        grf_right = (0.0, 0.0, 0.0)







    class _UppercaseStateResponse:



        current_state = "PASSIVE"



        current_speed_ratio = 0



        obstacle_avoidance_enabled = True



        robot_state = _RealShapedRobotState()







    class _UppercaseStateClient:



        def enable_safety_ready(self):



            pass







        def is_quad_wheel(self):



            return False







        def get_state(self):



            return _UppercaseStateResponse()







    adapter = DobotAdapter(lambda: _UppercaseStateClient())



    await adapter.connect()



    snapshot = await adapter.get_telemetry_snapshot()



    assert snapshot.current_state == "passive"











@pytest.mark.asyncio



async def test_get_telemetry_snapshot_reports_unknown_battery_as_none():



    """Real dobot_quad.RobotClient has no battery_percent attribute (battery



    is DDS/BMS-only) -- must report None, meaning "unknown", rather than 0.0.



    A fabricated 0.0 reads as a flat battery to the UI and to the safety gate,

    which is how a gRPC-only host came to reject every command as

    REJECTED_LOW_BATTERY. See the 2026-08-12 PRD-vs-SDK audit, F1."""







    class _RealShapedRobotState:



        pos_body = (1.0, 2.0, 0.0)



        vel_body = (0.0, 0.0, 0.0)



        acc_body = (0.0, 0.0, 0.0)



        omega_body = (0.0, 0.0, 0.0)



        ori_body = (0.0, 0.0, 0.0)



        jpos_leg = [0.0] * 12



        jvel_leg = [0.0] * 12



        jtau_leg = [0.0] * 12



        grf_left = (0.0, 0.0, 0.0)



        grf_right = (0.0, 0.0, 0.0)







    class _RealShapedStateResponse:



        current_state = "balance_stand"



        current_speed_ratio = 50



        obstacle_avoidance_enabled = True



        robot_state = _RealShapedRobotState()







    class _RealShapedClient:



        def enable_safety_ready(self):



            pass







        def is_quad_wheel(self):



            return False







        def get_state(self):



            return _RealShapedStateResponse()







    adapter = DobotAdapter(lambda: _RealShapedClient())



    await adapter.connect()



    snapshot = await adapter.get_telemetry_snapshot()



    assert snapshot.battery_percent is None



    assert snapshot.pos_body == (1.0, 2.0, 0.0)











@pytest.mark.asyncio



async def test_disconnect_closes_client_and_clears_state():



    client = FakeRobotClient()



    adapter = DobotAdapter(lambda: client)



    await adapter.connect()



    await adapter.disconnect()



    with pytest.raises(RuntimeError):



        await adapter.get_sdk_state()











@pytest.mark.asyncio



async def test_change_mode_leaves_robot_type_unchanged():



    """change_mode() switches gait on quad (walk <-> flying_trot) or leg



    configuration on wheel (parallel <-> X), NOT quad <-> wheel. Robot type is



    physical hardware: the SDK exposes get_robot_type() and no setter, as



    FootTypeSection.tsx already documents. This previously asserted a type



    flip, which encoded a misreading of the vendored SDK."""



    for robot_type in ("quad", "wheel"):



        client = FakeRobotClient(robot_type=robot_type)



        adapter = DobotAdapter(lambda client=client: client)



        await adapter.connect()



        await adapter.change_mode()



        assert client.robot_type == robot_type



        assert await adapter.get_robot_config() == robot_type











@pytest.mark.asyncio



async def test_set_speed_ratio_calls_client():



    client = FakeRobotClient()



    adapter = DobotAdapter(lambda: client)



    await adapter.connect()



    await adapter.set_speed_ratio(75)



    assert client.get_state().current_speed_ratio == 75











@pytest.mark.asyncio



async def test_set_speed_ratio_reflected_in_telemetry_snapshot():



    """set_speed_ratio must be observable end-to-end via telemetry, not just



    on the client -- get_telemetry_snapshot() reads FakeRobotClient.get_state(),



    which reads the same _speed_ratio attribute set_speed_ratio writes to."""



    client = FakeRobotClient()



    adapter = DobotAdapter(lambda: client)



    await adapter.connect()



    await adapter.set_speed_ratio(75)



    snapshot = await adapter.get_telemetry_snapshot()



    assert snapshot.current_speed_ratio == 75











@pytest.mark.asyncio



async def test_send_velocity_sequence_calls_client():



    client = FakeRobotClient()



    adapter = DobotAdapter(lambda: client)



    await adapter.connect()



    await adapter.send_velocity_sequence([(0.5, 0.0, 0.0, 0.25)], gait="walk", speed_ratio=60)



    assert client.last_velocity_sequence == {



        "steps": [(0.5, 0.0, 0.0, 0.25)],



        "gait": "walk",



        "speed_ratio": 60,



        "stand_down_after": False,



    }











@pytest.mark.asyncio



async def test_line_walk_calls_client():



    client = FakeRobotClient()



    adapter = DobotAdapter(lambda: client)



    await adapter.connect()



    await adapter.line_walk("forward", 2.0)



    assert client.last_line_walk == {"direction": "forward", "distance": 2.0}











@pytest.mark.asyncio



async def test_rotate_calls_client():



    client = FakeRobotClient()



    adapter = DobotAdapter(lambda: client)



    await adapter.connect()



    await adapter.rotate("left", 45.0)



    assert client.last_rotate == {"direction": "left", "angle": 45.0}











@pytest.mark.asyncio



async def test_circle_calls_client():



    client = FakeRobotClient()



    adapter = DobotAdapter(lambda: client)



    await adapter.connect()



    await adapter.circle("right", 2)



    assert client.last_circle == {"direction": "right", "turns": 2}











@pytest.mark.asyncio



async def test_balance_axis_calls_correct_client_method():



    client = FakeRobotClient()



    adapter = DobotAdapter(lambda: client)



    await adapter.connect()



    await adapter.balance_axis("yaw", 15.0, 0.5, "dynamic")



    assert client.last_balance_call == ("yaw", 15.0, 0.5, "dynamic")











@pytest.mark.asyncio



async def test_balance_neutral_calls_client():



    client = FakeRobotClient()



    adapter = DobotAdapter(lambda: client)



    await adapter.connect()



    await adapter.balance_neutral()



    assert client.last_balance_call[0] == "neutral"











@pytest.mark.asyncio



async def test_balance_sequence_calls_client():



    client = FakeRobotClient()



    adapter = DobotAdapter(lambda: client)



    await adapter.connect()



    steps = [("balance_pitch", 15.0, 0.5, "dynamic")]



    await adapter.balance_sequence(steps)



    assert client.last_balance_sequence == steps











@pytest.mark.asyncio



async def test_dynamic_pose_calls_client():



    client = FakeRobotClient()



    adapter = DobotAdapter(lambda: client)



    await adapter.connect()



    await adapter.dynamic_pose(2.0, roll_deg=10.0, pitch_deg=5.0, yaw_deg=0.0, height_m=-0.05)



    assert client.last_pose_call == ("dynamic", 2.0, 10.0, 5.0, 0.0, -0.05)











@pytest.mark.asyncio



async def test_static_pose_calls_client():



    client = FakeRobotClient()



    adapter = DobotAdapter(lambda: client)



    await adapter.connect()



    await adapter.static_pose(3.0, roll_deg=-10.0, pitch_deg=0.0, yaw_deg=5.0, height_m=0.0)



    assert client.last_pose_call == ("static", 3.0, -10.0, 0.0, 5.0, 0.0)











@pytest.mark.asyncio



async def test_get_motions_returns_motion_id_list():



    adapter = DobotAdapter(lambda: FakeRobotClient())



    await adapter.connect()



    motions = await adapter.get_motions()



    assert "walk" in motions



    assert isinstance(motions, list)











class _FakeDdsMessages:



    @staticmethod



    def led_control():



        from fake_dds_middleware import FakeLEDControl



        return FakeLEDControl()







    @staticmethod



    def leds_cmd():



        from fake_dds_middleware import FakeLedsCmd



        return FakeLedsCmd()







    @staticmethod



    def header():



        from fake_dds_middleware import FakeHeader



        return FakeHeader()







    @staticmethod



    def time():



        from fake_dds_middleware import FakeTime



        return FakeTime()







    @staticmethod



    def voice_cmd():



        from fake_dds_middleware import FakeVoiceCmd



        return FakeVoiceCmd()







    @staticmethod



    def voice_priority_normal():



        return 0











@pytest.mark.asyncio



async def test_set_led_creates_writer_once_and_publishes():



    from fake_dds_middleware import FakePyDDSMiddleware







    middleware = FakePyDDSMiddleware(0)



    adapter = DobotAdapter(



        lambda: FakeRobotClient(),



        dds_middleware_factory=lambda: middleware,



        dds_messages=_FakeDdsMessages,



    )



    await adapter.connect()







    await adapter.set_led({"name": "leg_light1", "r": 255, "g": 0, "b": 0, "brightness": 255, "priority": 0})



    await adapter.set_led({"name": "leg_light2", "r": 0, "g": 255, "b": 0, "brightness": 255, "priority": 0})







    assert "rt/leds/cmd" in middleware.created_writers



    assert len(middleware.published["rt/leds/cmd"]) == 2



    first_cmd = middleware.published["rt/leds/cmd"][0]



    assert first_cmd.leds()[0].name() == "leg_light1"



    assert first_cmd.leds()[0].r() == 255











async def _no_sleep(_seconds):



    """Skips speak_pcm's real-time chunk pacing (and the DDS discovery settle)



    so these tests don't take seconds of wall clock."""



    return None











@pytest.mark.asyncio



async def test_speak_pcm_streams_audio_bytes_not_a_path():



    """Streaming mode carries the audio in the message, so it needs no file on



    the robot's disk. Forwarding a path was why uploaded clips never played: it



    named a file on the *cloud's* disk, while the robot resolves



    VoiceCmd(type="file") against its own."""



    from fake_dds_middleware import FakePyDDSMiddleware







    middleware = FakePyDDSMiddleware(0)



    adapter = DobotAdapter(



        lambda: FakeRobotClient(),



        dds_middleware_factory=lambda: middleware,



        dds_messages=_FakeDdsMessages,



        sleep=_no_sleep,



    )



    await adapter.connect()







    pcm = bytes([1, 2]) * 4800  # 2 chunks worth at 24kHz/16-bit

    chunks = await adapter.speak_pcm(pcm)







    assert "rt/voice/cmd" in middleware.created_writers



    assert chunks == 2



    published = middleware.published["rt/voice/cmd"]



    assert len(published) == 2



    for message in published:



        assert message.type() == "streaming"



        assert message.path() == ""



        assert message.data()



    # Reassembled payload must be the original PCM, byte for byte.



    assert bytes(b for m in published for b in m.data()) == pcm











@pytest.mark.asyncio



async def test_speak_pcm_flags_only_the_final_chunk():



    """The stream-end flag: without it the robot can hold the tail of the audio



    waiting for more."""



    from fake_dds_middleware import FakePyDDSMiddleware







    middleware = FakePyDDSMiddleware(0)



    adapter = DobotAdapter(



        lambda: FakeRobotClient(),



        dds_middleware_factory=lambda: middleware,



        dds_messages=_FakeDdsMessages,



        sleep=_no_sleep,



    )



    await adapter.connect()







    await adapter.speak_pcm(bytes([0, 1]) * 12000)  # 5 chunks







    flags = [m.flag() for m in middleware.published["rt/voice/cmd"]]



    assert len(flags) == 5



    assert flags[-1] is True



    assert not any(flags[:-1])











@pytest.mark.asyncio



async def test_speak_file_still_available_for_robot_side_clips():



    """Kept for the future clip-library-on-the-robot path (better for repeated



    announcements), which is blocked only on robot filesystem credentials."""



    from fake_dds_middleware import FakePyDDSMiddleware







    middleware = FakePyDDSMiddleware(0)



    adapter = DobotAdapter(



        lambda: FakeRobotClient(),



        dds_middleware_factory=lambda: middleware,



        dds_messages=_FakeDdsMessages,



        sleep=_no_sleep,



    )



    await adapter.connect()







    await adapter.speak_file("/root/announcement.wav")







    published = middleware.published["rt/voice/cmd"][-1]



    assert published.type() == "file"



    assert published.path() == "/root/announcement.wav"



    assert published.data() == []











@pytest.mark.asyncio



async def test_subscribe_lower_state_translates_imu_motors_and_battery():



    from fake_dds_middleware import FakePyDDSMiddleware, FakeLowerStateData, FakeMotorStateData







    middleware = FakePyDDSMiddleware(0)



    adapter = DobotAdapter(lambda: FakeRobotClient(), dds_middleware_factory=lambda: middleware)



    await adapter.connect()







    received = []



    await adapter.subscribe_lower_state(lambda imu, motors, battery_level: received.append((imu, motors, battery_level)))







    assert "rt/lower/state" in middleware.subscriptions



    fake_state = FakeLowerStateData(



        motors=[FakeMotorStateData(mode=4, q=i * 0.1, motor_temp=30 + i) for i in range(16)],



        battery_level=72,



    )



    middleware.subscriptions["rt/lower/state"](fake_state)







    assert len(received) == 1



    imu, motors, battery_level = received[0]



    assert imu.accelerometer == (0.0, 0.0, 9.8)



    assert len(motors) == 16



    assert motors[5].q == pytest.approx(0.5)



    assert motors[5].motor_temp == 35



    assert battery_level == 72











@pytest.mark.asyncio



async def test_subscribe_lower_state_caches_battery_for_telemetry_snapshot():



    """Regression test: get_telemetry_snapshot() previously always reported



    battery_percent=0.0 on the real robot (no gRPC field exists) -- once a



    real DDS BMS reading arrives via subscribe_lower_state(), it must use



    that instead."""



    from fake_dds_middleware import FakePyDDSMiddleware, FakeLowerStateData







    middleware = FakePyDDSMiddleware(0)



    adapter = DobotAdapter(lambda: FakeRobotClient(), dds_middleware_factory=lambda: middleware)



    await adapter.connect()



    await adapter.subscribe_lower_state(lambda imu, motors, battery_level: None)







    middleware.subscriptions["rt/lower/state"](FakeLowerStateData(battery_level=63))







    snapshot = await adapter.get_telemetry_snapshot()



    assert snapshot.battery_percent == 63.0











@pytest.mark.asyncio



async def test_subscribe_rgb_frame_passes_through_jpeg_bytes_unmodified():



    from fake_dds_middleware import FakePyDDSMiddleware, FakeCompressedImageData







    middleware = FakePyDDSMiddleware(0)



    adapter = DobotAdapter(lambda: FakeRobotClient(), dds_middleware_factory=lambda: middleware)



    await adapter.connect()







    received = []



    await adapter.subscribe_rgb_frame("front", lambda jpeg_bytes, frame_id: received.append((jpeg_bytes, frame_id)))







    assert "rt/camera/camera2/image_compressed" in middleware.subscriptions



    middleware.subscriptions["rt/camera/camera2/image_compressed"](



        FakeCompressedImageData(data=b"\xff\xd8\xff\xe0fakejpeg", frame_id="camera2_optical_frame"),



    )







    assert received == [(b"\xff\xd8\xff\xe0fakejpeg", "camera2_optical_frame")]











@pytest.mark.asyncio



async def test_subscribe_rgb_frame_back_camera_uses_camera3_topic():



    from fake_dds_middleware import FakePyDDSMiddleware







    middleware = FakePyDDSMiddleware(0)



    adapter = DobotAdapter(lambda: FakeRobotClient(), dds_middleware_factory=lambda: middleware)



    await adapter.connect()







    await adapter.subscribe_rgb_frame("back", lambda jpeg_bytes, frame_id: None)







    assert "rt/camera/camera3/image_compressed" in middleware.subscriptions











@pytest.mark.asyncio



async def test_subscribe_depth_frame_passes_through_raw_fields():



    from fake_dds_middleware import FakePyDDSMiddleware, FakeImageData







    middleware = FakePyDDSMiddleware(0)



    adapter = DobotAdapter(lambda: FakeRobotClient(), dds_middleware_factory=lambda: middleware)



    await adapter.connect()







    received = []



    await adapter.subscribe_depth_frame("front", lambda w, h, enc, data: received.append((w, h, enc, data)))







    middleware.subscriptions["rt/camera/camera2/image_depth"](



        FakeImageData(width=640, height=480, encoding="16UC1", data=b"\x00\x01"),



    )







    assert received == [(640, 480, "16UC1", b"\x00\x01")]











@pytest.mark.asyncio



async def test_subscribe_voice_state_passes_through_audio_and_angle():



    from fake_dds_middleware import FakePyDDSMiddleware, FakeVoiceStateData







    middleware = FakePyDDSMiddleware(0)



    adapter = DobotAdapter(lambda: FakeRobotClient(), dds_middleware_factory=lambda: middleware)



    await adapter.connect()







    received = []



    await adapter.subscribe_voice_state(lambda pcm_bytes, angle_deg: received.append((pcm_bytes, angle_deg)))







    assert "rt/voice/state" in middleware.subscriptions



    middleware.subscriptions["rt/voice/state"](FakeVoiceStateData(data=b"\x00\x00\x01\x01", angle=42.5))







    assert received == [(b"\x00\x00\x01\x01", 42.5)]











@pytest.mark.asyncio



async def test_set_state_settles_after_the_switch():



    """The SDK's own state helpers sleep DEFAULT_STATE_POST_SLEEP_SECONDS (2.0)



    after a successful switch; we call set_target_state() directly and so have



    to apply it ourselves. Without it a chained transition commands the second



    switch the instant the first reports done, while the robot is still moving."""



    slept = []



    client = FakeRobotClient(robot_type="wheel")



    adapter = DobotAdapter(lambda: client, sleep=lambda s: _noop_sleep(slept, s))



    await adapter.connect()







    await adapter.set_state("ready")







    assert slept == [DobotAdapter.DEFAULT_STATE_SETTLE_S]











@pytest.mark.asyncio



async def test_set_state_settle_can_be_disabled():



    slept = []



    adapter = DobotAdapter(



        lambda: FakeRobotClient(robot_type="wheel"),



        state_settle_s=0.0, sleep=lambda s: _noop_sleep(slept, s),



    )



    await adapter.connect()







    await adapter.set_state("ready")







    assert slept == []











@pytest.mark.asyncio



async def test_set_state_settles_once_per_switch_in_a_chain():



    slept = []



    client = FakeRobotClient(robot_type="wheel")



    adapter = DobotAdapter(lambda: client, sleep=lambda s: _noop_sleep(slept, s))



    await adapter.connect()







    await adapter.set_state("ready")



    await adapter.set_state("wheel_loco")







    assert slept == [2.0, 2.0]



    assert client.get_current_state_name() == "wheel_loco"











async def _noop_sleep(recorder, seconds):



    """Records the requested delay instead of waiting for it."""



    recorder.append(seconds)











@pytest.mark.asyncio



async def test_blocking_sdk_calls_do_not_stall_the_event_loop():



    """Every dobot_quad call is synchronous gRPC. Run directly in the event



    loop, one unreachable robot starves everything else on that loop.







    Measured against real hardware: get_state() returns in ~0ms when the robot



    answers, but blocks 3.07s when it doesn't (UNAVAILABLE by timeout, as



    opposed to an instant "connection refused"). telemetry_reader polls at 10Hz,



    so the loop was blocked ~97% of the time -- and commands, which arrive on



    paho's thread and are queued with run_coroutine_threadsafe, never got



    scheduled. They sat at "Sending..." forever while telemetry and heartbeat



    kept publishing, so the bridge still looked online.



    """



    import asyncio as _asyncio



    import time as _time







    class _SlowClient(FakeRobotClient):



        def get_state(self):



            _time.sleep(0.3)



            return super().get_state()







    adapter = DobotAdapter(



        lambda: _SlowClient(robot_type="wheel"), state_settle_s=0.0,



    )



    await adapter.connect()







    ticks = 0







    async def ticker():



        nonlocal ticks



        while True:



            await _asyncio.sleep(0.01)



            ticks += 1







    task = _asyncio.create_task(ticker())



    await _asyncio.sleep(0)  # let the ticker start



    await adapter.get_telemetry_snapshot()



    during = ticks



    task.cancel()







    # A 0.3s blocking call offloaded to a thread leaves room for ~30 ticks.



    # Run inline, the loop is frozen and the ticker cannot advance at all.



    assert during >= 10, f"event loop was starved during the SDK call ({during} ticks)"











@pytest.mark.asyncio



async def test_enable_safety_ready_runs_on_the_main_thread():



    """The real SDK's enable_safety_ready() installs a SIGINT handler so Ctrl+C



    lies the robot down before exit. CPython only permits signal.signal() on the



    main thread, so offloading this particular call to a worker raised



    "ValueError: signal only works in main thread of the main interpreter" and



    the bridge died at startup -- caught on the device, not here, because the



    fake didn't model the constraint until now."""



    import threading







    client = FakeRobotClient(robot_type="wheel")



    adapter = DobotAdapter(lambda: client, state_settle_s=0.0)



    await adapter.connect()







    assert client.safety_ready_called is True



    assert client.safety_ready_thread is threading.main_thread()











def test_dds_middleware_arg_prefers_the_yaml_config_path():



    """PyDDSMiddleware is overloaded: a str is a YAML config path, an int is a



    bare domain id. Passing only the domain id creates a participant on the



    right domain -- so SPDP discovery works and tcpdump shows the robot's



    multicast arriving -- but applies none of the QoS from the vendor's



    dds_config.yaml, so readers never match the robot's writers and ZERO



    samples are delivered. Confirmed on hardware: the vendored



    e4_imu_state_sub.py (which passes the yaml) streams thousands of



    LowerState messages while our bridge saw none.







    Our own low_level_sdk_playground already preferred the config path



    (low_level_shared.py); only the bridge hardcoded the domain id."""



    from dobot_adapter import dds_middleware_arg







    class _Cfg:



        dds_config_path = "/etc/roverhub/dds_config.yaml"



        dds_domain_id = 0







    assert dds_middleware_arg(_Cfg()) == "/etc/roverhub/dds_config.yaml"











def test_dds_middleware_arg_falls_back_to_domain_id():



    from dobot_adapter import dds_middleware_arg







    class _Cfg:



        dds_config_path = ""



        dds_domain_id = 3







    assert dds_middleware_arg(_Cfg()) == 3











def test_default_dds_config_path_points_at_the_vendored_yaml():



    """Default resolves off __file__, not cwd -- the vendor example only worked



    because it was run from low_level/python where 'config/dds_config.yaml' is



    relative; the bridge runs from robot_bridge/."""



    from pathlib import Path



    from config import BridgeConfig







    cfg = BridgeConfig.from_env()



    assert cfg.dds_config_path.endswith("dds_config.yaml")



    assert Path(cfg.dds_config_path).is_absolute()





# --- volume ----------------------------------------------------------------

#

# VoiceCmd carries no volume field and the robot exposes no speaker-volume API,

# so scaling the samples is the only control available. Applied at stream time so

# changing volume needs no re-upload.





def test_scale_pcm_volume_halves_amplitude():

    from array import array



    src = array("h", [10000, -10000, 4, -4]).tobytes()

    out = array("h")

    out.frombytes(DobotAdapter.scale_pcm_volume(src, 0.5))



    assert list(out) == [5000, -5000, 2, -2]





def test_scale_pcm_volume_is_a_no_op_at_full_volume():

    from array import array



    src = array("h", [1, -2, 32767, -32768]).tobytes()



    assert DobotAdapter.scale_pcm_volume(src, 1.0) == src





def test_scale_pcm_volume_silences_at_zero():

    from array import array



    src = array("h", [10000, -10000]).tobytes()

    out = array("h")

    out.frombytes(DobotAdapter.scale_pcm_volume(src, 0.0))



    assert list(out) == [0, 0]

    assert len(DobotAdapter.scale_pcm_volume(src, 0.0)) == len(src)





def test_scale_pcm_volume_clamps_instead_of_wrapping_when_boosted():

    # Wrapping would flip a loud sample to the opposite extreme -- a

    # full-amplitude screech. Clipping is merely distortion.

    from array import array



    src = array("h", [30000, -30000]).tobytes()

    out = array("h")

    out.frombytes(DobotAdapter.scale_pcm_volume(src, 4.0))



    assert list(out) == [32767, -32768]





def test_scale_pcm_volume_tolerates_an_odd_trailing_byte():

    # A truncated final byte cannot form a sample; dropping it beats raising.

    assert DobotAdapter.scale_pcm_volume(bytes([1, 2, 3]), 0.5) is not None





@pytest.mark.asyncio

async def test_speak_pcm_applies_volume_before_streaming():

    from array import array

    from fake_dds_middleware import FakePyDDSMiddleware



    middleware = FakePyDDSMiddleware(0)

    adapter = DobotAdapter(

        lambda: FakeRobotClient(),

        dds_middleware_factory=lambda: middleware,

        dds_messages=_FakeDdsMessages,

        sleep=_no_sleep,

    )

    await adapter.connect()



    loud = array("h", [20000] * 4800).tobytes()

    await adapter.speak_pcm(loud, volume=0.5)



    sent = array("h")

    sent.frombytes(bytes(b for m in middleware.published["rt/voice/cmd"] for b in m.data()))

    assert set(sent) == {10000}


# --- stopping playback -----------------------------------------------------
#
# There is no stop command in the SDK's voice API, so stopping means declining to
# send the rest of the stream and telling the robot it has ended. Audio ends
# almost immediately because chunks are paced in real time -- at most the ~100ms
# already in flight, not the remainder of the clip.


def _voice_adapter(middleware):
    return DobotAdapter(
        lambda: FakeRobotClient(),
        dds_middleware_factory=lambda: middleware,
        dds_messages=_FakeDdsMessages,
        sleep=_no_sleep,
    )


@pytest.mark.asyncio
async def test_stop_speaking_cancels_an_in_flight_stream():
    from array import array
    from fake_dds_middleware import FakePyDDSMiddleware

    middleware = FakePyDDSMiddleware(0)
    adapter = _voice_adapter(middleware)
    await adapter.connect()

    # Stop arrives after the third chunk, mid-playback.
    original = adapter._sleep
    sent = {"n": 0}

    async def _stop_partway(seconds):
        sent["n"] += 1
        if sent["n"] == 3:
            await adapter.stop_speaking()
        return await original(seconds)

    adapter._sleep = _stop_partway
    pcm = array("h", [1000] * (4800 * 10)).tobytes()  # 20 chunks

    published_chunks = await adapter.speak_pcm(pcm)

    assert published_chunks < 20, "playback should have been abandoned early"
    # The last frame must be an empty stream-end, so the robot is not left waiting.
    last = middleware.published["rt/voice/cmd"][-1]
    assert last.flag() is True
    assert last.data() == []


@pytest.mark.asyncio
async def test_stop_speaking_reports_whether_anything_was_playing():
    from fake_dds_middleware import FakePyDDSMiddleware

    middleware = FakePyDDSMiddleware(0)
    adapter = _voice_adapter(middleware)
    await adapter.connect()

    # Nothing has ever played -- no writer, nothing to stop.
    assert await adapter.stop_speaking() is False

    await adapter.speak_pcm(bytes(4800))
    assert await adapter.stop_speaking() is True


@pytest.mark.asyncio
async def test_a_stop_does_not_cancel_the_next_playback():
    """A stop arriving just after playback ended must not silently kill the
    following announcement -- which is why this uses a generation counter rather
    than a boolean flag."""
    from fake_dds_middleware import FakePyDDSMiddleware

    middleware = FakePyDDSMiddleware(0)
    adapter = _voice_adapter(middleware)
    await adapter.connect()

    await adapter.speak_pcm(bytes(4800))
    await adapter.stop_speaking()

    chunks = await adapter.speak_pcm(bytes(4800 * 3))

    assert chunks == 3, "the next clip should play in full"


# --- SDK success checking (2026-08-12 audit F2) -------------------------------
#
# Written in the normal house style of the other test modules rather than this
# file's anomalous 3-11 blank lines between statements.

# Every adapter method that issues a motion or mutation, with args that are
# valid for a quad FakeRobotClient. A robot-reported failure on ANY of these
# must surface as SdkExecutionError -- the SDK signals it the same way for all
# of them (a returned success=False), so a fix that covers only some is a
# fix that leaves the same bug behind in the rest.
MUTATING_ADAPTER_CALLS = [
    ("set_state", ("balance_stand",), {}),
    ("enable_obstacle_avoidance", (True,), {}),
    ("change_mode", (), {}),
    ("set_speed_ratio", (50,), {}),
    ("send_velocity_sequence", ([(0.2, 0.0, 0.0, 0.25)], "walk", 60), {}),
    ("line_walk", ("forward", 1.5), {}),
    ("rotate", ("left", 90.0), {}),
    ("circle", ("left", 1), {}),
    ("balance_axis", ("pitch", 10.0, 2.0, "dynamic"), {}),
    ("balance_neutral", (), {}),
    ("balance_sequence", ([("balance_pitch", 5.0, 1.0, "dynamic")],), {}),
    ("dynamic_pose", (2.0, 0.0, 5.0, 0.0, 0.0), {}),
    ("static_pose", (2.0, 0.0, 5.0, 0.0, 0.0), {}),
]


@pytest.mark.parametrize("method_name,args,kwargs", MUTATING_ADAPTER_CALLS)
@pytest.mark.asyncio
async def test_raises_when_sdk_reports_the_motion_failed(method_name, args, kwargs):
    from dobot_adapter import SdkExecutionError

    client = FakeRobotClient()
    client.fail_executions("robot refused: joint limit exceeded")
    adapter = DobotAdapter(lambda: client, state_settle_s=0.0)
    await adapter.connect()

    with pytest.raises(SdkExecutionError) as excinfo:
        await getattr(adapter, method_name)(*args, **kwargs)

    assert "joint limit exceeded" in str(excinfo.value)


@pytest.mark.parametrize("method_name,args,kwargs", MUTATING_ADAPTER_CALLS)
@pytest.mark.asyncio
async def test_raises_when_the_sdk_swallows_a_transport_error(method_name, args, kwargs):
    """execute() catches grpc.RpcError and returns None. None is not success."""
    from dobot_adapter import SdkExecutionError

    client = FakeRobotClient()
    client.swallow_executions()
    adapter = DobotAdapter(lambda: client, state_settle_s=0.0)
    await adapter.connect()

    with pytest.raises(SdkExecutionError):
        await getattr(adapter, method_name)(*args, **kwargs)


# --- Reader QoS -------------------------------------------------------------
#
# Every consumer in this bridge is latest-value-only: stream_manager holds a
# single-slot _FrameBuffer per camera, and low_level_reader decimates to
# lower_state_publish_hz. Anything the reader queues beyond the newest sample is
# therefore latency and memory we can never spend.
#
# Left implicit, these readers inherited default_reader_qos from the *vendored*
# dds_config.yaml -- history_depth 10, which is twice the ceiling the SDK's own
# guidance gives for both scenarios we are in ("Real-time sensor data: 1-5",
# "Image data: 1-5", low_level.md section 2.3). That file is read-only, so the
# depth could not be corrected there even in principle.


async def _subscribe_rgb(adapter):
    await adapter.subscribe_rgb_frame("front", lambda jpeg_bytes, frame_id: None)


async def _subscribe_depth(adapter):
    await adapter.subscribe_depth_frame("front", lambda w, h, enc, data: None)


async def _subscribe_lower_state(adapter):
    await adapter.subscribe_lower_state(lambda imu, motors, battery_level: None)


async def _subscribe_voice_state(adapter):
    await adapter.subscribe_voice_state(lambda pcm, angle: None)


LATEST_ONLY_READERS = [
    (_subscribe_rgb, "rt/camera/camera2/image_compressed"),
    (_subscribe_depth, "rt/camera/camera2/image_depth"),
    (_subscribe_lower_state, "rt/lower/state"),
    (_subscribe_voice_state, "rt/voice/state"),
]


@pytest.mark.parametrize("subscribe,topic", LATEST_ONLY_READERS)
@pytest.mark.asyncio
async def test_reader_requests_best_effort_keep_last_one(subscribe, topic):
    """Each subscription must state its QoS explicitly rather than inherit the
    vendored file's depth of 10."""
    from fake_dds_middleware import FakePyDDSMiddleware

    middleware = FakePyDDSMiddleware(0)
    adapter = DobotAdapter(lambda: FakeRobotClient(), dds_middleware_factory=lambda: middleware)
    await adapter.connect()

    await subscribe(adapter)

    assert middleware.reader_qos[topic] == {
        "reliability": "best_effort",
        "history_kind": "keep_last",
        "history_depth": 1,
        "durability": "volatile",
    }


# --- DDS liveness -----------------------------------------------------------


@pytest.mark.asyncio
async def test_dds_connected_goes_false_when_lower_state_stops_arriving():
    """dds_connected latched true forever: the cached battery level was only
    ever written, never aged out. A DDS link that silently rotted -- the exact
    failure systemd cannot catch, since the process stays up -- kept reporting
    itself connected indefinitely."""
    from fake_dds_middleware import FakePyDDSMiddleware, FakeLowerStateData

    now = [1000.0]
    middleware = FakePyDDSMiddleware(0)
    adapter = DobotAdapter(
        lambda: FakeRobotClient(), dds_middleware_factory=lambda: middleware,
        dds_stale_after_s=5.0, monotonic=lambda: now[0],
    )
    await adapter.connect()
    await adapter.subscribe_lower_state(lambda imu, motors, battery_level: None)

    middleware.subscriptions["rt/lower/state"](FakeLowerStateData(battery_level=80))
    assert adapter.dds_connected is True

    now[0] += 4.9
    assert adapter.dds_connected is True

    now[0] += 0.2
    assert adapter.dds_connected is False


@pytest.mark.asyncio
async def test_battery_reverts_to_unknown_when_the_dds_reading_goes_stale():
    """A stale battery reading is worse than none: the UI renders it as
    current, and safety_manager gates commands on it as if it were fresh.
    None is the value that means "unknown" everywhere downstream (F1)."""
    from fake_dds_middleware import FakePyDDSMiddleware, FakeLowerStateData

    now = [1000.0]
    middleware = FakePyDDSMiddleware(0)
    # battery_percent=None models the real dobot_quad.RobotClient, which has no
    # battery attribute at all -- gRPC exposes no battery field. The fake's
    # default of 87.5 is a test fixture with no counterpart on hardware, and
    # leaving it in place would let a stale DDS reading fall back to a value
    # that can never exist in production.
    adapter = DobotAdapter(
        lambda: FakeRobotClient(battery_percent=None), dds_middleware_factory=lambda: middleware,
        dds_stale_after_s=5.0, monotonic=lambda: now[0],
    )
    await adapter.connect()
    await adapter.subscribe_lower_state(lambda imu, motors, battery_level: None)

    middleware.subscriptions["rt/lower/state"](FakeLowerStateData(battery_level=63))
    assert (await adapter.get_telemetry_snapshot()).battery_percent == 63.0

    now[0] += 6.0

    assert (await adapter.get_telemetry_snapshot()).battery_percent is None


@pytest.mark.asyncio
async def test_a_fresh_lower_state_message_revives_a_stale_reading():
    """Staleness is recoverable -- a reconnected DDS link must restore both the
    battery reading and dds_connected without restarting the bridge."""
    from fake_dds_middleware import FakePyDDSMiddleware, FakeLowerStateData

    now = [1000.0]
    middleware = FakePyDDSMiddleware(0)
    adapter = DobotAdapter(
        lambda: FakeRobotClient(), dds_middleware_factory=lambda: middleware,
        dds_stale_after_s=5.0, monotonic=lambda: now[0],
    )
    await adapter.connect()
    await adapter.subscribe_lower_state(lambda imu, motors, battery_level: None)

    middleware.subscriptions["rt/lower/state"](FakeLowerStateData(battery_level=63))
    now[0] += 6.0
    assert adapter.dds_connected is False

    middleware.subscriptions["rt/lower/state"](FakeLowerStateData(battery_level=61))

    assert adapter.dds_connected is True
    assert (await adapter.get_telemetry_snapshot()).battery_percent == 61.0


# --- LED: front and rear are separate lights --------------------------------


@pytest.mark.asyncio
async def test_set_led_lights_every_named_light_in_one_command():
    """`fill_light1` (front) and `fill_light3` (rear) are physically separate
    lights -- low_level.md's LED table lists them as distinct entries, with
    `fill_light2` marked unavailable. set_led published a single-element
    `leds([led])` list, so the Light button could only ever illuminate the front
    and the rear stayed dark.

    LedsCmd carries a LIST for exactly this reason (E3 builds several), so both
    lights go in ONE message rather than two commands: one ACK, one operator
    action, and both lights change together instead of a visible beat apart."""
    from fake_dds_middleware import FakePyDDSMiddleware

    middleware = FakePyDDSMiddleware(0)
    adapter = DobotAdapter(
        lambda: FakeRobotClient(), dds_middleware_factory=lambda: middleware,
        dds_messages=_FakeDdsMessages,
    )
    await adapter.connect()

    await adapter.set_led({
        "names": ["fill_light1", "fill_light3"], "brightness": 255,
        "r": 0, "g": 0, "b": 0, "priority": 0,
    })

    published = middleware.published["rt/leds/cmd"]
    assert len(published) == 1, "both lights must travel in a single LedsCmd"
    leds = published[0].leds()
    assert [led.name() for led in leds] == ["fill_light1", "fill_light3"]
    assert all(led.brightness() == 255 for led in leds)


@pytest.mark.asyncio
async def test_set_led_still_accepts_a_single_name():
    """`name` remains supported -- it is the shape already on the wire, and the
    LED_SIGNAL params dict is an untyped contract shared with the frontend."""
    from fake_dds_middleware import FakePyDDSMiddleware

    middleware = FakePyDDSMiddleware(0)
    adapter = DobotAdapter(
        lambda: FakeRobotClient(), dds_middleware_factory=lambda: middleware,
        dds_messages=_FakeDdsMessages,
    )
    await adapter.connect()

    await adapter.set_led({"name": "leg_light1", "r": 255, "g": 0, "b": 0, "brightness": 200, "priority": 0})

    leds = middleware.published["rt/leds/cmd"][0].leds()
    assert [led.name() for led in leds] == ["leg_light1"]
    assert leds[0].r() == 255
    assert leds[0].brightness() == 200


@pytest.mark.asyncio
async def test_get_motions_records_reported_motions():
    adapter = DobotAdapter(lambda: FakeRobotClient())
    await adapter.connect()
    assert adapter.reported_motions == frozenset()

    motions = await adapter.get_motions()

    assert adapter.reported_motions == frozenset(motions)


@pytest.mark.asyncio
async def test_set_state_waits_out_a_gesture_like_the_sdk_does():
    """gongxi runs for ~11.5 s after the robot arrives in it. A 2 s settle acked
    it ~9.5 s early, and a program's next block landed mid-gesture."""
    slept = []
    client = FakeRobotClient(robot_type="quad")
    adapter = DobotAdapter(lambda: client, sleep=lambda s: _noop_sleep(slept, s))
    await adapter.connect()

    await adapter.set_state("gongxi")
    await adapter.set_state("recovery")
    await adapter.set_state("walk")

    assert slept == [11.5, 4.0, 2.0]


def test_gesture_settle_is_disabled_with_the_default():
    adapter = DobotAdapter(lambda: FakeRobotClient(robot_type="quad"), state_settle_s=0.0)

    assert adapter.state_settle_s("gongxi") == 0.0


def test_state_settle_table_matches_vendored_sdk():
    """SDK-bump tripwire: every state whose named wrapper waits something other
    than the default must be in STATE_SETTLE_S with the same value."""
    import re
    from pathlib import Path

    from dobot_adapter import STATE_SETTLE_S

    source = (
        Path(__file__).resolve().parents[2]
        / "vendor/dobot_quad_sdk/high_level/python/dobot_quad/robot_client.py"
    ).read_text(encoding="utf-8")
    constants = {
        name: float(value)
        for name, value in re.findall(r"^([A-Z_]+_SECONDS) = ([\d.]+)$", source, re.M)
    }

    def seconds(token):
        return constants[token] if token in constants else float(token)

    sdk = {
        state: seconds(delay)
        for state, delay in re.findall(
            r'_set_state_with_delay\(\s*"(\w+)",\s*([\w.]+)', source,
        )
        if delay != "duration"
    }
    sdk["dance0"] = constants["DEFAULT_DANCE_SECONDS"]
    # wave is held until sent again, so we deliberately wait only the default
    # (see STATE_SETTLE_S). Its SDK wrapper still has a timed wait, so check it
    # is the wrapper we think it is.
    assert constants["DEFAULT_WAVE_SECONDS"] == 5.0
    default = constants["DEFAULT_STATE_POST_SLEEP_SECONDS"]
    expected = {state: s for state, s in sdk.items() if s != default}
    expected["choreo"] = expected["gongxi"]

    assert default == DobotAdapter.DEFAULT_STATE_SETTLE_S
    assert STATE_SETTLE_S == expected

def test_atomic_action_settle_table_matches_vendored_sdk():
    import ast
    from pathlib import Path

    from dobot_adapter import ATOMIC_ACTION_SETTLE_S

    tree = ast.parse((
        Path(__file__).resolve().parents[2]
        / "vendor/dobot_quad_sdk/high_level/python/dobot_quad/robot_client.py"
    ).read_text(encoding="utf-8"))
    sdk = next(
        ast.literal_eval(node.value) for node in tree.body
        if isinstance(node, ast.Assign)
        and any(getattr(t, "id", None) == "ATOMIC_ACTION_POST_SLEEP_SECONDS" for t in node.targets)
    )
    assert ATOMIC_ACTION_SETTLE_S == sdk


@pytest.mark.asyncio
async def test_atomic_action_runs_as_a_sequence_not_a_state():
    """groove is not an FSM state: set_target_state("groove") raises, which is
    why every one of these eight menu entries was refused."""
    slept = []
    client = FakeRobotClient(robot_type="quad")
    adapter = DobotAdapter(lambda: client, sleep=lambda s: _noop_sleep(slept, s))
    await adapter.connect()

    await adapter.set_state("groove")

    assert client.executed == ["groove"]
    assert slept == [9.0]


def _blocking_sleep():
    """A settle that never finishes by itself, so only an interrupt can end it."""
    async def sleep(_seconds):
        await asyncio.Event().wait()
    return sleep


@pytest.mark.asyncio
async def test_a_new_state_command_ends_the_running_gesture_wait():
    """Tapping a held gesture again (or Stand) is how an operator stops it; the
    first command must finish then, not sit 'running' for the full wait."""
    client = FakeRobotClient(robot_type="quad")
    adapter = DobotAdapter(lambda: client, sleep=_blocking_sleep())
    await adapter.connect()
    first = asyncio.ensure_future(adapter.set_state("dance0"))
    await asyncio.sleep(0.05)
    assert not first.done()

    second = asyncio.ensure_future(adapter.set_state("dance0"))
    await asyncio.wait_for(first, 1.0)   # completes, does not raise
    second.cancel()


@pytest.mark.asyncio
async def test_estop_fails_a_gesture_that_is_still_running():
    client = FakeRobotClient(robot_type="quad")
    adapter = DobotAdapter(lambda: client, sleep=_blocking_sleep())
    await adapter.connect()
    gesture = asyncio.ensure_future(adapter.set_state("gongxi"))
    await asyncio.sleep(0.05)

    await adapter.cancel_motions("E-Stop")

    with pytest.raises(SdkExecutionError):
        await asyncio.wait_for(gesture, 1.0)

@pytest.mark.asyncio
async def test_set_speak_volume_changes_a_clip_that_is_already_playing():
    """The slider used to reach only the next clip: volume was baked into the
    whole clip before the first chunk went out."""
    from array import array

    from fake_dds_middleware import FakePyDDSMiddleware
    from dobot_adapter import VOICE_CHUNK_BYTES

    middleware = FakePyDDSMiddleware(0)
    adapter = None

    async def sleep(_seconds):
        # Between chunk 1 and chunk 2 the operator drags the slider to 50%.
        adapter.set_speak_volume(0.5)

    adapter = DobotAdapter(
        lambda: FakeRobotClient(), dds_middleware_factory=lambda: middleware,
        dds_messages=_FakeDdsMessages, sleep=sleep,
    )
    await adapter.connect()
    loud = array("h", [10000] * (VOICE_CHUNK_BYTES // 2 * 2)).tobytes()

    await adapter.speak_pcm(loud, volume=1.0)

    first, second = (bytes(m.data()) for m in middleware.published["rt/voice/cmd"][:2])
    assert array("h", first)[0] == 10000
    assert array("h", second)[0] == 5000

@pytest.mark.asyncio
async def test_subscribe_rgb_frame_can_read_the_primary_cameras():
    """camera0/1 are the main cameras; camera2/3 the depth modules' colour
    output. The primary pair was never readable before DDS_CAMERAS existed."""
    from fake_dds_middleware import FakePyDDSMiddleware

    middleware = FakePyDDSMiddleware(0)
    adapter = DobotAdapter(lambda: FakeRobotClient(), dds_middleware_factory=lambda: middleware)
    await adapter.connect()

    await adapter.subscribe_rgb_frame("front", lambda jpeg, frame_id: None, "primary")
    await adapter.subscribe_rgb_frame("back", lambda jpeg, frame_id: None, "primary")

    assert "rt/camera/camera0/image_compressed" in middleware.subscriptions
    assert "rt/camera/camera1/image_compressed" in middleware.subscriptions


@pytest.mark.asyncio
async def test_battery_percent_is_the_live_dds_reading_whatever_grpc_does():
    """Audit follow-up: read straight from the DDS cache with its age rule, so
    a gRPC poll -- failed or not -- never refreshes it."""
    from fake_dds_middleware import FakePyDDSMiddleware, FakeLowerStateData

    now = [1000.0]
    middleware = FakePyDDSMiddleware(0)
    client = FakeRobotClient(battery_percent=None)
    adapter = DobotAdapter(
        lambda: client, dds_middleware_factory=lambda: middleware,
        dds_stale_after_s=5.0, monotonic=lambda: now[0],
    )
    await adapter.connect()
    await adapter.subscribe_lower_state(lambda imu, motors, battery_level: None)
    middleware.subscriptions["rt/lower/state"](FakeLowerStateData(battery_level=63))
    assert adapter.battery_percent() == 63.0

    def dead():
        raise RuntimeError("UNAVAILABLE")

    client.get_state = dead  # gRPC down from here
    now[0] += 5.1
    assert adapter.battery_percent() is None
