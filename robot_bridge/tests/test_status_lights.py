import pytest

from dobot_adapter import DobotAdapter, SdkExecutionError
from status_lights import StatusLights
from fake_robot_client import FakeRobotClient


async def _connected(client):
    adapter = DobotAdapter(lambda: client)
    await adapter.connect()
    return adapter


@pytest.mark.asyncio
async def test_first_state_releases_the_lights_to_the_robot():
    """Also clears red left behind by a bridge that died mid-E-Stop."""
    client = FakeRobotClient()
    lights = StatusLights(await _connected(client))

    lights.update("STAND")
    await lights.wait_idle()

    assert client.led_calls == [("reset",)]


@pytest.mark.asyncio
async def test_estop_turns_legs_red_and_recovery_releases_them():
    client = FakeRobotClient()
    lights = StatusLights(await _connected(client))

    for state in ("STAND", "E_STOP", "PASSIVE"):
        lights.update(state)
        await lights.wait_idle()

    assert client.led_calls == [("reset",), ("set", 255, 0, 0, 255), ("reset",)]


@pytest.mark.asyncio
async def test_fault_is_amber():
    client = FakeRobotClient()
    lights = StatusLights(await _connected(client))

    lights.update("FAULT")
    await lights.wait_idle()

    assert client.led_calls == [("set", 255, 140, 0, 255)]


@pytest.mark.asyncio
async def test_transitions_between_normal_states_send_nothing():
    client = FakeRobotClient()
    lights = StatusLights(await _connected(client))

    for state in ("PASSIVE", "STAND", "MANUAL", "ASSISTED"):
        lights.update(state)
        await lights.wait_idle()

    assert client.led_calls == [("reset",)]


@pytest.mark.asyncio
async def test_a_burst_of_transitions_applies_only_the_latest():
    client = FakeRobotClient()
    lights = StatusLights(await _connected(client))

    lights.update("STAND")
    lights.update("FAULT")
    lights.update("E_STOP")
    await lights.wait_idle()

    assert client.led_calls == [("set", 255, 0, 0, 255)]


@pytest.mark.asyncio
async def test_rejected_call_is_retried_on_the_next_state_change():
    client = FakeRobotClient()
    client.leds_accepted = False
    lights = StatusLights(await _connected(client))

    lights.update("E_STOP")
    await lights.wait_idle()
    client.leds_accepted = True
    lights.update("E_STOP")
    await lights.wait_idle()

    assert client.led_calls == [("set", 255, 0, 0, 255), ("set", 255, 0, 0, 255)]


@pytest.mark.asyncio
async def test_disabled_sends_nothing():
    client = FakeRobotClient()
    lights = StatusLights(await _connected(client), enabled=False)

    lights.update("E_STOP")
    await lights.wait_idle()

    assert client.led_calls == []


@pytest.mark.asyncio
async def test_adapter_raises_when_robot_rejects_set_leds():
    client = FakeRobotClient()
    client.leds_accepted = False
    adapter = await _connected(client)

    with pytest.raises(SdkExecutionError):
        await adapter.set_leg_lights(255, 0, 0)
    with pytest.raises(SdkExecutionError):
        await adapter.release_leg_lights()
