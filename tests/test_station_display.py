"""Keep display selection independent from the simulated pilot and sensors."""

import asyncio
from types import SimpleNamespace
from unittest.mock import Mock

import pytest

from uuv_mujoco import viser_app as station

pytest.importorskip("websockets")


def request(console, path="/", websocket=False):
    headers = {"Host": "127.0.0.1:8765"}
    if websocket:
        headers.update(Upgrade="websocket", Origin="http://127.0.0.1:8765")
    ws = SimpleNamespace(respond=lambda code, body: SimpleNamespace(status_code=code, body=body))
    return console._request(ws, SimpleNamespace(path=path, headers=headers))


@pytest.mark.parametrize("mode", ["mujoco", "viser", "none"])
def test_initial_view_is_explicit_and_does_not_start_viser(monkeypatch, mode):
    monkeypatch.setattr(station, "find_spec", lambda name: object())
    console = station.Console(None, 8765, **({} if mode == "mujoco" else {"viewer_mode": mode}))
    response = request(console)
    assert f'data-viewer="{mode}"'.encode() in response.body
    assert len(response.body) == int(response.headers["Content-Length"])
    assert console.viewer is None and console.native is None
    assert request(console, "/scene", True) is None
    assert request(console, "/control", True) is None


def test_installed_station_can_run_without_viser(monkeypatch):
    monkeypatch.setattr(station, "find_spec", lambda name: None)
    console = station.Console(None, 8765)
    assert b'data-viser="unavailable"' in request(console).body
    assert request(console, "/control", True) is None
    assert request(console, "/scene").status_code == 404
    assert request(console, "/scene", True).status_code == 404
    assert request(station.Console(None, 8765, offline=True), "/scene").status_code == 404


@pytest.mark.parametrize("mode", ["mujoco", "none", "viser"])
def test_only_native_mode_displays_without_a_browser_and_always_cleans_up(monkeypatch, mode):
    class Done(Exception):
        pass

    pilot = Mock(busy=False)
    pilot.tick.side_effect = [None, Done()]
    native = Mock()
    factory = Mock(return_value=native)
    monkeypatch.setattr(station, "NativeViewer", factory)
    console = station.Console(pilot, 0, viewer_mode=mode)
    with pytest.raises(Done):
        asyncio.run(console.run())
    if mode == "mujoco":
        factory.assert_called_once_with(station.SCENE)
        native.start.assert_called_once()
        native.update.assert_called_once_with(pilot.frame)
        native.close.assert_called_once()
    else:
        factory.assert_not_called()
    assert console.viewer is None
    assert pilot.tick.call_count == 2
