"""LTE_STATUS_* settings (schema 0.0.51)."""
from config import BridgeConfig


def test_lte_status_defaults(monkeypatch):
    for k in ("LTE_STATUS_SOURCE", "LTE_STATUS_URL", "LTE_INTERFACE"):
        monkeypatch.delenv(k, raising=False)
    c = BridgeConfig.from_env()
    assert (c.lte_status_source, c.lte_status_url, c.lte_interface) == ("auto", "http://192.168.0.1", "")


def test_lte_status_from_env(monkeypatch):
    monkeypatch.setenv("LTE_STATUS_SOURCE", " ZTE ")
    monkeypatch.setenv("LTE_STATUS_URL", "http://10.0.0.1/")
    monkeypatch.setenv("LTE_INTERFACE", "usb0")
    c = BridgeConfig.from_env()
    assert (c.lte_status_source, c.lte_status_url, c.lte_interface) == ("zte", "http://10.0.0.1", "usb0")
