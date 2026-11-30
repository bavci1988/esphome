"""Tests for the xr806 ha_wifi_fw_keepalive option."""

from __future__ import annotations

from collections.abc import Callable
from pathlib import Path

import pytest

from esphome.config import read_config
from esphome.core import CORE

CONFIG = "ha_wifi_fw_keepalive.yaml"


def _defined(name: str) -> bool:
    return any(define.name == name for define in CORE.defines)


def _variant(
    component_config_path: Callable[[str], Path], tmp_path: Path, old: str, new: str
) -> Path:
    config = component_config_path(CONFIG).read_text()
    assert old in config
    path = tmp_path / CONFIG
    path.write_text(config.replace(old, new))
    return path


def test_ha_wifi_fw_keepalive(
    generate_main: Callable[[str | Path], str],
    component_config_path: Callable[[str], Path],
) -> None:
    generated = generate_main(component_config_path(CONFIG))

    assert _defined("USE_XR806_API_KEEPALIVE_OFFLOAD")
    assert not _defined("USE_XR806_WLAN_FW_LOAD_AT_BOOT")
    assert "set_keepalive_offload(8, true)" in generated
    assert "XR806WlanFirmwareSwap" in generated
    for symbol in ("lwip_write", "lwip_writev", "image_rw"):
        assert f"-Wl,--wrap={symbol}" in CORE.build_flags
    scripts = CORE.platformio_options["extra_scripts"]
    assert any(
        script.endswith("xr806_wlan_fw.py.script") and script.startswith("post:")
        for script in scripts
    )


@pytest.mark.parametrize(
    ("old", "new", "expected"),
    [
        (
            "    ping_interval: 8s\n",
            "    ping_interval: 8s\n    load_at_boot: true\n",
            "set_keepalive_offload(8, true)",
        ),
        ("    ping_interval: 8s\n", "", "set_keepalive_offload(10, true)"),
        (
            "    ping_interval: 8s\n",
            "    ping_interval: 8s\n    host_sleep: false\n",
            "set_keepalive_offload(8, false)",
        ),
    ],
    ids=["load_at_boot", "default_interval", "no_host_sleep"],
)
def test_ha_wifi_fw_keepalive_options(
    generate_main: Callable[[str | Path], str],
    component_config_path: Callable[[str], Path],
    tmp_path: Path,
    old: str,
    new: str,
    expected: str,
) -> None:
    generated = generate_main(_variant(component_config_path, tmp_path, old, new))

    assert expected in generated
    assert _defined("USE_XR806_WLAN_FW_LOAD_AT_BOOT") == ("load_at_boot" in new)


@pytest.mark.parametrize(
    ("wake_after", "warns"),
    [("272s", False), ("273s", True)],
)
def test_ha_wifi_fw_keepalive_warns_about_long_sleep(
    generate_main: Callable[[str | Path], str],
    component_config_path: Callable[[str], Path],
    tmp_path: Path,
    caplog: pytest.LogCaptureFixture,
    wake_after: str,
    warns: bool,
) -> None:
    generate_main(
        _variant(
            component_config_path,
            tmp_path,
            "wake_after: 60s",
            f"wake_after: {wake_after}",
        )
    )

    assert ("wakes after about 272 s" in caplog.text) == warns


@pytest.mark.parametrize(
    "enabled", ["    enabled: false\n", ""], ids=["disabled", "default"]
)
def test_ha_wifi_fw_keepalive_disabled(
    generate_main: Callable[[str | Path], str],
    component_config_path: Callable[[str], Path],
    tmp_path: Path,
    enabled: str,
) -> None:
    config = component_config_path(CONFIG).read_text()
    path = tmp_path / CONFIG
    # Without an API key the enabled block is rejected; a disabled one must not be.
    path.write_text(
        config.replace(
            "    enabled: true\n    ping_interval", f"{enabled}    ping_interval"
        ).replace(
            '  encryption:\n    key: "pz9e6sCcYa7KLRn94ZBPVEnoRBrE6XrJtg3Lbb6pfpM="\n',
            "",
        )
    )

    generated = generate_main(path)

    assert not _defined("USE_XR806_API_KEEPALIVE_OFFLOAD")
    assert "set_keepalive_offload" not in generated
    assert "XR806WlanFirmwareSwap" not in generated
    assert "extra_scripts" not in CORE.platformio_options or not any(
        script.endswith("xr806_wlan_fw.py.script") and script.startswith("post:")
        for script in CORE.platformio_options["extra_scripts"]
    )


@pytest.mark.parametrize(
    ("old", "new", "message"),
    [
        (
            "  wlan:\n    stay_connected: true\n",
            "",
            "xr806.ha_wifi_fw_keepalive requires xr806.wlan.stay_connected",
        ),
        (
            '  encryption:\n    key: "pz9e6sCcYa7KLRn94ZBPVEnoRBrE6XrJtg3Lbb6pfpM="\n',
            "",
            "xr806.ha_wifi_fw_keepalive requires api with an encryption key",
        ),
        ("    ping_interval: 8s\n", "    ping_interval: 300s\n", "ping_interval"),
    ],
    ids=["no_stay_connected", "no_api_key", "interval_too_long"],
)
def test_ha_wifi_fw_keepalive_rejects_invalid_configs(
    component_config_path: Callable[[str], Path],
    tmp_path: Path,
    capsys: pytest.CaptureFixture[str],
    old: str,
    new: str,
    message: str,
) -> None:
    CORE.config_path = _variant(component_config_path, tmp_path, old, new)

    assert read_config({}) is None
    assert message in capsys.readouterr().out
