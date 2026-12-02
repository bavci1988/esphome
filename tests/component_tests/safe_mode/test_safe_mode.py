"""Tests for the safe_mode component."""

from collections.abc import Callable

import pytest

from esphome.components.safe_mode import (
    CONF_BOOT_IS_GOOD_AFTER,
    DOMAIN,
    boot_is_good_after,
)
from esphome.config_validation import TimePeriod
from esphome.const import CONF_DISABLED
from esphome.core import CORE
from esphome.types import ConfigType

SHUTDOWN_DEFINE = "USE_SAFE_MODE_BOOT_IS_GOOD_ON_SHUTDOWN"


def _has_define(name: str) -> bool:
    return any(define.name == name for define in CORE.defines)


def test_boot_is_good_on_shutdown_default(
    generate_main: Callable[[str], str],
) -> None:
    """By default, an orderly shutdown confirms the app image."""
    main_cpp = generate_main(
        "tests/component_tests/safe_mode/test_safe_mode_default.yaml"
    )

    assert "safe_mode::SafeModeComponent" in main_cpp
    assert _has_define(SHUTDOWN_DEFINE)


def test_boot_is_good_on_shutdown_disabled(
    generate_main: Callable[[str], str],
) -> None:
    """With boot_is_good_on_shutdown: false, the define is not added."""
    main_cpp = generate_main(
        "tests/component_tests/safe_mode/test_safe_mode_no_shutdown_confirm.yaml"
    )

    assert "safe_mode::SafeModeComponent" in main_cpp
    assert not _has_define(SHUTDOWN_DEFINE)


def test_safe_mode_disabled(generate_main: Callable[[str], str]) -> None:
    """With safe_mode disabled, no component and no define are generated."""
    main_cpp = generate_main(
        "tests/component_tests/safe_mode/test_safe_mode_disabled.yaml"
    )

    assert "safe_mode::SafeModeComponent" not in main_cpp
    assert not _has_define(SHUTDOWN_DEFINE)


@pytest.mark.parametrize(
    ("config", "expected"),
    [
        pytest.param(None, None, id="no_safe_mode"),
        pytest.param(
            {CONF_DISABLED: True, CONF_BOOT_IS_GOOD_AFTER: TimePeriod(minutes=1)},
            None,
            id="disabled",
        ),
        pytest.param(
            {CONF_DISABLED: False, CONF_BOOT_IS_GOOD_AFTER: TimePeriod(seconds=30)},
            TimePeriod(seconds=30),
            id="enabled",
        ),
    ],
)
def test_boot_is_good_after(
    config: ConfigType | None, expected: TimePeriod | None
) -> None:
    """boot_is_good_after() reads the time only from an enabled safe_mode."""
    CORE.config = {} if config is None else {DOMAIN: config}
    assert boot_is_good_after() == expected
