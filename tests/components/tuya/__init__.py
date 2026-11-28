from pathlib import Path

import esphome.codegen as cg
from esphome.loader import FileResource
from esphome.types import ConfigType
from tests.testing_helpers import ComponentManifestOverride

# The XR806 standby controller as it is built for the device. The standby simulation compiles it on the host
# against stand-ins for the SDK headers; without USE_XR806_STANDBY_CONTROLLER the file itself is empty.
XR806_STANDBY_SOURCES = (
    "api_keepalive_offload.h",
    "lowpower_policy.h",
    "standby_controller.cpp",
    "standby_controller.h",
    "standby_coordinator_state.h",
    "wlan_fw_swap.h",
    "wlan_mib.h",
    "wlan_power.h",
    "wlan_sleep_diag.h",
)
XR806_SDK_STUBS = Path(__file__).parent / "components" / "xr806_sdk_stubs"


def override_manifest(manifest: ComponentManifestOverride) -> None:
    async def to_code_testing(config: ConfigType) -> None:
        # The frame tests drive TuyaUART with the low_power protocol compiled in
        cg.add_define("USE_TUYA_LOW_POWER")
        cg.add_build_flag(f"-I{XR806_SDK_STUBS}")

    manifest.to_code = to_code_testing
    manifest.dependencies = [*manifest.dependencies, "uart"]
    manifest.add_resources(
        *(
            FileResource("esphome.components.xr806", name)
            for name in XR806_STANDBY_SOURCES
        )
    )
