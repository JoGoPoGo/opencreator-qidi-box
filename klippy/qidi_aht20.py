"""Optional AHT20_F sensor factory (`[qidi_aht20]`) for the Qidi Box v1 dryer air sensor.

WP1 stub for OpenCreator manifest validation (`oc_plugin.load_manifest`).
Full implementation follows in WP3 per `docs/PLUGIN-BLUEPRINT.md` Section 3:
- Registers sensor factory `AHT20_F` on Kalico's `heaters` object without modifying
  core `temperature_sensors.cfg`.
- Implements 7-byte I2C read + CRC-8 validation (`0x31`, init `0xFF`), soft reset,
  and non-critical MCU reconnect event handling for `QidiBox_1`.
"""


class QidiAHT20ModuleStub:
    """Minimal placeholder object for `[qidi_aht20]` until WP3."""

    def __init__(self, config):
        self.printer = config.get_printer()


def load_config(config):
    """Kalico entry point for `[qidi_aht20]`."""
    return QidiAHT20ModuleStub(config)
