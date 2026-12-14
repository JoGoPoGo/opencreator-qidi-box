"""Kalico / AFC unit driver for the Qidi Box v1 on FlashForge Creator 5 (Direct Mode).

WP1 stub for OpenCreator manifest validation (`oc_plugin.load_manifest`).
Full implementation follows in WP2 and WP3 per `docs/PLUGIN-BLUEPRINT.md`:
- WP2: `afcQidiBox(afcUnit)` direct-mode load/unload (`sensor_to_gears` + synced catch
  with `update_current=False`), `klippy:mcu_identify` endstop binding fix for lowercase
  `[afc_qidi_box ...]`, discrete red/white slot LEDs, and non-critical MCU offline guard.
- WP3: Dryer G-codes (`AFC_QIDIBOX_DRY` / `AFC_QIDIBOX_DRY_STOP`), spool rotation,
  `PROFILE=calibrated` PID autoload, and Python-level `C5_PRINT_STOP` / shutdown safety hook.
"""


class AfcQidiBoxStub:
    """Minimal placeholder object for `[afc_qidi_box <name>]` until WP2."""

    def __init__(self, config):
        self.printer = config.get_printer()
        self.full_name = config.get_name()
        self.name = self.full_name.split()[-1]


def load_config_prefix(config):
    """Kalico entry point for `[afc_qidi_box <name>]`."""
    return AfcQidiBoxStub(config)
