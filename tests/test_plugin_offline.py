"""Offline unit tests for the OpenCreator `qidi-box` plugin (WP2).

Runs completely without a live printer or Klipper C-extensions by providing
lightweight mocks mirroring Kalico's `afcUnit`, `AFCLane`, `MCU`, and
`ConfigWrapper` interfaces.
"""

from __future__ import annotations

import configparser
import importlib.util
import sys
import types
import unittest
from enum import Enum
from pathlib import Path
from typing import Any, Dict, List, Optional, Tuple


PLUGIN_ROOT = Path(__file__).resolve().parents[1]
WORKSPACE_ROOT = PLUGIN_ROOT.parents[1]
QIDI_BOX_CFG = PLUGIN_ROOT / "config" / "qidi_box.cfg"
AFC_QIDI_BOX_PY = PLUGIN_ROOT / "klippy" / "afc_qidi_box.py"
OC_PLUGIN_PY = (
    WORKSPACE_ROOT
    / "target"
    / "opencreator-fs"
    / "fs"
    / "usr"
    / "data"
    / "opencreator"
    / "plugin-manager"
    / "oc_plugin.py"
)


# ----------------------------------------------------------------------
# Lightweight Kalico / AFC stubs for offline import of afc_qidi_box.py
# ----------------------------------------------------------------------


class FakeConfigError(Exception):
    pass


class FakeAssistActive(Enum):
    YES = 1
    NO = 2
    DYNAMIC = 3


class FakeSpeedMode(Enum):
    NONE = None
    LONG = 1
    SHORT = 2
    HUB = 3
    NIGHT = 4
    CALIBRATION = 5
    DIST_HUB = 6


class FakeMoveDirection(float, Enum):
    POS = 1.0
    NEG = -1.0


class FakeAFCLaneState(str, Enum):
    NONE = "None"
    ERROR = "Error"
    LOADED = "Loaded"
    TOOLED = "Tooled"
    TOOL_LOADED = "Tool Loaded"
    TOOL_LOADING = "Tool Loading"
    TOOL_UNLOADING = "Tool Unloading"
    HUB_LOADING = "HUB Loading"
    EJECTING = "Ejecting"
    CALIBRATING = "Calibrating"
    INFINITE_RUNOUT = "Infinite Runout"


class FakeAFCHomingPoints(str):
    NONE = None
    HUB = "hub"
    LOAD = "load"
    TOOL = "tool"
    TOOL_START = "tool_start"
    BUFFER = "buffer"
    BUFFER_TRAIL = "buffer_trailing"
    SELECTOR = "selector"
    PREP = "prep"


class FakeAfcUnit:
    """Minimal mirror of `target/kalico/klippy/extras/AFC_unit.py::afcUnit`."""

    def __init__(self, config: Any) -> None:
        self.printer = config.get_printer()
        self.gcode = self.printer.load_object(config, "gcode")
        self.printer.register_event_handler("klippy:connect", self.handle_connect)
        self.printer.register_event_handler("klippy:ready", self.handle_ready)
        self.afc = self.printer.load_object(config, "AFC")
        self.reactor = self.printer.get_reactor()
        self.function = self.afc.function
        self.logger = self.afc.logger
        self.type = ""
        self.lanes: Dict[str, Any] = {}
        self.stepperless_drive = False

        self.full_name = config.get_name().split()
        self.name = self.full_name[-1]
        self.hub = config.get("hub", None)
        self.extruder = config.get("extruder", None)
        self.buffer_name = config.get("buffer", None)

    def handle_connect(self) -> None:
        self.afc = self.printer.lookup_object("AFC")
        self.afc.units[self.name] = self
        self.printer.send_event(f"AFC_unit_{self.name}:connect", self)

    def handle_ready(self) -> None:
        pass

    def get_status(self, eventtime: Optional[float] = None) -> Dict[str, Any]:
        return {
            "lanes": [lane.name for lane in self.lanes.values()],
            "extruders": [],
            "hubs": [],
            "buffers": [],
        }

    def _check_led_state(self, lane: Any, state: str) -> bool:
        if lane.current_led_state == state:
            return False
        lane.current_led_state = state
        return True

    def lane_not_ready(self, lane: Any, gcmd: Any) -> None:
        self._check_led_state(lane, "not_ready")

    def lane_loaded(self, lane: Any, force: bool = False, *, gcmd: Any) -> None:
        if not self._check_led_state(lane, "loaded") and not force:
            return

    def lane_unloading(self, lane: Any, gcmd: Any) -> None:
        self._check_led_state(lane, "unloading")

    def lane_unloaded(self, lane: Any, gcmd: Any) -> None:
        self._check_led_state(lane, "unloaded")

    def lane_loading(self, lane: Any, gcmd: Any) -> None:
        self._check_led_state(lane, "loading")

    def lane_tool_loaded_gears(self, lane: Any, gcmd: Any) -> None:
        self._check_led_state(lane, "tool_loaded_gears")

    def lane_tool_loaded(self, lane: Any, gcmd: Any) -> None:
        self._check_led_state(lane, "tool_loaded")

    def lane_tool_unloaded(self, lane: Any, gcmd: Any) -> None:
        self._check_led_state(lane, "tool_unloaded")

    def lane_tool_loaded_idle(self, lane: Any, gcmd: Any) -> None:
        self._check_led_state(lane, "tool_loaded_idle")

    def lane_fault(self, lane: Any, gcmd: Any) -> None:
        self._check_led_state(lane, "fault")


def _load_module_from_path(name: str, path: Path) -> types.ModuleType:
    spec = importlib.util.spec_from_file_location(name, str(path))
    if spec is None or spec.loader is None:
        raise RuntimeError(f"Could not create module spec for {path}")
    module = importlib.util.module_from_spec(spec)
    sys.modules[name] = module
    spec.loader.exec_module(module)
    return module


def _load_afc_qidi_box_module() -> types.ModuleType:
    """Import `klippy/afc_qidi_box.py` with minimal Kalico stub modules."""
    klippy_pkg = types.ModuleType("klippy")
    klippy_cfg = types.ModuleType("klippy.configfile")
    klippy_cfg.error = FakeConfigError
    klippy_pkg.configfile = klippy_cfg

    extras_pkg = types.ModuleType("extras")
    afc_unit_mod = types.ModuleType("extras.AFC_unit")
    afc_unit_mod.afcUnit = FakeAfcUnit
    afc_lane_mod = types.ModuleType("extras.AFC_lane")
    afc_lane_mod.AFCLaneState = FakeAFCLaneState
    afc_lane_mod.SpeedMode = FakeSpeedMode
    afc_lane_mod.AssistActive = FakeAssistActive
    afc_lane_mod.AFCHomingPoints = FakeAFCHomingPoints
    afc_lane_mod.MoveDirection = FakeMoveDirection
    extras_pkg.AFC_unit = afc_unit_mod
    extras_pkg.AFC_lane = afc_lane_mod

    sys.modules["klippy"] = klippy_pkg
    sys.modules["klippy.configfile"] = klippy_cfg
    sys.modules["extras"] = extras_pkg
    sys.modules["extras.AFC_unit"] = afc_unit_mod
    sys.modules["extras.AFC_lane"] = afc_lane_mod

    return _load_module_from_path("afc_qidi_box_under_test", AFC_QIDI_BOX_PY)


AFC_QIDI_BOX = _load_afc_qidi_box_module()
OC_PLUGIN = _load_module_from_path("oc_plugin_under_test", OC_PLUGIN_PY)


# ----------------------------------------------------------------------
# Test doubles for Printer, ConfigWrapper, MCU, Pins, AFC, Lane, Extruder
# ----------------------------------------------------------------------


class FakeLogger:
    def __init__(self) -> None:
        self.messages: List[Tuple[str, str]] = []

    def info(self, msg: str) -> None:
        self.messages.append(("info", msg))

    def warning(self, msg: str) -> None:
        self.messages.append(("warning", msg))

    def error(self, msg: str) -> None:
        self.messages.append(("error", msg))

    def debug(self, msg: str) -> None:
        self.messages.append(("debug", msg))

    def raw(self, msg: str) -> None:
        self.messages.append(("raw", msg))


class FakeReactor:
    def __init__(self, start_time: float = 10.0) -> None:
        self.now = start_time

    def monotonic(self) -> float:
        return self.now


class FakeMCU:
    def __init__(self, name: str = "QidiBox_1", disconnected: bool = False) -> None:
        self._name = name
        self.non_critical_disconnected = disconnected
        self._reconnecting = False

    def get_name(self) -> str:
        return self._name

    def estimated_print_time(self, eventtime: float) -> float:
        return eventtime

    def get_non_critical_disconnect_event_name(self) -> str:
        return f"danger:non_critical_mcu_{self._name}:disconnected"

    def get_non_critical_reconnect_event_name(self) -> str:
        return f"danger:non_critical_mcu_{self._name}:reconnected"


class FakeDigitalOutPin:
    def __init__(self, pin_desc: str, mcu: FakeMCU) -> None:
        self.pin_desc = pin_desc
        self._mcu = mcu
        self.max_duration: Optional[float] = None
        self.start_value: Optional[Tuple[float, float]] = None
        self.writes: List[Tuple[float, float]] = []

    def get_mcu(self) -> FakeMCU:
        return self._mcu

    def setup_max_duration(self, val: float) -> None:
        self.max_duration = val

    def setup_start_value(self, start: float, shutdown: float) -> None:
        self.start_value = (start, shutdown)

    def set_digital(self, print_time: float, value: float) -> None:
        if self._mcu.non_critical_disconnected:
            raise RuntimeError(
                f"Cannot set pin on disconnected MCU '{self._mcu.get_name()}'"
            )
        self.writes.append((print_time, value))


class FakePrinterPins:
    def __init__(self, mcu: FakeMCU) -> None:
        self.mcu = mcu
        self.created_pins: Dict[str, FakeDigitalOutPin] = {}

    def setup_pin(self, pin_type: str, pin_desc: str) -> FakeDigitalOutPin:
        assert pin_type == "digital_out"
        pin = FakeDigitalOutPin(pin_desc, self.mcu)
        self.created_pins[pin_desc] = pin
        return pin


class FakeEndstop:
    def __init__(self, name: str) -> None:
        self.name = name
        self._steppers: List[Any] = []
        self.add_calls: int = 0

    def get_steppers(self) -> List[Any]:
        return list(self._steppers)

    def add_stepper(self, stepper: Any) -> None:
        self.add_calls += 1
        self._steppers.append(stepper)


class FakeToolhead:
    def __init__(self) -> None:
        self.wait_moves_calls = 0

    def wait_moves(self) -> None:
        self.wait_moves_calls += 1


class FakeFunction:
    def __init__(self, in_print: bool = False) -> None:
        self._in_print = in_print
        self.assigned_lanes: List[str] = []

    def in_print(self) -> bool:
        return self._in_print

    def TcmdAssign(self, lane: Any) -> None:
        self.assigned_lanes.append(lane.name)


class FakeError:
    def __init__(self) -> None:
        self.lane_failures: List[Tuple[str, str, bool]] = []
        self.afc_errors: List[Tuple[str, bool]] = []

    def handle_lane_failure(
        self, cur_lane: Any, message: str, pause: bool = True, *, gcmd: Any
    ) -> None:
        cur_lane.do_enable(False)
        cur_lane.status = FakeAFCLaneState.ERROR
        self.lane_failures.append((cur_lane.name, message, pause))

    def AFC_error(
        self, message: str, pause: bool = True, *, gcmd: Any = None
    ) -> None:
        self.afc_errors.append((message, pause))


class FakeAFC:
    def __init__(self, in_print: bool = False) -> None:
        self.units: Dict[str, Any] = {}
        self.logger = FakeLogger()
        self.function = FakeFunction(in_print=in_print)
        self.error = FakeError()
        self.toolhead = FakeToolhead()
        self.current: Optional[str] = None
        self.post_unload_macro: Optional[str] = None

        self.e_moves: List[Tuple[float, float, str, bool]] = []
        self.scripts: List[str] = []
        self.save_vars_calls = 0
        self.cut_tip_calls = 0
        self.tool_unload_calls: List[str] = []
        self.cut_tip_exception: Optional[Exception] = None

    def move_e_pos(
        self, e_amount: float, speed: float, log_string: str = "", wait_tool: bool = False
    ) -> None:
        self.e_moves.append((e_amount, speed, log_string, wait_tool))

    def do_tool_cut_tip_form(
        self, cur_lane: Any, cur_extruder: Any, gcmd: Any
    ) -> None:
        self.cut_tip_calls += 1
        if self.cut_tip_exception is not None:
            raise self.cut_tip_exception

    def run_script(self, script: str, *, gcmd: Any) -> None:
        self.scripts.append(script)

    def save_vars(self) -> None:
        self.save_vars_calls += 1

    def TOOL_UNLOAD(self, lane: Any, *, gcmd: Any) -> bool:
        self.tool_unload_calls.append(lane.name)
        lane.tool_loaded = False
        return True


class FakeExtruder:
    def __init__(
        self,
        name: str = "extruder0",
        tool_stn: float = 70.0,
        tool_stn_unload: float = 100.0,
        tool_load_speed: float = 6.0,
        tool_unload_speed: float = 10.0,
    ) -> None:
        self.name = name
        self.tool_stn = tool_stn
        self.tool_stn_unload = tool_stn_unload
        self.tool_load_speed = tool_load_speed
        self.tool_unload_speed = tool_unload_speed
        self.lane_loaded: Optional[str] = None


class FakeLane:
    def __init__(
        self,
        name: str = "lane1",
        unit: str = "QidiBox_1",
        index: int = 1,
        extruder_obj: Optional[FakeExtruder] = None,
    ) -> None:
        self.name = name
        self.unit = unit
        self.index = index
        self.unit_obj: Any = None
        self.extruder_obj = extruder_obj or FakeExtruder()

        self.prep_state = True
        self._raw_load_state = False
        self.loaded_to_hub = False
        self.tool_loaded = False
        self.status = FakeAFCLaneState.NONE
        self.current_led_state = ""
        self.map = [f"T{index - 1}"]

        self.short_move_dis = 10.0
        self.long_moves_accel = 400.0

        self.stepper = object()
        self.extruder_stepper = types.SimpleNamespace(stepper=self.stepper)
        self.endstops: Dict[str, Dict[str, Any]] = {}
        self._endstops: Dict[str, Tuple[Any, str]] = {}

        # Call recording
        self.move_calls: List[Tuple[float, float, float]] = []
        self.move_advanced_calls: List[Tuple[float, Any]] = []
        self.sync_calls: List[bool] = []
        self.unsync_calls: List[bool] = []
        self.enable_calls: List[bool] = []
        self.activate_extruder_calls = 0
        self.disable_buffer_calls = 0
        self.set_tool_unloaded_calls = 0
        self.prep_done_calls = 0

        # Optional scripted sensor transitions keyed by move_advanced count
        self.on_move_advanced: Any = None
        self.on_move: Any = None

    @property
    def raw_load_state(self) -> bool:
        return self._raw_load_state

    @raw_load_state.setter
    def raw_load_state(self, val: bool) -> None:
        self._raw_load_state = bool(val)

    def map_to_string(self) -> str:
        return ",".join(self.map)

    def move(
        self, distance: float, speed: float, accel: float, *, gcmd: Any
    ) -> None:
        self.move_calls.append((distance, speed, accel))
        if self.on_move is not None:
            self.on_move(distance, speed, accel)

    def move_advanced(
        self, distance: float, speed_mode: Any, *, gcmd: Any
    ) -> None:
        self.move_advanced_calls.append((distance, speed_mode))
        if self.on_move_advanced is not None:
            self.on_move_advanced(distance, speed_mode, len(self.move_advanced_calls))

    def sync_to_extruder(
        self, update_current: bool = True, *, th_extruder_name: Optional[str] = None, gcmd: Any
    ) -> None:
        self.sync_calls.append(update_current)

    def unsync_to_extruder(
        self, update_current: bool = True, *, gcmd: Any
    ) -> None:
        self.unsync_calls.append(update_current)

    def do_enable(self, enable: bool) -> None:
        self.enable_calls.append(enable)

    def activate_toolhead_extruder(self) -> None:
        self.activate_extruder_calls += 1

    def disable_buffer(self) -> None:
        self.disable_buffer_calls += 1

    def set_tool_unloaded(
        self, normal_toolchange: bool = False, *, gcmd: Any
    ) -> None:
        self.set_tool_unloaded_calls += 1
        self.tool_loaded = False
        self.extruder_obj.lane_loaded = None
        self.status = FakeAFCLaneState.NONE

    def set_afc_prep_done(self) -> None:
        self.prep_done_calls += 1


class FakePrinter:
    def __init__(self, mcu: Optional[FakeMCU] = None, in_print: bool = False) -> None:
        self.reactor = FakeReactor()
        self.mcu = mcu if mcu is not None else FakeMCU("QidiBox_1")
        self.pins = FakePrinterPins(self.mcu)
        self.afc = FakeAFC(in_print=in_print)
        self.gcode = types.SimpleNamespace()
        self.event_handlers: Dict[str, List[Any]] = {}
        self.objects: Dict[str, Any] = {
            "pins": self.pins,
            "AFC": self.afc,
            "gcode": self.gcode,
            f"mcu {self.mcu.get_name()}": self.mcu,
        }

    def get_reactor(self) -> FakeReactor:
        return self.reactor

    def register_event_handler(self, event: str, callback: Any) -> None:
        self.event_handlers.setdefault(event, []).append(callback)

    def send_event(self, event: str, *params: Any) -> None:
        for cb in self.event_handlers.get(event, []):
            cb(*params)

    def load_object(self, config: Any, name: str, default: Any = None) -> Any:
        return self.objects.get(name, default)

    def lookup_object(self, name: str, default: Any = None) -> Any:
        return self.objects.get(name, default)

    def lookup_objects(self, module: Optional[str] = None) -> List[Tuple[str, Any]]:
        if module is None:
            return list(self.objects.items())
        prefix = module + " "
        return [
            (name, obj)
            for name, obj in self.objects.items()
            if name == module or name.startswith(prefix)
        ]


class FakeConfigWrapper:
    """Strict ConfigWrapper double that tracks every read key & enforces bounds."""

    def __init__(
        self, printer: FakePrinter, section_name: str, values: Dict[str, str]
    ) -> None:
        self._printer = printer
        self._section_name = section_name
        self._values = {k.lower(): str(v) for k, v in values.items()}
        self.accessed_keys: set[str] = set()

    def get_printer(self) -> FakePrinter:
        return self._printer

    def get_name(self) -> str:
        return self._section_name

    def get(self, option: str, default: Any = None) -> Any:
        key = option.lower()
        if key in self._values:
            self.accessed_keys.add(key)
            return self._values[key]
        return default

    def getint(
        self,
        option: str,
        default: Any = None,
        minval: Optional[int] = None,
        maxval: Optional[int] = None,
    ) -> int:
        raw = self.get(option, default)
        val = int(raw)
        if minval is not None and val < minval:
            raise FakeConfigError(f"{option}={val} < minval {minval}")
        if maxval is not None and val > maxval:
            raise FakeConfigError(f"{option}={val} > maxval {maxval}")
        return val

    def getfloat(
        self,
        option: str,
        default: Any = None,
        minval: Optional[float] = None,
        maxval: Optional[float] = None,
        above: Optional[float] = None,
    ) -> float:
        raw = self.get(option, default)
        val = float(raw)
        if minval is not None and val < minval:
            raise FakeConfigError(f"{option}={val} < minval {minval}")
        if maxval is not None and val > maxval:
            raise FakeConfigError(f"{option}={val} > maxval {maxval}")
        if above is not None and val <= above:
            raise FakeConfigError(f"{option}={val} <= above {above}")
        return val

    def getboolean(self, option: str, default: Any = None) -> bool:
        raw = self.get(option, default)
        if isinstance(raw, bool):
            return raw
        low = str(raw).strip().lower()
        if low in ("true", "1", "yes", "on"):
            return True
        if low in ("false", "0", "no", "off"):
            return False
        raise FakeConfigError(f"Invalid boolean for {option}: {raw!r}")

    def getlist(
        self, option: str, default: Any = None, sep: str = ","
    ) -> List[str]:
        raw = self.get(option, None)
        if raw is None:
            return list(default) if default is not None else []
        return [item.strip() for item in str(raw).split(sep) if item.strip()]


def _parse_qidi_box_section() -> Dict[str, str]:
    parser = configparser.RawConfigParser(strict=False, inline_comment_prefixes=("#", ";"))
    parser.read(str(QIDI_BOX_CFG), encoding="utf-8")
    section = "afc_qidi_box QidiBox_1"
    if not parser.has_section(section):
        raise AssertionError(f"Missing [{section}] in {QIDI_BOX_CFG}")
    return dict(parser.items(section))


def _make_unit(
    overrides: Optional[Dict[str, str]] = None,
    disconnected: bool = False,
    in_print: bool = False,
) -> Tuple[Any, FakePrinter, FakeConfigWrapper]:
    printer = FakePrinter(
        mcu=FakeMCU("QidiBox_1", disconnected=disconnected), in_print=in_print
    )
    values = _parse_qidi_box_section()
    if overrides:
        values.update({k.lower(): str(v) for k, v in overrides.items()})
    cfg = FakeConfigWrapper(printer, "afc_qidi_box QidiBox_1", values)
    unit = AFC_QIDI_BOX.load_config_prefix(cfg)
    return unit, printer, cfg


# ----------------------------------------------------------------------
# Test Suite
# ----------------------------------------------------------------------


class TestQidiBoxPluginWP2(unittest.TestCase):
    """Offline tests covering manifest, config parsing, endstop fix, load/unload, and LEDs."""

    def test_a_manifest_loads_cleanly_with_oc_plugin(self) -> None:
        manifest = OC_PLUGIN.load_manifest(str(PLUGIN_ROOT))
        self.assertEqual(manifest["id"], "qidi-box")
        self.assertEqual(manifest["klipper_config"], "config/qidi_box.cfg")
        self.assertIn("klippy/afc_qidi_box.py", manifest["klippy_extras"])
        self.assertIn("klippy/qidi_aht20.py", manifest["klippy_extras"])
        self.assertEqual(manifest["startup"], [])

    def test_b_all_cfg_options_read_without_unused_keys(self) -> None:
        unit, printer, cfg = _make_unit()
        expected_keys = set(_parse_qidi_box_section().keys())
        unused_keys = expected_keys - cfg.accessed_keys
        self.assertEqual(
            unused_keys,
            set(),
            f"Unread config options in [afc_qidi_box QidiBox_1]: {sorted(unused_keys)}",
        )
        # Spot-check parsed WP2 + WP3 attributes and LED pin setup
        self.assertEqual(unit.type, "QidiBox")
        self.assertFalse(unit.stepperless_drive)
        self.assertEqual(unit.mcu_name, "QidiBox_1")
        self.assertEqual(unit.max_short_moves, 80)
        self.assertEqual(unit.sensor_to_gears, 680.0)
        self.assertEqual(unit.sensor_to_gears_speed, 60.0)
        self.assertEqual(unit.sensor_to_gears_catch, 150.0)
        self.assertFalse(unit.sync_during_print)
        self.assertTrue(unit.park_at_load_sensor)
        self.assertEqual(unit.eject_extra_dist, 50.0)
        self.assertEqual(unit.dryer_heater_name, "QidiBox_1_dryer")
        self.assertEqual(unit.dryer_max_temp, 65.0)
        self.assertEqual(unit.dryer_pid_profile, "calibrated")
        self.assertEqual(
            unit.dryer_ntc_sensors,
            (
                "temperature_sensor QidiBox_1_heater_a",
                "temperature_sensor QidiBox_1_heater_b",
            ),
        )
        self.assertEqual(len(printer.pins.created_pins), 8)
        for pin in printer.pins.created_pins.values():
            self.assertEqual(pin.max_duration, 0.0)
            self.assertEqual(pin.start_value, (0.0, 0.0))

    def test_c_mcu_identify_binds_endstops_idempotently(self) -> None:
        unit, printer, _ = _make_unit()

        lane1 = FakeLane(name="lane1", unit="QidiBox_1", index=1)
        es_prep = FakeEndstop("lane1_prep")
        es_load = FakeEndstop("lane1_load")
        es_tool = FakeEndstop("lane1_tool")
        es_sel = FakeEndstop("lane1_selector")
        lane1.endstops = {
            "prep": {"endstop": es_prep, "endstop_name": "lane1_prep"},
            "load": {"endstop": es_load, "endstop_name": "lane1_load"},
            "tool": {"endstop": es_tool, "endstop_name": "lane1_tool"},
            "selector": {"endstop": es_sel, "endstop_name": "lane1_selector"},
        }

        other_lane = FakeLane(name="lane9", unit="OtherUnit", index=1)
        es_other = FakeEndstop("lane9_load")
        other_lane.endstops = {
            "load": {"endstop": es_other, "endstop_name": "lane9_load"},
        }

        printer.objects["AFC_stepper lane1"] = lane1
        printer.objects["AFC_stepper lane9"] = other_lane

        # Trigger klippy:mcu_identify twice to confirm idempotency
        printer.send_event("klippy:mcu_identify")
        printer.send_event("klippy:mcu_identify")

        self.assertIs(lane1.unit_obj, unit)
        self.assertEqual(set(lane1._endstops.keys()), {"lane1_prep", "lane1_load", "lane1_tool"})
        self.assertEqual(lane1._endstops["lane1_load"], (es_load, "lane1_load"))
        self.assertEqual(es_prep.add_calls, 1)
        self.assertEqual(es_load.add_calls, 1)
        self.assertEqual(es_tool.add_calls, 1)
        self.assertEqual(es_sel.add_calls, 0)

        # Foreign unit lane must remain untouched
        self.assertIsNone(other_lane.unit_obj)
        self.assertEqual(other_lane._endstops, {})
        self.assertEqual(es_other.add_calls, 0)

    def test_d1_unit_load_lane_success_all_three_stages(self) -> None:
        unit, printer, _ = _make_unit()
        extruder = FakeExtruder(tool_stn=70.0, tool_load_speed=6.0)
        lane = FakeLane(name="lane1", unit="QidiBox_1", index=1, extruder_obj=extruder)
        lane.prep_state = True
        lane.raw_load_state = False

        # Trigger load sensor on the 3rd short move in Stage 1
        def trigger_on_third(dist: float, speed_mode: Any, call_num: int) -> None:
            if call_num >= 3:
                lane.raw_load_state = True

        lane.on_move_advanced = trigger_on_third

        ok = unit.unit_load_lane(lane, extruder, load_to_gears=False, gcmd="test")

        self.assertTrue(ok)
        # Stage 1: 3 short moves
        self.assertEqual(len(lane.move_advanced_calls), 3)
        self.assertTrue(
            all(d == 10.0 and m == FakeSpeedMode.SHORT for d, m in lane.move_advanced_calls)
        )
        self.assertTrue(lane.loaded_to_hub)

        # Stage 2a: fast unsynced feed of 680 - 150 = 530 mm at 60 mm/s
        self.assertEqual(lane.move_calls, [(530.0, 60.0, 400.0)])

        # Stage 2b & Stage 3: synced catch (150 mm) + tool_stn (70 mm)
        self.assertEqual(
            printer.afc.e_moves,
            [
                (150.0, 6.0, "QidiBox gear catch", True),
                (70.0, 6.0, "QidiBox tool stn", True),
            ],
        )
        self.assertEqual(lane.activate_extruder_calls, 2)

        # Every sync/unsync MUST pass update_current=False (no TMC UART on Qidi Box)
        self.assertEqual(lane.sync_calls, [False])
        self.assertEqual(lane.unsync_calls, [False, False])
        # sync_during_print is False -> freewheel motor disabled at end
        self.assertEqual(lane.enable_calls, [False])
        self.assertEqual(lane.status, FakeAFCLaneState.TOOL_LOADED)
        self.assertEqual(printer.afc.save_vars_calls, 1)

    def test_d2_unit_load_lane_fails_cleanly_when_mcu_offline(self) -> None:
        unit, printer, _ = _make_unit(disconnected=True, in_print=True)
        extruder = FakeExtruder()
        lane = FakeLane(name="lane1", extruder_obj=extruder)
        lane.prep_state = True

        ok = unit.unit_load_lane(lane, extruder, gcmd="test")

        self.assertFalse(ok)
        self.assertEqual(lane.move_calls, [])
        self.assertEqual(lane.move_advanced_calls, [])
        self.assertEqual(len(printer.afc.error.lane_failures), 1)
        self.assertTrue(printer.afc.error.lane_failures[0][2])  # pause=True during print

    def test_d3_unit_load_lane_fails_on_sensor_timeout(self) -> None:
        unit, printer, _ = _make_unit(overrides={"max_short_moves": "4"})
        extruder = FakeExtruder()
        lane = FakeLane(name="lane1", extruder_obj=extruder)
        lane.prep_state = True
        lane.raw_load_state = False  # Never triggers

        ok = unit.unit_load_lane(lane, extruder, gcmd="test")

        self.assertFalse(ok)
        self.assertEqual(len(lane.move_advanced_calls), 4)
        self.assertEqual(lane.move_calls, [])
        self.assertIn(False, lane.enable_calls)
        self.assertEqual(lane.current_led_state, "fault")
        self.assertEqual(len(printer.afc.error.lane_failures), 1)

    def test_e1_unit_unload_lane_success_with_sensor_parking(self) -> None:
        unit, printer, _ = _make_unit()
        printer.afc.post_unload_macro = "AFC_POST_UNLOAD"
        extruder = FakeExtruder(tool_stn_unload=100.0, tool_unload_speed=10.0)
        lane = FakeLane(name="lane2", unit="QidiBox_1", index=2, extruder_obj=extruder)
        lane.prep_state = True
        lane.raw_load_state = True
        lane.tool_loaded = True
        extruder.lane_loaded = "lane2"

        # Clear load sensor on 2nd short retract, re-trigger on 2nd forward park step
        def scripted_sensor(dist: float, speed_mode: Any, call_num: int) -> None:
            if dist < 0 and call_num >= 2:
                lane.raw_load_state = False
            elif dist > 0 and call_num >= 4:
                lane.raw_load_state = True

        lane.on_move_advanced = scripted_sensor

        ok = unit.unit_unload_lane(lane, extruder, gcmd="test")

        self.assertTrue(ok)
        self.assertEqual(
            printer.afc.e_moves,
            [
                (-2, 10.0, "Quick Pull", False),
                (-100.0, 10.0, "QidiBox STN unload", True),
            ],
        )
        self.assertEqual(lane.disable_buffer_calls, 1)
        self.assertEqual(printer.afc.cut_tip_calls, 1)
        # Retract through PTFE: -(680 + 10) = -690 mm
        self.assertEqual(lane.move_calls, [(-690.0, 60.0, 400.0)])
        # 2 short retracts (-10) to clear + 2 short forward moves (+10) to park
        self.assertEqual(
            lane.move_advanced_calls,
            [
                (-10.0, FakeSpeedMode.SHORT),
                (-10.0, FakeSpeedMode.SHORT),
                (10.0, FakeSpeedMode.SHORT),
                (10.0, FakeSpeedMode.SHORT),
            ],
        )
        self.assertEqual(printer.afc.scripts, ["AFC_POST_UNLOAD"])
        self.assertEqual(lane.set_tool_unloaded_calls, 1)
        self.assertTrue(lane.loaded_to_hub)
        self.assertEqual(lane.status, FakeAFCLaneState.NONE)
        self.assertEqual(lane.sync_calls, [False])
        self.assertTrue(all(u is False for u in lane.unsync_calls))
        self.assertIn(False, lane.enable_calls)

    def test_e2_unit_unload_lane_finally_unsyncs_and_disables_on_exception(self) -> None:
        unit, printer, _ = _make_unit()
        printer.afc.cut_tip_exception = RuntimeError("simulated tip-form error")
        extruder = FakeExtruder()
        lane = FakeLane(name="lane1", extruder_obj=extruder)
        lane.raw_load_state = True

        with self.assertRaises(RuntimeError):
            unit.unit_unload_lane(lane, extruder, gcmd="test")

        # Guaranteed cleanup from finally -> finish_unload
        self.assertEqual(lane.sync_calls, [False])
        self.assertEqual(lane.unsync_calls, [False])
        self.assertEqual(lane.enable_calls, [False])

    def test_f_slot_leds_online_and_offline_non_critical_mcu(self) -> None:
        unit, printer, _ = _make_unit(disconnected=True)
        lane = FakeLane(name="lane1", index=1)

        # Offline MCU: LED updates must NOT raise and must NOT write to pins
        unit.lane_loading(lane, gcmd="test")
        unit.lane_loaded(lane, gcmd="test")
        unit.lane_fault(lane, gcmd="test")
        unit.lane_not_ready(lane, gcmd="test")

        white_pin = printer.pins.created_pins["QidiBox_1:LED1_W"]
        red_pin = printer.pins.created_pins["QidiBox_1:LED1_R"]
        self.assertEqual(white_pin.writes, [])
        self.assertEqual(red_pin.writes, [])

        # Reconnect MCU and verify discrete White/Red transitions
        printer.mcu.non_critical_disconnected = False
        unit._handle_mcu_reconnect()

        unit.lane_loaded(lane, gcmd="test")
        self.assertEqual(white_pin.writes[-1][1], 1.0)
        self.assertEqual(red_pin.writes[-1][1], 0.0)

        unit.lane_fault(lane, gcmd="test")
        self.assertEqual(white_pin.writes[-1][1], 0.0)
        self.assertEqual(red_pin.writes[-1][1], 1.0)

        unit.lane_loading(lane, gcmd="test")
        self.assertEqual(white_pin.writes[-1][1], 1.0)
        self.assertEqual(red_pin.writes[-1][1], 1.0)

        unit.lane_not_ready(lane, gcmd="test")
        self.assertEqual(white_pin.writes[-1][1], 0.0)
        self.assertEqual(red_pin.writes[-1][1], 0.0)

        # Verify strictly monotonic print_times
        white_times = [t for t, _ in white_pin.writes]
        self.assertEqual(white_times, sorted(white_times))
        self.assertEqual(len(white_times), len(set(white_times)))

    def test_g_system_test_and_lifecycle_methods(self) -> None:
        unit, printer, _ = _make_unit(overrides={"max_short_moves": "5"})
        lane = FakeLane(name="lane3", index=3)
        lane.prep_state = True
        lane.raw_load_state = True

        passed = unit.system_Test(
            lane, delay=0.5, assignTcmd=True, enable_movement=True, gcmd="test"
        )
        self.assertTrue(passed)
        self.assertEqual(printer.afc.function.assigned_lanes, ["lane3"])
        self.assertTrue(lane.loaded_to_hub)
        self.assertEqual(lane.prep_done_calls, 1)

        # Eject retracts until prep_state clears + extra distance
        def clear_prep_on_second(dist: float, speed_mode: Any, call_num: int) -> None:
            if call_num >= 2:
                lane.prep_state = False

        lane.on_move_advanced = clear_prep_on_second
        unit.eject_lane(lane, gcmd="test")
        self.assertEqual(
            lane.move_advanced_calls,
            [
                (-10.0, FakeSpeedMode.LONG),
                (-10.0, FakeSpeedMode.LONG),
                (-50.0, FakeSpeedMode.SHORT),
            ],
        )
        self.assertFalse(lane.loaded_to_hub)
        self.assertEqual(lane.current_led_state, "not_ready")

        # Offline system_Test does not raise and marks prep done
        printer.mcu.non_critical_disconnected = True
        offline_lane = FakeLane(name="lane4", index=4)
        self.assertFalse(
            unit.system_Test(
                offline_lane, delay=0.5, assignTcmd=False, enable_movement=True, gcmd="test"
            )
        )
        self.assertEqual(offline_lane.prep_done_calls, 1)


if __name__ == "__main__":
    unittest.main()
