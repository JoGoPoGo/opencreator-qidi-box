"""Offline unit & end-to-end tests for the OpenCreator `qidi-box` plugin (WP2–WP4).

Runs completely without a live printer or Klipper C-extensions:
- WP2 & WP3: Deterministic unit tests with lightweight mocks mirroring Kalico's
  `afcUnit`, `AFCLane`, `MCU`, `GCodeDispatch`, `PrinterHeaters` (`ProfileManager`),
  `bus.MCU_I2C_from_config`, and `ConfigWrapper`.
- WP4: End-to-end offline integration tests against the real `target/kalico` and
  `target/opencreator-fs` workspace repositories (real `AFC_unit`/`AFC_lane`/`bus`
  imports, `oc_plugin.py` manifest/requires/include/sync & collision checks, and
  full `RawConfigParser` merge verification of all ADR-003 invariants).
"""

from __future__ import annotations

import configparser
import contextlib
import importlib.util
import os
import shutil
import sys
import tempfile
import types
import unittest
from enum import Enum
from pathlib import Path
from typing import Any, Dict, Iterator, List, Optional, Tuple
from unittest import mock


PLUGIN_ROOT = Path(__file__).resolve().parents[1]
WORKSPACE_ROOT = PLUGIN_ROOT.parents[1]
QIDI_BOX_CFG = PLUGIN_ROOT / "config" / "qidi_box.cfg"
AFC_QIDI_BOX_PY = PLUGIN_ROOT / "klippy" / "afc_qidi_box.py"
QIDI_AHT20_PY = PLUGIN_ROOT / "klippy" / "qidi_aht20.py"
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
        # Real afcUnit reads these movement overrides from the unit section
        self.long_moves_speed = config.getfloat("long_moves_speed", 100.0)
        self.short_moves_speed = config.getfloat("short_moves_speed", 25.0)
        self.short_move_dis = config.getfloat("short_move_dis", 10.0)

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


def _install_fake_bus_module(
    klippy_pkg: types.ModuleType, extras_pkg: types.ModuleType
) -> types.ModuleType:
    """Install a lightweight stub for `klippy.extras.bus` / `extras.bus`."""
    bus_mod = types.ModuleType("klippy.extras.bus")

    class FakeMCUI2C:
        def __init__(
            self,
            mcu: Any,
            bus_name: Optional[str],
            addr: int,
            speed: int,
            sw_pins: Optional[Tuple[str, str]] = None,
        ) -> None:
            self.mcu = mcu
            self.bus = bus_name
            self.addr = addr
            self.speed = speed
            self.sw_pins = sw_pins
            self.writes: List[List[int]] = []
            self.read_queue: List[Optional[bytes]] = []

        def get_mcu(self) -> Any:
            return self.mcu

        def i2c_write(self, data: List[int]) -> None:
            if getattr(self.mcu, "non_critical_disconnected", False):
                raise RuntimeError("I2C write on disconnected non-critical MCU")
            self.writes.append(list(data))

        def i2c_read(
            self, write: List[int], read_len: int
        ) -> Optional[Dict[str, bytes]]:
            if getattr(self.mcu, "non_critical_disconnected", False):
                raise RuntimeError("I2C read on disconnected non-critical MCU")
            if not self.read_queue:
                return {"response": bytes([0x00] * read_len)}
            nxt = self.read_queue.pop(0)
            if nxt is None:
                return None
            return {"response": bytes(nxt)}

    def MCU_I2C_from_config(
        config: Any,
        default_addr: Optional[int] = None,
        default_speed: int = 100000,
    ) -> FakeMCUI2C:
        printer = config.get_printer()
        mcu_name = config.get("i2c_mcu", "mcu")
        mcu_obj = (
            printer.lookup_object(f"mcu {mcu_name}", None)
            or printer.lookup_object(mcu_name, None)
            or printer.mcu
        )
        speed = config.getint("i2c_speed", default_speed, minval=100000)
        if default_addr is None:
            addr = config.getint("i2c_address", minval=0, maxval=127)
        else:
            addr = config.getint(
                "i2c_address", default_addr, minval=0, maxval=127
            )
        scl = config.get("i2c_software_scl_pin", None)
        if scl is not None:
            sda = config.get("i2c_software_sda_pin", None)
            sw_pins: Optional[Tuple[str, str]] = (str(scl), str(sda))
            bus_name = None
        else:
            sw_pins = None
            bus_name = config.get("i2c_bus", None)
        i2c = FakeMCUI2C(mcu_obj, bus_name, addr, speed, sw_pins)
        printer.last_i2c = i2c
        return i2c

    bus_mod.MCU_I2C_from_config = MCU_I2C_from_config
    klippy_extras_pkg = types.ModuleType("klippy.extras")
    klippy_extras_pkg.bus = bus_mod
    klippy_pkg.extras = klippy_extras_pkg
    extras_pkg.bus = bus_mod

    sys.modules["klippy.extras"] = klippy_extras_pkg
    sys.modules["klippy.extras.bus"] = bus_mod
    sys.modules["extras.bus"] = bus_mod
    return bus_mod


def _load_plugin_modules() -> Tuple[types.ModuleType, types.ModuleType]:
    """Import `klippy/afc_qidi_box.py` and `klippy/qidi_aht20.py` with Kalico stubs."""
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
    _install_fake_bus_module(klippy_pkg, extras_pkg)

    afc_mod = _load_module_from_path("afc_qidi_box_under_test", AFC_QIDI_BOX_PY)
    aht_mod = _load_module_from_path("qidi_aht20_under_test", QIDI_AHT20_PY)
    return afc_mod, aht_mod


AFC_QIDI_BOX, QIDI_AHT20 = _load_plugin_modules()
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


class FakeReactorTimer:
    def __init__(self, callback: Any, waketime: float) -> None:
        self.callback = callback
        self.waketime = waketime
        self.timer_is_running = False


class FakeReactor:
    NOW = 0.0
    NEVER = 9999999999999999.0

    def __init__(self, start_time: float = 10.0) -> None:
        self.now = start_time
        self.timers: List[FakeReactorTimer] = []
        self.pending_callbacks: List[Tuple[float, Any]] = []

    def monotonic(self) -> float:
        return self.now

    def pause(self, waketime: float) -> float:
        if waketime > self.now:
            self.now = waketime
        return self.now

    def register_timer(
        self, callback: Any, waketime: float = NEVER
    ) -> FakeReactorTimer:
        timer = FakeReactorTimer(callback, waketime)
        self.timers.append(timer)
        return timer

    def update_timer(self, timer: FakeReactorTimer, waketime: float) -> None:
        if timer.timer_is_running:
            return
        timer.waketime = waketime

    def unregister_timer(self, timer: FakeReactorTimer) -> None:
        timer.waketime = self.NEVER
        if timer in self.timers:
            self.timers.remove(timer)

    def register_callback(self, callback: Any, waketime: float = NOW) -> None:
        due = self.now if waketime <= self.NOW else waketime
        self.pending_callbacks.append((due, callback))

    def advance_to(self, target_time: float) -> None:
        """Deterministically run due reactor timers and one-shot callbacks up to `target_time`."""
        safety = 0
        while safety < 1000:
            safety += 1
            next_due = self.NEVER
            next_kind = ""
            next_item: Any = None

            for due, cb in self.pending_callbacks:
                if due < next_due:
                    next_due = due
                    next_kind = "cb"
                    next_item = (due, cb)

            for timer in list(self.timers):
                if timer.waketime < next_due:
                    next_due = timer.waketime
                    next_kind = "timer"
                    next_item = timer

            if next_due > target_time or next_due >= self.NEVER:
                break

            if next_due > self.now:
                self.now = next_due

            if next_kind == "cb":
                self.pending_callbacks.remove(next_item)
                next_item[1](self.now)
            elif next_kind == "timer":
                t: FakeReactorTimer = next_item
                t.waketime = self.NEVER
                t.timer_is_running = True
                try:
                    new_wake = t.callback(self.now)
                finally:
                    t.timer_is_running = False
                t.waketime = self.NEVER if new_wake is None else float(new_wake)

        if target_time > self.now:
            self.now = target_time


class FakeCommandError(Exception):
    pass


class FakeGCodeMutex:
    def __init__(self) -> None:
        self.is_locked = False

    def test(self) -> bool:
        return self.is_locked

    def __enter__(self) -> FakeGCodeMutex:
        self.is_locked = True
        return self

    def __exit__(self, exc_type: Any, exc: Any, tb: Any) -> None:
        self.is_locked = False


class FakeGCodeCommand:
    error = FakeCommandError
    _sentinel = object()

    def __init__(
        self,
        gcode: FakeGCode,
        command: str,
        commandline: str,
        params: Optional[Dict[str, Any]] = None,
    ) -> None:
        self._gcode = gcode
        self._command = command
        self._commandline = commandline
        self._params = {
            str(k).upper(): str(v) for k, v in (params or {}).items()
        }
        self.responses: List[str] = []

    def get_commandline(self) -> str:
        return self._commandline

    def respond_info(self, msg: str, log: bool = True) -> None:
        self.responses.append(msg)
        self._gcode.responses.append(msg)

    def get(
        self,
        name: str,
        default: Any = _sentinel,
        parser: Any = str,
        minval: Any = None,
        maxval: Any = None,
        above: Any = None,
        below: Any = None,
    ) -> Any:
        raw = self._params.get(name.upper(), None)
        if raw is None:
            if default is self._sentinel:
                raise self.error(f"Missing parameter {name}")
            return default
        try:
            val = parser(raw)
        except Exception as exc:
            raise self.error(f"Unable to parse {name}={raw!r}: {exc}")
        if minval is not None and val < minval:
            raise self.error(f"{name} < {minval}")
        if maxval is not None and val > maxval:
            raise self.error(f"{name} > {maxval}")
        if above is not None and val <= above:
            raise self.error(f"{name} <= {above}")
        if below is not None and val >= below:
            raise self.error(f"{name} >= {below}")
        return val

    def get_int(
        self,
        name: str,
        default: Any = _sentinel,
        minval: Optional[int] = None,
        maxval: Optional[int] = None,
    ) -> Any:
        return self.get(
            name, default, parser=int, minval=minval, maxval=maxval
        )

    def get_float(
        self,
        name: str,
        default: Any = _sentinel,
        minval: Optional[float] = None,
        maxval: Optional[float] = None,
        above: Optional[float] = None,
        below: Optional[float] = None,
    ) -> Any:
        return self.get(
            name,
            default,
            parser=float,
            minval=minval,
            maxval=maxval,
            above=above,
            below=below,
        )


class FakeGCode:
    error = FakeCommandError

    def __init__(self) -> None:
        self.mutex = FakeGCodeMutex()
        self.ready_gcode_handlers: Dict[str, Any] = {}
        self.gcode_help: Dict[str, str] = {}
        self.mux_commands: Dict[str, Tuple[str, Dict[str, Any]]] = {}
        self.responses: List[str] = []
        self.scripts_run: List[str] = []

    def run_script_from_command(self, script: str) -> None:
        self.scripts_run.append(script)

    def get_mutex(self) -> FakeGCodeMutex:
        return self.mutex

    def respond_info(self, msg: str, log: bool = True) -> None:
        self.responses.append(msg)

    def register_command(
        self,
        cmd: str,
        func: Any,
        when_not_ready: bool = False,
        desc: Optional[str] = None,
        lockfree: bool = False,
    ) -> Any:
        if func is None:
            old = self.ready_gcode_handlers.pop(cmd, None)
            return old
        if cmd in self.ready_gcode_handlers:
            raise FakeConfigError(f"Command {cmd} already registered")
        self.ready_gcode_handlers[cmd] = func
        if desc is not None:
            self.gcode_help[cmd] = desc
        return None

    def register_mux_command(
        self,
        cmd: str,
        key: str,
        value: str,
        func: Any,
        desc: Optional[str] = None,
    ) -> None:
        prev = self.mux_commands.get(cmd)
        if prev is None:

            def _mux_dispatch(gcmd: FakeGCodeCommand) -> Any:
                mux_key, values = self.mux_commands[cmd]
                key_val = gcmd.get(mux_key)
                if key_val not in values:
                    raise gcmd.error(
                        f"Value {key_val!r} not valid for {cmd} {mux_key}"
                    )
                return values[key_val](gcmd)

            self.register_command(cmd, _mux_dispatch, desc=desc)
            self.mux_commands[cmd] = prev = (key, {})
        prev_key, prev_values = prev
        if prev_key != key:
            raise FakeConfigError(f"Conflicting mux key for {cmd}")
        if value in prev_values:
            raise FakeConfigError(f"Duplicate mux value {value} for {cmd}")
        prev_values[value] = func

    def create_gcode_command(
        self,
        command: str,
        commandline: str,
        params: Dict[str, Any],
    ) -> FakeGCodeCommand:
        return FakeGCodeCommand(self, command, commandline, params)

    def run_cmd(
        self, cmd: str, params: Optional[Dict[str, Any]] = None
    ) -> FakeGCodeCommand:
        if cmd not in self.ready_gcode_handlers:
            raise FakeCommandError(f"Unknown command {cmd}")
        cmdline = cmd
        if params:
            cmdline += " " + " ".join(f"{k}={v}" for k, v in params.items())
        gcmd = self.create_gcode_command(cmd, cmdline, params or {})
        self.ready_gcode_handlers[cmd](gcmd)
        return gcmd


class FakeTempSensor:
    def __init__(
        self, temperature: Any = 25.0, humidity: Optional[float] = None
    ) -> None:
        self.temperature = temperature
        self.humidity = humidity

    def get_status(self, eventtime: Optional[float] = None) -> Dict[str, Any]:
        st: Dict[str, Any] = {"temperature": self.temperature}
        if self.humidity is not None:
            st["humidity"] = self.humidity
        return st


class FakeControl:
    def __init__(self, profile: Dict[str, Any], load_clean: bool = False) -> None:
        self._profile = dict(profile)
        self.load_clean = load_clean

    def get_profile(self) -> Dict[str, Any]:
        return self._profile


class FakeProfileManager:
    """Mirrors `target/kalico/klippy/extras/heaters.py::Heater.ProfileManager`."""

    def __init__(
        self,
        outer_instance: FakeHeater,
        extra_profiles: Optional[Dict[str, Dict[str, Any]]] = None,
    ) -> None:
        self.outer_instance = outer_instance
        self.profiles: Dict[str, Dict[str, Any]] = {
            "default": {
                "name": "default",
                "control": "pid",
                "pid_kp": 63.418,
                "pid_ki": 1.342,
                "pid_kd": 749.125,
            }
        }
        if extra_profiles:
            for name, prof in extra_profiles.items():
                entry = dict(prof)
                entry["name"] = name
                self.profiles[name] = entry
        self.load_calls: List[Tuple[str, str]] = []

    def load_profile(
        self, profile_name: str, gcmd: FakeGCodeCommand, verbose: Any
    ) -> None:
        verb = gcmd.get("VERBOSE", "low").lower()
        load_clean = gcmd.get_int("LOAD_CLEAN", 0, minval=0, maxval=1)
        keep_target = gcmd.get_int("KEEP_TARGET", 0, minval=0, maxval=1)
        self.load_calls.append((profile_name, verb))
        if (
            profile_name
            == self.outer_instance.get_control().get_profile()["name"]
            and not load_clean
        ):
            return
        profile = self.profiles.get(profile_name, None)
        if profile is None:
            default_name = gcmd.get("DEFAULT", None)
            if default_name is None or default_name not in self.profiles:
                raise self.outer_instance.gcode.error(
                    f"pid_profile: Unknown profile [{profile_name}]"
                )
            profile = self.profiles[default_name]
        control = self.outer_instance.lookup_control(profile, bool(load_clean))
        self.outer_instance.set_control(control, bool(keep_target))


class FakeHeater:
    def __init__(
        self,
        short_name: str,
        gcode: FakeGCode,
        extra_profiles: Optional[Dict[str, Dict[str, Any]]] = None,
    ) -> None:
        self.short_name = short_name
        self.name = f"heater_generic {short_name}"
        self.gcode = gcode
        self.target_temp: float = 0.0
        self.min_temp: float = 5.0
        self.max_temp: float = 70.0
        self.pmgr = FakeProfileManager(self, extra_profiles=extra_profiles)
        self.control = FakeControl(self.pmgr.profiles["default"], True)
        self.set_temp_history: List[float] = []

    def lookup_control(
        self, profile: Dict[str, Any], load_clean: bool = False
    ) -> FakeControl:
        return FakeControl(profile, load_clean)

    def set_control(
        self, control: FakeControl, keep_target: bool = True
    ) -> FakeControl:
        old = self.control
        self.control = control
        if not keep_target:
            self.target_temp = 0.0
        return old

    def get_control(self) -> FakeControl:
        return self.control

    def set_temp(self, degrees: float) -> None:
        if degrees and (degrees < self.min_temp or degrees > self.max_temp):
            raise FakeCommandError(
                f"Requested temperature ({degrees}) out of range"
            )
        self.target_temp = float(degrees)
        self.set_temp_history.append(float(degrees))

    def get_status(self, eventtime: Optional[float] = None) -> Dict[str, Any]:
        return {
            "temperature": 25.0,
            "target": self.target_temp,
            "power": 0.0,
            "pid_profile": self.get_control().get_profile()["name"],
        }


class FakePrinterHeaters:
    def __init__(self) -> None:
        self.heaters: Dict[str, FakeHeater] = {}
        self.sensor_factories: Dict[str, Any] = {}
        self.set_temperature_calls: List[Tuple[str, float, bool]] = []

    def add_sensor_factory(self, sensor_type: str, factory: Any) -> None:
        self.sensor_factories[sensor_type] = factory

    def register_heater(self, heater: FakeHeater) -> None:
        self.heaters[heater.short_name] = heater

    def lookup_heater(self, heater_name: str) -> FakeHeater:
        short = (
            heater_name.split(" ", 1)[1]
            if " " in heater_name
            else heater_name
        )
        if short not in self.heaters:
            raise FakeConfigError(f"Unknown heater '{heater_name}'")
        return self.heaters[short]

    def set_temperature(
        self, heater: FakeHeater, temp: float, wait: bool = False
    ) -> None:
        self.set_temperature_calls.append((heater.short_name, float(temp), wait))
        heater.set_temp(temp)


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
        self.dist_hub = 680.0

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
        self.gcode = FakeGCode()
        self.heaters = FakePrinterHeaters()
        self.event_handlers: Dict[str, List[Any]] = {}
        self.shutdown_messages: List[str] = []
        self.last_i2c: Any = None
        self.objects: Dict[str, Any] = {
            "pins": self.pins,
            "AFC": self.afc,
            "gcode": self.gcode,
            "heaters": self.heaters,
            f"mcu {self.mcu.get_name()}": self.mcu,
        }

    def get_reactor(self) -> FakeReactor:
        return self.reactor

    def is_shutdown(self) -> bool:
        return bool(self.shutdown_messages)

    def invoke_shutdown(self, msg: str) -> None:
        self.shutdown_messages.append(msg)

    def add_object(self, name: str, obj: Any) -> None:
        if name in self.objects:
            raise FakeConfigError(f"Printer object '{name}' already exists")
        self.objects[name] = obj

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
        self.assertEqual(unit.long_moves_speed, 80.0)
        self.assertEqual(unit.prep_load_margin, 50.0)
        self.assertEqual(unit.load_search_dist, 200.0)
        self.assertEqual(unit.fast_move_chunk, 0.0)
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

    def test_b2_ui_alias_object_registered_and_reports_lanes(self) -> None:
        unit, printer, _ = _make_unit()
        alias = "AFC_QidiBox QidiBox_1"
        self.assertIs(printer.objects[alias], unit)
        self.assertIs(printer.lookup_object(alias), unit)

        # Lanes register into unit.lanes via AFC_unit_<name>:connect in Kalico
        for idx in range(1, 5):
            lane = FakeLane(name=f"lane{idx}", unit="QidiBox_1", index=idx)
            unit.lanes[lane.name] = lane
        printer.send_event("klippy:connect")
        self.assertIs(printer.afc.units["QidiBox_1"], unit)

        # Same name the UI derives from AFC.get_status()['units']
        ui_key = "AFC_" + f"{unit.type} {unit.name}"
        status = printer.objects[ui_key].get_status()
        self.assertEqual(status["lanes"], ["lane1", "lane2", "lane3", "lane4"])
        self.assertEqual(status["type"], "QidiBox")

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
        lane.dist_hub = 250.0  # fast phase: 250 - 50 margin = 200 mm

        # Trigger load sensor on the 3rd short (fine) move of Stage 1
        def trigger_on_third_short(dist: float, speed_mode: Any, call_num: int) -> None:
            shorts = [c for c in lane.move_advanced_calls if c[1] == FakeSpeedMode.SHORT]
            if len(shorts) >= 3:
                lane.raw_load_state = True

        lane.on_move_advanced = trigger_on_third_short

        ok = unit.unit_load_lane(lane, extruder, load_to_gears=False, gcmd="test")

        self.assertTrue(ok)
        # Stage 1: single fast LONG move over dist_hub - margin, then 3 short fine moves
        self.assertEqual(
            lane.move_advanced_calls,
            [
                (200.0, FakeSpeedMode.LONG),
                (10.0, FakeSpeedMode.SHORT),
                (10.0, FakeSpeedMode.SHORT),
                (10.0, FakeSpeedMode.SHORT),
            ],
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

    def test_d1b_unit_load_lane_moves_to_purge_bucket_when_idle(self) -> None:
        unit, printer, _ = _make_unit(in_print=False)
        printer.gcode.ready_gcode_handlers["C5_MOVE_TO_PURGE_BUCKET"] = lambda *_: None
        extruder = FakeExtruder(tool_stn=70.0, tool_load_speed=6.0)
        lane = FakeLane(name="lane1", unit="QidiBox_1", index=1, extruder_obj=extruder)
        lane.prep_state = True
        lane.raw_load_state = True

        ok = unit.unit_load_lane(lane, extruder, load_to_gears=False, gcmd="test")
        self.assertTrue(ok)
        self.assertEqual(printer.gcode.scripts_run, ["C5_MOVE_TO_PURGE_BUCKET"])

        # During a print, do not move to purge bucket before tool_stn
        printer.gcode.scripts_run.clear()
        printer.afc.function._in_print = True
        ok = unit.unit_load_lane(lane, extruder, load_to_gears=False, gcmd="test")
        self.assertTrue(ok)
        self.assertEqual(printer.gcode.scripts_run, [])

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
        unit, printer, _ = _make_unit(overrides={"load_search_dist": "40"})
        extruder = FakeExtruder()
        lane = FakeLane(name="lane1", extruder_obj=extruder)
        lane.prep_state = True
        lane.raw_load_state = False  # Never triggers
        lane.dist_hub = 250.0

        ok = unit.unit_load_lane(lane, extruder, gcmd="test")

        self.assertFalse(ok)
        # 2 fast chunks (200 mm) + 4 fine moves (40 mm search), then fail
        self.assertEqual(
            [m for _, m in lane.move_advanced_calls],
            [FakeSpeedMode.LONG] * 2 + [FakeSpeedMode.SHORT] * 4,
        )
        self.assertEqual(lane.move_calls, [])
        self.assertIn(False, lane.enable_calls)
        self.assertEqual(lane.current_led_state, "fault")
        self.assertEqual(len(printer.afc.error.lane_failures), 1)
        self.assertIn("did not reach", printer.afc.error.lane_failures[0][1])
        self.assertIn("240 mm", printer.afc.error.lane_failures[0][1])

    def test_d4_prep_load_uses_dist_hub_fast_long_moves(self) -> None:
        unit, printer, _ = _make_unit()
        lane = FakeLane(name="lane1", index=1)
        lane.prep_state = True
        lane.raw_load_state = False
        lane.dist_hub = 1150.0  # fast phase: 1100 mm in 100 mm LONG chunks

        def trigger_after_fast(dist: float, speed_mode: Any, call_num: int) -> None:
            if sum(d for d, _ in lane.move_advanced_calls) >= 1120.0:
                lane.raw_load_state = True

        lane.on_move_advanced = trigger_after_fast
        unit.prep_load(lane, gcmd="test")

        longs = [d for d, m in lane.move_advanced_calls if m == FakeSpeedMode.LONG]
        shorts = [d for d, m in lane.move_advanced_calls if m == FakeSpeedMode.SHORT]
        self.assertEqual(longs, [1100.0])
        self.assertEqual(shorts, [10.0, 10.0])
        self.assertTrue(lane.raw_load_state)
        # Motor released afterwards, no error reported
        self.assertEqual(lane.enable_calls[-1], False)
        self.assertEqual(printer.afc.error.afc_errors, [])
        self.assertTrue(
            any("reached after 1120 mm" in msg for _, msg in printer.afc.logger.messages)
        )

        # prep_post_load marks lane loaded
        unit.prep_post_load(lane, gcmd="test")
        self.assertTrue(lane.loaded_to_hub)
        self.assertEqual(lane.current_led_state, "loaded")

    def test_d5_prep_load_reports_error_when_load_sensor_not_reached(self) -> None:
        unit, printer, _ = _make_unit(overrides={"load_search_dist": "30"})
        lane = FakeLane(name="lane2", index=2)
        lane.prep_state = True
        lane.raw_load_state = False  # Never triggers
        lane.dist_hub = 300.0

        unit.prep_load(lane, gcmd="test")

        self.assertEqual(
            [m for _, m in lane.move_advanced_calls],
            [FakeSpeedMode.LONG] + [FakeSpeedMode.SHORT] * 3,
        )
        self.assertEqual(len(printer.afc.error.afc_errors), 1)
        msg, pause = printer.afc.error.afc_errors[0]
        self.assertFalse(pause)  # never pauses a running print
        self.assertIn("did not reach", msg)
        self.assertIn("dist_hub=300", msg)
        self.assertEqual(lane.current_led_state, "fault")
        self.assertEqual(lane.enable_calls[-1], False)

        # Already parked at load sensor -> no movement at all
        parked = FakeLane(name="lane3", index=3)
        parked.raw_load_state = True
        unit.prep_load(parked, gcmd="test")
        self.assertEqual(parked.move_advanced_calls, [])

    def test_d6_fast_chunk_capped_and_stops_when_prep_lost(self) -> None:
        unit, printer, _ = _make_unit(
            overrides={"fast_move_chunk": "100", "sensor_to_gears_catch": "60"}
        )
        lane = FakeLane(name="lane1", index=1)
        lane.dist_hub = 400.0

        def lose_prep(dist: float, speed_mode: Any, call_num: int) -> None:
            if call_num >= 2:
                lane.prep_state = False

        lane.on_move_advanced = lose_prep
        unit.prep_load(lane, gcmd="test")

        # Chunks capped to sensor_to_gears_catch (60 mm), feed stops on prep loss
        self.assertEqual(
            lane.move_advanced_calls,
            [(60.0, FakeSpeedMode.LONG), (60.0, FakeSpeedMode.LONG)],
        )
        self.assertEqual(len(printer.afc.error.afc_errors), 1)
        self.assertIn("Prep sensor lost filament", printer.afc.error.afc_errors[0][0])
        self.assertEqual(lane.current_led_state, "fault")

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
                (-200.0, FakeSpeedMode.LONG),
                (-10.0, FakeSpeedMode.SHORT),
                (-50.0, FakeSpeedMode.SHORT),
            ],
        )
        self.assertFalse(lane.loaded_to_hub)
        self.assertEqual(lane.current_led_state, "not_ready")

        # Eject longer than the old max_short_moves * short_move_dis (5 * 10 mm)
        long_lane = FakeLane(name="lane2", index=2)
        long_lane.dist_hub = 1250.0

        def clear_prep_late(dist: float, speed_mode: Any, call_num: int) -> None:
            if -sum(d for d, _ in long_lane.move_advanced_calls) >= 1220.0:
                long_lane.prep_state = False

        long_lane.on_move_advanced = clear_prep_late
        unit.eject_lane(long_lane, gcmd="test")
        longs = [d for d, m in long_lane.move_advanced_calls if m == FakeSpeedMode.LONG]
        self.assertEqual(longs, [-1200.0])
        self.assertFalse(long_lane.prep_state)
        self.assertEqual(long_lane.move_advanced_calls[-1], (-50.0, FakeSpeedMode.SHORT))
        self.assertEqual(long_lane.current_led_state, "not_ready")

        # Eject that never clears the prep sensor reports an error (no silent stop)
        stuck_lane = FakeLane(name="lane1", index=1)
        stuck_lane.dist_hub = 200.0
        errors_before = len(printer.afc.error.afc_errors)
        unit.eject_lane(stuck_lane, gcmd="test")
        self.assertEqual(len(printer.afc.error.afc_errors), errors_before + 1)
        self.assertIn("incomplete", printer.afc.error.afc_errors[-1][0])
        self.assertFalse(printer.afc.error.afc_errors[-1][1])
        self.assertEqual(stuck_lane.current_led_state, "fault")
        self.assertEqual(stuck_lane.enable_calls[-1], False)

    def test_e2_manual_eject_unloads_without_extruder_and_retracts_past_prep(self) -> None:
        unit, printer, _ = _make_unit()
        lane = FakeLane(name="lane1", index=1)
        lane.dist_hub = 250.0
        lane.tool_loaded = True
        lane.loaded_to_hub = True
        unit.lanes["lane1"] = lane

        def clear_prep_on_second(dist: float, speed_mode: Any, call_num: int) -> None:
            if call_num >= 2:
                lane.prep_state = False

        lane.on_move_advanced = clear_prep_on_second
        gcmd = FakeGCodeCommand(params={"LANE": "lane1"})
        unit.cmd_QIDIBOX_MANUAL_EJECT(gcmd)

        self.assertFalse(lane.tool_loaded)
        self.assertFalse(lane.loaded_to_hub)
        self.assertFalse(lane.prep_state)
        self.assertEqual(printer.afc.e_moves, [])
        self.assertEqual(
            lane.move_advanced_calls,
            [
                (-200.0, FakeSpeedMode.LONG),
                (-10.0, FakeSpeedMode.SHORT),
                (-50.0, FakeSpeedMode.SHORT),
            ],
        )

        # Offline system_Test does not raise and marks prep done
        printer.mcu.non_critical_disconnected = True
        offline_lane = FakeLane(name="lane4", index=4)
        self.assertFalse(
            unit.system_Test(
                offline_lane, delay=0.5, assignTcmd=False, enable_movement=True, gcmd="test"
            )
        )
        self.assertEqual(offline_lane.prep_done_calls, 1)

    def test_h_optional_user_override_include_is_last_and_glob_safe(self) -> None:
        """Mirror Kalico configfile._parse_config/_resolve_include for the user include."""
        import glob
        import os
        import tempfile

        headers = []
        for line in QIDI_BOX_CFG.read_text(encoding="utf-8").splitlines():
            pos = line.find("#")
            if pos >= 0:
                line = line[:pos]
            mo = configparser.RawConfigParser.SECTCRE.match(line)
            if mo:
                headers.append(mo.group("header"))
        self.assertEqual(headers[-1], "include ../qidi_box_user.cf[g]")
        spec = headers[-1][8:].strip()

        with tempfile.TemporaryDirectory() as tmp:
            plugins_dir = os.path.join(tmp, "plugins")
            os.makedirs(plugins_dir)
            include_glob = os.path.join(plugins_dir, spec)
            # Missing user file: empty match is allowed because spec has glob magic
            self.assertTrue(glob.has_magic(include_glob))
            self.assertEqual(glob.glob(include_glob), [])
            # Present user file next to printer.cfg is picked up (and only that name)
            user_cfg = os.path.join(tmp, "qidi_box_user.cfg")
            Path(user_cfg).write_text("[AFC_stepper lane1]\ndist_hub: 1150\n", encoding="utf-8")
            Path(os.path.join(tmp, "qidi_box_user_old.cfg")).write_text("", encoding="utf-8")
            found = glob.glob(include_glob)
            self.assertEqual(len(found), 1)
            self.assertTrue(os.path.samefile(found[0], user_cfg))


def _setup_dryer_environment(
    printer: FakePrinter,
    ntc_a_temp: Any = 26.0,
    ntc_b_temp: Any = 27.0,
    humidity: float = 42.5,
    extra_profiles: Optional[Dict[str, Dict[str, Any]]] = None,
) -> FakeHeater:
    """Register dryer heater, dual NTC protection sensors, and humidity sensor on `printer`."""
    heater = FakeHeater(
        "QidiBox_1_dryer", printer.gcode, extra_profiles=extra_profiles
    )
    printer.heaters.register_heater(heater)
    printer.objects["heater_generic QidiBox_1_dryer"] = heater
    if ntc_a_temp is not None:
        printer.objects["temperature_sensor QidiBox_1_heater_a"] = (
            FakeTempSensor(temperature=ntc_a_temp)
        )
    if ntc_b_temp is not None:
        printer.objects["temperature_sensor QidiBox_1_heater_b"] = (
            FakeTempSensor(temperature=ntc_b_temp)
        )
    printer.objects["aht10 QidiBox_1_dryer_air"] = FakeTempSensor(
        temperature=25.5, humidity=humidity
    )
    return heater


def _build_aht20_frame(
    temp_c: float,
    humidity_pct: float,
    busy: bool = False,
    calibrated: bool = True,
    corrupt_crc: bool = False,
) -> bytes:
    """Encode a 7-byte AHT20 response frame with authentic CRC-8 (0x31 / init 0xFF)."""
    status = 0x00
    if busy:
        status |= 0x80
    if calibrated:
        status |= 0x08

    hum_raw = int(round((humidity_pct / 100.0) * 1048576.0))
    hum_raw = max(0, min(0xFFFFF, hum_raw))

    temp_raw = int(round(((temp_c + 50.0) / 200.0) * 1048576.0))
    temp_raw = max(0, min(0xFFFFF, temp_raw))

    b1 = (hum_raw >> 12) & 0xFF
    b2 = (hum_raw >> 4) & 0xFF
    b3 = ((hum_raw & 0x0F) << 4) | ((temp_raw >> 16) & 0x0F)
    b4 = (temp_raw >> 8) & 0xFF
    b5 = temp_raw & 0xFF

    payload = [status, b1, b2, b3, b4, b5]
    crc = QIDI_AHT20.QidiAHT20F.calc_crc8(payload, 6)
    if corrupt_crc:
        crc ^= 0xFF
    return bytes(payload + [crc])


class TestQidiBoxPluginWP3(unittest.TestCase):
    """Offline tests covering dryer G-codes, spool rotation, PID autoload, C5_PRINT_STOP, and AHT20_F."""

    def test_a1_dryer_valid_start_status_stop_and_timeout(self) -> None:
        unit, printer, _ = _make_unit()
        heater = _setup_dryer_environment(printer, humidity=38.4)

        # Start dryer at 55 C for 10 minutes
        printer.gcode.run_cmd(
            "AFC_QIDIBOX_DRY",
            {"UNIT": "QidiBox_1", "TEMP": "55", "DURATION": "10", "ROTATE": "0"},
        )
        self.assertEqual(heater.target_temp, 55.0)

        st = unit.get_status(printer.reactor.monotonic())
        self.assertTrue(st["dryer_active"])
        self.assertEqual(st["dryer_target_temp"], 55.0)
        self.assertEqual(st["dryer_remaining_min"], 10.0)
        self.assertFalse(st["dryer_rotate_active"])
        self.assertEqual(st["humidity"], 38.4)

        # Advance 4 minutes -> still active with 6.0 min remaining
        start_ts = printer.reactor.monotonic()
        printer.reactor.advance_to(start_ts + 240.0)
        self.assertEqual(heater.target_temp, 55.0)
        self.assertEqual(
            unit.get_status(printer.reactor.monotonic())["dryer_remaining_min"],
            6.0,
        )

        # Advance past 10 minutes -> reactor timer automatically shuts off heater to 0.0 C
        printer.reactor.advance_to(start_ts + 601.0)
        self.assertEqual(heater.target_temp, 0.0)
        st_after = unit.get_status(printer.reactor.monotonic())
        self.assertFalse(st_after["dryer_active"])
        self.assertEqual(st_after["dryer_target_temp"], 0.0)
        self.assertEqual(st_after["dryer_remaining_min"], 0.0)

        # Restart and explicitly stop via AFC_QIDIBOX_DRY_STOP + MCU disconnect
        printer.gcode.run_cmd(
            "AFC_QIDIBOX_DRY",
            {"UNIT": "QidiBox_1", "TEMP": "50", "DURATION": "60", "ROTATE": "1"},
        )
        self.assertTrue(unit.get_status()["dryer_rotate_active"])
        printer.gcode.run_cmd("AFC_QIDIBOX_DRY_STOP", {"UNIT": "QidiBox_1"})
        self.assertEqual(heater.target_temp, 0.0)
        self.assertFalse(unit.get_status()["dryer_active"])
        self.assertFalse(unit.get_status()["dryer_rotate_active"])

        # Non-critical MCU disconnect and klippy:shutdown must also stop active dryer
        printer.gcode.run_cmd(
            "AFC_QIDIBOX_DRY", {"UNIT": "QidiBox_1", "TEMP": "45", "DURATION": "30"}
        )
        self.assertEqual(heater.target_temp, 45.0)
        unit._handle_mcu_disconnect()
        self.assertEqual(heater.target_temp, 0.0)
        self.assertFalse(unit.get_status()["dryer_active"])

    def test_a2_dryer_rejects_overtemp_offline_mcu_and_implausible_ntc(self) -> None:
        unit, printer, _ = _make_unit()
        heater = _setup_dryer_environment(printer)

        # 1. Reject TEMP > 65 C (hard limit) and TEMP < 20 C
        with self.assertRaises(FakeCommandError):
            printer.gcode.run_cmd(
                "AFC_QIDIBOX_DRY", {"UNIT": "QidiBox_1", "TEMP": "66"}
            )
        self.assertEqual(heater.target_temp, 0.0)
        self.assertFalse(unit.get_status()["dryer_active"])

        with self.assertRaises(FakeCommandError):
            printer.gcode.run_cmd(
                "AFC_QIDIBOX_DRY", {"UNIT": "QidiBox_1", "TEMP": "19.5"}
            )
        self.assertEqual(heater.target_temp, 0.0)

        # 2. Reject when Qidi Box MCU is offline
        printer.mcu.non_critical_disconnected = True
        with self.assertRaises(FakeCommandError):
            printer.gcode.run_cmd(
                "AFC_QIDIBOX_DRY", {"UNIT": "QidiBox_1", "TEMP": "50"}
            )
        self.assertEqual(heater.target_temp, 0.0)
        printer.mcu.non_critical_disconnected = False

        # 3. Reject when NTC sensor < 5.0 C (open/short thermistor), > 125.0 C, or missing
        printer.objects["temperature_sensor QidiBox_1_heater_a"].temperature = 4.9
        with self.assertRaises(FakeCommandError):
            printer.gcode.run_cmd(
                "AFC_QIDIBOX_DRY", {"UNIT": "QidiBox_1", "TEMP": "50"}
            )
        self.assertEqual(heater.target_temp, 0.0)

        printer.objects["temperature_sensor QidiBox_1_heater_a"].temperature = 25.0
        printer.objects["temperature_sensor QidiBox_1_heater_b"].temperature = 125.5
        with self.assertRaises(FakeCommandError):
            printer.gcode.run_cmd(
                "AFC_QIDIBOX_DRY", {"UNIT": "QidiBox_1", "TEMP": "50"}
            )
        self.assertEqual(heater.target_temp, 0.0)

        # Missing NTC sensor while heater was active forces target back to 0.0 C
        printer.objects["temperature_sensor QidiBox_1_heater_b"].temperature = 28.0
        printer.gcode.run_cmd(
            "AFC_QIDIBOX_DRY", {"UNIT": "QidiBox_1", "TEMP": "50"}
        )
        self.assertEqual(heater.target_temp, 50.0)
        del printer.objects["temperature_sensor QidiBox_1_heater_b"]
        with self.assertRaises(FakeCommandError):
            printer.gcode.run_cmd(
                "AFC_QIDIBOX_DRY", {"UNIT": "QidiBox_1", "TEMP": "55"}
            )
        self.assertEqual(heater.target_temp, 0.0)
        self.assertFalse(unit.get_status()["dryer_active"])

    def test_b_spool_rotation_rotates_only_free_lanes_and_skips_during_print(
        self,
    ) -> None:
        unit, printer, _ = _make_unit(
            overrides={
                "dry_rotate_interval": "60",
                "dry_rotate_length": "40",
                "dry_rotate_speed": "35",
            }
        )
        _setup_dryer_environment(printer)

        # lane1: completely free/unloaded (prep=False, raw_load=False, tool_loaded=False)
        lane1 = FakeLane(name="lane1", unit="QidiBox_1", index=1)
        lane1.prep_state = False
        lane1.raw_load_state = False
        lane1.tool_loaded = False

        # lane2: spool staged at prep sensor -> MUST NOT rotate
        lane2 = FakeLane(name="lane2", unit="QidiBox_1", index=2)
        lane2.prep_state = True
        lane2.raw_load_state = False
        lane2.tool_loaded = False

        # lane3: loaded at C5 filament sensor -> MUST NOT rotate
        lane3 = FakeLane(name="lane3", unit="QidiBox_1", index=3)
        lane3.prep_state = False
        lane3.raw_load_state = True
        lane3.tool_loaded = False

        # lane4: loaded in toolhead -> MUST NOT rotate
        lane4 = FakeLane(name="lane4", unit="QidiBox_1", index=4)
        lane4.prep_state = False
        lane4.raw_load_state = False
        lane4.tool_loaded = True

        for ln in (lane1, lane2, lane3, lane4):
            unit.lanes[ln.name] = ln
            printer.objects[f"AFC_stepper {ln.name}"] = ln

        start_ts = printer.reactor.monotonic()
        printer.gcode.run_cmd(
            "AFC_QIDIBOX_DRY",
            {"UNIT": "QidiBox_1", "TEMP": "50", "DURATION": "30", "ROTATE": "1"},
        )

        # Tick 1 at +60s (idle): only lane1 rotates (-40 mm @ 35 mm/s) and immediately disables motor
        printer.reactor.advance_to(start_ts + 61.0)
        self.assertEqual(lane1.move_calls, [(-40.0, 35.0, 400.0)])
        self.assertEqual(lane1.enable_calls, [False])
        self.assertEqual(lane2.move_calls, [])
        self.assertEqual(lane3.move_calls, [])
        self.assertEqual(lane4.move_calls, [])

        # Tick 2 at +120s while `afc.function.in_print() == True`: tick MUST be skipped
        printer.afc.function._in_print = True
        printer.reactor.advance_to(start_ts + 121.0)
        self.assertEqual(len(lane1.move_calls), 1)

        # Tick 3 at +180s while `print_stats.state == "printing"`: tick MUST also be skipped
        printer.afc.function._in_print = False
        printer.objects["print_stats"] = types.SimpleNamespace(state="printing")
        printer.reactor.advance_to(start_ts + 181.0)
        self.assertEqual(len(lane1.move_calls), 1)

        # Tick 4 at +240s after print finishes (`standby`): lane1 rotates again
        printer.objects["print_stats"].state = "standby"
        printer.reactor.advance_to(start_ts + 241.0)
        self.assertEqual(len(lane1.move_calls), 2)
        self.assertEqual(lane1.enable_calls, [False, False])

    def test_c_pid_profile_calibrated_autoload_on_ready(self) -> None:
        # Case 1: 'calibrated' profile exists in ProfileManager -> activated automatically
        unit_with_prof, printer_with, _ = _make_unit()
        heater_with = _setup_dryer_environment(
            printer_with,
            extra_profiles={
                "calibrated": {
                    "control": "pid",
                    "pid_target": 55.0,
                    "pid_tolerance": 0.02,
                    "pid_kp": 48.100,
                    "pid_ki": 0.980,
                    "pid_kd": 590.250,
                }
            },
        )
        self.assertEqual(heater_with.get_status()["pid_profile"], "default")
        printer_with.send_event("klippy:ready")
        self.assertEqual(heater_with.get_status()["pid_profile"], "calibrated")
        self.assertEqual(len(heater_with.pmgr.load_calls), 1)
        self.assertEqual(heater_with.pmgr.load_calls[0][0], "calibrated")
        self.assertTrue(
            any(
                level == "info" and "calibrated" in msg
                for level, msg in printer_with.afc.logger.messages
            )
        )

        # Case 2: 'calibrated' profile does NOT exist -> fallback 'default' remains untouched
        unit_no_prof, printer_no, _ = _make_unit()
        heater_no = _setup_dryer_environment(printer_no, extra_profiles=None)
        printer_no.send_event("klippy:ready")
        self.assertEqual(heater_no.get_status()["pid_profile"], "default")
        self.assertEqual(heater_no.pmgr.load_calls, [])

    def test_d_c5_print_stop_wrapper_stops_box_and_always_calls_prev_cmd(
        self,
    ) -> None:
        unit, printer, _ = _make_unit()
        heater = _setup_dryer_environment(printer)

        lane1 = FakeLane(name="lane1", unit="QidiBox_1", index=1)
        lane2 = FakeLane(name="lane2", unit="QidiBox_1", index=2)
        unit.lanes = {"lane1": lane1, "lane2": lane2}

        prev_calls: List[Any] = []

        def _orig_c5_print_stop(gcmd: Any) -> str:
            prev_calls.append(gcmd)
            return "c5_stopped"

        printer.gcode.register_command(
            "C5_PRINT_STOP", _orig_c5_print_stop, desc="Core Creator 5 stop"
        )

        # Trigger klippy:ready twice to verify idempotent wrapping
        printer.send_event("klippy:ready")
        printer.send_event("klippy:ready")

        # Start dryer, then trigger C5_PRINT_STOP
        printer.gcode.run_cmd(
            "AFC_QIDIBOX_DRY",
            {"UNIT": "QidiBox_1", "TEMP": "55", "DURATION": "60", "ROTATE": "1"},
        )
        self.assertEqual(heater.target_temp, 55.0)

        printer.gcode.run_cmd("C5_PRINT_STOP")
        self.assertEqual(len(prev_calls), 1)
        self.assertEqual(heater.target_temp, 0.0)
        self.assertFalse(unit.get_status()["dryer_active"])
        self.assertEqual(lane1.unsync_calls, [False])
        self.assertEqual(lane1.enable_calls, [False])
        self.assertEqual(lane2.unsync_calls, [False])
        self.assertEqual(lane2.enable_calls, [False])

        # Fault injection: internal box errors MUST NEVER block prev_cmd(gcmd)!
        def _exploding_stop() -> None:
            raise RuntimeError("simulated dryer stop crash")

        def _exploding_unsync(*args: Any, **kwargs: Any) -> None:
            raise RuntimeError("simulated unsync crash")

        unit._stop_dryer_safe = _exploding_stop
        lane1.unsync_to_extruder = _exploding_unsync  # type: ignore[method-assign]

        with self.assertLogs(level="ERROR") as err_logs:
            printer.gcode.run_cmd("C5_PRINT_STOP")
        self.assertTrue(
            any("simulated dryer stop crash" in line for line in err_logs.output)
        )
        self.assertEqual(len(prev_calls), 2)
        # Even though _stop_dryer_safe and lane1.unsync_to_extruder raised,
        # lane1.do_enable(False) and lane2 cleanup STILL ran before prev_cmd!
        self.assertEqual(lane1.enable_calls, [False, False])
        self.assertEqual(lane2.unsync_calls, [False, False])
        self.assertEqual(lane2.enable_calls, [False, False])

    def test_e_qidi_aht20_factory_crc8_validation_and_non_critical_reconnect(
        self,
    ) -> None:
        # Start with offline non-critical MCU to test deferred init + reconnect
        printer = FakePrinter(mcu=FakeMCU("QidiBox_1", disconnected=True))

        # 1. Load [qidi_aht20] -> registers 'AHT20_F' factory on heaters
        mod_cfg = FakeConfigWrapper(printer, "qidi_aht20", {})
        QIDI_AHT20.load_config(mod_cfg)
        self.assertIn("AHT20_F", printer.heaters.sensor_factories)
        factory = printer.heaters.sensor_factories["AHT20_F"]

        # 2. Instantiate sensor with software I2C pins & report_time=5
        sensor_cfg = FakeConfigWrapper(
            printer,
            "temperature_sensor QidiBox_1_dryer_air",
            {
                "sensor_type": "AHT20_F",
                "i2c_mcu": "QidiBox_1",
                "i2c_software_scl_pin": "QidiBox_1:AHT_SCL",
                "i2c_software_sda_pin": "QidiBox_1:AHT_SDA",
                "i2c_address": "56",
                "aht10_report_time": "5",
            },
        )
        sensor = factory(sensor_cfg)
        sensor.setup_minmax(5.0, 100.0)
        cb_readings: List[Tuple[float, float]] = []
        sensor.setup_callback(lambda pt, temp: cb_readings.append((pt, temp)))

        self.assertIs(
            printer.lookup_object("qidi_aht20 QidiBox_1_dryer_air"), sensor
        )
        self.assertEqual(sensor.get_report_time_delta(), 5)
        self.assertEqual(
            printer.last_i2c.sw_pins,
            ("QidiBox_1:AHT_SCL", "QidiBox_1:AHT_SDA"),
        )
        self.assertEqual(printer.last_i2c.addr, 0x38)

        # klippy:connect while MCU is disconnected -> deferred without I2C error
        printer.send_event("klippy:connect")
        self.assertFalse(sensor.init_sent)
        self.assertEqual(printer.last_i2c.writes, [])

        # 3. Reconnect non-critical MCU with a valid initial 7-byte frame (25.0 C, 50.0 %RH)
        valid_25c_50rh = _build_aht20_frame(25.0, 50.0)
        valid_48c_22rh = _build_aht20_frame(48.25, 22.5)
        corrupt_95c_99rh = _build_aht20_frame(95.0, 99.0, corrupt_crc=True)

        printer.last_i2c.read_queue.extend(
            [valid_25c_50rh, valid_48c_22rh, corrupt_95c_99rh]
        )
        printer.mcu.non_critical_disconnected = False
        printer.send_event(printer.mcu.get_non_critical_reconnect_event_name())

        # Init sent soft reset [0xBA], init [0xBE, 0x08, 0x00], and initial measure [0xAC, 0x33, 0x00]
        self.assertTrue(sensor.init_sent)
        self.assertEqual(printer.last_i2c.writes[0], [0xBA])
        self.assertEqual(printer.last_i2c.writes[1], [0xBE, 0x08, 0x00])
        self.assertEqual(printer.last_i2c.writes[2], [0xAC, 0x33, 0x00])
        self.assertEqual(
            sensor.get_status(), {"temperature": 25.0, "humidity": 50.0}
        )

        # Run scheduled sample timer -> consumes valid_48c_22rh
        printer.reactor.advance_to(printer.reactor.monotonic() + 0.1)
        st_good = sensor.get_status()
        self.assertAlmostEqual(st_good["temperature"], 48.25, places=1)
        self.assertAlmostEqual(st_good["humidity"], 22.5, places=1)
        self.assertEqual(len(cb_readings), 1)
        self.assertAlmostEqual(cb_readings[0][1], 48.25, places=1)

        # Next sample at +5s receives corrupted CRC-8 frame -> warning logged & frame discarded!
        with self.assertLogs(level="WARNING") as log_ctx:
            printer.reactor.advance_to(printer.reactor.monotonic() + 5.1)
        self.assertTrue(
            any("CRC-8 mismatch" in line for line in log_ctx.output)
        )
        # Previous valid reading is preserved and callback is NOT poisoned with 95.0 C
        self.assertEqual(sensor.get_status(), st_good)
        self.assertEqual(len(cb_readings), 1)
        self.assertEqual(printer.shutdown_messages, [])


KALICO_ROOT = WORKSPACE_ROOT / "target" / "kalico"
KALICO_KLIPPY_DIR = KALICO_ROOT / "klippy"
KALICO_EXTRAS_DIR = KALICO_KLIPPY_DIR / "extras"
OC_CONFIG_DIR = (
    WORKSPACE_ROOT / "target" / "opencreator-fs" / "fs" / "usr" / "data" / "config"
)
PRINTER_CFG = OC_CONFIG_DIR / "printer.cfg"
PRINTER_CREATOR5_CFG = OC_CONFIG_DIR / "printer.creator5.cfg"
PRINTER_AFC_STANDALONE_CFG = OC_CONFIG_DIR / "printer.afc-standalone.cfg"
OC_CATALOG_JSON = OC_PLUGIN_PY.parent / "catalog.json"

_KALICO_MODULE_PREFIXES = (
    "klippy",
    "extras",
    "configfile",
    "gcode",
    "mcu",
    "pins",
    "reactor",
    "toolhead",
    "webhooks",
    "msgproto",
    "queuelogger",
    "chelper",
    "stepper",
    "kinematics",
)

# Host-external C/pip or Linux-only stdlib modules imported by Kalico's top-level
# `klippy/__init__.py` -> `printer.py` chain when running offline on Windows Python.
_EXTERNAL_HOST_DEPS = (
    "jinja2",
    "cffi",
    "greenlet",
    "serial",
    "numpy",
    "fcntl",
    "pty",
    "termios",
    "grp",
    "pwd",
)


@contextlib.contextmanager
def _isolated_import_state() -> Iterator[None]:
    """Snapshot and restore `sys.path` and `sys.modules` around real Kalico imports."""
    orig_path = list(sys.path)
    orig_modules = dict(sys.modules)
    orig_dont_write_bytecode = sys.dont_write_bytecode
    sys.dont_write_bytecode = True
    try:
        for mod_name in list(sys.modules.keys()):
            if any(
                mod_name == prefix or mod_name.startswith(prefix + ".")
                for prefix in _KALICO_MODULE_PREFIXES
            ):
                sys.modules.pop(mod_name, None)
        yield
    finally:
        sys.dont_write_bytecode = orig_dont_write_bytecode
        sys.path[:] = orig_path
        for mod_name in list(sys.modules.keys()):
            if mod_name not in orig_modules:
                sys.modules.pop(mod_name, None)
        sys.modules.update(orig_modules)


def _ensure_external_host_stubs() -> None:
    """Stub only missing non-Windows POSIX / external pip libs (never `target/kalico` code)."""
    for ext in _EXTERNAL_HOST_DEPS:
        try:
            __import__(ext)
        except ImportError:
            stub = types.ModuleType(ext)
            if ext == "cffi":
                stub.FFI = object  # type: ignore[attr-defined]
            elif ext == "greenlet":
                stub.greenlet = object  # type: ignore[attr-defined]
            sys.modules[ext] = stub


def _os_supports_unprivileged_symlinks(probe_dir: Path) -> bool:
    """Return False on Windows when `os.symlink` raises WinError 1314 (Developer Mode off)."""
    target = probe_dir / "_symlink_probe_target.txt"
    link = probe_dir / "_symlink_probe_link.txt"
    target.write_text("probe\n", encoding="utf-8")
    try:
        os.symlink(str(target), str(link))
        return True
    except OSError as exc:
        if getattr(exc, "winerror", None) == 1314:
            return False
        raise
    finally:
        if os.path.lexists(link):
            os.unlink(link)
        if target.exists():
            target.unlink()


class TestQidiBoxPluginWP4EndToEnd(unittest.TestCase):
    """End-to-end offline verification against real `target/kalico` and `target/opencreator-fs`."""

    def test_a_real_kalico_imports_and_dual_path_fallbacks(self) -> None:
        self.assertTrue(KALICO_KLIPPY_DIR.is_dir(), f"Missing {KALICO_KLIPPY_DIR}")

        # 1. Exact `target/kalico/klippy/klippy.py` runtime sys.path layout:
        #    `target/kalico` (inserted at index 0 by klippy.py:7) + `target/kalico/klippy`.
        with _isolated_import_state():
            _ensure_external_host_stubs()
            sys.path[:0] = [str(KALICO_ROOT), str(KALICO_KLIPPY_DIR)]

            from extras.AFC_lane import (  # type: ignore[import-not-found]
                AFCHomingPoints,
                AFCLane,
                AFCLaneState,
                SpeedMode,
            )
            from extras.AFC_unit import afcUnit  # type: ignore[import-not-found]
            from klippy.configfile import (  # type: ignore[import-not-found]
                error as real_config_error,
            )
            from klippy.extras import bus  # type: ignore[import-not-found]

            # Verify modules physically loaded from target/kalico/klippy/
            afc_unit_file = Path(sys.modules["extras.AFC_unit"].__file__).resolve()
            afc_lane_file = Path(sys.modules["extras.AFC_lane"].__file__).resolve()
            bus_file = Path(bus.__file__).resolve()
            self.assertEqual(afc_unit_file, (KALICO_EXTRAS_DIR / "AFC_unit.py").resolve())
            self.assertEqual(afc_lane_file, (KALICO_EXTRAS_DIR / "AFC_lane.py").resolve())
            self.assertEqual(bus_file, (KALICO_EXTRAS_DIR / "bus.py").resolve())

            real_afc_mod = _load_module_from_path(
                "e2e_real_afc_qidi_box", AFC_QIDI_BOX_PY
            )
            real_aht_mod = _load_module_from_path(
                "e2e_real_qidi_aht20", QIDI_AHT20_PY
            )

            self.assertTrue(issubclass(real_afc_mod.afcQidiBox, afcUnit))
            self.assertIs(real_afc_mod.config_error, real_config_error)
            self.assertIs(real_afc_mod.AFCLaneState, AFCLaneState)
            self.assertIs(real_afc_mod.SpeedMode, SpeedMode)
            self.assertIs(real_afc_mod.AFCHomingPoints, AFCHomingPoints)
            self.assertIs(real_aht_mod.bus, bus)
            self.assertTrue(callable(real_afc_mod.load_config_prefix))
            self.assertTrue(callable(real_aht_mod.load_config))
            self.assertTrue(hasattr(AFCLane, "sync_to_extruder"))

            # Verify overridden hooks exist on real Kalico `afcUnit`
            for hook_name in (
                "handle_connect",
                "handle_ready",
                "system_Test",
                "prep_load",
                "prep_post_load",
                "eject_lane",
                "lane_loaded",
                "lane_loading",
                "lane_unloading",
                "lane_fault",
                "lane_not_ready",
            ):
                self.assertTrue(
                    hasattr(afcUnit, hook_name),
                    f"Expected base hook {hook_name} on real Kalico afcUnit",
                )

        # 2. Verify dual-import fallback in `afc_qidi_box.py` when `extras.*` or
        #    `klippy.configfile` is absent (e.g. `klippy.extras.*` or top-level `configfile`).
        with _isolated_import_state():
            alt_cfg = types.ModuleType("configfile")
            alt_cfg.error = FakeConfigError  # type: ignore[attr-defined]
            alt_klippy = types.ModuleType("klippy")
            alt_klippy_extras = types.ModuleType("klippy.extras")
            alt_afc_unit = types.ModuleType("klippy.extras.AFC_unit")

            class AltRealBaseUnit:
                pass

            alt_afc_unit.afcUnit = AltRealBaseUnit  # type: ignore[attr-defined]
            alt_afc_lane = types.ModuleType("klippy.extras.AFC_lane")
            alt_afc_lane.AFCHomingPoints = FakeAFCHomingPoints  # type: ignore[attr-defined]
            alt_afc_lane.AFCLaneState = FakeAFCLaneState  # type: ignore[attr-defined]
            alt_afc_lane.AssistActive = FakeAssistActive  # type: ignore[attr-defined]
            alt_afc_lane.MoveDirection = FakeMoveDirection  # type: ignore[attr-defined]
            alt_afc_lane.SpeedMode = FakeSpeedMode  # type: ignore[attr-defined]

            sys.modules["configfile"] = alt_cfg
            sys.modules["klippy"] = alt_klippy
            sys.modules["klippy.extras"] = alt_klippy_extras
            sys.modules["klippy.extras.AFC_unit"] = alt_afc_unit
            sys.modules["klippy.extras.AFC_lane"] = alt_afc_lane

            alt_mod = _load_module_from_path(
                "e2e_fallback_afc_qidi_box", AFC_QIDI_BOX_PY
            )
            self.assertTrue(issubclass(alt_mod.afcQidiBox, AltRealBaseUnit))
            self.assertIs(alt_mod.config_error, FakeConfigError)

    def test_b_oc_plugin_compatibility_include_sync_and_no_extras_collision(
        self,
    ) -> None:
        manifest = OC_PLUGIN.load_manifest(str(PLUGIN_ROOT))
        OC_PLUGIN.check_requires(manifest["requires"])
        self.assertEqual(OC_PLUGIN.runs_on_text(manifest["requires"]), "SoC, SBC")

        # 1. Zero module name collisions against all core files in target/kalico/klippy/extras/
        self.assertTrue(KALICO_EXTRAS_DIR.is_dir(), f"Missing {KALICO_EXTRAS_DIR}")
        builtin_entries = {p.name for p in KALICO_EXTRAS_DIR.iterdir()}
        builtin_stems = {p.stem for p in KALICO_EXTRAS_DIR.glob("*.py")}
        self.assertGreater(len(builtin_stems), 50)
        for rel_extra in manifest["klippy_extras"]:
            extra_filename = Path(rel_extra).name
            extra_stem = Path(rel_extra).stem
            self.assertNotIn(
                extra_filename,
                builtin_entries,
                f"Plugin module {extra_filename} collides with target/kalico/klippy/extras/",
            )
            self.assertNotIn(
                extra_stem,
                builtin_stems,
                f"Plugin stem {extra_stem} collides with target/kalico/klippy/extras/",
            )

        with tempfile.TemporaryDirectory() as tmp:
            tmpdir = Path(tmp)

            # 2. Verify `compat_problems` & `printer_memory_mb` across Creator5 + soc/sbc + 256MB/512MB
            mem256 = tmpdir / "meminfo_256"
            mem512 = tmpdir / "meminfo_512"
            mem256.write_text("MemTotal:         229000 kB\n", encoding="utf-8")
            mem512.write_text("MemTotal:         484000 kB\n", encoding="utf-8")

            for mem_file, expected_mb in ((mem256, 256), (mem512, 512)):
                with mock.patch.object(OC_PLUGIN, "MEMINFO", str(mem_file)):
                    self.assertEqual(OC_PLUGIN.printer_memory_mb(), expected_mb)
                    for mode in ("soc", "sbc"):
                        fake_paths = types.SimpleNamespace(
                            model="Creator5",
                            mode=mode,
                            config=str(tmpdir / "config"),
                        )
                        problems = OC_PLUGIN.compat_problems(
                            fake_paths, manifest["requires"], warn=False
                        )
                        self.assertEqual(
                            problems,
                            [],
                            f"Unexpected compat problem for Creator5/{mode}/{expected_mb}MB: {problems}",
                        )
                        # Also verify explicit Creator5 + memory_mb constraint check
                        explicit_req = {
                            "models": ["Creator5"],
                            "modes": ["soc", "sbc"],
                            "memory_mb": 256,
                        }
                        OC_PLUGIN.check_requires(explicit_req)
                        self.assertEqual(
                            OC_PLUGIN.compat_problems(
                                fake_paths, explicit_req, warn=False
                            ),
                            [],
                        )

            # 3. Verify `_ensure_include` on a temporary copy of the real `printer.cfg`
            cfg_dir = tmpdir / "config"
            cfg_dir.mkdir(parents=True, exist_ok=True)
            tmp_printer_cfg = cfg_dir / "printer.cfg"
            shutil.copyfile(str(PRINTER_CFG), str(tmp_printer_cfg))
            orig_printer_text = PRINTER_CFG.read_text(encoding="utf-8")
            orig_save_idx = orig_printer_text.index("#*# <")
            orig_save_block = orig_printer_text[orig_save_idx:]

            added_first = OC_PLUGIN._ensure_include(
                str(tmp_printer_cfg), OC_PLUGIN.KLIPPER_INCLUDE
            )
            self.assertTrue(added_first)
            updated_text = tmp_printer_cfg.read_text(encoding="utf-8")
            inc_idx = updated_text.index(OC_PLUGIN.KLIPPER_INCLUDE)
            save_idx = updated_text.index("#*# <")
            self.assertLess(
                inc_idx,
                save_idx,
                "[include plugins/*.cfg] must be inserted before SAVE_CONFIG",
            )
            self.assertTrue(
                updated_text.endswith(orig_save_block),
                "SAVE_CONFIG block in printer.cfg must remain 100% intact",
            )

            # Second call must be idempotent
            added_second = OC_PLUGIN._ensure_include(
                str(tmp_printer_cfg), OC_PLUGIN.KLIPPER_INCLUDE
            )
            self.assertFalse(added_second)
            self.assertEqual(
                tmp_printer_cfg.read_text(encoding="utf-8").count(
                    OC_PLUGIN.KLIPPER_INCLUDE
                ),
                1,
            )

            # 4. Dry-run `OC_PLUGIN.sync()` with real `target/kalico/klippy/extras` as `p.builtin`
            plugins_dir = tmpdir / "plugins_store"
            staged_plugin = plugins_dir / "qidi-box"
            shutil.copytree(
                str(PLUGIN_ROOT),
                str(staged_plugin),
                ignore=shutil.ignore_patterns(".git", "__pycache__", "*.pyc"),
            )
            klippy_plugins_dir = tmpdir / "klippy_plugins"
            klippy_plugins_dir.mkdir(parents=True, exist_ok=True)
            moonraker_components_dir = tmpdir / "moonraker_components"
            moonraker_components_dir.mkdir(parents=True, exist_ok=True)
            tmp_moonraker_conf = cfg_dir / "moonraker.conf"
            tmp_moonraker_conf.write_text("[server]\nhost: 0.0.0.0\n", encoding="utf-8")

            p = types.SimpleNamespace(
                tunneled=False,
                plugins=str(plugins_dir),
                klipper=str(KALICO_ROOT),
                config=str(cfg_dir),
                builtin=str(KALICO_EXTRAS_DIR),
                extras=str(klippy_plugins_dir),
                components=str(moonraker_components_dir),
                klipper_cfg=str(cfg_dir / "plugins"),
                moonraker_cfg=str(cfg_dir / "plugins" / "moonraker"),
                state=str(plugins_dir / "state.json"),
                data=str(plugins_dir / ".data"),
                run=str(plugins_dir / ".run"),
                logs=str(plugins_dir / ".logs"),
                mode="soc",
                model="Creator5",
                catalog=str(OC_CATALOG_JSON),
                catalog_cache=str(plugins_dir / ".catalog.json"),
            )

            recorded_links: Dict[str, str] = {}
            can_symlink = _os_supports_unprivileged_symlinks(tmpdir)

            if can_symlink:
                sync_problems = OC_PLUGIN.sync(p, klipper=True, moonraker=True)
            else:
                # Standard Windows without Developer Mode raises WinError 1314 on os.symlink;
                # shim `_link` / `_owned` so `oc_plugin.sync()` still runs every path & collision check.
                def _win_safe_owned(link: str, _p: Any) -> bool:
                    return os.path.normcase(link) in recorded_links

                def _win_safe_link(target: str, link: str, p_obj: Any) -> None:
                    if os.path.lexists(link) and not _win_safe_owned(link, p_obj):
                        raise OC_PLUGIN.PluginError(
                            f"{link} already exists and is not a plugin link"
                        )
                    os.makedirs(os.path.dirname(link), exist_ok=True)
                    shutil.copyfile(target, link)
                    recorded_links[os.path.normcase(link)] = target

                with mock.patch.object(
                    OC_PLUGIN, "_link", side_effect=_win_safe_link
                ), mock.patch.object(
                    OC_PLUGIN, "_owned", side_effect=_win_safe_owned
                ):
                    sync_problems = OC_PLUGIN.sync(p, klipper=True, moonraker=True)

            self.assertEqual(sync_problems, [])
            expected_afc_link = klippy_plugins_dir / "afc_qidi_box.py"
            expected_aht_link = klippy_plugins_dir / "qidi_aht20.py"
            expected_cfg_link = cfg_dir / "plugins" / "qidi-box.cfg"
            expected_menu_cfg = cfg_dir / "plugins" / "_oc-plugins.cfg"
            expected_keep_conf = (
                cfg_dir / "plugins" / "moonraker" / "00-oc-plugins.conf"
            )

            self.assertTrue(os.path.lexists(expected_afc_link))
            self.assertTrue(os.path.lexists(expected_aht_link))
            self.assertTrue(os.path.lexists(expected_cfg_link))
            self.assertTrue(expected_menu_cfg.is_file())
            self.assertTrue(expected_keep_conf.is_file())
            self.assertIn(
                "'id': 'qidi-box'",
                expected_menu_cfg.read_text(encoding="utf-8"),
            )
            if can_symlink:
                self.assertEqual(
                    Path(os.path.realpath(expected_afc_link)),
                    (staged_plugin / "klippy" / "afc_qidi_box.py").resolve(),
                )
                self.assertEqual(
                    Path(os.path.realpath(expected_cfg_link)),
                    (staged_plugin / "config" / "qidi_box.cfg").resolve(),
                )
            else:
                self.assertEqual(
                    Path(recorded_links[os.path.normcase(str(expected_afc_link))]).resolve(),
                    (staged_plugin / "klippy" / "afc_qidi_box.py").resolve(),
                )
                self.assertEqual(
                    Path(recorded_links[os.path.normcase(str(expected_cfg_link))]).resolve(),
                    (staged_plugin / "config" / "qidi_box.cfg").resolve(),
                )

    def test_c_real_opencreator_fs_config_merge_adr003_invariants(self) -> None:
        for cfg_path in (
            PRINTER_CREATOR5_CFG,
            PRINTER_AFC_STANDALONE_CFG,
            QIDI_BOX_CFG,
        ):
            self.assertTrue(cfg_path.is_file(), f"Missing config file {cfg_path}")

        def _new_parser() -> configparser.RawConfigParser:
            return configparser.RawConfigParser(
                strict=False, inline_comment_prefixes=("#", ";")
            )

        creator5_only = _new_parser()
        creator5_only.read(str(PRINTER_CREATOR5_CFG), encoding="utf-8")

        qidi_only = _new_parser()
        qidi_only.read(str(QIDI_BOX_CFG), encoding="utf-8")

        merged = _new_parser()
        read_files = merged.read(
            [
                str(PRINTER_CREATOR5_CFG),
                str(PRINTER_AFC_STANDALONE_CFG),
                str(QIDI_BOX_CFG),
            ],
            encoding="utf-8",
        )
        self.assertEqual(len(read_files), 3)

        # ADR-003 Point 1: Lowercase `[afc_qidi_box QidiBox_1]` + explicit lane fields + no UART current
        self.assertTrue(merged.has_section("afc_qidi_box QidiBox_1"))
        self.assertFalse(merged.has_section("AFC_qidi_box QidiBox_1"))
        qidi_sections = qidi_only.sections()
        self.assertLess(
            qidi_sections.index("qidi_aht20"),
            qidi_sections.index("temperature_sensor QidiBox_1_dryer_air"),
            "[qidi_aht20] must be loaded before [temperature_sensor QidiBox_1_dryer_air]",
        )

        expected_load_pins = [
            "!eheaterboard:PC13",
            "!eheaterboard:PC14",
            "!eheaterboard:PC3",
            "!eheaterboard:PA2",
        ]
        for idx, expected_pin in enumerate(expected_load_pins):
            lane_sec = f"AFC_stepper lane{idx + 1}"
            self.assertTrue(merged.has_section(lane_sec))
            self.assertEqual(merged.get(lane_sec, "unit"), f"QidiBox_1:{idx + 1}")
            self.assertEqual(merged.get(lane_sec, "hub"), "direct")
            self.assertEqual(merged.get(lane_sec, "extruder"), f"extruder{idx}")
            self.assertEqual(merged.get(lane_sec, "map"), f"T{idx}")
            self.assertEqual(merged.get(lane_sec, "prep"), f"!QidiBox_1:TRG{idx + 1}")
            self.assertEqual(merged.get(lane_sec, "load"), expected_pin)
            self.assertFalse(merged.has_option(lane_sec, "print_current"))
            self.assertFalse(merged.has_option(lane_sec, "run_current"))

        # ADR-003 Point 2: `[AFC_extruder extruder0..3]` preserve `pin_tool_start` AND add `tool_stn`
        self.assertFalse(
            merged.has_section("AFC_extruder extruder"),
            "Must NOT create [AFC_extruder extruder]; Creator 5 uses extruder0..3",
        )
        for idx, expected_pin in enumerate(expected_load_pins):
            ext_sec = f"AFC_extruder extruder{idx}"
            self.assertTrue(merged.has_section(ext_sec))
            self.assertEqual(merged.get(ext_sec, "pin_tool_start"), expected_pin)
            self.assertEqual(merged.get(ext_sec, "toolchanger_unit"), "Tools")
            self.assertEqual(merged.get(ext_sec, "map"), f"T{idx}")
            self.assertEqual(merged.getint(ext_sec, "tool_stn"), 70)
            self.assertEqual(merged.getint(ext_sec, "tool_stn_unload"), 100)
            self.assertEqual(merged.getint(ext_sec, "tool_load_speed"), 6)
            self.assertEqual(merged.getint(ext_sec, "tool_unload_speed"), 10)

        # ADR-003 Point 3: `[gcode_macro C5_PRINT_STOP]` 100% untouched; `CHANGE_TOOL`/`TOOL_LOAD` replaced
        self.assertFalse(
            qidi_only.has_section("gcode_macro C5_PRINT_STOP"),
            "qidi_box.cfg must NOT override [gcode_macro C5_PRINT_STOP]",
        )
        orig_stop_items = dict(creator5_only.items("gcode_macro C5_PRINT_STOP"))
        merged_stop_items = dict(merged.items("gcode_macro C5_PRINT_STOP"))
        self.assertEqual(merged_stop_items, orig_stop_items)
        self.assertIn("TURN_OFF_HEATERS", merged_stop_items["gcode"])
        self.assertIn("C5_TOOL_DOCK", merged_stop_items["gcode"])
        self.assertIn("M84", merged_stop_items["gcode"])

        change_tool_gcode = merged.get("gcode_macro CHANGE_TOOL", "gcode")
        self.assertEqual(
            merged.get("gcode_macro CHANGE_TOOL", "rename_existing"),
            "_AFC_CHANGE_TOOL",
        )
        self.assertIn("printer['AFC_stepper ' ~ lane]", change_tool_gcode)
        self.assertNotIn("AFC_lane", change_tool_gcode)
        self.assertIn("_QIDIBOX_AUTOLOAD LANE={lane}", change_tool_gcode)
        self.assertIn("C5_LOAD_FILAMENT", change_tool_gcode)

        tool_load_gcode = merged.get("gcode_macro TOOL_LOAD", "gcode")
        self.assertEqual(
            merged.get("gcode_macro TOOL_LOAD", "rename_existing"),
            "_AFC_TOOL_LOAD",
        )
        self.assertIn("AFC_SET_SPOOL_TEMP", tool_load_gcode)
        self.assertIn("_AFC_TOOL_LOAD {rawparams}", tool_load_gcode)
        self.assertIn("C5_LOAD_FILAMENT", tool_load_gcode)

        # ADR-003 Point 4 & Hardware Safety: named PID profile `calibrated`, min_temp >= 5, shutdown_speed: 0
        self.assertEqual(
            merged.get("afc_qidi_box QidiBox_1", "dryer_pid_profile"),
            "calibrated",
        )
        self.assertLessEqual(
            merged.getfloat("afc_qidi_box QidiBox_1", "dryer_max_temp"), 65.0
        )
        self.assertIn(
            "PROFILE=calibrated",
            merged.get("gcode_macro QIDIBOX_DRYER_PID_CALIBRATE", "gcode"),
        )
        for temp_sec in (
            "temperature_sensor QidiBox_1",
            "temperature_sensor QidiBox_1_dryer_air",
            "heater_generic QidiBox_1_dryer",
            "temperature_sensor QidiBox_1_heater_a",
            "temperature_sensor QidiBox_1_heater_b",
        ):
            self.assertGreaterEqual(
                merged.getfloat(temp_sec, "min_temp"),
                5.0,
                f"{temp_sec} must enforce min_temp >= 5",
            )
        for fan_sec in (
            "heater_fan QidiBox_1_dryer_fan_a",
            "heater_fan QidiBox_1_dryer_fan_b",
            "controller_fan QidiBox_1_board_fan",
        ):
            self.assertEqual(
                merged.getfloat(fan_sec, "shutdown_speed"),
                0.0,
                f"{fan_sec} must set shutdown_speed: 0 against USB brown-out",
            )


if __name__ == "__main__":
    unittest.main()
