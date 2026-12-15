"""Kalico / AFC unit driver for the Qidi Box v1 on FlashForge Creator 5 (Direct Mode).

Implements `afcQidiBox(afcUnit)` for `[afc_qidi_box <name>]` per `docs/PLUGIN-BLUEPRINT.md`:
- WP2: Config parsing (all WP2 + WP3 options), non-critical MCU offline guard,
  `klippy:mcu_identify` endstop binding fix (ADR-003 Trap 1a), direct-mode
  `unit_load_lane` / `unit_unload_lane` / `finish_unload` (`sensor_to_gears` +
  synced catch with `update_current=False`), spool lifecycle (`system_Test`,
  `prep_load`, `prep_post_load`, `eject_lane`), and discrete white/red slot LEDs.
- WP3: Dryer G-codes (`AFC_QIDIBOX_DRY`, `AFC_QIDIBOX_DRY_STOP`) with NTC sensor
  plausibility checks, print-safe unloaded spool rotation (`ROTATE=1`),
  `PROFILE=calibrated` PID autoload in `handle_ready` (ADR-003 Trap 4), and
  fail-safe Python wrapping of `C5_PRINT_STOP` + `klippy:shutdown` (ADR-003 Trap 3).
"""

from __future__ import annotations

import logging
import math
from typing import TYPE_CHECKING, Any, Dict, List, Optional, Tuple

try:
    from klippy.configfile import error as config_error
except ImportError:
    from configfile import error as config_error  # type: ignore[no-redef]

try:
    from extras.AFC_lane import (
        AFCHomingPoints,
        AFCLaneState,
        AssistActive,
        MoveDirection,
        SpeedMode,
    )
    from extras.AFC_unit import afcUnit
except ImportError:
    from klippy.extras.AFC_lane import (  # type: ignore[no-redef]
        AFCHomingPoints,
        AFCLaneState,
        AssistActive,
        MoveDirection,
        SpeedMode,
    )
    from klippy.extras.AFC_unit import afcUnit  # type: ignore[no-redef]

if TYPE_CHECKING:
    from configfile import ConfigWrapper
    from extras.AFC_extruder import AFCExtruder
    from extras.AFC_lane import AFCLane
    from extras.AFC_utils import AFCGcmd

PIN_MIN_TIME = 0.100
SLOTS_PER_UNIT = 4
PARK_MAX_TRIES = 5

DRYER_MIN_TEMP = 20.0
DRYER_HARD_MAX_TEMP = 65.0
DRYER_MAX_DURATION_MIN = 1440.0
NTC_MIN_VALID_TEMP = 5.0
NTC_MAX_VALID_TEMP = 125.0


class _MinimalGcmdParams:
    """Fallback parameter carrier if `gcode.create_gcode_command` is unavailable."""

    def __init__(self, params: Dict[str, str], commandline: str = "") -> None:
        self._params = dict(params)
        self._commandline = commandline

    def get(self, name: str, default: Any = None) -> Any:
        return self._params.get(name, default)

    def get_int(
        self,
        name: str,
        default: Any = None,
        minval: Optional[int] = None,
        maxval: Optional[int] = None,
    ) -> Any:
        val = self._params.get(name, None)
        if val is None:
            return default
        ival = int(val)
        if minval is not None and ival < minval:
            raise ValueError(f"{name} < {minval}")
        if maxval is not None and ival > maxval:
            raise ValueError(f"{name} > {maxval}")
        return ival

    def get_float(
        self,
        name: str,
        default: Any = None,
        minval: Optional[float] = None,
        maxval: Optional[float] = None,
    ) -> Any:
        val = self._params.get(name, None)
        if val is None:
            return default
        fval = float(val)
        if minval is not None and fval < minval:
            raise ValueError(f"{name} < {minval}")
        if maxval is not None and fval > maxval:
            raise ValueError(f"{name} > {maxval}")
        return fval

    def get_commandline(self) -> str:
        return self._commandline


class afcQidiBox(afcUnit):
    """AFC unit driver for the Qidi Box v1 running in 4-tube Direct Mode."""

    def __init__(self, config: ConfigWrapper) -> None:
        super().__init__(config)

        self.type = "QidiBox"

        # UI alias: AFC.get_status()['units'] reports "<type> <name>" and the
        # Fluidd/Mainsail AFC panel resolves the unit object as "AFC_<type> <name>".
        # Our section is lowercase ([afc_qidi_box ...], oc_plugin MODULE_RE), so
        # without this alias the panel shows the unit header but no lanes.
        alias = f"AFC_{self.type} {self.name}"
        if self.printer.lookup_object(alias, None) is None:
            self.printer.add_object(alias, self)

        self.stepperless_drive = False
        self.logo = "<span class=success--text>QidiBox Ready\n</span>"
        self.logo_error = "<span class=error--text>QidiBox Not Ready\n</span>"

        # Non-critical MCU reference for offline detection
        self.mcu_name: str = config.get("mcu", self.name)
        self._mcu_obj: Any = None

        # Direct-mode and movement parameters
        self.max_short_moves: int = config.getint("max_short_moves", 80, minval=1)
        self.sensor_to_gears: float = config.getfloat(
            "sensor_to_gears", 680.0, minval=0.0
        )
        self.sensor_to_gears_speed: float = config.getfloat(
            "sensor_to_gears_speed", 60.0, above=0.0
        )
        self.sensor_to_gears_catch: float = config.getfloat(
            "sensor_to_gears_catch", 150.0, minval=0.0
        )
        self.sync_during_print: bool = config.getboolean("sync_during_print", False)
        self.park_at_load_sensor: bool = config.getboolean(
            "park_at_load_sensor", True
        )
        self.eject_extra_dist: float = config.getfloat(
            "eject_extra_dist", 50.0, minval=0.0
        )
        # Fast PTFE feed between Box prep sensor and C5 load sensor (lane.dist_hub):
        # - fast phase: single SpeedMode.LONG move over `dist_hub - prep_load_margin`
        #   (or chunked if `fast_move_chunk > 0`)
        # - fine phase: SpeedMode.SHORT pulses for at most `load_search_dist` mm
        self.prep_load_margin: float = config.getfloat(
            "prep_load_margin", 50.0, minval=0.0
        )
        self.load_search_dist: float = config.getfloat(
            "load_search_dist", 200.0, above=0.0
        )
        self.fast_move_chunk: float = config.getfloat(
            "fast_move_chunk", 0.0, minval=0.0
        )

        # Dryer and spool-rotation parameters (parsed now so Kalico ConfigWrapper
        # validates every option in [afc_qidi_box ...]; commands follow in WP3)
        self.dryer_heater_name: Optional[str] = config.get("dryer_heater", None)
        self.dryer_humidity_sensor: Optional[str] = config.get(
            "dryer_humidity_sensor", None
        )
        self.dryer_max_temp: float = config.getfloat(
            "dryer_max_temp", 65.0, minval=20.0, maxval=70.0
        )
        self.dryer_default_temp: float = config.getfloat(
            "dryer_default_temp", 50.0, minval=20.0, maxval=self.dryer_max_temp
        )
        self.dryer_default_duration: int = config.getint(
            "dryer_default_duration", 240, minval=1, maxval=1440
        )
        self.dryer_pid_profile: str = config.get("dryer_pid_profile", "calibrated")
        self.dry_rotate_length: float = config.getfloat(
            "dry_rotate_length", 50.0, minval=5.0
        )
        self.dry_rotate_speed: float = config.getfloat(
            "dry_rotate_speed", 40.0, above=0.0
        )
        self.dry_rotate_interval: float = config.getfloat(
            "dry_rotate_interval", 300.0, minval=30.0
        )
        self.dryer_ntc_sensors: Tuple[str, ...] = tuple(
            config.getlist("dryer_ntc_sensors", ())
        )

        # WP3 runtime state (pure reactor timers/callbacks; no threads/daemons)
        self._dryer_timer: Any = None
        self._rotate_timer: Any = None
        self._dryer_active: bool = False
        self._dryer_target_temp: float = 0.0
        self._rotate_active: bool = False
        self._rotation_in_progress: bool = False
        self._dryer_end_time: Optional[float] = None
        self._c5_print_stop_wrapped: bool = False
        self._dryer_cmds_registered: bool = False

        # Discrete red/white slot LEDs (slots 1..4)
        self._slot_led_pins: Dict[int, Dict[str, Any]] = {}
        self._led_min_time: Dict[Tuple[int, str], float] = {}
        self._led_last_value: Dict[Tuple[int, str], float] = {}
        self._init_slot_leds(config)
        self._register_dryer_commands()

        # ADR-003 Trap 1a: bind AFC_stepper endstops during klippy:mcu_identify
        # because AFCLane._get_steppers() only searches sections starting with "AFC_".
        self.printer.register_event_handler(
            "klippy:mcu_identify", self._handle_mcu_identify
        )
        self.printer.register_event_handler("klippy:shutdown", self._handle_shutdown)

    # ------------------------------------------------------------------
    # Initialization & MCU connection helpers
    # ------------------------------------------------------------------

    def _init_slot_leds(self, config: ConfigWrapper) -> None:
        """Read and configure optional discrete white/red digital_out LED pins."""
        ppins = None
        for slot in range(1, SLOTS_PER_UNIT + 1):
            white_pin = config.get(f"slot_{slot}_led_white", None)
            red_pin = config.get(f"slot_{slot}_led_red", None)
            if white_pin is None and red_pin is None:
                continue
            if ppins is None:
                ppins = self.printer.lookup_object("pins")
            slot_pins: Dict[str, Any] = {}
            for color, pin_desc in (("white", white_pin), ("red", red_pin)):
                if not pin_desc:
                    continue
                mcu_pin = ppins.setup_pin("digital_out", pin_desc)
                mcu_pin.setup_max_duration(0.0)
                mcu_pin.setup_start_value(0.0, 0.0)
                slot_pins[color] = mcu_pin
            if slot_pins:
                self._slot_led_pins[slot] = slot_pins

    def _resolve_mcu(self) -> Any:
        """Resolve the Klipper MCU object referenced by `self.mcu_name`."""
        if self._mcu_obj is not None:
            return self._mcu_obj

        candidates = []
        if self.mcu_name:
            if self.mcu_name == "mcu" or self.mcu_name.startswith("mcu "):
                candidates.append(self.mcu_name)
            else:
                candidates.append(f"mcu {self.mcu_name}")
                candidates.append(self.mcu_name)

        for obj_name in candidates:
            mcu_obj = self.printer.lookup_object(obj_name, None)
            if mcu_obj is not None:
                self._mcu_obj = mcu_obj
                return self._mcu_obj

        # Fallback: derive MCU handle from any configured slot LED pin
        for slot_pins in self._slot_led_pins.values():
            for mcu_pin in slot_pins.values():
                if hasattr(mcu_pin, "get_mcu"):
                    self._mcu_obj = mcu_pin.get_mcu()
                    return self._mcu_obj
        return None

    def _is_mcu_online(self) -> bool:
        """Return True when the Qidi Box MCU is connected and ready for commands."""
        mcu_obj = self._resolve_mcu()
        if mcu_obj is None:
            return False
        if getattr(mcu_obj, "non_critical_disconnected", False):
            return False
        if getattr(mcu_obj, "_reconnecting", False):
            return False
        return True

    def _reset_led_cache(self) -> None:
        """Clear cached LED pin states/timestamps (e.g., on disconnect/reconnect)."""
        self._led_min_time.clear()
        self._led_last_value.clear()

    def _handle_mcu_identify(self) -> None:
        """Bind endstops of all [AFC_stepper] lanes belonging to this unit.

        Workaround for ADR-003 Trap 1a: `AFCLane._get_steppers()` searches
        config sections case-sensitively with `s.startswith("AFC_")` and skips
        `[afc_qidi_box ...]`. Running inside `klippy:mcu_identify` guarantees
        endstop steppers are attached before `MCU._build_config()` completes.
        """
        for _, lane in self.printer.lookup_objects("AFC_stepper"):
            if getattr(lane, "unit", None) != self.name:
                continue

            if getattr(lane, "unit_obj", None) is None:
                lane.unit_obj = self

            extruder_stepper = getattr(lane, "extruder_stepper", None)
            stepper = getattr(extruder_stepper, "stepper", None)
            if stepper is None:
                continue

            if not hasattr(lane, "_endstops") or lane._endstops is None:
                lane._endstops = {}

            endstops = getattr(lane, "endstops", None) or {}
            for es in endstops.values():
                endstop_name = es.get("endstop_name", "")
                endstop = es.get("endstop")
                if endstop is None or not endstop_name:
                    continue
                if AFCHomingPoints.SELECTOR in endstop_name:
                    continue

                if hasattr(endstop, "get_steppers"):
                    if stepper not in endstop.get_steppers():
                        endstop.add_stepper(stepper)
                elif endstop_name not in lane._endstops:
                    endstop.add_stepper(stepper)

                lane._endstops[endstop_name] = (endstop, endstop_name)

    def handle_connect(self) -> None:
        """Register unit with AFC and subscribe to non-critical MCU events."""
        super().handle_connect()
        self._register_dryer_commands()
        mcu_obj = self._resolve_mcu()
        if mcu_obj is not None:
            if hasattr(mcu_obj, "get_non_critical_disconnect_event_name"):
                self.printer.register_event_handler(
                    mcu_obj.get_non_critical_disconnect_event_name(),
                    self._handle_mcu_disconnect,
                )
            if hasattr(mcu_obj, "get_non_critical_reconnect_event_name"):
                self.printer.register_event_handler(
                    mcu_obj.get_non_critical_reconnect_event_name(),
                    self._handle_mcu_reconnect,
                )

    def handle_ready(self) -> None:
        """Sort lanes, autoload calibrated dryer PID profile, and wrap C5_PRINT_STOP."""
        super().handle_ready()
        self._autoload_dryer_pid_profile()
        self._wrap_c5_print_stop()

    def _handle_mcu_disconnect(self) -> None:
        self._stop_dryer_safe()
        self._reset_led_cache()
        self.logger.warning(f"Qidi Box MCU '{self.mcu_name}' disconnected.")

    def _handle_mcu_reconnect(self) -> None:
        self._reset_led_cache()
        self.logger.info(f"Qidi Box MCU '{self.mcu_name}' reconnected.")

    def _handle_shutdown(self) -> None:
        """Stop dryer/rotation timers immediately and clear LED cache on shutdown."""
        self._stop_dryer_safe()
        self._reset_led_cache()

    def get_status(self, eventtime: Optional[float] = None) -> Dict[str, Any]:
        ts = self.reactor.monotonic() if eventtime is None else eventtime
        status = super().get_status(eventtime)
        status["type"] = self.type
        status["mcu_online"] = self._is_mcu_online()
        status["dryer_active"] = bool(self._dryer_active)
        status["dryer_target_temp"] = (
            round(self._dryer_target_temp, 1) if self._dryer_active else 0.0
        )
        if self._dryer_active and self._dryer_end_time is not None:
            remaining_min = max(0.0, (self._dryer_end_time - ts) / 60.0)
            status["dryer_remaining_min"] = round(remaining_min, 1)
        else:
            status["dryer_remaining_min"] = 0.0
        status["dryer_rotate_active"] = bool(
            self._dryer_active and self._rotate_active
        )
        status["humidity"] = self._read_dryer_humidity(ts)
        return status

    # ------------------------------------------------------------------
    # WP3: Dryer G-codes, Spool Rotation, PID Autoload & C5_PRINT_STOP Hook
    # ------------------------------------------------------------------

    cmd_AFC_QIDIBOX_DRY_help = (
        "Start Qidi Box filament dryer: "
        "AFC_QIDIBOX_DRY UNIT=<name> [TEMP=50] [DURATION=240] [ROTATE=0|1]"
    )
    cmd_AFC_QIDIBOX_DRY_STOP_help = (
        "Stop Qidi Box filament dryer and spool rotation: "
        "AFC_QIDIBOX_DRY_STOP UNIT=<name>"
    )

    def _register_dryer_commands(self) -> None:
        """Register muxed dryer G-code commands once for `UNIT=<self.name>`."""
        if self._dryer_cmds_registered:
            return
        if not hasattr(self.gcode, "register_mux_command"):
            return
        self.gcode.register_mux_command(
            "AFC_QIDIBOX_DRY",
            "UNIT",
            self.name,
            self.cmd_AFC_QIDIBOX_DRY,
            desc=self.cmd_AFC_QIDIBOX_DRY_help,
        )
        self.gcode.register_mux_command(
            "AFC_QIDIBOX_DRY_STOP",
            "UNIT",
            self.name,
            self.cmd_AFC_QIDIBOX_DRY_STOP,
            desc=self.cmd_AFC_QIDIBOX_DRY_STOP_help,
        )
        if hasattr(self.gcode, "register_command") and (
            "QIDIBOX_MANUAL_EJECT"
            not in getattr(self.gcode, "ready_gcode_handlers", {})
        ):
            self.gcode.register_command(
                "QIDIBOX_MANUAL_EJECT",
                self.cmd_QIDIBOX_MANUAL_EJECT,
                desc=self.cmd_QIDIBOX_MANUAL_EJECT_help,
            )
        self._dryer_cmds_registered = True

    def _iter_unit_lanes(self) -> List[AFCLane]:
        """Return all lanes belonging to this unit without duplicates."""
        seen: Dict[str, AFCLane] = {}
        for lane_name, lane in self.lanes.items():
            seen[lane_name] = lane
        for _, lane in self.printer.lookup_objects("AFC_stepper"):
            if getattr(lane, "unit", None) == self.name:
                lane_name = getattr(lane, "name", "")
                if lane_name and lane_name not in seen:
                    seen[lane_name] = lane
        return list(seen.values())

    def _lookup_dryer_heater(self) -> Tuple[Any, Any]:
        """Return `(pheaters, heater)` for `self.dryer_heater_name` or `(None, None)`."""
        if not self.dryer_heater_name:
            return None, None
        pheaters = self.printer.lookup_object("heaters", None)
        if pheaters is None or not hasattr(pheaters, "lookup_heater"):
            return pheaters, None
        try:
            heater = pheaters.lookup_heater(self.dryer_heater_name)
        except Exception:
            return pheaters, None
        return pheaters, heater

    def _set_dryer_heater_temp(self, temp: float) -> None:
        """Set dryer heater target via Kalico `pheaters.set_temperature` with safe fallback."""
        pheaters, heater = self._lookup_dryer_heater()
        if heater is None:
            return
        is_shutdown = (
            hasattr(self.printer, "is_shutdown") and self.printer.is_shutdown()
        )
        if (
            pheaters is not None
            and hasattr(pheaters, "set_temperature")
            and not is_shutdown
        ):
            try:
                pheaters.set_temperature(heater, temp, wait=False)
                return
            except Exception as exc:
                logging.debug(
                    "QidiBox %s: pheaters.set_temperature(%.1f) fallback to heater.set_temp: %s",
                    self.name,
                    temp,
                    exc,
                )
        if hasattr(heater, "set_temp"):
            heater.set_temp(temp)

    def _stop_dryer_safe(self) -> None:
        """Immediately disarm dryer/rotation timers and force dryer target temp to 0.0 C."""
        self._dryer_active = False
        self._rotate_active = False
        self._dryer_target_temp = 0.0
        self._dryer_end_time = None

        never = getattr(self.reactor, "NEVER", 9999999999999999.0)
        if self._dryer_timer is not None and hasattr(self.reactor, "update_timer"):
            try:
                self.reactor.update_timer(self._dryer_timer, never)
            except Exception as exc:
                logging.debug(
                    "QidiBox %s: failed to disarm dryer timer: %s", self.name, exc
                )
        if self._rotate_timer is not None and hasattr(self.reactor, "update_timer"):
            try:
                self.reactor.update_timer(self._rotate_timer, never)
            except Exception as exc:
                logging.debug(
                    "QidiBox %s: failed to disarm rotate timer: %s", self.name, exc
                )

        try:
            self._set_dryer_heater_temp(0.0)
        except Exception as exc:
            logging.debug(
                "QidiBox %s: error forcing dryer heater to 0.0 C: %s",
                self.name,
                exc,
            )

    def _read_dryer_humidity(self, eventtime: float) -> Optional[float]:
        """Read relative humidity from `self.dryer_humidity_sensor` if available."""
        if not self.dryer_humidity_sensor:
            return None
        candidates = [self.dryer_humidity_sensor]
        if " " in self.dryer_humidity_sensor:
            short_name = self.dryer_humidity_sensor.split(None, 1)[1]
            for alt_prefix in ("qidi_aht20", "aht10"):
                alt_name = f"{alt_prefix} {short_name}"
                if alt_name not in candidates:
                    candidates.append(alt_name)
        for obj_name in candidates:
            sensor_obj = self.printer.lookup_object(obj_name, None)
            if sensor_obj is None or not hasattr(sensor_obj, "get_status"):
                continue
            try:
                st = sensor_obj.get_status(eventtime)
            except Exception:
                continue
            if isinstance(st, dict):
                hum = st.get("humidity")
                if isinstance(hum, (int, float)) and not isinstance(hum, bool):
                    return round(float(hum), 2)
        return None

    def _validate_dryer_ntc_sensors(self, eventtime: float, gcmd: Any) -> None:
        """Verify all configured heater NTC monitors exist and report 5.0..125.0 C."""
        for sensor_name in self.dryer_ntc_sensors:
            sensor_obj = self.printer.lookup_object(sensor_name, None)
            if sensor_obj is None or not hasattr(sensor_obj, "get_status"):
                self._stop_dryer_safe()
                raise gcmd.error(
                    f"Cannot start {self.name} dryer: NTC safety sensor "
                    f"'{sensor_name}' is missing."
                )
            try:
                st = sensor_obj.get_status(eventtime)
            except Exception as exc:
                self._stop_dryer_safe()
                raise gcmd.error(
                    f"Cannot start {self.name} dryer: failed to read NTC sensor "
                    f"'{sensor_name}': {exc}"
                )
            temp_val = st.get("temperature") if isinstance(st, dict) else None
            if (
                temp_val is None
                or isinstance(temp_val, bool)
                or not isinstance(temp_val, (int, float))
                or math.isnan(float(temp_val))
                or float(temp_val) < NTC_MIN_VALID_TEMP
                or float(temp_val) > NTC_MAX_VALID_TEMP
            ):
                self._stop_dryer_safe()
                raise gcmd.error(
                    f"Cannot start {self.name} dryer: NTC sensor '{sensor_name}' "
                    f"temperature {temp_val!r} C is outside safe range "
                    f"[{NTC_MIN_VALID_TEMP:.1f}, {NTC_MAX_VALID_TEMP:.1f}] C."
                )

    def cmd_AFC_QIDIBOX_DRY(self, gcmd: Any) -> None:
        """Start filament drying with safety pre-checks, timeout timer, and optional spool rotation."""
        if not self._is_mcu_online():
            self._stop_dryer_safe()
            raise gcmd.error(
                f"Cannot start {self.name} dryer: Qidi Box MCU '{self.mcu_name}' is offline."
            )

        if not self.dryer_heater_name:
            self._stop_dryer_safe()
            raise gcmd.error(
                f"Cannot start {self.name} dryer: no 'dryer_heater' configured."
            )

        pheaters, heater = self._lookup_dryer_heater()
        if pheaters is None or heater is None:
            self._stop_dryer_safe()
            raise gcmd.error(
                f"Cannot start {self.name} dryer: heater '{self.dryer_heater_name}' not found."
            )

        temp = gcmd.get_float("TEMP", self.dryer_default_temp)
        duration = gcmd.get_float("DURATION", float(self.dryer_default_duration))
        rotate_int = gcmd.get_int("ROTATE", 0)

        effective_max_temp = min(self.dryer_max_temp, DRYER_HARD_MAX_TEMP)
        if temp < DRYER_MIN_TEMP or temp > effective_max_temp:
            self._stop_dryer_safe()
            raise gcmd.error(
                f"Invalid TEMP={temp:.1f} C for {self.name} dryer: must be between "
                f"{DRYER_MIN_TEMP:.1f} C and {effective_max_temp:.1f} C."
            )

        if duration <= 0.0 or duration > DRYER_MAX_DURATION_MIN:
            self._stop_dryer_safe()
            raise gcmd.error(
                f"Invalid DURATION={duration} min for {self.name} dryer: must be "
                f"between 1 and {int(DRYER_MAX_DURATION_MIN)} minutes."
            )

        if rotate_int not in (0, 1):
            self._stop_dryer_safe()
            raise gcmd.error(
                f"Invalid ROTATE={rotate_int} for {self.name} dryer: must be 0 or 1."
            )

        now = self.reactor.monotonic()
        self._validate_dryer_ntc_sensors(now, gcmd)

        # Activate dryer heater and schedule automatic shutoff timer
        self._set_dryer_heater_temp(float(temp))
        self._dryer_active = True
        self._dryer_target_temp = float(temp)
        self._dryer_end_time = now + (float(duration) * 60.0)
        self._rotate_active = bool(rotate_int == 1)

        never = getattr(self.reactor, "NEVER", 9999999999999999.0)
        if self._dryer_timer is None:
            self._dryer_timer = self.reactor.register_timer(
                self._dryer_timeout_event, never
            )
        self.reactor.update_timer(self._dryer_timer, self._dryer_end_time)

        if self._rotate_active:
            if self._rotate_timer is None:
                self._rotate_timer = self.reactor.register_timer(
                    self._rotate_timer_event, never
                )
            self.reactor.update_timer(
                self._rotate_timer, now + self.dry_rotate_interval
            )
        elif self._rotate_timer is not None:
            self.reactor.update_timer(self._rotate_timer, never)

        msg = (
            f"QidiBox {self.name}: dryer started at {temp:.1f} C for "
            f"{duration:.0f} min (ROTATE={rotate_int})."
        )
        if hasattr(gcmd, "respond_info"):
            gcmd.respond_info(msg)
        else:
            self.logger.info(msg)

    def cmd_AFC_QIDIBOX_DRY_STOP(self, gcmd: Any) -> None:
        """Stop filament drying, disarm timers, and set target temperature to 0.0 C."""
        self._stop_dryer_safe()
        msg = f"QidiBox {self.name}: dryer stopped."
        if hasattr(gcmd, "respond_info"):
            gcmd.respond_info(msg)
        else:
            self.logger.info(msg)

    def _dryer_timeout_event(self, eventtime: float) -> float:
        """Reactor timer callback firing once `DURATION` minutes have elapsed."""
        self._stop_dryer_safe()
        self.logger.info(
            f"QidiBox {self.name}: dryer duration elapsed, heater turned off."
        )
        return getattr(self.reactor, "NEVER", 9999999999999999.0)

    def _is_printing_active(self, eventtime: Optional[float] = None) -> bool:
        """Return True whenever a print is active so rotation never touches toolhead."""
        if self.afc is not None and hasattr(self.afc, "function"):
            try:
                if self.afc.function.in_print():
                    return True
            except Exception:
                pass
        print_stats = self.printer.lookup_object("print_stats", None)
        if print_stats is not None:
            ps_state = getattr(print_stats, "state", None)
            if ps_state is None and hasattr(print_stats, "get_status"):
                ts = self.reactor.monotonic() if eventtime is None else eventtime
                try:
                    ps_state = print_stats.get_status(ts).get("state")
                except Exception:
                    ps_state = None
            if ps_state == "printing":
                return True
        return False

    def _rotate_timer_event(self, eventtime: float) -> float:
        """Non-blocking reactor timer tick that delegates motion to `register_callback`."""
        never = getattr(self.reactor, "NEVER", 9999999999999999.0)
        if (
            not self._dryer_active
            or not self._rotate_active
            or not self._is_mcu_online()
        ):
            return never
        if self._dryer_end_time is not None and eventtime >= self._dryer_end_time:
            return never

        # Completely skip rotation tick while printing or while another command holds gcode lock
        if self._is_printing_active(eventtime) or self._rotation_in_progress:
            return eventtime + self.dry_rotate_interval

        mutex = (
            self.gcode.get_mutex() if hasattr(self.gcode, "get_mutex") else None
        )
        if mutex is not None and hasattr(mutex, "test") and mutex.test():
            return eventtime + self.dry_rotate_interval

        self.reactor.register_callback(self._execute_dry_rotation_callback)
        return eventtime + self.dry_rotate_interval

    def _execute_dry_rotation_callback(self, eventtime: float) -> None:
        """Execute unloaded spool rotation inside a pause-safe reactor callback greenlet."""
        if (
            not self._dryer_active
            or not self._rotate_active
            or not self._is_mcu_online()
            or self._rotation_in_progress
            or self._is_printing_active(eventtime)
        ):
            return

        mutex = (
            self.gcode.get_mutex() if hasattr(self.gcode, "get_mutex") else None
        )
        if mutex is not None and hasattr(mutex, "test") and mutex.test():
            return

        def _rotate_free_lanes() -> None:
            self._rotation_in_progress = True
            try:
                for lane in self._iter_unit_lanes():
                    if (
                        not self._dryer_active
                        or not self._rotate_active
                        or not self._is_mcu_online()
                        or self._is_printing_active(self.reactor.monotonic())
                    ):
                        break
                    # Only rotate completely free/unloaded lanes
                    if (
                        lane.prep_state
                        or lane.raw_load_state
                        or lane.tool_loaded
                    ):
                        continue
                    try:
                        lane.move(
                            -self.dry_rotate_length,
                            self.dry_rotate_speed,
                            lane.long_moves_accel,
                            gcmd="dryer_rotate",
                        )
                    except Exception as exc:
                        logging.warning(
                            "QidiBox %s: dry spool rotation skipped/failed on %s: %s",
                            self.name,
                            getattr(lane, "name", "?"),
                            exc,
                        )
                    finally:
                        self._safe_disable_lane(lane)
            finally:
                self._rotation_in_progress = False

        if mutex is not None and hasattr(mutex, "__enter__"):
            with mutex:
                _rotate_free_lanes()
        else:
            _rotate_free_lanes()

    def _autoload_dryer_pid_profile(self) -> None:
        """ADR-003 Trap 4: autoload saved named PID profile (default 'calibrated') on ready."""
        if not self.dryer_heater_name or not self.dryer_pid_profile:
            return
        _, heater = self._lookup_dryer_heater()
        if heater is None:
            return

        pmgr = getattr(heater, "pmgr", None)
        profiles = getattr(pmgr, "profiles", None)
        if (
            pmgr is None
            or not isinstance(profiles, dict)
            or self.dryer_pid_profile not in profiles
        ):
            return

        cmd_line = (
            f"PID_PROFILE HEATER={self.dryer_heater_name} "
            f"LOAD={self.dryer_pid_profile} VERBOSE=none"
        )
        params = {
            "HEATER": self.dryer_heater_name,
            "LOAD": self.dryer_pid_profile,
            "VERBOSE": "none",
        }
        try:
            if hasattr(self.gcode, "create_gcode_command"):
                gcmd = self.gcode.create_gcode_command(
                    "PID_PROFILE", cmd_line, params
                )
            else:
                gcmd = _MinimalGcmdParams(params, cmd_line)
            pmgr.load_profile(self.dryer_pid_profile, gcmd, False)
            self.logger.info(
                f"QidiBox {self.name}: loaded PID profile '{self.dryer_pid_profile}' "
                f"for dryer heater '{self.dryer_heater_name}'."
            )
        except Exception as exc:
            logging.warning(
                "QidiBox %s: failed to autoload PID profile '%s' for '%s': %s",
                self.name,
                self.dryer_pid_profile,
                self.dryer_heater_name,
                exc,
            )

    def _wrap_c5_print_stop(self) -> None:
        """ADR-003 Trap 3: fail-safe, idempotent Python wrapper around `C5_PRINT_STOP`."""
        if self._c5_print_stop_wrapped:
            return
        if not hasattr(self.gcode, "register_command"):
            return

        prev_desc = None
        if hasattr(self.gcode, "gcode_help") and isinstance(
            self.gcode.gcode_help, dict
        ):
            prev_desc = self.gcode.gcode_help.get("C5_PRINT_STOP")

        prev_cmd = self.gcode.register_command("C5_PRINT_STOP", None)
        if prev_cmd is None:
            return

        def _wrapped_c5_print_stop(gcmd: Any) -> Any:
            try:
                try:
                    self._stop_dryer_safe()
                except Exception as exc:
                    logging.exception(
                        "QidiBox %s: error stopping dryer during C5_PRINT_STOP: %s",
                        self.name,
                        exc,
                    )
                if self._is_mcu_online():
                    for lane in self._iter_unit_lanes():
                        try:
                            lane.unsync_to_extruder(
                                update_current=False, gcmd=gcmd
                            )
                        except Exception as exc:
                            logging.debug(
                                "QidiBox %s: unsync error during C5_PRINT_STOP on %s: %s",
                                self.name,
                                getattr(lane, "name", "?"),
                                exc,
                            )
                        try:
                            lane.do_enable(False)
                        except Exception as exc:
                            logging.debug(
                                "QidiBox %s: disable error during C5_PRINT_STOP on %s: %s",
                                self.name,
                                getattr(lane, "name", "?"),
                                exc,
                            )
            except Exception as exc:
                logging.exception(
                    "QidiBox %s: unexpected error in C5_PRINT_STOP wrapper: %s",
                    self.name,
                    exc,
                )
            return prev_cmd(gcmd)

        self.gcode.register_command(
            "C5_PRINT_STOP", _wrapped_c5_print_stop, desc=prev_desc
        )
        self._c5_print_stop_wrapped = True

    # ------------------------------------------------------------------
    # Safe motor & failure helpers
    # ------------------------------------------------------------------

    def _safe_disable_lane(self, lane: AFCLane) -> None:
        """Disable a lane stepper without raising if the box MCU is offline."""
        try:
            lane.do_enable(False)
        except Exception as exc:
            logging.debug(
                "QidiBox %s: do_enable(False) skipped for %s: %s",
                self.name,
                getattr(lane, "name", "?"),
                exc,
            )

    def _safe_unsync_lane(
        self, lane: AFCLane, gcmd: Optional[AFCGcmd] = None
    ) -> None:
        """Unsync a lane from the extruder without touching TMC current."""
        try:
            lane.unsync_to_extruder(update_current=False, gcmd=gcmd)
        except Exception as exc:
            logging.debug(
                "QidiBox %s: unsync_to_extruder skipped for %s: %s",
                self.name,
                getattr(lane, "name", "?"),
                exc,
            )

    # ------------------------------------------------------------------
    # PTFE feed helpers (Box prep sensor <-> Creator 5 load sensor)
    # ------------------------------------------------------------------

    def _fast_chunk_len(self, total: float) -> float:
        """Step size for the fast phase (`0` means one continuous move over `total`)."""
        if self.fast_move_chunk <= 0.0:
            return max(total, 1.0)
        chunk = self.fast_move_chunk
        if self.sensor_to_gears_catch > 0.0:
            chunk = min(chunk, self.sensor_to_gears_catch)
        return max(chunk, 1.0)

    def _feed_guard(self, lane: AFCLane) -> Optional[str]:
        """Return an error string if feeding must stop (MCU offline / prep lost)."""
        if not self._is_mcu_online():
            return (
                f"Qidi Box MCU '{self.mcu_name}' disconnected while feeding "
                f"{lane.name} to the load sensor."
            )
        if not lane.prep_state:
            return (
                f"Prep sensor lost filament while feeding {lane.name} "
                f"to the load sensor."
            )
        return None

    def _feed_to_load_sensor(
        self, lane: AFCLane, gcmd: AFCGcmd
    ) -> Tuple[bool, float, str]:
        """Feed filament from the Box towards the Creator 5 load sensor.

        Phase 1 (fast): `SpeedMode.LONG` moves in chunks of `_fast_chunk_len()`
        over `max(0, lane.dist_hub - prep_load_margin)` mm, stopping early as
        soon as `lane.raw_load_state` triggers.
        Phase 2 (fine): `SpeedMode.SHORT` steps of `lane.short_move_dis` until
        the load sensor triggers, for at most `load_search_dist` mm.

        :return: (reached, total_mm_moved, error_message)
        """
        dist_hub = max(0.0, float(getattr(lane, "dist_hub", 0.0) or 0.0))
        fast_total = max(0.0, dist_hub - self.prep_load_margin)
        chunk = self._fast_chunk_len(fast_total)
        moved = 0.0

        # Phase 1: fast, smooth feed through the PTFE tube
        while moved < fast_total - 1e-6 and not lane.raw_load_state:
            err = self._feed_guard(lane)
            if err:
                return False, moved, err
            step = min(chunk, fast_total - moved)
            lane.move_advanced(step, SpeedMode.LONG, gcmd=gcmd)
            self.afc.toolhead.wait_moves()
            moved += step

        if lane.raw_load_state:
            if moved < fast_total - 1e-6:
                self.logger.info(
                    f"{lane.name}: load sensor reached after {moved:.0f} mm, earlier than "
                    f"expected (dist_hub={dist_hub:.0f} mm). dist_hub may be too long."
                )
            return True, moved, ""

        # Phase 2: fine search with short moves
        short = float(getattr(lane, "short_move_dis", 0.0) or 0.0)
        if short <= 0.0:
            short = 10.0
        searched = 0.0
        while searched < self.load_search_dist - 1e-6 and not lane.raw_load_state:
            err = self._feed_guard(lane)
            if err:
                return False, moved + searched, err
            step = min(short, self.load_search_dist - searched)
            lane.move_advanced(step, SpeedMode.SHORT, gcmd=gcmd)
            self.afc.toolhead.wait_moves()
            searched += step
        moved += searched

        if lane.raw_load_state:
            self.logger.info(
                f"{lane.name}: load sensor reached after {moved:.0f} mm "
                f"(dist_hub={dist_hub:.0f} mm)."
            )
            return True, moved, ""

        return False, moved, (
            f"Filament of {lane.name} did not reach the Creator 5 load sensor after "
            f"{moved:.0f} mm (dist_hub={dist_hub:.0f} mm, prep_load_margin="
            f"{self.prep_load_margin:.0f} mm, load_search_dist={self.load_search_dist:.0f} mm). "
            f"Check the PTFE tube for jams and set dist_hub to the real PTFE length "
            f"between Box and printer."
        )

    def _fail_lane(
        self, cur_lane: AFCLane, message: str, gcmd: AFCGcmd
    ) -> bool:
        """Put lane into safe state, set fault LED, and report failure to AFC."""
        self._safe_unsync_lane(cur_lane, gcmd=gcmd)
        self._safe_disable_lane(cur_lane)
        self.lane_fault(cur_lane, gcmd=gcmd)
        self.afc.error.handle_lane_failure(
            cur_lane,
            message,
            pause=self.afc.function.in_print(),
            gcmd=gcmd,
        )
        return False

    # ------------------------------------------------------------------
    # Direct-Mode Load & Unload hooks (called by AFC.py)
    # ------------------------------------------------------------------

    def unit_load_lane(
        self,
        cur_lane: AFCLane,
        cur_extruder: AFCExtruder,
        load_to_gears: bool = False,
        *,
        gcmd: AFCGcmd,
    ) -> bool:
        """Load a Qidi Box lane through the shared C5 sensor into the toolhead.

        Stage 1: Fast `SpeedMode.LONG` feed over `dist_hub - prep_load_margin`,
        then short moves until `cur_lane.raw_load_state` triggers (C5 sensor).
        See `_feed_to_load_sensor`.
        Stage 2a: Fast unsynced feed for `sensor_to_gears - catch`.
        Stage 2b: Synced box + toolhead extruder move over `catch` mm so gears grab.
        Stage 3: Advance `tool_stn` mm (unless `load_to_gears`), then release or
        keep sync according to `sync_during_print`.
        """
        if not self._is_mcu_online():
            return self._fail_lane(
                cur_lane,
                f"Cannot load {cur_lane.name}: Qidi Box MCU '{self.mcu_name}' is disconnected.",
                gcmd=gcmd,
            )

        if not cur_lane.prep_state:
            return self._fail_lane(
                cur_lane,
                f"Cannot load {cur_lane.name}: prep sensor is not triggered (no filament in slot).",
                gcmd=gcmd,
            )

        cur_lane.status = AFCLaneState.TOOL_LOADING
        self.lane_loading(cur_lane, gcmd=gcmd)

        try:
            # Stage 1: Advance to Creator 5 filament sensor (raw_load_state)
            if not cur_lane.raw_load_state:
                reached, _moved, err = self._feed_to_load_sensor(cur_lane, gcmd)
                if not reached:
                    return self._fail_lane(cur_lane, err, gcmd=gcmd)

            cur_lane.loaded_to_hub = True

            # Stage 2: Push past the shared C5 sensor to extruder gears
            catch = min(self.sensor_to_gears_catch, self.sensor_to_gears)
            fast = self.sensor_to_gears - catch

            # Stage 2a: Fast unsynced feed through PTFE tube
            if fast >= 0.5:
                cur_lane.unsync_to_extruder(update_current=False, gcmd=gcmd)
                cur_lane.move(
                    fast,
                    self.sensor_to_gears_speed,
                    cur_lane.long_moves_accel,
                    gcmd=gcmd,
                )

            # Stage 2b: Synchronized gear catch with toolhead extruder
            if catch >= 0.5:
                cur_lane.activate_toolhead_extruder()
                cur_lane.sync_to_extruder(update_current=False, gcmd=gcmd)
                self.afc.move_e_pos(
                    catch,
                    cur_extruder.tool_load_speed,
                    "QidiBox gear catch",
                    wait_tool=True,
                )

            # Stage 3: Advance tool_stn to nozzle & finalize coupling
            self.lane_tool_loaded_gears(cur_lane, gcmd=gcmd)

            tool_stn = cur_extruder.tool_stn or 0.0
            if not load_to_gears and tool_stn > 0.0:
                if (
                    not self.afc.function.in_print()
                    and "C5_MOVE_TO_PURGE_BUCKET"
                    in getattr(self.gcode, "ready_gcode_handlers", {})
                    and hasattr(self.gcode, "run_script_from_command")
                ):
                    self.gcode.run_script_from_command("C5_MOVE_TO_PURGE_BUCKET")
                cur_lane.activate_toolhead_extruder()
                self.afc.move_e_pos(
                    tool_stn,
                    cur_extruder.tool_load_speed,
                    "QidiBox tool stn",
                    wait_tool=True,
                )

            if self.sync_during_print:
                cur_lane.sync_to_extruder(update_current=False, gcmd=gcmd)
            else:
                cur_lane.unsync_to_extruder(update_current=False, gcmd=gcmd)
                cur_lane.do_enable(False)

            cur_lane.status = AFCLaneState.TOOL_LOADED
            self.afc.save_vars()
            return True
        except Exception as exc:
            return self._fail_lane(
                cur_lane,
                f"Qidi Box load failed for {cur_lane.name}: {exc}",
                gcmd=gcmd,
            )

    def finish_unload(
        self, lane: AFCLane, gcmd: Optional[AFCGcmd] = None
    ) -> None:
        """Guarantee unsync + motor disable after any unload exit or abort."""
        self._safe_unsync_lane(lane, gcmd=gcmd)
        self._safe_disable_lane(lane)

    def unit_unload_lane(
        self,
        cur_lane: AFCLane,
        cur_extruder: AFCExtruder,
        gcmd: AFCGcmd,
    ) -> bool:
        """Unload a Qidi Box lane from the toolhead back to the C5 filament sensor.

        Always unsyncs and disables the box stepper in `finally` (via `finish_unload`).
        """
        cur_lane.status = AFCLaneState.TOOL_UNLOADING
        try:
            if not self._is_mcu_online():
                return self._fail_lane(
                    cur_lane,
                    f"Cannot unload {cur_lane.name}: Qidi Box MCU '{self.mcu_name}' is disconnected.",
                    gcmd=gcmd,
                )

            # 1. Quick pull, buffer disable, sync, and tip forming / cut
            self.afc.move_e_pos(
                -2, cur_extruder.tool_unload_speed, "Quick Pull", wait_tool=False
            )
            cur_lane.disable_buffer()
            cur_lane.activate_toolhead_extruder()
            cur_lane.sync_to_extruder(update_current=False, gcmd=gcmd)
            self.afc.do_tool_cut_tip_form(cur_lane, cur_extruder, gcmd=gcmd)
            self.afc.toolhead.wait_moves()

            # 2. Synchronized retract out of hotend and extruder gears
            tool_stn_unload = cur_extruder.tool_stn_unload or 0.0
            if tool_stn_unload > 0.0:
                self.afc.move_e_pos(
                    -tool_stn_unload,
                    cur_extruder.tool_unload_speed,
                    "QidiBox STN unload",
                    wait_tool=True,
                )
            cur_lane.unsync_to_extruder(update_current=False, gcmd=gcmd)

            # 3. Retract through PTFE tube past the shared C5 filament sensor
            retract_dist = self.sensor_to_gears + cur_lane.short_move_dis
            if retract_dist > 0.0:
                cur_lane.move(
                    -retract_dist,
                    self.sensor_to_gears_speed,
                    cur_lane.long_moves_accel,
                    gcmd=gcmd,
                )
                self.afc.toolhead.wait_moves()

            # Follow-up short retracts until the C5 sensor clears
            retract_tries = 0
            while cur_lane.raw_load_state:
                if retract_tries >= self.max_short_moves:
                    return self._fail_lane(
                        cur_lane,
                        f"Load sensor did not clear after {self.max_short_moves} "
                        f"short retract moves while unloading {cur_lane.name}.",
                        gcmd=gcmd,
                    )
                if not self._is_mcu_online():
                    return self._fail_lane(
                        cur_lane,
                        f"Qidi Box MCU '{self.mcu_name}' disconnected while unloading {cur_lane.name}.",
                        gcmd=gcmd,
                    )
                cur_lane.move_advanced(
                    -cur_lane.short_move_dis, SpeedMode.SHORT, gcmd=gcmd
                )
                self.afc.toolhead.wait_moves()
                retract_tries += 1

            # 4. Optionally park tip right back at the C5 sensor for fast reload
            if self.park_at_load_sensor and cur_lane.prep_state:
                park_tries = 0
                while (
                    not cur_lane.raw_load_state
                    and cur_lane.prep_state
                    and park_tries < PARK_MAX_TRIES
                ):
                    cur_lane.move_advanced(
                        cur_lane.short_move_dis, SpeedMode.SHORT, gcmd=gcmd
                    )
                    self.afc.toolhead.wait_moves()
                    park_tries += 1

            # 5. Post-unload macro and state finalization
            if self.afc.post_unload_macro is not None:
                self.afc.run_script(self.afc.post_unload_macro, gcmd=gcmd)

            cur_lane.set_tool_unloaded(normal_toolchange=True, gcmd=gcmd)
            cur_lane.loaded_to_hub = bool(cur_lane.raw_load_state)
            cur_lane.status = AFCLaneState.NONE
            cur_lane.do_enable(False)
            self.afc.save_vars()
            return True
        finally:
            self.finish_unload(cur_lane, gcmd=gcmd)

    # ------------------------------------------------------------------
    # Spool lifecycle methods (afcUnit overrides)
    # ------------------------------------------------------------------

    def system_Test(
        self,
        cur_lane: AFCLane,
        delay: float,
        assignTcmd: bool,
        enable_movement: bool,
        gcmd: AFCGcmd,
    ) -> bool:
        """Check Qidi Box lane sensor states during AFC PREP."""
        if assignTcmd:
            self.afc.function.TcmdAssign(cur_lane)
        if hasattr(cur_lane, "send_lane_data"):
            cur_lane.send_lane_data()

        map_str = (
            cur_lane.map_to_string()
            if hasattr(cur_lane, "map_to_string")
            else ",".join(cur_lane.map or [])
        )

        if not self._is_mcu_online():
            self.logger.raw(
                f"{cur_lane.name} tool cmd: {map_str:3} "
                f"<span class=warning--text>QIDI BOX MCU OFFLINE ({self.mcu_name})</span>"
            )
            cur_lane.set_afc_prep_done()
            return False

        self._safe_unsync_lane(cur_lane, gcmd=gcmd)
        self._safe_disable_lane(cur_lane)

        succeeded = True
        msg = ""
        if not cur_lane.prep_state:
            if not cur_lane.raw_load_state:
                cur_lane.loaded_to_hub = False
                cur_lane.tool_loaded = False
                cur_lane.status = AFCLaneState.NONE
                self.lane_not_ready(cur_lane, gcmd=gcmd)
                msg = "<span class=success--text>EMPTY READY FOR SPOOL</span>"
            else:
                cur_lane.status = AFCLaneState.ERROR
                self.lane_fault(cur_lane, gcmd=gcmd)
                msg = "<span class=error--text>CHECK FILAMENT Prep: False - Load: True</span>"
                succeeded = False
        else:
            cur_lane.loaded_to_hub = bool(cur_lane.raw_load_state)
            extruder_obj = getattr(cur_lane, "extruder_obj", None)
            if (
                cur_lane.tool_loaded
                and extruder_obj is not None
                and extruder_obj.lane_loaded == cur_lane.name
            ):
                if self.sync_during_print:
                    cur_lane.sync_to_extruder(update_current=False, gcmd=gcmd)
                cur_lane.status = AFCLaneState.TOOLED
                if self.afc.current == cur_lane.name:
                    self.lane_tool_loaded(cur_lane, gcmd=gcmd)
                else:
                    self.lane_tool_loaded_idle(cur_lane, gcmd=gcmd)
                msg = "<span class=success--text>LOADED IN TOOLHEAD</span>"
            else:
                if (
                    cur_lane.tool_loaded
                    and extruder_obj is not None
                    and extruder_obj.lane_loaded != cur_lane.name
                ):
                    cur_lane.tool_loaded = False
                cur_lane.status = AFCLaneState.LOADED
                self.lane_loaded(cur_lane, gcmd=gcmd)
                if cur_lane.raw_load_state:
                    msg = "<span class=success--text>LOCKED AND LOADED</span>"
                else:
                    msg = "<span class=success--text>LOCKED IN SLOT</span>"

        self.logger.raw(f"{cur_lane.name} tool cmd: {map_str:3} {msg}")
        cur_lane.set_afc_prep_done()
        return succeeded

    def prep_load(self, lane: AFCLane, gcmd: AFCGcmd) -> None:
        """Advance newly inserted filament until the Creator 5 load sensor triggers.

        Uses the fast `dist_hub` feed (`_feed_to_load_sensor`). If the load sensor
        is not reached, an error is printed to the console (no print pause) and
        the slot LED is set to fault.
        """
        if not self._is_mcu_online():
            self.logger.warning(
                f"Cannot prep_load {lane.name}: Qidi Box MCU '{self.mcu_name}' is offline."
            )
            return
        if not lane.prep_state or lane.raw_load_state:
            return

        try:
            reached, _moved, err = self._feed_to_load_sensor(lane, gcmd)
            if not reached:
                self.afc.error.AFC_error(err, pause=False, gcmd=gcmd)
                self.lane_fault(lane, gcmd=gcmd)
        finally:
            self._safe_disable_lane(lane)

    def prep_post_load(self, lane: AFCLane, gcmd: AFCGcmd) -> None:
        """Update staged state and slot LED after `prep_load` finishes."""
        lane.loaded_to_hub = bool(lane.raw_load_state)
        self._safe_disable_lane(lane)
        if lane.prep_state and lane.raw_load_state:
            self.lane_loaded(lane, gcmd=gcmd)
        else:
            self.lane_fault(lane, gcmd=gcmd)

    cmd_QIDIBOX_MANUAL_EJECT_help = (
        "Mark a Qidi Box lane unloaded after manual filament cut and eject it completely"
    )

    def cmd_QIDIBOX_MANUAL_EJECT(self, gcmd: AFCGcmd) -> None:
        """Unload state without heating/extruder move and retract past prep."""
        lane_name = gcmd.get("LANE", "")
        lane = self.lanes.get(lane_name)
        if lane is None:
            raise gcmd.error(
                f"Unknown Qidi Box lane '{lane_name}' for QIDIBOX_MANUAL_EJECT."
            )
        if not self._is_mcu_online():
            self.afc.error.AFC_error(
                f"Cannot eject {lane.name}: Qidi Box MCU '{self.mcu_name}' is disconnected.",
                pause=False,
                gcmd=gcmd,
            )
            return
        if lane.tool_loaded:
            lane.set_tool_unloaded(normal_toolchange=False, gcmd=gcmd)
            spool = getattr(self.afc, "spool", None)
            if spool is not None and hasattr(spool, "set_active_spool"):
                spool.set_active_spool(None)
        self.eject_lane(lane, gcmd=gcmd)
        self.afc.save_vars()

    def eject_lane(self, lane: AFCLane, gcmd: AFCGcmd) -> None:
        """Unload from toolhead if needed, then retract filament out of the slot."""
        if not self._is_mcu_online():
            self.afc.error.AFC_error(
                f"Cannot eject {lane.name}: Qidi Box MCU '{self.mcu_name}' is disconnected.",
                pause=False,
                gcmd=gcmd,
            )
            return

        if lane.tool_loaded:
            if not self.afc.TOOL_UNLOAD(lane, gcmd=gcmd):
                return

        try:
            lane.unsync_to_extruder(update_current=False, gcmd=gcmd)
            self.lane_unloading(lane, gcmd=gcmd)

            # Fast retract through the PTFE tube (prep sensor polled per chunk),
            # then short retracts until the prep sensor clears.
            dist_hub = max(0.0, float(getattr(lane, "dist_hub", 0.0) or 0.0))
            fast_total = max(0.0, dist_hub - self.prep_load_margin)
            chunk = self._fast_chunk_len(fast_total)
            moved = 0.0
            while (
                moved < fast_total - 1e-6
                and lane.prep_state
                and self._is_mcu_online()
            ):
                step = min(chunk, fast_total - moved)
                lane.move_advanced(-step, SpeedMode.LONG, gcmd=gcmd)
                self.afc.toolhead.wait_moves()
                moved += step

            short = float(getattr(lane, "short_move_dis", 0.0) or 0.0)
            if short <= 0.0:
                short = 10.0
            searched = 0.0
            while (
                searched < self.load_search_dist - 1e-6
                and lane.prep_state
                and self._is_mcu_online()
            ):
                step = min(short, self.load_search_dist - searched)
                lane.move_advanced(-step, SpeedMode.SHORT, gcmd=gcmd)
                self.afc.toolhead.wait_moves()
                searched += step

            if lane.prep_state:
                reason = (
                    f"Qidi Box MCU '{self.mcu_name}' went offline"
                    if not self._is_mcu_online()
                    else f"prep sensor still triggered after {moved + searched:.0f} mm"
                )
                self.afc.error.AFC_error(
                    f"Eject of {lane.name} incomplete: {reason}. "
                    f"Check filament path / dist_hub (={dist_hub:.0f} mm).",
                    pause=False,
                    gcmd=gcmd,
                )
                self.lane_fault(lane, gcmd=gcmd)
                return

            if (
                not lane.prep_state
                and self.eject_extra_dist > 0.0
                and self._is_mcu_online()
            ):
                lane.move_advanced(-self.eject_extra_dist, SpeedMode.SHORT, gcmd=gcmd)
                self.afc.toolhead.wait_moves()

            lane.loaded_to_hub = False
            self.lane_not_ready(lane, gcmd=gcmd)
        finally:
            self._safe_disable_lane(lane)

    # ------------------------------------------------------------------
    # Discrete White / Red Slot LEDs (afcUnit LED overrides)
    # ------------------------------------------------------------------

    def _set_slot_led(self, slot_index: int, white: float, red: float) -> None:
        """Drive discrete white and red digital_out LEDs for a 1-based slot index.

        Safely no-ops when the slot has no LED pins configured or when the
        non-critical Qidi Box MCU is disconnected.
        """
        if not self._is_mcu_online():
            return
        slot_pins = self._slot_led_pins.get(slot_index)
        if not slot_pins:
            return

        systime = self.reactor.monotonic()
        for color, raw_val in (("white", white), ("red", red)):
            mcu_pin = slot_pins.get(color)
            if mcu_pin is None:
                continue
            pin_mcu = mcu_pin.get_mcu() if hasattr(mcu_pin, "get_mcu") else None
            if pin_mcu is not None and getattr(
                pin_mcu, "non_critical_disconnected", False
            ):
                continue

            val = 1.0 if raw_val else 0.0
            cache_key = (slot_index, color)
            if self._led_last_value.get(cache_key) == val:
                continue

            try:
                if pin_mcu is not None and hasattr(pin_mcu, "estimated_print_time"):
                    est_pt = pin_mcu.estimated_print_time(systime + PIN_MIN_TIME)
                else:
                    est_pt = systime + PIN_MIN_TIME
                min_pt = self._led_min_time.get(cache_key, 0.0)
                print_time = max(est_pt, min_pt)
                mcu_pin.set_digital(print_time, val)
                self._led_min_time[cache_key] = print_time + PIN_MIN_TIME
                self._led_last_value[cache_key] = val
            except Exception as exc:
                logging.debug(
                    "QidiBox %s: LED update skipped for slot %s (%s): %s",
                    self.name,
                    slot_index,
                    color,
                    exc,
                )

    def _update_lane_slot_led(
        self, lane: AFCLane, white: float, red: float
    ) -> None:
        slot_index = getattr(lane, "index", 0)
        if slot_index:
            self._set_slot_led(slot_index, white, red)

    def lane_not_ready(
        self, lane: AFCLane, gcmd: Optional[AFCGcmd] = None
    ) -> None:
        super().lane_not_ready(lane, gcmd=gcmd)
        self._update_lane_slot_led(lane, 0.0, 0.0)

    def lane_loaded(
        self,
        lane: AFCLane,
        force: bool = False,
        *,
        gcmd: Optional[AFCGcmd] = None,
    ) -> None:
        super().lane_loaded(lane, force=force, gcmd=gcmd)
        self._update_lane_slot_led(lane, 1.0, 0.0)

    def lane_unloading(
        self, lane: AFCLane, gcmd: Optional[AFCGcmd] = None
    ) -> None:
        super().lane_unloading(lane, gcmd=gcmd)
        self._update_lane_slot_led(lane, 1.0, 1.0)

    def lane_unloaded(
        self, lane: AFCLane, gcmd: Optional[AFCGcmd] = None
    ) -> None:
        super().lane_unloaded(lane, gcmd=gcmd)
        self._update_lane_slot_led(lane, 0.0, 0.0)

    def lane_loading(
        self, lane: AFCLane, gcmd: Optional[AFCGcmd] = None
    ) -> None:
        super().lane_loading(lane, gcmd=gcmd)
        self._update_lane_slot_led(lane, 1.0, 1.0)

    def lane_tool_loaded_gears(
        self, lane: AFCLane, gcmd: Optional[AFCGcmd] = None
    ) -> None:
        super().lane_tool_loaded_gears(lane, gcmd=gcmd)
        self._update_lane_slot_led(lane, 1.0, 0.0)

    def lane_tool_loaded(
        self, lane: AFCLane, gcmd: Optional[AFCGcmd] = None
    ) -> None:
        super().lane_tool_loaded(lane, gcmd=gcmd)
        self._update_lane_slot_led(lane, 1.0, 0.0)

    def lane_tool_unloaded(
        self, lane: AFCLane, gcmd: Optional[AFCGcmd] = None
    ) -> None:
        super().lane_tool_unloaded(lane, gcmd=gcmd)
        self._update_lane_slot_led(lane, 1.0, 0.0)

    def lane_tool_loaded_idle(
        self, lane: AFCLane, gcmd: Optional[AFCGcmd] = None
    ) -> None:
        super().lane_tool_loaded_idle(lane, gcmd=gcmd)
        self._update_lane_slot_led(lane, 1.0, 0.0)

    def lane_fault(
        self, lane: AFCLane, gcmd: Optional[AFCGcmd] = None
    ) -> None:
        super().lane_fault(lane, gcmd=gcmd)
        self._update_lane_slot_led(lane, 0.0, 1.0)


def load_config_prefix(config: ConfigWrapper) -> afcQidiBox:
    """Kalico entry point for `[afc_qidi_box <name>]`."""
    return afcQidiBox(config)
