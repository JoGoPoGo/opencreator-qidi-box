"""Kalico / AFC unit driver for the Qidi Box v1 on FlashForge Creator 5 (Direct Mode).

Implements `afcQidiBox(afcUnit)` for `[afc_qidi_box <name>]` per `docs/PLUGIN-BLUEPRINT.md`:
- WP2: Config parsing (all WP2 + WP3 options), non-critical MCU offline guard,
  `klippy:mcu_identify` endstop binding fix (ADR-003 Trap 1a), direct-mode
  `unit_load_lane` / `unit_unload_lane` / `finish_unload` (`sensor_to_gears` +
  synced catch with `update_current=False`), spool lifecycle (`system_Test`,
  `prep_load`, `prep_post_load`, `eject_lane`), and discrete white/red slot LEDs.
- WP3 extension hooks (config & state prepared): Dryer G-codes, spool rotation,
  `PROFILE=calibrated` PID autoload, and Python-level `C5_PRINT_STOP` safety hook.
"""

from __future__ import annotations

import logging
from typing import TYPE_CHECKING, Any, Dict, Optional, Tuple

from klippy.configfile import error as config_error

from extras.AFC_lane import (
    AFCHomingPoints,
    AFCLaneState,
    AssistActive,
    MoveDirection,
    SpeedMode,
)
from extras.AFC_unit import afcUnit

if TYPE_CHECKING:
    from configfile import ConfigWrapper
    from extras.AFC_extruder import AFCExtruder
    from extras.AFC_lane import AFCLane
    from extras.AFC_utils import AFCGcmd

PIN_MIN_TIME = 0.100
SLOTS_PER_UNIT = 4
PARK_MAX_TRIES = 5


class afcQidiBox(afcUnit):
    """AFC unit driver for the Qidi Box v1 running in 4-tube Direct Mode."""

    def __init__(self, config: ConfigWrapper) -> None:
        super().__init__(config)

        self.type = "QidiBox"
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

        # WP3 runtime state placeholders (no threads/daemons)
        self._dryer_timer: Any = None
        self._rotate_timer: Any = None
        self._dryer_active: bool = False
        self._rotate_active: bool = False
        self._dryer_end_time: Optional[float] = None
        self._c5_print_stop_wrapped: bool = False

        # Discrete red/white slot LEDs (slots 1..4)
        self._slot_led_pins: Dict[int, Dict[str, Any]] = {}
        self._led_min_time: Dict[Tuple[int, str], float] = {}
        self._led_last_value: Dict[Tuple[int, str], float] = {}
        self._init_slot_leds(config)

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
        """Sort lanes on klippy:ready (WP3 adds PID autoload & C5_PRINT_STOP hook)."""
        super().handle_ready()

    def _handle_mcu_disconnect(self) -> None:
        self._reset_led_cache()
        self.logger.warning(f"Qidi Box MCU '{self.mcu_name}' disconnected.")

    def _handle_mcu_reconnect(self) -> None:
        self._reset_led_cache()
        self.logger.info(f"Qidi Box MCU '{self.mcu_name}' reconnected.")

    def _handle_shutdown(self) -> None:
        """Clean up local state on klippy:shutdown (WP3 stops dryer timers here)."""
        self._reset_led_cache()

    def get_status(self, eventtime: Optional[float] = None) -> Dict[str, Any]:
        status = super().get_status(eventtime)
        status["type"] = self.type
        status["mcu_online"] = self._is_mcu_online()
        return status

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

        Stage 1: Short moves until `cur_lane.raw_load_state` triggers (C5 sensor).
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
                for _ in range(self.max_short_moves):
                    if not self._is_mcu_online():
                        return self._fail_lane(
                            cur_lane,
                            f"Qidi Box MCU '{self.mcu_name}' disconnected while loading {cur_lane.name}.",
                            gcmd=gcmd,
                        )
                    if not cur_lane.prep_state:
                        return self._fail_lane(
                            cur_lane,
                            f"Prep sensor lost filament while feeding {cur_lane.name} to load sensor.",
                            gcmd=gcmd,
                        )
                    cur_lane.move_advanced(
                        cur_lane.short_move_dis, SpeedMode.SHORT, gcmd=gcmd
                    )
                    self.afc.toolhead.wait_moves()
                    if cur_lane.raw_load_state:
                        break

                if not cur_lane.raw_load_state:
                    return self._fail_lane(
                        cur_lane,
                        f"Filament did not reach load sensor within {self.max_short_moves} "
                        f"short moves while loading {cur_lane.name}.",
                        gcmd=gcmd,
                    )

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
        """Advance newly inserted filament until the Creator 5 load sensor triggers."""
        if not self._is_mcu_online():
            self.logger.warning(
                f"Cannot prep_load {lane.name}: Qidi Box MCU '{self.mcu_name}' is offline."
            )
            return
        if not lane.prep_state:
            return

        try:
            for _ in range(self.max_short_moves):
                if lane.raw_load_state or not lane.prep_state or not self._is_mcu_online():
                    break
                lane.move_advanced(lane.short_move_dis, SpeedMode.SHORT, gcmd=gcmd)
                self.afc.toolhead.wait_moves()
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

            for _ in range(self.max_short_moves):
                if not lane.prep_state or not self._is_mcu_online():
                    break
                lane.move_advanced(-lane.short_move_dis, SpeedMode.LONG, gcmd=gcmd)
                self.afc.toolhead.wait_moves()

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
