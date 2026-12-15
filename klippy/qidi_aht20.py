"""Optional AHT20_F sensor factory (`[qidi_aht20]`) for the Qidi Box v1 dryer air sensor.

Implements `docs/PLUGIN-BLUEPRINT.md` Section 3 against Kalico's `aht10.py` and `bus.py`:
- Registers sensor factory `AHT20_F` on Kalico's `heaters` object without modifying
  core `temperature_sensors.cfg`.
- Supports both hardware I2C (`i2c_bus` + `i2c_mcu`) and Kalico software I2C
  (`i2c_software_scl_pin` + `i2c_software_sda_pin` + `i2c_mcu`) via
  `bus.MCU_I2C_from_config`.
- Implements soft reset (`0xBA`) + AHT2x init (`0xBE 0x08 0x00`), 7-byte read,
  and CRC-8 validation (polynomial `0x31`, init `0xFF`), discarding corrupted
  frames with a warning log instead of poisoning heater control or crashing.
- Subscribes to `klippy:connect` and Kalico's non-critical MCU reconnect/disconnect
  events so an unplugged Qidi Box (`is_non_critical: true`) recovers cleanly.
"""

from __future__ import annotations

import logging
from typing import Any, Callable, Dict, Optional, Sequence

try:
    from klippy.extras import bus
except ImportError:
    from extras import bus  # type: ignore[no-redef]

try:
    from klippy.extras.danger_options import get_danger_options
except ImportError:
    try:
        from extras.danger_options import get_danger_options  # type: ignore[no-redef]
    except ImportError:
        get_danger_options = None  # type: ignore[assignment]


I2C_ADDR = 0x38

CMD_MEASURE = [0xAC, 0x33, 0x00]
CMD_RESET = [0xBA]
CMD_INIT_AHT2X = [0xBE, 0x08, 0x00]

STATUS_BUSY = 0x80
STATUS_CALIBRATED = 0x08

MAX_BUSY_CYCLES = 5
READ_LEN = 7
CRC8_POLY = 0x31
CRC8_INIT = 0xFF
KELVIN_TO_CELSIUS = -273.15


class QidiAHT20F:
    """CRC-8 validated AHT20 temperature & humidity sensor (`sensor_type: AHT20_F`)."""

    model = "aht20_f"
    read_count = READ_LEN

    def __init__(self, config: Any) -> None:
        self.printer = config.get_printer()
        self.name: str = config.get_name().split()[-1]
        self.reactor = self.printer.get_reactor()
        self.i2c = bus.MCU_I2C_from_config(
            config, default_addr=I2C_ADDR, default_speed=100000
        )
        self.mcu = self.i2c.get_mcu()
        self.report_time: int = config.getint("aht10_report_time", 5, minval=5)

        self.temp: float = 0.0
        self.humidity: float = 0.0
        self.min_temp: float = KELVIN_TO_CELSIUS
        self.max_temp: float = 99999999.9
        self.is_calibrated: bool = False
        self.init_sent: bool = False
        self._consecutive_errors: int = 0
        self._callback: Optional[Callable[[float, float], None]] = None

        self.sample_timer = self.reactor.register_timer(self._sample_aht)

        self.printer.add_object("qidi_aht20 " + self.name, self)
        self.printer.register_event_handler("klippy:connect", self.handle_connect)
        if hasattr(self.mcu, "get_non_critical_reconnect_event_name"):
            self.printer.register_event_handler(
                self.mcu.get_non_critical_reconnect_event_name(),
                self.handle_connect,
            )
        if hasattr(self.mcu, "get_non_critical_disconnect_event_name"):
            self.printer.register_event_handler(
                self.mcu.get_non_critical_disconnect_event_name(),
                self.handle_disconnect,
            )

    @staticmethod
    def calc_crc8(data: Sequence[int], length: int = 6) -> int:
        """Compute AHT20 CRC-8 (polynomial 0x31, initial value 0xFF)."""
        crc = CRC8_INIT
        for i in range(length):
            crc ^= data[i] & 0xFF
            for _ in range(8):
                if crc & 0x80:
                    crc = ((crc << 1) ^ CRC8_POLY) & 0xFF
                else:
                    crc = (crc << 1) & 0xFF
        return crc

    def _check_crc8(self, data: Sequence[int], length: int = 6) -> int:
        return self.calc_crc8(data, length)

    def handle_connect(self) -> None:
        """Initialize sensor on Klipper connect or non-critical MCU reconnect."""
        if getattr(self.mcu, "non_critical_disconnected", False):
            logging.info(
                "%s %s: MCU '%s' is offline, deferring sensor init until reconnect",
                self.model,
                self.name,
                self.mcu.get_name() if hasattr(self.mcu, "get_name") else "?",
            )
            return
        self._init_sensor()
        self.reactor.update_timer(self.sample_timer, self.reactor.NOW)

    def handle_disconnect(self) -> None:
        """Pause sampling cleanly when the non-critical Qidi Box MCU disconnects."""
        self.init_sent = False
        self.reactor.update_timer(self.sample_timer, self.reactor.NEVER)

    def _send_init(self) -> None:
        """Send soft reset (0xBA) followed by AHT2x calibration init (0xBE 0x08 0x00)."""
        self.i2c.i2c_write(CMD_RESET)
        self.reactor.pause(self.reactor.monotonic() + 0.020)
        self.i2c.i2c_write(CMD_INIT_AHT2X)
        self.reactor.pause(self.reactor.monotonic() + 0.100)

    def _soft_reset(self) -> None:
        logging.info("%s %s: performing soft reset", self.model, self.name)
        self.i2c.i2c_write(CMD_RESET)
        self.reactor.pause(self.reactor.monotonic() + 0.020)
        self.i2c.i2c_write(CMD_INIT_AHT2X)
        self.reactor.pause(self.reactor.monotonic() + 0.040)

    def _init_sensor(self) -> None:
        try:
            self._send_init()
            self.init_sent = True
        except Exception as exc:
            logging.warning(
                "%s %s: failed to send init sequence: %s",
                self.model,
                self.name,
                exc,
            )
            self.init_sent = False
            return

        if self._make_measurement():
            if not self.is_calibrated:
                logging.warning(
                    "%s %s: not calibrated, possible OTP fault",
                    self.model,
                    self.name,
                )
            logging.info(
                "%s %s: successfully initialized, initial temp: %.3f, humidity: %.3f",
                self.model,
                self.name,
                self.temp,
                self.humidity,
            )

    def _make_measurement(self) -> bool:
        """Trigger measurement, read 7 bytes, validate CRC-8, and decode T/RH."""
        if not self.init_sent:
            return False
        if getattr(self.mcu, "non_critical_disconnected", False):
            return False

        data: Optional[bytearray] = None
        is_busy = True
        cycles = 0

        try:
            while is_busy:
                if cycles >= MAX_BUSY_CYCLES:
                    logging.warning(
                        "%s %s: device reported busy after %d cycles, resetting device",
                        self.model,
                        self.name,
                        MAX_BUSY_CYCLES,
                    )
                    self._soft_reset()
                    return False

                cycles += 1
                self.i2c.i2c_write(CMD_MEASURE)
                self.reactor.pause(self.reactor.monotonic() + 0.110)

                read = self.i2c.i2c_read([], self.read_count)
                if read is None:
                    logging.warning(
                        "%s %s: received data from i2c_read is None",
                        self.model,
                        self.name,
                    )
                    continue

                data = bytearray(read["response"])
                if len(data) < self.read_count:
                    logging.warning(
                        "%s %s: received bytes less than expected: got %d, need %d",
                        self.model,
                        self.name,
                        len(data),
                        self.read_count,
                    )
                    continue

                if data[0] & STATUS_BUSY:
                    is_busy = True
                    continue

                expected_crc = self._check_crc8(data[:6], 6)
                if data[6] != expected_crc:
                    logging.warning(
                        "%s %s: CRC-8 mismatch (got 0x%02X, expected 0x%02X), "
                        "discarding corrupted frame",
                        self.model,
                        self.name,
                        data[6],
                        expected_crc,
                    )
                    return False

                self.is_calibrated = bool(data[0] & STATUS_CALIBRATED)
                is_busy = False
        except Exception as exc:
            logging.exception(
                "%s %s: exception encountered reading data: %s",
                self.model,
                self.name,
                exc,
            )
            return False

        if data is None:
            return False

        # Parse 20-bit raw temperature and 20-bit raw relative humidity
        temp_raw = ((data[3] & 0x0F) << 16) | (data[4] << 8) | data[5]
        self.temp = ((temp_raw * 200.0) / 1048576.0) - 50.0

        hum_raw = ((data[1] << 16) | (data[2] << 8) | data[3]) >> 4
        humidity = (hum_raw * 100.0) / 1048576.0
        if humidity > 100.0:
            humidity = 100.0
        elif humidity < 0.0:
            humidity = 0.0
        self.humidity = humidity
        return True

    def _sample_aht(self, eventtime: float) -> float:
        if getattr(self.mcu, "non_critical_disconnected", False):
            return self.reactor.NEVER

        if not self._make_measurement():
            self._consecutive_errors += 1
            if self._consecutive_errors >= MAX_BUSY_CYCLES:
                try:
                    self._soft_reset()
                except Exception:
                    pass
                self._consecutive_errors = 0
            return self.reactor.monotonic() + self.report_time

        self._consecutive_errors = 0

        ignore_limits = False
        if get_danger_options is not None:
            try:
                ignore_limits = bool(get_danger_options().temp_ignore_limits)
            except Exception:
                ignore_limits = False

        if (
            self.temp < self.min_temp or self.temp > self.max_temp
        ) and not ignore_limits:
            self.printer.invoke_shutdown(
                "%s temperature %.1f outside range of %.1f:%.1f"
                % (self.model.upper(), self.temp, self.min_temp, self.max_temp)
            )

        measured_time = self.reactor.monotonic()
        print_time = self.mcu.estimated_print_time(measured_time)
        if self._callback is not None:
            self._callback(print_time, self.temp)
        return measured_time + self.report_time

    def setup_minmax(self, min_temp: float, max_temp: float) -> None:
        self.min_temp = min_temp
        self.max_temp = max_temp

    def setup_callback(self, cb: Callable[[float, float], None]) -> None:
        self._callback = cb

    def get_report_time_delta(self) -> int:
        return self.report_time

    def get_status(self, eventtime: Optional[float] = None) -> Dict[str, float]:
        return {
            "temperature": round(self.temp, 2),
            "humidity": round(self.humidity, 2),
        }


class QidiAHT20Module:
    """Printer object loaded by `[qidi_aht20]` to register the `AHT20_F` factory."""

    def __init__(self, config: Optional[Any] = None) -> None:
        self.printer = config.get_printer() if config is not None else None


def load_config(config: Any) -> QidiAHT20Module:
    """Kalico entry point for `[qidi_aht20]`."""
    pheaters = config.get_printer().load_object(config, "heaters")
    pheaters.add_sensor_factory("AHT20_F", QidiAHT20F)
    return QidiAHT20Module(config)
