# OpenCreator Plugin: Qidi Box (`qidi-box`)

Eigenständiges OpenCreator-Plugin zur Integration der **Qidi Box v1** (STM32F402RCT6) im **AFC Direct Mode** am **FlashForge Creator 5** (SoC- und SBC-Modus) unter Kalico — ohne Änderungen an Core-Dateien von Kalico oder OpenCreator.

## Architektur-Überblick (Direct Mode)

- **Direkte Klipper-MCU (`[mcu QidiBox_1]`):** Die Qidi Box spricht ab Werk Klipper über USB (`/dev/ttyACM0`, `115200` Baud, `is_non_critical: true`). Ein Translation-Daemon oder Bootloader-Wechsel (Katapult/DFU) ist für den regulären Betrieb nicht erforderlich.
- **4-Slot Direct Mode (`lane1`..`lane4` → `T0`..`T3`):** Jeder der 4 Box-Slots fördert direkt in seinen zugeordneten Creator-5-Druckkopf (`extruder0`..`extruder3`) bis zum jeweiligen Toolhead-Filamentschalter (`!eheaterboard:PC13/PC14/PC3/PA2`) und übergibt anschließend synchron über den ~680-mm-PTFE-Pfad in die Extruder-Zahnräder.
- **Integrierte Trockner- & Lüftersteuerung:** Heizungsregelung über `temperature_combined` (`AHT2X` bzw. optional `AHT20_F`), zwei Heizkörper-NTCs (`max_temp: 130`), USB-Brown-out-geschützte Lüfter (`shutdown_speed: 0`, `heater_temp: 35`) und sichere Temperaturgrenzen (`min_temp: 5`, Software-Limit `65 °C`).
- **Ressourcenschonend (256 MB / 512 MB SoC-tauglich):** Keine Hintergrund-Daemons (`startup` leer), keine `/tmp`-RAM-Nutzung, ausschließlich Python-Standardbibliothek.

## Installation via `oc-plugin`

Auf dem Creator 5 per SSH:

```sh
oc-plugin install <git-url-dieses-repos>
```

Das Plugin registriert automatisch:
- `klippy/afc_qidi_box.py` → `[afc_qidi_box QidiBox_1]`
- `klippy/qidi_aht20.py` → `[qidi_aht20]` (optionaler `AHT20_F`-Sensortyp)
- `config/qidi_box.cfg` → wird über `config/plugins/qidi-box.cfg` eingebunden

## Entwicklungsstatus (Arbeitspakete WP1–WP4)

- **WP1 (Abgeschlossen):** Repository-Struktur, Manifest (`opencreator-plugin.json`), vollständige & sicherheitsbereinigte `config/qidi_box.cfg` sowie Python-Modul-Stubs.
- **WP2 (Ausstehend):** Vollständige AFC-Unit-Logik in `klippy/afc_qidi_box.py` (`klippy:mcu_identify`-Endstop-Binding, Direct-Mode Load/Unload, Slot-LEDs, Offline-MCU-Guard).
- **WP3 (Ausstehend):** Trockner-G-Codes (`AFC_QIDIBOX_DRY` / `AFC_QIDIBOX_DRY_STOP`), Spulenrotation, `PROFILE=calibrated`-PID-Autoload, Python-Safety-Hook für `C5_PRINT_STOP` sowie `klippy/qidi_aht20.py` (`AHT20_F`).
- **WP4 (Ausstehend):** End-to-End-Offline-Testsuite (`tests/test_plugin_offline.py`) und Inbetriebnahme-Checkliste für den ersten Hardware-Test.
