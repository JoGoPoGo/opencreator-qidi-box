# OpenCreator Plugin: Qidi Box (`qidi-box`)

Eigenständiges OpenCreator-Plugin zur Integration der **Qidi Box v1** (`STM32F402RCT6`) im **AFC Direct Mode** am **FlashForge Creator 5** (Standard-Modell, SoC- und SBC-Modus) auf Basis von **Kalico** — komplett ohne Änderungen an Core-Dateien von Kalico oder OpenCreator.

Repository: `https://github.com/JoGoPoGo/opencreator-qidi-box.git`

---

## 1. Funktionsüberblick

- **4-Slot AFC Direct Mode (`T0`–`T3`) ohne Qidi-Hub:** Jeder der 4 Box-Slots (`lane1`..`lane4`) führt über einen eigenen PTFE-Schlauch direkt in seinen zugeordneten Creator-5-Druckkopf (`extruder0`..`extruder3`). Ein externer 4-auf-1-Hub oder Filament-Buffer wird nicht benötigt.
- **Zweistufige, synchrone Extruder-Übergabe (~680 mm):** Da sich `load` und `pin_tool_start` den oberen Creator-5-Filamentschalter (`!eheaterboard:PC13/PC14/PC3/PA2`) teilen, fördert das Plugin nach Auslösen des Sensors zunächst zügig durch den PTFE-Schlauch und übergibt die letzten `150 mm` exakt 1:1 synchronisiert (`sync_to_extruder(update_current=False)`) in die Extruder-Zahnräder.
- **Integrierter Filament-Trockner & drucksichere Spulenrotation:**
  - Geregelte Beheizung bis max. **65 °C** (`AFC_QIDIBOX_DRY` / `AFC_QIDIBOX_DRY_STOP`) mit automatischer Abschaltung nach `DURATION` Minuten und Vorab-Plausibilitätsprüfung beider Heizkörper-Schutzthermistoren (`5 °C`–`125 °C`, Hardware-Shutdown ab `130 °C`).
  - Optionale Spulenrotation (`ROTATE=1`), die ausschließlich komplett freie/ungeladene Slots im Standby bewegt und während eines laufenden Drucks automatisch pausiert.
  - Optionaler CRC-8-geprüfter Luftfeuchte-/Temperaturtreiber (`[qidi_aht20]` → `sensor_type: AHT20_F`) als robuster Fallback zu Kalicos `AHT2X`.
- **Non-Critical USB Hotplug & Hardware-Sicherheit:**
  - Die Box ist mit `is_non_critical: true` eingebunden: Der Creator 5 startet und druckt im Standalone-Betrieb auch dann normal, wenn die Box abgesteckt oder ausgeschaltet ist.
  - Alle Box-Lüfter setzen `shutdown_speed: 0` (verhindert 24V/5V-Spannungseinbrüche und USB-Disconnects bei einem Klipper-Shutdown).
  - Ein ausfallsicherer Python-Hook auf `C5_PRINT_STOP` und `klippy:shutdown` schaltet Trockner, Rotation und Box-Stepper sofort ab, ohne das originale `C5_PRINT_STOP`-Makro von OpenCreator zu überschreiben.
- **Ressourcenschonend (256-MB- & 512-MB-tauglich):** Keine Hintergrund-Daemons (`startup` leer), `0 KB` `/tmp`-RAM-Belastung, ausschließlich Python-Standardbibliothek.

---

## 2. Installation, Update & Deinstallation (`oc-plugin`)

Verbinde dich per SSH mit dem Creator 5 (oder dem gekoppelten SBC) und nutze den eingebauten OpenCreator Plugin-Manager:

### Installation über GitHub (Standard)
```sh
oc-plugin install https://github.com/JoGoPoGo/opencreator-qidi-box.git
```

### Lokale Test-Installation aus einem Ordner (z. B. vor einem Release)
Falls du den Plugin-Ordner vorab per SCP/SFTP nach `/usr/data/oc-qidi-box` auf den Drucker kopiert hast:
```sh
oc-plugin install /usr/data/oc-qidi-box
```

### Update, Deaktivieren & Deinstallation
```sh
# Auf die neueste GitHub-Version aktualisieren
oc-plugin update qidi-box

# Vorübergehend deaktivieren / wieder aktivieren
oc-plugin disable qidi-box
oc-plugin enable qidi-box

# Vollständig entfernen (inkl. Symlinks in Klipper & Config)
oc-plugin remove qidi-box
```

> **Hinweis:** `oc-plugin` legt automatisch Symlinks für `klippy/afc_qidi_box.py`, `klippy/qidi_aht20.py` sowie `config/plugins/qidi-box.cfg` an und fügt `[include plugins/*.cfg]` oberhalb des `SAVE_CONFIG`-Blocks in `printer.cfg` ein.

---

## 3. Sichere Schritt-für-Schritt-Erstinbetriebnahme am Drucker

Führe die Erstinbetriebnahme **unbedingt in dieser Reihenfolge** und außerhalb eines laufenden Drucks durch:

### Schritt 1: RAM-Check & USB-Check mit der originalen Stock-Qidi-Box-Firmware

> **⚠️ WICHTIGE SICHERHEITSWARNUNG (Bootloader / Katapult / DFU):**
> - Die **originale Stock-Firmware der Qidi Box v1 spricht bereits ab Werk direkt Klipper über USB** (`115200` Baud)! Ein Umflashen des Bootloaders (z. B. Katapult über DFU `0483:df11` mit `mass-erase` auf `0x08000000`) oder Mainline-Klipper ist für den Betrieb **optional und nicht erforderlich**.
> - **Brick-Risiko:** Ein Verbindungsabbruch, Stromausfall oder falsches Binary beim DFU-/Bootloader-Flash kann den `STM32F402RCT6` der Box unbrauchbar machen (*Brick*). Eine Wiederherstellung ist dann **nur noch physisch über ein geöffnetes Gehäuse mit einem ST-Link-Adapter (SWD)** möglich (zudem teilen sich `PA13`/`PA14` auf dem Board die Leitungen mit Slot-3-Sensor `TRG3` und `LED3_W`).
> - **Empfehlung:** Nimm die Box zuerst unverändert mit ihrer **Stock-Qidi-Firmware** in Betrieb!

1. **RAM-Klasse des Druckers prüfen** (per SSH):
   ```sh
   grep MemTotal /proc/meminfo
   ```
   - `~484000 kB` → **512-MB-Creator-5** (unkritisch).
   - `~229000 kB` → **256-MB-Creator-5** (kein Swap vorhanden!): Dieses Plugin selbst verbraucht keinen Zusatz-Daemon-RAM, achte auf 256-MB-Geräten aber auf schlanke Dienste (z. B. GrumpyScreen-Hinweise der OpenCreator-Doku beachten und bei großen Mehrfarbdrucken nicht gleichzeitig hochauflösende Kamera-Streams betreiben).
2. **USB-Gerätepfad prüfen:** Schließe die eingeschaltete Qidi Box per USB an den Creator 5 an und prüfe:
   ```sh
   ls -l /dev/ttyACM* /dev/serial/by-id/*
   ```
   Ist die Box das einzige USB-CDC-Gerät, passt die Voreinstellung `serial: /dev/ttyACM0` in `config/qidi_box.cfg` sofort. Starte Klipper neu (`FIRMWARE_RESTART`) und prüfe in Fluidd/Mainsail, dass `mcu QidiBox_1` als verbunden angezeigt wird und realistische MCU-/Luft-Temperaturen (~20–35 °C) liefert.

---

### Schritt 2: Trockentest aller Sensoren ohne Motorfahrt

Bevor irgendein Motor bewegt wird, prüfe alle **8 Filamentsensoren** stromlos bzw. mit deaktivierten Steppern rein von Hand mit einem kurzen Stück 1,75-mm-Filament:

1. **4× Box-Eingangssensoren (`prep` / `TRG1`..`TRG4`):**
   - Schiebe ein Filamentstück nacheinander kurz in Slot 1 bis Slot 4 der Qidi Box ein und ziehe es wieder heraus.
   - Prüfe per `QUERY_ENDSTOPS` bzw. `AFC_STATUS` in der Konsole, dass `lane1_prep` bis `lane4_prep` leer *offen* und eingesteckt *ausgelöst (triggered)* melden (die jeweilige Slot-LED reagiert entsprechend).
2. **4× Creator-5-Filamentschalter (`load` / `pin_tool_start`):**
   - Stecke das Teststück oben am Drucker nacheinander in die 4 Filamentsensoren für `T0` (`!eheaterboard:PC13`), `T1` (`PC14`), `T2` (`PC3`) und `T3` (`PA2`).
   - Verifiziere, dass `lane1` genau mit `T0`, `lane2` mit `T1`, `lane3` mit `T2` und `lane4` mit `T3` korrespondiert, damit später kein Schlauch überkreuzt angeschlossen ist.

---

### Schritt 3: Einzelmotor- & Drehrichtungs-Check (inkl. Slot-1-Hinweis)

Lasse die langen PTFE-Schläuche zum Druckkopf noch oben an den Creator-5-Eingängen abgezogen, damit das Filament bei Bedarf frei ins Leere ausfahren kann, und halte die Hand am Schalter:

1. Teste jeden Slot (`lane1` bis `lane4`) einzeln mit einer kurzen Bewegung über die Konsole:
   ```gcode
   STEPPER_BUZZ STEPPER="AFC_stepper lane1"
   STEPPER_BUZZ STEPPER="AFC_stepper lane2"
   STEPPER_BUZZ STEPPER="AFC_stepper lane3"
   STEPPER_BUZZ STEPPER="AFC_stepper lane4"
   ```
2. **Spezieller Hardware-Hinweis zu Slot 1 (`PC14` / `PC13`):**
   - Beide Qidi-Referenzkonfigurationen verwenden `M1_STEP=PC14` und `M1_DIR=PC13` (so in `config/qidi_box.cfg` gesetzt), während eine ältere Community-Pinout-Tabelle `STEP=PC13` / `DIR=PC14` umgekehrt aufführt.
   - **Symptom & Lösung:** Falls sich `lane1` bei `STEPPER_BUZZ` nicht sauber vor/zurück bewegt (sondern nur einmal zuckt oder nur in eine Richtung dreht), tausche in `config/qidi_box.cfg` unter `[board_pins QidiBox_1]` die beiden Pins auf `M1_STEP=PC13, M1_DIR=PC14` und führe `FIRMWARE_RESTART` aus.
3. **Drehrichtung prüfen:** Schiebe ein kurzes Filamentstück in Slot 1–4 bis `TRG1..4`: Das automatische Vorladen (`prep_load`) muss das Filament **in Richtung Box-Ausgang** ziehen (nicht rückwärts zur Spule auswerfen). Falls ein Slot rückwärts fördert, ergänze oder entferne das `!` vor `dir_pin:` im jeweiligen `[AFC_stepper laneX]`.

---

### Schritt 4: Kalibrierung von `rotation_distance` und `sensor_to_gears` (~680 mm)

1. **`rotation_distance` feinjustieren (Voreinstellung `13.6`):**
   - Markiere am abgezogenen Box-Ausgangsschlauch z. B. `120 mm` vor dem Schlauchende am Filament, fördere exakt `100 mm` und miss die tatsächlich geschobene Strecke:
     $$\text{rotation\_distance}_{\text{neu}} = \text{rotation\_distance}_{\text{alt}} \times \frac{\text{gemessene Strecke in mm}}{100}$$
2. **`sensor_to_gears` prüfen (Voreinstellung `680` mm, `sensor_to_gears_catch: 150` mm):**
   - Stecke die 4 PTFE-Schläuche wieder fest in die Creator-5-Eingänge (`T0`–`T3`).
   - Der Weg vom oberen Creator-5-Filamentschalter (`load` / `pin_tool_start`) bis zu den Extruder-Zahnrädern beträgt beim Creator 5 ca. **680 mm** (plus `tool_stn: 70` mm von den Zahnrädern bis zur Düse).
   - Starte im aufgeheizten, gehomten Zustand (`G28`) einen Einzel-Ladetests mit `TOOL_LOAD LANE=lane1 TEMP=215`:
     - Das Filament fährt erst bis zum C5-Filamentschalter, danach `530 mm` schnell durch das PTFE-Rohr und die letzten `150 mm` synchron mit dem Extruder in die Zahnräder.
     - Greift der Extruder zu früh (Rattern) → `sensor_to_gears` in `10–20 mm`-Schritten verkleinern. Greift der Extruder noch nicht → `sensor_to_gears` leicht erhöhen.

### Schritt 4b: PTFE-Länge Box → Drucker (`dist_hub`) einstellen

`dist_hub` ist die **Länge des PTFE-Schlauchs (in mm) zwischen dem Slot-Sensor der Box (`prep`) und dem Filamentsensor des Creator 5 (`load`)**, getrennt pro Lane. Damit fördert das Plugin beim Einlegen (`prep_load`), beim Laden (`load`) und beim Auswerfen (`eject`):

1. **Schnell:** mit `long_moves_speed` (Vorgabe `80` mm/s) in Abschnitten von `fast_move_chunk` (`100` mm) über `dist_hub - prep_load_margin` mm. Zwischen den Abschnitten wird der Sensor geprüft.
2. **Fein:** in `short_move_dis`-Schritten (AFC-Standard `10` mm) höchstens `load_search_dist` (`200` mm) weit, bis der `load`-Sensor auslöst.
3. **Wird der Sensor nicht erreicht:** Es kommt eine Fehlermeldung in der Konsole und die Slot-LED wird rot (es läuft nicht mehr still ins Leere).

Bei Erfolg meldet die Konsole z. B. `lane1: load sensor reached after 1130 mm (dist_hub=1150 mm)`. Diesen Messwert kannst du direkt als `dist_hub` übernehmen. Zum schnellen Ausprobieren ohne Neustart geht auch `SET_HUB_DIST LANE=lane1 LENGTH=1150` (gilt bis zum nächsten Neustart).

> **Wichtig: `config/plugins/qidi-box.cfg` nicht direkt bearbeiten.** Diese Datei ist ein schreibgeschützter Symlink (eine Verknüpfung), den `oc-plugin` verwaltet und bei jedem Update ersetzt. Ob `SAVE_HUB_DIST` den Wert dauerhaft und richtig speichert, ist für dieses Plugin nicht geprüft; trage den Wert lieber selbst wie unten beschrieben ein.

**Update-sichere, bearbeitbare Anpassung: `qidi_box_user.cfg`**

Lege im selben Ordner wie `printer.cfg` (also eine Ebene über `plugins/`) die Datei `qidi_box_user.cfg` an. Das Plugin lädt sie automatisch als **letzten** Abschnitt (`[include ../qidi_box_user.cf[g]]`). Fehlt die Datei, ist das kein Fehler: Das `[g]` ist ein Glob-Muster (Platzhalter), und Kalicos `configfile.py` meldet fehlende Dateien nur dann als Fehler, wenn kein Platzhalter im Pfad steht. Beispiel:

```ini
# qidi_box_user.cfg  (neben printer.cfg, wird von oc-plugin-Updates nicht angefasst)
[AFC_stepper lane1]
dist_hub: 1150

[AFC_stepper lane2]
dist_hub: 1180

[afc_qidi_box QidiBox_1]
long_moves_speed: 80
load_search_dist: 250
```

Nur die Werte eintragen, die du ändern willst. Alle anderen kommen weiter aus der Plugin-Config. Danach `FIRMWARE_RESTART` ausführen.

*Alternative:* Dieselben Abschnitte kannst du auch direkt in `printer.cfg` eintragen: **nach** der Zeile `[include plugins/*.cfg]` und **oberhalb** des `#*# <---------------------- SAVE_CONFIG ---------------------->`-Blocks. Hinweis: Weil das Plugin `qidi_box_user.cfg` zuletzt lädt, haben die Werte dort Vorrang vor denselben Werten in `printer.cfg`.

---

### Schritt 5: Trockner-PID-Kalibrierung (`PROFILE=calibrated`) & Trockner-Befehle

Kalico benötigt für `[heater_generic QidiBox_1_dryer]` zwingend ein **benanntes PID-Profil (`PROFILE=calibrated`)**, damit `SAVE_CONFIG` die Werte sauber in `printer.cfg` (`#*# [pid_profile QidiBox_1_dryer calibrated]`) ablegt, ohne mit inkludierten Plugin-Dateien zu kollidieren.

1. **Einmalige PID-Kalibrierung bei geschlossener Box durchführen:**
   ```gcode
   QIDIBOX_DRYER_PID_CALIBRATE TARGET=55
   ```
   Warte, bis die Kalibrierung in der Konsole als abgeschlossen gemeldet wird (dauert bei der großen Luftkammer einige Minuten), und speichere danach mit:
   ```gcode
   SAVE_CONFIG
   ```
   Ab dem nächsten Neustart erkennt und aktiviert das Plugin das Profil `calibrated` beim Klipper-Start vollautomatisch.

2. **Trockner im Alltag starten & stoppen:**
   ```gcode
   # Trocknen bei 50 °C für 240 Minuten (4 Stunden) ohne Spulenrotation:
   AFC_QIDIBOX_DRY UNIT=QidiBox_1 TEMP=50 DURATION=240 ROTATE=0

   # Trocknen bei 55 °C für 300 Minuten MIT periodischer Rotation komplett freier Spulen:
   AFC_QIDIBOX_DRY UNIT=QidiBox_1 TEMP=55 DURATION=300 ROTATE=1

   # Trockner und Spulenrotation jederzeit sofort ausschalten:
   AFC_QIDIBOX_DRY_STOP UNIT=QidiBox_1
   ```

---

## 4. Fehlerbehebung (Troubleshooting)

| Symptom / Fehlermeldung | Ursache | Lösung |
| :--- | :--- | :--- |
| **`mcu 'QidiBox_1': Unable to connect`** nach Neustart oder mit USB-Kamera/Stick | `/dev/ttyACM0` hat sich durch ein weiteres USB-Gerät verschoben. | Per SSH `ls /dev/serial/by-id/` ausführen und in `config/qidi_box.cfg` unter `[mcu QidiBox_1]` den eindeutigen Pfad `serial: /dev/serial/by-id/usb-Klipper_stm32f402xx_...` eintragen. |
| **Luftsensor `QidiBox_1_dryer_air` liefert Aussetzer, Sprünge oder I2C-Fehler** | Kalicos Standard-`AHT2X`-Treiber verwirft gestörte Frames nicht per CRC-8 (oder Box wurde auf Mainline-Klipper umgeflasht). | In `config/qidi_box.cfg` unter `[temperature_sensor QidiBox_1_dryer_air]` auf **`sensor_type: AHT20_F`** wechseln und unter `[afc_qidi_box QidiBox_1]` `dryer_humidity_sensor: qidi_aht20 QidiBox_1_dryer_air` aktivieren. *(Nur falls die Box auf Mainline-Klipper umgeflasht wurde: `i2c_bus: i2c3` auskommentieren und `i2c_software_scl_pin: QidiBox_1:AHT_SCL` + `i2c_software_sda_pin: QidiBox_1:AHT_SDA` aktivieren.)* |
| **Extruder zieht Filament im Druck schwer / leichte Unterextrusion bei vollen 1-kg-Spulen** | Standardmäßig schaltet die Box nach dem Laden in den Freilauf (`sync_during_print: False`), sodass der Extruder allein durch ~1,8 m PTFE zieht. | In `config/qidi_box.cfg` unter `[afc_qidi_box QidiBox_1]` **`sync_during_print: True`** setzen (`FIRMWARE_RESTART`). Dadurch fördert der aktive Box-Stepper während des gesamten Drucks 1:1 synchron mit dem Extruder mit. |
| **Slot 1 (`lane1`) zuckt nur / dreht bei `STEPPER_BUZZ` nicht** | Abweichende `STEP`/`DIR`-Belegung auf einer Board-Revision (`PC14` vs. `PC13`). | In `[board_pins QidiBox_1]` `M1_STEP=PC13, M1_DIR=PC14` tauschen und mit `STEPPER_BUZZ STEPPER="AFC_stepper lane1"` erneut prüfen. |
| **`AFC_QIDIBOX_DRY` bricht sofort mit Fehler ab** | Zieltemperatur `> 65 °C`, Box-MCU offline oder einer der Schutz-NTCs (`heater_a`/`heater_b`) meldet `< 5 °C` bzw. `> 125 °C`. | `TEMP` zwischen `20` und `65` wählen und in Fluidd/Mainsail prüfen, dass `QidiBox_1_heater_a` und `QidiBox_1_heater_b` plausible Raumtemperaturen anzeigen. |
