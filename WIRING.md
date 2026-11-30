# STEVAL-VL53L9 ↔ ESP32-S3 DevKit (WROOM-2 N32R16V) – Verdrahtung

## Jumper auf dem STEVAL
- **JP3 / J3 (Host IO Select): Position 1-2 = 3V3** (Host-Seite der Level-Shifter auf 3,3 V).
  Auf 1V8 würden 3,3-V-Pegel des ESP in den 1,8-V-Eingang des PI4ULS3V204 gehen.

## Header J2 (8-polig, 2,54 mm)

| J2 Pin | Signal  | ESP32-S3 GPIO | Richtung | Bemerkung |
|-------:|---------|---------------|----------|-----------|
| 1 | GND     | GND           | –        | kurz, am besten 2 GND-Drähte |
| 2 | SDA     | **GPIO4**     | bidir.   | 2,2 kΩ Pull-up auf dem STEVAL vorhanden |
| 3 | SCL     | **GPIO5**     | out      | 2,2 kΩ Pull-up auf dem STEVAL vorhanden |
| 4 | AP_CLK  | **GPIO16**    | in (Mess) | 12-MHz-Quarzoszillator Y1 ist auf dem Board → ESP **nicht** treiben |
| 5 | XSHUT   | **GPIO6**     | out      | Low = HW-Standby, High = an |
| 6 | INTR    | **GPIO7**     | in       | Polarität undokumentiert, Code zählt Flanken |
| 7 | SYNC_IN | **GPIO15**    | in (frei)| nur für externen Trigger, sonst offen lassen |
| 8 | 3V3     | 3V3 (siehe unten) | –    | versorgt Sensor + LDOs (2V8/1V8/1V2) |

Vermeiden: GPIO3, GPIO46 (Strapping), GPIO35–37 (Octal PSRAM/Flash), GPIO47/48 (1,8-V-Domäne bei N32R16V).
Reserve: GPIO17, 18, 9, 10, 11, 13, 14.

## Versorgung
Auf dem STEVAL hängen VBAT_LDD und VBAT_RX direkt an 3V3, DVDD/AVDD/IOVDD über LDK130-LDOs ebenfalls an 3V3.

| Zustand | Strom an 3V3 (typ / max) |
|---|---|
| Ready to boot / Standby | ≈ 10 mA / 25 mA |
| Ranging (30 fps) | ≈ 205 mA / ≈ 670 mA, Peaks +50 % → **~1 A** |

- **Inbetriebnahme (I²C, ID lesen, Boot):** 3V3 vom DevKit reicht.
- **Ranging/Streaming:** separate 3,3-V-Quelle ≥ 1 A (Labornetzteil oder LDO/Buck aus 5 V), 100–470 µF nahe J2,
  **GND gemeinsam**, externe 3,3 V **nicht** mit dem 3V3-Pin des DevKits verbinden (kein Rückspeisen).
