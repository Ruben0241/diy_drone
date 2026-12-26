# Return Home mit der eigenen Firmware

Branch `return-home`. Stand 22.12.2026: **Stufe 1 ist programmiert und auf dem PC getestet, noch nicht mit dem echten Modul.**
Die Drohne fliegt damit noch nicht von selbst zurück.

| Stufe | Inhalt | Stand |
|---|---|---|
| 1 | GPS, Kompass, Barometer lesen, Startpunkt merken, aufzeichnen, Position an die Funke | programmiert |
| 2 | Höhe halten, dazu einfaches Safe Landing ohne GPS | programmiert, nur simuliert ([safe_landing.md](safe_landing.md)) |
| 3 | Position halten | offen |
| 4 | Zurückfliegen, nur per Schalter | offen |
| 5 | Landen, Auslösen bei Funkverlust | offen |

Stufe 1 verändert weder Sollwerte noch Motoren, Stufe 2 erst mit gesetztem Schalterkanal. Ab Werk ist alles ausgeschaltet.
Bei Funkverlust gehen die Motoren weiterhin sofort aus.

## Bauteil: GEPRC GEP-M10-DQ (GPS u-blox M10, Kompass QMC5883L, Barometer DPS310)

Anschluss nach der Anleitung des TAKER F722 BLS 60A V2. Akku ab, nach Beschriftung verdrahten:

| Modul | Flightcontroller |
|---|---|
| 5V | 5V |
| GND | GND |
| TX | R4 |
| RX | T4 |
| SCL | SCL |
| SDA | SDA |

Antenne nach oben, weg von Akkukabeln, ESC und Spannungswandlern.

## Einrichten (Propeller ab, CLI im Configurator)

```
set gps_uart 4
set nav_i2c 1
save
reboot
nav
```

1. `nav` zeigt alle Sensoren. Draussen muss `sats` nach einigen Minuten über 8 steigen.
2. Kompass oder Barometer «nicht gefunden»: `i2cscan`. Erwartet werden 0x0D und 0x76 oder 0x77.
3. Einbaurichtung: Drohne flach hinstellen, Nase nach Norden (Handy-Kompass, 2 m Abstand). `heading` muss ungefähr 0 zeigen und
   beim Drehen im Uhrzeigersinn zunehmen (Osten = 90). Sonst `mag_align` 0 bis 7 durchprobieren (4 bis 7: Modul auf dem Kopf).
4. `magcal`: 30 s in alle Richtungen drehen, draussen, weg von Metall. Danach `save` und Punkt 3 wiederholen.
5. Barometer: Drohne 1 m anheben. Der Druck `pa` sinkt um ca. 12 Pa.
6. Störung durch Motorstrom: erst im Log nach dem Schwebeflug prüfen (`heading_deg` darf beim Gasgeben nicht springen).

Vor dem Armen warten, bis `nav` ok=1 und mindestens 8 Satelliten zeigt. Nur dann wird der Startpunkt gesetzt.

## Auswertung

`tools/analysis/buildb_log.py` schreibt neben dem Fluglog eine Datei `..._nav.csv` (10 Hz).

## Quellen

- Anschluss: Anleitung GEPRC TAKER F722 BLS 60A V2 (rotorama.com)
- UBX-Protokoll: u-blox M10 Interface Description, UBX-21035062
- Barometer: Infineon DPS310 Datenblatt, Kap. 4.9 und 8.11
- Zahlenwerte (Register, Schlüssel) verglichen mit Betaflight, Linux-Treiber `dps310.c` und SparkFun-Bibliothek, kein Code übernommen
