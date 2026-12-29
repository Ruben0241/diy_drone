# Return Home mit der eigenen Firmware

Stand 30.12.2026 (v0.3.4, Branch `kompass`): **Stufe 1 ist programmiert und auf dem PC getestet, noch nicht mit dem echten Modul.**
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

## Bauteil: GEPRC GEP-M10-DQ (GPS u-blox M10, Kompass, Barometer DPS310)

Als Kompass kann laut Shop ein QMC5883L oder ein IST8310 verbaut sein. Die Firmware erkennt beide selbst,
dazu den Nachfolger QMC5883P.

Anschluss, Akku und USB ab, nach Beschriftung verdrahten:

| Modul | Flightcontroller |
|---|---|
| 5V | 5V |
| GND | GND |
| TX | R4 |
| RX | T4 |
| SCL | **T3** |
| SDA | **R3** |

Warum T3/R3 und nicht SCL/SDA: Auf dem Flightcontroller sitzt schon ein Barometer an SCL/SDA (0x76 oder 0x77).
Das Barometer im Modul kann die gleiche Adresse haben. Dann stören sich beide, und Höhe halten und Safe Landing
rechnen mit falschen Werten. An T3/R3 hat das Modul einen eigenen Bus (I2C2). Fällt es aus, bleibt das
Barometer auf dem Board davon unberührt. Das Barometer im Modul wird nicht benutzt.
UART3 ist damit belegt (war für den Sensor MTF-01 vorgesehen).

## Platzierung

- Waagrecht, Antenne nach oben, freie Sicht zum Himmel (nicht unter dem Akku).
- So weit wie möglich weg von Akkukabel, ESC, Motorkabeln und Summer, keine Stahlschrauben direkt daneben.
- Kanten parallel zur Drohne: `magalign` kennt nur Schritte von 90 Grad. Fest montieren, danach nicht mehr verschieben.

## Einrichten (Propeller ab, CLI im Configurator)

```
set nav_i2c 2
set gps_uart 4
save
reboot
nav
```

1. `nav`: bei `mag` steht der Name des Chips, bei `baro` weiterhin das Barometer auf dem Board.
   Draussen muss `sats` nach einigen Minuten über 8 steigen.
2. Kompass «nicht gefunden»: `i2cscan`. An T3/R3 erwartet: 0x0D (QMC5883L), 0x2C (QMC5883P) oder 0x0C bis 0x0F (IST8310),
   dazu 0x76 oder 0x77 (Barometer im Modul). Ist die Zeile leer: SCL und SDA vertauscht oder keine 5 V.
3. `magcal`: 30 s in alle Richtungen drehen, draussen, weg von Metall und Laptop. `feld` in `nav` liegt danach bei etwa 0.48.
4. `magalign`: Drohne waagrecht, Nase nach Norden (Handy-Kompass, danach 2 m weg). Findet die Einbaurichtung selbst.
5. `save`. Prüfen mit `nav`: `heading` Norden ca. 0, Osten 90, Süden 180, Westen 270.
6. Störung durch Motorstrom: im Log nach dem Schwebeflug (`heading_deg` darf beim Gasgeben nicht springen).

Alternative `nav_i2c 1`: Kompass an SCL/SDA. Nur wenn `i2cscan` vorher und nachher zeigt, dass die Barometer
verschiedene Adressen haben (2 Adressen 0x76 und 0x77).

Vor dem Armen warten, bis `nav` ok=1 und mindestens 8 Satelliten zeigt. Nur dann wird der Startpunkt gesetzt.

## Auswertung

`tools/analysis/buildb_log.py` schreibt neben dem Fluglog eine Datei `..._nav.csv` (10 Hz).

## Quellen

- Anschluss: Anleitung GEPRC TAKER F722 BLS 60A V2 (rotorama.com)
- UBX-Protokoll: u-blox M10 Interface Description, UBX-21035062
- Kompass-Register: verglichen mit Betaflight, PX4 und Adafruit-Bibliothek, kein Code übernommen
- Gleiche Barometer-Adresse: https://github.com/iNavFlight/inav/issues/10442
- Barometer: Infineon DPS310 Datenblatt, Kap. 4.9 und 8.11
- Zahlenwerte (Register, Schlüssel) verglichen mit Betaflight, Linux-Treiber `dps310.c` und SparkFun-Bibliothek, kein Code übernommen
