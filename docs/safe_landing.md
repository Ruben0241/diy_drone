# Höhe halten und Safe Landing

Stand 26.12.2026 (v0.3.2). Erster Flug mit v0.3.1: Höhe halten funktionierte (±0.2 m), die Landung sprang am Boden wieder hoch und die Motoren gingen nicht von selbst aus. v0.3.2 behebt das in der Simulation, **geflogen ist sie noch nicht**.
Ab Werk ausgeschaltet (`hold_ch 0`, `land_ch 0`). Dann verhält sich die Firmware genau wie vorher.

## Was es macht

| | Höhe halten | Safe Landing |
|---|---|---|
| Lage | waagrecht (Angle-Mode), Sticks bis 30° | waagrecht, Sticks erst nach dem Loslassen, bis 15° |
| Höhe | bleibt, Gasstick = steigen/sinken (max. 1 m/s) | sinkt mit 1.5 m/s, unter 5 m mit 0.5 m/s |
| Ende | Schalter aus | am Boden gehen die Motoren von selbst aus, oder Schalter aus = Abbruch, bleibt dann stehen |
| Ort | **driftet mit dem Wind** (kein GPS) | **driftet mit dem Wind** |

- Der Arm-Schalter schaltet die Motoren immer sofort aus, auch während der Landung.
- Funkverlust während Safe Landing: Die Drohne landet selbst fertig (`land_failsafe 1`). **Ohne Funk lässt sie sich dann nicht mehr stoppen.** Nach spätestens 3 Minuten gehen die Motoren aus.
- Funkverlust sonst (normaler Flug, Höhe halten): Motoren sofort aus, wie bisher.
- Landung abbrechen: Schalter aus. Die Drohne bleibt stehen (Anzeige `GAS?`), bis der Gasstick ungefähr auf Schwebegas steht (±4 %). Dann übernimmt der Pilot ohne Ruck. Ist «Höhe halten» eingeschaltet, bleibt sie in diesem Modus.
- Steht sie beim Abbruch schon am Boden, gilt sofort der Stick.
- Höhe halten lässt sich nur im Flug einschalten. War der Schalter schon beim Start ein: zuerst aus, dann ein.
- Mit eingeschaltetem Safe-Landing-Schalter lässt sich die Drohne nicht armen.

## Wenn das Barometer fehlt

| Situation | Verhalten | Anzeige auf der Funke |
|---|---|---|
| Höhe halten, Barometer fällt aus | Pilot übernimmt, Gas vom Stick | ANGL |
| Safe Landing ohne Barometer eingeschaltet | nur waagrecht, **Gas bleibt beim Piloten** | NOBARO |
| Barometer fällt während der Landung aus | sinkt mit festem Gas weiter, **Motoren am Boden selbst ausschalten** (zusätzlich ohne Funk: Motoren aus nach 10 s + 2 s pro Meter Höhe) | LAND! |

## Funktionsweise (`src/core/alt.c`)

1. Der Beschleunigungssensor (1 kHz) wird zu Geschwindigkeit und Höhe integriert, das Barometer korrigiert langsam (1 rad/s).
2. Höhenfehler → Soll-Steiggeschwindigkeit → Gas (PI-Regler um das im Flug gelernte Schwebegas).
3. Boden erkannt: Gas mindestens 15 % unter dem Schwebegas, keine Beschleunigung, zusammen 1 s lang.
   Die Höhe zählt nicht, weil das Barometer am Boden durch den Propellerwind falsch misst.

## Propellerwind am Boden (Logs 25–29 vom 26.12.2026)

- Am Boden misst das Barometer mit laufenden Propellern bis zu **12 m zu tief**, ab etwa 0.5 m Höhe ist der Fehler weg. Die Simulation hatte 0.8 m angenommen.
- Folge in v0.3.1: Der Regler glaubte kurz vor dem Aufsetzen, die Drohne stürze ab, und gab Gas. Beim Start stand die geschätzte Höhe auf −10 m und brauchte mehrere Sekunden zum Erholen.
- v0.3.2: Vor dem Abheben zählt das Barometer nicht (Höhe 0). Fällt der Wert plötzlich mehr als 0.8 m unter die Schätzung, führt nur der Beschleunigungssensor, höchstens 1.5 s (bei der Landung in Bodennähe 5 s).
- Beträgt der Sprung bei der Landung mehr als 1.5 m, ist der Boden nah: Das Gas geht nie mehr über das Schwebegas und nimmt ab, sobald die Drohne steht.
- Zusätzlich hilft offenporiger Schaumstoff auf dem Barometer.

## Einrichten

```
set nav_i2c 1      (2, wenn der Kompass an T3/R3 angeschlossen ist)
set hold_ch <Kanal>
set land_ch <Kanal>
save
reboot
nav
```

Bereich wie bei Arm und Angle: `hold_min_us`/`hold_max_us`, `land_min_us`/`land_max_us` (Standard 1700–2100 µs).

## Tests an der Drohne, in dieser Reihenfolge

Ohne Propeller:

1. `i2cscan` und `nav`: Zeigt `baro` DPS310 oder BMP280? Ohne Barometer hier aufhören.
2. ACC auf einer waagrechten Fläche kalibrieren. Ein Fehler von 1° lässt die Drohne schon bei Windstille abdriften.
3. Barometer: mit `nav` den Druck `pa` am Boden und 2 m höher ablesen, dreimal abwechselnd. Er sinkt um ca. 12 Pa pro Meter. `h_m` taugt dafür nicht: Solange nicht gearmt ist, wird der Nullpunkt laufend nachgeführt (`nav_on_baro`), erst beim Armen bleibt er fest.
4. Safe-Landing-Schalter ein: Armen muss gesperrt sein.
5. Armen, wenig Gas, Safe Landing ein: Motoren müssen nach wenigen Sekunden ausgehen.

Mit Propellern, windstill, grosse Wiese:

6. Normal 1 Minute in 2–3 m schweben, Log auslesen: Passen `h_m` und `v_mps` zum Flug? Erst dann weiter.
7. Höhe halten in 3 m, Finger am Schalter.
8. Safe Landing aus 3 m, danach aus 5 m und 10 m.
9. Erst wenn das zuverlässig klappt: Safe Landing aus 2–3 m, dann die Funke ausschalten. Abstand halten, niemand in der Nähe.

Das Barometer sollte vor Propellerwind und Licht geschützt sein (offenporiger Schaumstoff).

## Aufzeichnung

Das Log enthält 50-mal pro Sekunde Höhe, Geschwindigkeit, Sollwert und Gas, ab v0.3.2 auch die Beschleunigung nach oben und den Zustand (am Boden, Barometer übergangen, Bodennähe). `buildb_log.py` schreibt sie nach `..._hoehe.csv`.

## Simulation

```bash
python tools/sim/test_sim.py                       # Tests
python tools/sim/alt_sim.py --out sim_ergebnisse   # Szenarien, Tabelle, Diagramm
```

Rauschen, Vibration, Wind und Propellerwind am Barometer sind Schätzungen. Die Simulation ersetzt die Tests oben nicht.

## Quellen

- BMP280: Bosch-Datenblatt, Kap. 3.11 und 8.1 (mit Rechenbeispiel geprüft)
- Anschluss des Barometers an I2C1: Betaflight-Konfiguration `GEPRCF722`. An der eigenen Drohne noch nicht geprüft
