/* Tests fuer groundtest.js: simulierte Handbewegungen und Funke */
'use strict';
const { GroundTest, STEPS } = require('../groundtest.js');
let n = 0, bad = 0;
const ok = (c, m) => { n++; if (!c) { bad++; console.log('FEHLER: ' + m); } };
const R = Math.PI / 180;
class Sim {
  constructor(sign = { r: 1, p: 1, y: 1 }) { this.t = 0; this.r = 0; this.p = 0; this.y = 0; this.sign = sign; this.ch = [992, 992, 172, 992, 172, 172, 172, 172]; this.fs = false; this.armed = false; }
  frame(dr = 0, dp = 0, dy = 0) {
    this.t += 20; this.r += dr; this.p += dp; this.y += dy;
    return { t_ms: this.t, armed: this.armed, failsafe: this.fs, gyro_r: dr * 50 * this.sign.r, gyro_p: dp * 50 * this.sign.p, gyro_y: dy * 50 * this.sign.y,
      acc_x: -Math.sin(this.p * R), acc_y: Math.sin(this.r * R) * Math.cos(this.p * R), acc_z: Math.cos(this.r * R) * Math.cos(this.p * R),
      sp_r: (this.ch[0] - 992) / 819 * 400, sp_p: (this.ch[1] - 992) / 819 * 400, sp_y: -(this.ch[3] - 992) / 819 * 400, ch: this.ch };
  }
}
const at = id => STEPS.findIndex(s => s.id === id);
const armOn = t => t.ch[4] > 1311;
function run(g, s, moves) { let r = null; for (const [cnt, ...d] of moves) for (let k = 0; k < cnt && !r; k++) r = g.feed(s.frame(...d), s.t); return r; }
const begin = (id) => { const g = new GroundTest(); g.begin(); g.go(at(id)); return g; };

{ /* ohne Start passiert nichts */
  const g = new GroundTest(), s = new Sim();
  run(g, s, [[20], [30, 2, 2, 2], [50]]); ok(!Object.keys(g.res).length, 'vor dem Start keine Auswertung');
  g.begin(); run(g, s, [[30, -2, 0, 0], [50]]); ok(!Object.keys(g.res).length, 'ohne «Messung starten» keine Auswertung');
}
{ /* richtig kippen, wiederholen */
  const g = begin('tilt_roll'), s = new Sim(); g.start(s.t);
  let r = run(g, s, [[200], [20, 2], [40]]); ok(r?.status === 'pass', 'Roll richtig');
  run(g, s, [[20, -4], [50]]); ok(g.res.tilt_roll.status === 'pass', 'nach dem Ergebnis nichts mehr ändern');
  s.r = 0; g.start(s.t); ok(!g.res.tilt_roll, 'Wiederholen löscht das Ergebnis'); r = run(g, s, [[200], [20, 2], [40]]); ok(r?.status === 'pass', 'Wiederholung');
}
{ /* Bewegung waehrend Countdown zaehlt nicht */
  const g = begin('tilt_pitch'), s = new Sim(); g.start(s.t);
  const r = run(g, s, [[30, 0, -1], [30, 0, 1], [140], [20, 0, 2], [40]]); ok(r?.status === 'pass', 'Countdown ignoriert Bewegung');
}
{ /* falsche Handbewegung: nie eine Korrektur */
  const g = begin('tilt_pitch'), s = new Sim();
  for (let k = 0; k < 4; k++) { s.p = 0; g.start(s.t); const r = run(g, s, [[200], [20, 0, -2], [40]]); ok(r?.status === 'retry' && !r.canFix, 'falsch gekippt -> wiederholen, keine Korrektur'); }
  s.p = 0; g.start(s.t); const r = run(g, s, [[200], [20, 2, 0], [40]]); ok(r?.status === 'retry', 'falsche Achse'); 
}
{ /* Vorzeichen wirklich falsch: Korrektur erst beim zweiten Mal */
  const g = begin('tilt_pitch'), s = new Sim({ r: 1, p: -1, y: 1 });
  g.start(s.t); let r = run(g, s, [[200], [20, 0, 2], [40]]); ok(r?.status === 'fault' && !r.canFix, 'erster Fehler: nur wiederholen');
  s.p = 0; g.start(s.t); r = run(g, s, [[200], [20, 0, -2], [40]]); ok(r?.status === 'fault' && r.canFix, 'zweiter Fehler: Korrektur (auch bei falscher Handrichtung erkannt)');
  g.fixed(); s.sign.p = 1; s.p = 0; ok(!g.res.tilt_pitch, 'nach Korrektur neu messen'); g.start(s.t); r = run(g, s, [[200], [20, 0, 2], [40]]); ok(r?.status === 'pass', 'nach Korrektur ok');
}
{ const g = begin('turn_yaw'), s = new Sim(); g.start(s.t); let r = run(g, s, [[200], [45, 0, 0, 2], [40]]); ok(r?.status === 'pass', 'Yaw links');
  g.start(s.t); r = run(g, s, [[200], [45, 0, 0, -2], [40]]); ok(r?.status === 'wrong' && !r.canFix, 'Yaw rechts: wiederholen'); }
{ /* Sticks */
  const g = begin('stick_roll'), s = new Sim(); g.start(s.t); run(g, s, [[30]]); s.ch[0] = 1811; ok(run(g, s, [[30]])?.status === 'pass', 'Roll-Stick');
  s.ch[0] = 992; g.start(s.t); run(g, s, [[30]]); s.ch[1] = 1811; ok(run(g, s, [[30]])?.status === 'retry', 'falscher Stick');
  s.ch[1] = 992; g.go(at('stick_yaw')); g.start(s.t); run(g, s, [[30]]); s.ch[3] = 1811; ok(run(g, s, [[30]])?.status === 'pass', 'Yaw-Stick');
  s.fs = true; g.start(s.t); ok(run(g, s, [[2]])?.status === 'retry', 'ohne Funke');
}
{ /* Arm */
  const g = begin('arm'), s = new Sim(); g.start(s.t, { armOn }); run(g, s, [[10]]); s.ch[4] = 1811; run(g, s, [[3]]); s.armed = true; run(g, s, [[50]]); s.ch[4] = 172; s.armed = false;
  ok(run(g, s, [[5]])?.status === 'pass', 'Arm ein/aus');
  s.ch[4] = 1811; g.start(s.t, { armOn }); ok(run(g, s, [[3]])?.status === 'retry', 'Arm schon ein'); s.ch[4] = 172;
  g.start(s.t, { armOn }); run(g, s, [[5]]); s.ch[4] = 1811; ok(run(g, s, [[100]])?.status === 'retry', 'armt nicht'); s.ch[4] = 172;
  s.ch[2] = 600; g.start(s.t, { armOn }); ok(run(g, s, [[3]])?.status === 'retry', 'Gas nicht unten');
}
{ const g = begin('failsafe'), s = new Sim(); g.start(s.t); run(g, s, [[10]]); s.fs = true; run(g, s, [[50]]); s.fs = false; ok(run(g, s, [[5]])?.status === 'pass', 'Failsafe'); }
{ const g = begin('level'), s = new Sim(); g.start(s.t); ok(run(g, s, [[80]])?.status === 'pass', 'Lage gut'); s.r = 8; g.start(s.t); ok(run(g, s, [[80]])?.status === 'level', 'schief -> kalibrieren anbieten'); }
{ const g = begin('tilt_roll'), s = new Sim(); g.start(s.t); ok(run(g, s, [[1300]])?.status === 'retry', 'keine Bewegung -> Zeitablauf'); g.skip(); ok(g.res.tilt_roll.status === 'skip' && g.step.id === 'tilt_pitch', 'überspringen'); ok(!g.passed, 'übersprungen ist nicht bestanden'); }
console.log(`\n${n} Pruefungen, ${bad} Fehler`); process.exit(bad ? 1 : 0);
