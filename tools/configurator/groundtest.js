/*
 * groundtest.js - Auswertung des Bodentests (ohne Oberflaeche, testbar mit Node)
 *
 * Grundsaetze:
 *  - Gemessen wird nur nach start(). Vorher und nach dem Ergebnis passiert nichts.
 *  - Kippen: Der Beschleunigungssensor (kennt "unten") prueft das Gyro. Damit laesst sich eine
 *    falsche Handbewegung (-> wiederholen) von einem falschen Vorzeichen (-> Fehler) unterscheiden.
 *  - Eine Korrektur wird erst angeboten, wenn derselbe Fehler zweimal nacheinander gemessen wurde.
 */
(function (root) {
  'use strict';
  const DEG = 180 / Math.PI;
  const bip = v => (v - 992) / 819;
  const accRoll = t => Math.atan2(t.acc_y, t.acc_z) * DEG;
  const accPitch = t => Math.asin(Math.max(-1, Math.min(1, -t.acc_x / (Math.hypot(t.acc_x, t.acc_y, t.acc_z) || 1)))) * DEG;
  const quiet = (t, lim) => Math.abs(t.gyro_r) < lim && Math.abs(t.gyro_p) < lim && Math.abs(t.gyro_y) < lim;

  const STEPS = [
    { id: 'level', kind: 'level', title: 'Gerade hinstellen', pic: 'flat', how: ['Drohne auf eine ebene Fläche stellen.', 'Nicht berühren.'], go: 'Nicht berühren' },
    { id: 'tilt_roll', kind: 'tilt', axis: 'r', title: 'Rechte Seite nach unten', pic: 'roll', param: 'gyro_sign_roll',
      how: ['Drohne waagrecht in die Hand nehmen, Nase von dir weg.', 'Nach dem Countdown: rechte Seite etwa 45° nach unten kippen und so halten.'], go: 'Rechte Seite nach unten kippen und halten', wrong: 'die linke Seite nach unten' },
    { id: 'tilt_pitch', kind: 'tilt', axis: 'p', title: 'Nase nach unten', pic: 'pitch', param: 'gyro_sign_pitch',
      how: ['Drohne waagrecht in die Hand nehmen, Nase von dir weg.', 'Nach dem Countdown: Nase etwa 45° nach unten kippen und so halten.'], go: 'Nase nach unten kippen und halten', wrong: 'die Nase nach oben' },
    { id: 'turn_yaw', kind: 'turn', title: 'Nach links drehen', pic: 'yaw', param: 'gyro_sign_yaw',
      how: ['Drohne flach hinstellen oder halten.', 'Nach dem Countdown: von oben gesehen nach links drehen (gegen den Uhrzeigersinn), etwa eine Vierteldrehung, dann halten.'], go: 'Nach links drehen und halten', wrong: 'nach rechts' },
    { id: 'stick_roll', kind: 'stick', ch: 0, key: 'sp_r', expect: 1, title: 'Rechter Stick nach rechts', pic: 'stickR', param: 'stick_sign_roll',
      how: ['Drohne hinlegen, Funke in die Hand.', 'Rechten Stick ganz nach rechts drücken und kurz halten.'], go: 'Rechten Stick ganz nach rechts', wrong: 'nach links' },
    { id: 'stick_pitch', kind: 'stick', ch: 1, key: 'sp_p', expect: 1, title: 'Rechter Stick nach vorne', pic: 'stickU', param: 'stick_sign_pitch',
      how: ['Rechten Stick ganz nach vorne (oben) drücken und kurz halten.'], go: 'Rechten Stick ganz nach vorne', wrong: 'nach hinten' },
    { id: 'stick_yaw', kind: 'stick', ch: 3, key: 'sp_y', expect: -1, title: 'Linker Stick nach rechts', pic: 'stickR', param: 'stick_sign_yaw',
      how: ['Linken Stick ganz nach rechts drücken und kurz halten.', 'Gas dabei unten lassen.'], go: 'Linken Stick ganz nach rechts', wrong: 'nach links' },
    { id: 'arm', kind: 'arm', title: 'Arm-Schalter ein und aus', pic: 'arm', motors: true,
      how: ['Drohne hinlegen, Finger weg. Gas ganz unten.', 'Arm-Schalter ein, 2 Sekunden warten, dann aus.'], go: 'Arm-Schalter einschalten' },
    { id: 'failsafe', kind: 'failsafe', title: 'Funke ausschalten', pic: 'radio',
      how: ['Arm-Schalter aus lassen.', 'Funke ausschalten, warten bis die Anzeige wechselt, dann wieder einschalten.'], go: 'Funke jetzt ausschalten' },
  ];

  const T = { countdown: 3000, still: 600, stillMax: 15000, moveMax: 20000, hold: 400, longMax: 90000 };

  class Measure {
    /* opt: { armOn(t) -> bool } */
    constructor(step, now, opt = {}) {
      this.s = step; this.opt = opt; this.t0 = now; this.result = null;
      this.since = null; this.last = null; this.g = { r: 0, p: 0, y: 0 };
      this.phase = ['tilt', 'turn'].includes(step.kind) ? 'countdown' : 'still';
      this.msg = '';
    }
    _phase(p, now) { this.phase = p; this.t0 = now; this.since = null; }
    _end(status, text, extra) { this.result = Object.assign({ status, text }, extra); this.phase = 'done'; return this.result; }
    /* Bedingung muss ms lang erfuellt sein */
    _for(ok, now, ms) { if (!ok) { this.since = null; return false; } if (this.since === null) this.since = now; return now - this.since >= ms; }
    remaining(now) { return Math.max(0, Math.ceil((T.countdown - (now - this.t0)) / 1000)); }

    feed(t, now) {
      if (this.result) return this.result;
      const s = this.s, el = now - this.t0;
      const dt = this.last === null ? 0 : Math.min(0.2, Math.max(0, (t.t_ms - this.last) / 1000));
      this.last = t.t_ms;
      const needRx = ['stick', 'arm'].includes(s.kind) || (s.kind === 'failsafe' && this.phase === 'still');
      if (needRx && t.failsafe) return this._end('retry', 'Keine Verbindung zur Funke. Funke einschalten und Akku anstecken, dann wiederholen.');
      if (['level', 'tilt', 'turn'].includes(s.kind) && t.armed) return this._end('retry', 'Die Drohne ist scharf. Arm-Schalter aus, dann wiederholen.');

      if (this.phase === 'countdown') { if (el >= T.countdown) this._phase('still', now); return null; }

      if (this.phase === 'still') {
        if (s.kind === 'stick') {
          if (this._for([0, 1, 3].every(c => Math.abs(bip(t.ch[c])) < 0.12), now, 300)) { this._phase('move', now); return null; }
          if (el > T.stillMax) return this._end('retry', 'Die Sticks stehen nicht in der Mitte. Loslassen und wiederholen.');
          this.msg = 'Sticks loslassen'; return null;
        }
        if (s.kind === 'arm') {
          if (this.opt.armOn(t) || t.armed) return this._end('retry', 'Der Arm-Schalter war schon ein. Ausschalten und wiederholen.');
          if (bip(t.ch[2]) > -0.88) return this._end('retry', 'Gas ist nicht ganz unten. Gas runter und wiederholen.');
          this._phase('move', now); return null;
        }
        if (s.kind === 'failsafe') {
          if (t.armed) return this._end('retry', 'Die Drohne ist scharf. Arm-Schalter aus, dann wiederholen.');
          this._phase('move', now); return null;
        }
        this.msg = 'Ruhig halten';
        const upright = t.acc_z > 0.85;
        if (this._for(quiet(t, 8) && (s.kind === 'level' || upright), now, s.kind === 'level' ? 1000 : T.still)) {
          if (s.kind === 'level') {
            const r = accRoll(t), p = accPitch(t);
            return Math.abs(r) <= 3 && Math.abs(p) <= 3
              ? this._end('pass', `Lage gut: Roll ${r.toFixed(1)}°, Pitch ${p.toFixed(1)}°. Kalibrieren nicht nötig.`)
              : this._end('level', `Lage zeigt Roll ${r.toFixed(1)}°, Pitch ${p.toFixed(1)}°. Steht die Drohne wirklich gerade? Dann kalibrieren, sonst gerade hinstellen und wiederholen.`);
          }
          this.a0 = { r: accRoll(t), p: accPitch(t) }; this.g = { r: 0, p: 0, y: 0 }; this._phase('move', now);
        } else if (el > T.stillMax) return this._end('retry', upright ? 'Die Drohne war zu unruhig. Ruhig halten und wiederholen.' : 'Die Drohne war am Anfang nicht waagrecht. Gerade halten und wiederholen.');
        return null;
      }

      /* ---------- Phase move ---------- */
      if (s.kind === 'failsafe') {
        if (t.failsafe) this.lost = true;
        if (this.lost && !t.failsafe) return this._end('pass', 'Ausfall erkannt, Verbindung wieder da.');
        this.msg = this.lost ? 'Erkannt. Funke wieder einschalten' : s.go;
        return el > T.longMax ? this._end('retry', 'Kein Funkausfall erkannt. Wiederholen.') : null;
      }
      if (s.kind === 'arm') {
        const on = this.opt.armOn(t);
        if (on && !this.on) { this.on = true; this.onAt = now; }
        if (t.armed) this.armed = true;
        if (this.on && !this.armed && now - this.onAt > 1500) return this._end('retry', 'Schalter erkannt, aber die Drohne armt nicht. Den Grund zeigt der Tab Übersicht.');
        if (this.on && this.armed && !on && !t.armed) return this._end('pass', 'Ein und aus erkannt.');
        this.msg = this.armed ? 'Scharf. Jetzt wieder ausschalten' : s.go;
        return el > T.moveMax ? this._end('retry', this.armed ? 'Der Schalter wurde nicht ausgeschaltet. Ausschalten und wiederholen.' : 'Kein Arm-Schalter erkannt (Kanal prüfen: Tab Empfänger).') : null;
      }
      this.msg = s.go;
      if (el > T.moveMax) return this._end('retry', 'Keine deutliche Bewegung erkannt. Weiter bewegen und wiederholen.');

      if (s.kind === 'stick') {
        const v = [0, 1, 3].map(c => [c, bip(t.ch[c])]);
        const big = v.reduce((a, b) => (Math.abs(b[1]) > Math.abs(a[1]) ? b : a));
        if (!this._for(Math.abs(big[1]) > 0.7, now, 300)) return null;
        if (big[0] !== s.ch) return this._end('retry', 'Das war ein anderer Stick oder eine andere Richtung. Wiederholen.');
        const sign = Math.sign(t[s.key]);
        return sign === s.expect ? this._end('pass', 'Richtung stimmt.', { value: t[s.key] })
          : this._end('wrong', `Gemessen: ${s.wrong}. Falsch gedrückt? Dann einfach wiederholen.`, { value: t[s.key] });
      }

      this.g.r += t.gyro_r * dt; this.g.p += t.gyro_p * dt; this.g.y += t.gyro_y * dt;

      if (s.kind === 'turn') {
        if (!this._for(Math.abs(this.g.y) > 50 && quiet(t, 25), now, T.hold)) return null;
        return this.g.y > 0 ? this._end('pass', `Richtung stimmt (${this.g.y.toFixed(0)}°).`, { value: this.g.y })
          : this._end('wrong', `Gemessen: ${s.wrong}. Falsch gedreht? Dann einfach wiederholen.`, { value: this.g.y });
      }
      /* tilt */
      const d = { r: accRoll(t) - this.a0.r, p: accPitch(t) - this.a0.p };
      const a = s.axis, o = a === 'r' ? 'p' : 'r';
      if (!this._for(Math.max(Math.abs(d.r), Math.abs(d.p)) > 25 && quiet(t, 25), now, T.hold)) return null;
      if (Math.abs(d[a]) < 25 || Math.abs(d[o]) > 0.7 * Math.abs(d[a])) return this._end('retry', 'Das war schräg oder die falsche Richtung. Gerade kippen und wiederholen.');
      const ratio = this.g[a] / d[a];
      if (Math.abs(ratio) < 0.5 || Math.abs(ratio) > 1.6) return this._end('retry', 'Messung unklar. Zügig in einer Bewegung kippen, dann halten.');
      if (ratio < 0) return this._end('fault', 'Gyro und Lagesensor widersprechen sich.', { value: this.g[a] });
      if (d[a] < 0) return this._end('retry', `Du hast ${s.wrong} gekippt. Wiederholen.`, { opposite: true });
      return this._end('pass', `Richtung stimmt (${d[a].toFixed(0)}°).`, { value: d[a] });
    }
  }

  /* Korrektur nur nach zwei gleichen Fehlern nacheinander anbieten */
  class GroundTest {
    constructor() { this.reset(); }
    reset() { this.started = false; this.i = 0; this.res = {}; this.bad = {}; this.m = null; }
    get step() { return STEPS[this.i]; }
    begin() { this.reset(); this.started = true; }
    start(now, opt) { delete this.res[this.step.id]; this.m = new Measure(this.step, now, opt); }
    cancel() { this.m = null; }
    go(i) { this.m = null; this.i = Math.max(0, Math.min(STEPS.length, i)); }
    skip() { this.res[this.step.id] = { status: 'skip', text: 'übersprungen' }; this.go(this.i + 1); }
    feed(t, now) {
      if (!this.started || !this.m || !this.step) return null;
      const r = this.m.feed(t, now);
      if (!r) return null;
      const id = this.step.id;
      if (r.status === 'fault' || r.status === 'wrong') { this.bad[id] = (this.bad[id] || 0) + 1; r.canFix = this.bad[id] >= 2; }
      else if (r.status === 'pass') this.bad[id] = 0;
      this.res[id] = r; this.m = null;
      return r;
    }
    fixed() { const id = this.step.id; this.bad[id] = 0; delete this.res[id]; }
    get passed() { return STEPS.every(s => this.res[s.id]?.status === 'pass'); }
  }

  const API = { STEPS, Measure, GroundTest, T };
  if (typeof module !== 'undefined' && module.exports) module.exports = API; else root.GTL = API;
})(typeof window !== 'undefined' ? window : globalThis);
