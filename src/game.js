// Score + objectives. Reads the body state once per frame; never touches physics.
//
// Score: while you're off the ground, points build with speed
//   (speed − 8 m/s)² × 0.05 per second, so 20 m/s ≈ 7/s, 35 m/s ≈ 36/s, 50 m/s ≈ 88/s.
//   Every 150 m travelled in the air adds 1 to the multiplier (max ×5).
//   Landing cleanly (0.25 s on your feet) banks points × multiplier.
//   A crash (decided by the physics: the body hitting something at ≥ 9 m/s, the
//   feet at ≥ 20 m/s, or sliding along the ground faster than 8 m/s / 15 m/s on
//   the feet) loses the unbanked combo and costs 50 + 25 per m/s over the limit.
const BONUS = 250, STAGE_BONUS = 500;
const OBJ_KEY = 'freerun.objectives', BEST_KEY = 'freerun.best.';

const near = (x, z, cx, cz, r) => Math.hypot(x - cx, z - cz) < r;

// value(g) → current value; done when value >= goal. g = the game state below.
const GENERAL = [
  { id: 'speed30', text: 'Reach 30 m/s (108 km/h)', goal: 30, value: (g) => g.speed },
  { id: 'air200', text: 'Travel 200 m without touching the ground', goal: 200, unit: 'm', value: (g) => g.airDist },
  { id: 'climb50', text: 'Climb 50 m of rope in one go', goal: 50, unit: 'm', value: (g) => g.ropeClimb },
  { id: 'wrap', text: 'Wrap a rope around a corner', goal: 1, value: (g) => (g.wraps ? 1 : 0) },
  { id: 'land20', text: 'Land from 20 m up without crashing', goal: 20, unit: 'm', value: (g) => g.lastLandDrop },
  { id: 'wing300', text: 'Glide 300 m in the wingsuit', goal: 300, unit: 'm', value: (g) => g.wingDist },
  { id: 'climb20', text: 'Climb at 20 m/s (both ropes + R1)', goal: 20, value: (g) => (g.bothRopes ? g.vy : 0) },
  { id: 'combo3', text: 'Bank a ×3 combo', goal: 3, value: (g) => g.lastBankMult },
  { id: 'wing50', text: 'Hit 50 m/s in the wingsuit', goal: 50, value: (g) => (g.wing ? g.speed : 0) },
  { id: 'bank500', text: 'Bank 500 points in one landing', goal: 500, value: (g) => g.lastBank },
];

const STAGE = {
  midtown: [
    { id: 'm.esb', text: 'Stand on the Empire State terrace (330 m)', goal: 1, value: (g) => (g.grounded && g.y > 325 && near(g.x, g.z, 153, 586, 70) ? 1 : 0) },
    { id: 'm.cpt', text: 'Stand on top of Central Park Tower (472 m)', goal: 1, value: (g) => (g.grounded && g.y > 455 ? 1 : 0) },
    { id: 'm.hy', text: 'Reach Hudson Yards (1.5 km west of Bryant Park)', goal: 1, value: (g) => (near(g.x, g.z, -1280, 670, 120) ? 1 : 0) },
  ],
  training: [
    { id: 't.tower', text: 'Stand on top of the climbing tower', goal: 1, value: (g) => (g.grounded && g.y > 119 && near(g.x, g.z, -70, -60, 9) ? 1 : 0) },
    { id: 't.steps', text: 'Reach the top step (40 m)', goal: 1, value: (g) => (g.grounded && g.y > 39 && g.x > 135 && g.x < 145 ? 1 : 0) },
    { id: 't.slalom', text: 'Fly the whole pillar slalom without touching the ground', goal: 1,
      value: (g) => (!g.grounded && g.segStart && g.segStart.x > 45 && g.segStart.x < 95 && g.segStart.z > -25 &&
        g.z < -265 && g.x > 40 && g.x < 100 ? 1 : 0) },
    { id: 't.big', text: 'Hit 40 m/s under the big-swing bridge', goal: 40,
      value: (g) => (g.x > -185 && g.x < -135 && g.z > -345 && g.z < -35 && g.y < 150 ? g.speed : 0) },
  ],
  proc: [
    { id: 'p.bridge', text: 'Stand on the skybridge', goal: 1, value: (g) => (g.grounded && g.y > 31 && Math.abs(g.x) < 10 && Math.abs(g.z) < 2.5 ? 1 : 0) },
  ],
};

const load = (k, d) => { try { const v = localStorage.getItem(k); return v == null ? d : JSON.parse(v); } catch { return d; } };
const save = (k, v) => { try { localStorage.setItem(k, JSON.stringify(v)); } catch { /* ignore */ } };

export class Game {
  constructor(stageId, flash) {
    this.stageId = stageId;
    this.flash = flash;
    this.objectives = [...(STAGE[stageId] || []), ...GENERAL];
    this.done = new Set(load(OBJ_KEY, []));
    this.progress = {}; // best value seen per objective (this session)
    this.total = 0;
    this.best = load(BEST_KEY + stageId, 0);
    this.reset();
  }

  reset() { // respawn: unbanked points are dropped, no penalty
    this.pending = 0; this.airDist = 0; this.mult = 1;
    this.groundTime = 0; this.crashCool = 0; this.air = false;
    this.maxY = -Infinity; this.segStart = null;
    this.ropeClimb = 0; this._ropeLen = [null, null];
    this.wingDist = 0;
    this.lastBank = 0; this.lastBankMult = 0; this.lastLandDrop = 0;
  }

  resetObjectives() { this.done.clear(); this.progress = {}; save(OBJ_KEY, []); }

  get combo() { return Math.round(this.pending * this.mult); }

  // ctx: { dt (sim s), com, vel, speed, grounded, ropes, wing, crash (severity, -1 = none) }
  update(c) {
    const dt = c.dt;
    if (dt <= 0) return;
    this.crashCool = Math.max(0, this.crashCool - dt);
    Object.assign(this, { speed: c.speed, x: c.com.x, y: c.com.y, z: c.com.z, vy: c.vel.y, grounded: c.grounded, wing: c.wing });

    // ---- crash
    const sev = c.crash;
    if (sev >= 0 && this.crashCool <= 0) {
      const pen = Math.round(50 + 25 * sev), lost = this.combo;
      this.total = Math.max(0, this.total - pen);
      this.pending = 0; this.airDist = 0; this.mult = 1; this.crashed = true;
      this.crashCool = 1.5;
      this.flash(`CRASH  −${pen}${lost ? `  ·  combo lost (${lost})` : ''}`, '#ff6b5a');
    }

    // ---- air / ground
    if (!c.grounded) {
      if (!this.air) { this.air = true; this.maxY = c.com.y; this.segStart = { x: c.com.x, z: c.com.z }; this.crashed = false; }
      this.groundTime = 0;
      this.airDist += c.speed * dt;
      this.maxY = Math.max(this.maxY, c.com.y);
      if (this.crashCool <= 0) this.pending += Math.max(0, c.speed - 8) ** 2 * 0.05 * dt;
      this.mult = Math.min(5, 1 + Math.floor(this.airDist / 150));
    } else {
      this.groundTime += dt;
      if (this.air && this.groundTime > 0.25) {
        this.air = false;
        const drop = this.maxY - c.com.y;
        if (!this.crashed) this.lastLandDrop = drop;
        const banked = this.combo;
        if (banked > 0) {
          this.total += banked;
          this.lastBank = banked; this.lastBankMult = this.mult;
          this.flash(`+${banked}${this.mult > 1 ? `  (×${this.mult})` : ''}`, '#7dff9a');
        }
        this.pending = 0; this.airDist = 0; this.mult = 1; this.segStart = null;
      }
    }

    // ---- rope climbing in one go (sum of reeled-in length while holding)
    let held = false;
    this.wraps = false;
    for (let h = 0; h < 2; h++) {
      const r = c.ropes[h];
      if (!r) { this._ropeLen[h] = null; continue; }
      held = true;
      if (r.wraps.length) this.wraps = true;
      if (this._ropeLen[h] != null && r.length < this._ropeLen[h]) this.ropeClimb += this._ropeLen[h] - r.length;
      this._ropeLen[h] = r.length;
    }
    if (!held) this.ropeClimb = 0;
    this.bothRopes = !!(c.ropes[0] && c.ropes[1]);

    // ---- wingsuit glide distance (horizontal)
    if (c.wing) this.wingDist += Math.hypot(c.vel.x, c.vel.z) * dt; else this.wingDist = 0;

    // ---- objectives
    for (const o of this.objectives) {
      if (this.done.has(o.id)) continue;
      const v = o.value(this);
      if (v > (this.progress[o.id] || 0)) this.progress[o.id] = v;
      if (v >= o.goal) {
        this.done.add(o.id);
        save(OBJ_KEY, [...this.done]);
        const b = o.id.includes('.') ? STAGE_BONUS : BONUS;
        this.total += b;
        this.flash(`✓ ${o.text}  +${b}`, '#ffd166');
      }
    }

    if (this.total > this.best) { this.best = this.total; save(BEST_KEY + this.stageId, this.best); }
  }

  // HUD panel (HTML string)
  html() {
    const fmt = (n) => Math.round(n).toLocaleString('en-US');
    const doneCount = this.objectives.filter((o) => this.done.has(o.id)).length;
    let s = `<span class="lbl">SCORE</span> <span class="big">${fmt(this.total)}</span>  <span class="lbl">best ${fmt(this.best)}</span>\n`;
    s += this.pending > 0.5
      ? `<span class="lbl">combo</span>  <span class="a">+${fmt(this.combo)}</span>  <span class="lbl">×${this.mult} · ${fmt(this.airDist)} m in the air</span>\n`
      : `<span class="lbl">combo</span>  <span class="lbl">— get some speed off the ground</span>\n`;
    s += `\n<span class="lbl">OBJECTIVES ${doneCount}/${this.objectives.length}</span>\n`;
    const open = this.objectives.filter((o) => !this.done.has(o.id)).slice(0, 4);
    if (!open.length) s += `<span class="a">all done on this stage!</span>\n`;
    for (const o of open) {
      const p = Math.min(1, (this.progress[o.id] || 0) / o.goal);
      const bar = o.goal > 1 ? `  <span class="bar"><i style="width:${(p * 100).toFixed(0)}%"></i></span>` : '';
      s += `□ ${o.text}${bar}\n`;
    }
    return s;
  }
}
