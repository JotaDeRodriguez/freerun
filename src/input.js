// Gamepad (standard mapping, PlayStation labels) + keyboard/mouse fallback.
//
// Pad:   L-stick move / legs (click L3 to sprint) · R-stick camera · L2/R2 ropes (hold)
//        Triangle climb · Cross jump (ground) / slide down (rope) · R1 climb boost
//        L1 free aim (hold: L-stick / R-stick aim the left / right web in a cone each) · R3 POV view · Options respawn · Share toggles help · touchpad / PS stage menu (D-pad, ✕, ○)
//        D-pad left aerial spawn picker
// KB/M:  WASD move / legs · mouse look (click to lock) · LMB/RMB ropes
//        E climb · Space jump / slide down · C climb boost · Ctrl sprint · Shift slow-mo · R respawn · H help

function deadzone(x, y, dz = 0.15) {
  const m = Math.hypot(x, y);
  if (m < dz) return [0, 0];
  const s = Math.min(1, (m - dz) / (1 - dz)) / m;
  return [x * s, y * s];
}

export class Input {
  constructor(el) {
    this.el = el;
    this.keys = new Set();
    this.mouse = [false, false, false];
    this.mdx = 0; this.mdy = 0;
    this.locked = false;
    this.trig = [false, false];
    this.prev = {};
    this.padName = '';
    this.noLock = false; // map mode: free cursor, no pointer lock
    this.wheel = 0;

    window.addEventListener('keydown', (e) => {
      this.keys.add(e.code);
      if (['Space', 'Tab', 'ShiftLeft'].includes(e.code)) e.preventDefault();
    });
    window.addEventListener('keyup', (e) => this.keys.delete(e.code));
    window.addEventListener('blur', () => { this.keys.clear(); this.mouse = [false, false, false]; });
    el.addEventListener('click', () => { if (!this.locked && !this.noLock) el.requestPointerLock?.(); });
    el.addEventListener('wheel', (e) => { this.wheel += Math.sign(e.deltaY); e.preventDefault(); }, { passive: false });
    document.addEventListener('pointerlockchange', () => {
      this.locked = document.pointerLockElement === el;
      if (!this.locked) this.mouse = [false, false, false];
    });
    document.addEventListener('mousemove', (e) => {
      if (!this.locked) return;
      this.mdx += e.movementX; this.mdy += e.movementY;
    });
    el.addEventListener('mousedown', (e) => { if (this.locked) this.mouse[e.button] = true; });
    document.addEventListener('mouseup', (e) => { this.mouse[e.button] = false; });
    el.addEventListener('contextmenu', (e) => e.preventDefault());
  }

  _pad() {
    const pads = navigator.getGamepads ? navigator.getGamepads() : [];
    let best = null;
    for (const p of pads) {
      if (!p || !p.connected) continue;
      if (!best || (p.mapping === 'standard' && best.mapping !== 'standard')) best = p;
    }
    return best;
  }

  poll() {
    const k = this.keys;
    const st = {
      move: { x: 0, y: 0 }, look: { x: 0, y: 0 },
      mouse: { dx: this.mdx, dy: this.mdy },
      rope: [false, false], climbUp: 0, jumpHeld: false,
      slowmo: false, respawn: false, help: false, sprint: false, boost: false, pad: false,
      menu: false, up: false, down: false, ok: false, back: false, trigVal: [0, 0],
      map: false, wheel: this.wheel, freeAim: false, aimStick: [{ x: 0, y: 0 }, { x: 0, y: 0 }],
    };
    this.wheel = 0;
    this.mdx = this.mdy = 0;

    const pad = this._pad();
    if (pad) {
      st.pad = true;
      this.padName = pad.id;
      const ax = pad.axes, bt = pad.buttons;
      const [lx, ly] = deadzone(ax[0] || 0, ax[1] || 0);
      const [rx, ry] = deadzone(ax[2] || 0, ax[3] || 0, 0.12);
      st.move.x = lx; st.move.y = ly;
      // slightly curved camera response for finer aiming
      st.look.x = rx * Math.abs(rx) * 0.6 + rx * 0.4;
      st.look.y = ry * Math.abs(ry) * 0.6 + ry * 0.4;
      const val = (i) => (bt[i] ? (bt[i].value ?? (bt[i].pressed ? 1 : 0)) : 0);
      const press = (i) => !!(bt[i] && bt[i].pressed);
      for (let h = 0; h < 2; h++) {
        const v = val(6 + h);
        if (!this.trig[h] && v > 0.4) this.trig[h] = true;
        else if (this.trig[h] && v < 0.2) this.trig[h] = false;
        st.rope[h] = this.trig[h];
        st.trigVal[h] = v; // analog pull (parachute lines)
      }
      st.climbUp = press(3) ? 1 : 0;
      st.jumpHeld = press(0);
      st.freeAim = press(4); // L1
      st.aimStick = [{ x: lx, y: ly }, { x: rx, y: ry }];
      st.respawn = press(9);
      st.help = press(8);
      st.sprint = press(10); // L3
      st.boost = press(5);   // R1
      st.pov = press(11);    // R3
      st.menu = press(17) || press(16); // touchpad click / PS
      st.up = press(12); st.down = press(13); st.ok = press(0); st.back = press(1);
      st.map = press(14); // D-pad left: aerial spawn picker
    }

    // keyboard / mouse (additive)
    let kx = 0, ky = 0;
    if (k.has('KeyA')) kx -= 1;
    if (k.has('KeyD')) kx += 1;
    if (k.has('KeyW')) ky -= 1;
    if (k.has('KeyS')) ky += 1;
    if (kx || ky) {
      const m = Math.hypot(kx, ky);
      st.move.x = kx / m; st.move.y = ky / m;
    }
    st.rope[0] = st.rope[0] || this.mouse[0] || k.has('KeyQ');
    st.rope[1] = st.rope[1] || this.mouse[2] || k.has('KeyF');
    if (this.mouse[0] || k.has('KeyQ')) st.trigVal[0] = 1;
    if (this.mouse[2] || k.has('KeyF')) st.trigVal[1] = 1;
    if (k.has('KeyE')) st.climbUp = 1;
    st.jumpHeld = st.jumpHeld || k.has('Space');
    st.slowmo = st.slowmo || k.has('ShiftLeft') || k.has('ShiftRight');
    st.respawn = st.respawn || k.has('KeyR');
    st.help = st.help || k.has('KeyH');
    st.sprint = st.sprint || k.has('ControlLeft') || k.has('ControlRight');
    st.boost = st.boost || k.has('KeyC');
    st.pov = st.pov || k.has('KeyV');
    st.menu = st.menu || k.has('KeyM');
    st.map = st.map || k.has('KeyP');
    st.up = st.up || k.has('ArrowUp'); st.down = st.down || k.has('ArrowDown');
    st.ok = st.ok || k.has('Enter'); st.back = st.back || k.has('Escape') || k.has('Backspace');

    // edges
    const edge = (name, now) => {
      const was = !!this.prev[name];
      this.prev[name] = now;
      return now && !was;
    };
    st.ropePressed = [edge('r0', st.rope[0]), edge('r1', st.rope[1])];
    st.jumpPressed = edge('jump', st.jumpHeld);
    st.respawnPressed = edge('respawn', st.respawn);
    st.helpPressed = edge('help', st.help);
    st.sprintPressed = edge('sprint', st.sprint);
    st.menuPressed = edge('menu', st.menu);
    st.povPressed = edge('pov', !!st.pov);
    st.mapPressed = edge('map', st.map);
    st.upPressed = edge('up', st.up); st.downPressed = edge('down', st.down);
    st.okPressed = edge('ok', st.ok); st.backPressed = edge('back', st.back);
    return st;
  }
}
