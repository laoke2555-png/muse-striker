// muse-striker — Season 3 Armor controller for battle.training
// Draft: missile + mbt + drone + scout (12 pts).
//  - drone spots (36-tile sensor) and stays out of trouble
//  - missile locks from range (drone spots for it via data link)
//  - MBT holds objectives and fights halted (zero dispersion when still)
//  - scout caps flanks fast and hunts drones (anti-air)
// Navigation: BFS flow fields per objective, computed once in hello().
// Everything is read from h.rules at runtime; nothing hard-coded.

const FP = 65536, FULL = 4096;

let R, MAP, SIDE, SPAWN, MW, MH;
let flows = [];      // per-objective Int32Array distance fields
let objList = [];    // objectives from hello, same order as o.objectives
let centreIdx = -1;  // objective closest to map centre
let mem = new Map(); // contact id -> {kind,x,y,heading,speed,hpFrac,tick}
let assign = {};     // unit id -> objective index
let smokeWait = {};  // unit id -> tick when it started holding outside smoke
let centre = [0, 0];

function dist(ax, ay, bx, by) { return Math.hypot(bx - ax, by - ay); }
function angleTo(ax, ay, bx, by) { return Math.round((Math.atan2(by - ay, bx - ax) / (2 * Math.PI)) * FULL) & (FULL - 1); }
function angDiff(a, b) { let d = (b - a) & (FULL - 1); return d > FULL / 2 ? d - FULL : d; }
function clamp(v, lo, hi) { return v < lo ? lo : v > hi ? hi : v; }

function passableTile(tx, ty) {
  if (tx < 0 || ty < 0 || tx >= MW || ty >= MH) return false;
  return (R.terrainSpeed[MAP.terrain[ty * MW + tx]] ?? 0) > 0;
}

// 4-connected BFS from (tx0,ty0) over passable tiles. 4-connected on purpose:
// hulls cannot slip diagonally between two blocking tiles that touch at a corner.
function bfsField(tx0, ty0) {
  const distF = new Int32Array(MW * MH).fill(-1);
  const q = new Int32Array(MW * MH);
  let qh = 0, qt = 0;
  const s = ty0 * MW + tx0;
  distF[s] = 0; q[qt++] = s;
  while (qh < qt) {
    const cur = q[qh++];
    const cx = cur % MW, cy = (cur / MW) | 0;
    const nd = distF[cur] + 1;
    if (cx + 1 < MW) { const n = cur + 1; if (distF[n] === -1 && passableTile(cx + 1, cy)) { distF[n] = nd; q[qt++] = n; } }
    if (cx - 1 >= 0) { const n = cur - 1; if (distF[n] === -1 && passableTile(cx - 1, cy)) { distF[n] = nd; q[qt++] = n; } }
    if (cy + 1 < MH) { const n = cur + MW; if (distF[n] === -1 && passableTile(cx, cy + 1)) { distF[n] = nd; q[qt++] = n; } }
    if (cy - 1 >= 0) { const n = cur - MW; if (distF[n] === -1 && passableTile(cx, cy - 1)) { distF[n] = nd; q[qt++] = n; } }
  }
  return distF;
}

// Next flow-field step for a unit towards objective i; null when arrived/unreachable.
function flowStep(u, fi) {
  const tx = Math.floor(u.x / FP), ty = Math.floor(u.y / FP);
  if (tx < 0 || ty < 0 || tx >= MW || ty >= MH) return null;
  const f = flows[fi];
  const cur = f[ty * MW + tx];
  if (cur <= 0) return null;
  let best = cur, bx = tx, by = ty;
  if (tx + 1 < MW) { const d = f[ty * MW + tx + 1]; if (d !== -1 && d < best) { best = d; bx = tx + 1; by = ty; } }
  if (tx - 1 >= 0) { const d = f[ty * MW + tx - 1]; if (d !== -1 && d < best) { best = d; bx = tx - 1; by = ty; } }
  if (ty + 1 < MH) { const d = f[(ty + 1) * MW + tx]; if (d !== -1 && d < best) { best = d; bx = tx; by = ty + 1; } }
  if (ty - 1 >= 0) { const d = f[(ty - 1) * MW + tx]; if (d !== -1 && d < best) { best = d; bx = tx; by = ty - 1; } }
  if (best === cur) return null;
  return [bx * FP + FP / 2, by * FP + FP / 2];
}

// Steer/throttle order towards a point (fan-out around obstacles when direct is blocked).
function moveOrder(u, spec, tx, ty, canMove) {
  if (!canMove) return {};
  let want = angleTo(u.x, u.y, tx, ty);
  const offsets = [0, 341, -341, 683, -683, 1024, -1024];
  for (const off of offsets) {
    const a = (want + off) & (FULL - 1);
    const rad = (a / FULL) * 2 * Math.PI;
    const px = u.x + Math.cos(rad) * FP * 1.5, py = u.y + Math.sin(rad) * FP * 1.5;
    const ptx = Math.floor(px / FP), pty = Math.floor(py / FP);
    if (passableTile(ptx, pty)) { want = a; break; }
  }
  const d = angDiff(u.heading, want);
  const steer = clamp(Math.round((d / (spec.turnRate || 34)) * FP), -FP, FP);
  const throttle = Math.abs(d) > 512 ? Math.round(FP * 0.2) : FP;
  if (u.blocked) return { steer: FP, throttle: -FP };
  return { steer, throttle };
}

const KIND_VALUE = { apc: 100, artillery: 95, missile: 90, mbt: 80, engineer: 50, scout: 40, drone: 30 };
function targetValue(c) { return KIND_VALUE[c.kind] ?? 30; }

// Best currently-seen contact for a shooter at (x,y): value, hp and range aware.
function pickTarget(contacts, x, y, maxRange) {
  let best = null, bestScore = -1;
  for (const c of contacts) {
    const d = dist(x, y, c.x, c.y);
    if (d > maxRange) continue;
    const score = targetValue(c) * (2 - (c.hpFrac || FP) / FP) / (1 + d / (10 * FP));
    if (score > bestScore) { bestScore = score; best = c; }
  }
  return best;
}

// Lead point for a direct gun: where the target will be when the shell arrives.
function leadPoint(u, c, shellSpeed) {
  const d = dist(u.x, u.y, c.x, c.y);
  const flight = shellSpeed > 0 ? d / shellSpeed : 0;
  const sp = c.speed || 0;
  const rad = ((c.heading || 0) / FULL) * 2 * Math.PI;
  return [Math.round(c.x + Math.cos(rad) * sp * flight), Math.round(c.y + Math.sin(rad) * sp * flight)];
}

// Is any friendly unit near the firing line from (x,y) to (px,py)? (Season 3 friendly fire.)
function friendlyInLine(x, y, px, py, meId, units) {
  const dx = px - x, dy = py - y;
  const len2 = dx * dx + dy * dy;
  if (len2 === 0) return false;
  for (const f of units) {
    if (!f.alive || f.id === meId) continue;
    const t = clamp(((f.x - x) * dx + (f.y - y) * dy) / len2, 0, 1);
    const cx = x + dx * t, cy = y + dy * t;
    if (dist(f.x, f.y, cx, cy) < 2.5 * FP) return true;
  }
  return false;
}

globalThis.controller = {
  draft(h) {
    const d = h.draft;
    if (!d) return undefined;
    const pick = ["missile", "mbt", "drone", "scout"];
    const cost = pick.reduce((c, k) => c + (d.costs[k] ?? 99), 0);
    return cost <= d.budget && pick.every(k => d.roster.includes(k)) ? pick : undefined;
  },

  hello(h) {
    R = h.rules; MAP = h.map; SIDE = h.side;
    MW = MAP.width; MH = MAP.height;
    SPAWN = h.map.spawns[SIDE];
    centre = [Math.floor(MW / 2) * FP + FP / 2, Math.floor(MH / 2) * FP + FP / 2];
    objList = h.objectives || [];
    flows = [];
    let bestCentre = Infinity;
    centreIdx = -1;
    for (let i = 0; i < objList.length; i++) {
      const o = objList[i];
      flows.push(bfsField(Math.floor(o.x / FP), Math.floor(o.y / FP)));
      const dc = dist(o.x, o.y, centre[0], centre[1]);
      if (dc < bestCentre) { bestCentre = dc; centreIdx = i; }
    }
    mem = new Map(); assign = {}; smokeWait = {};
  },

  tick(o) {
    const tick = o.tick;
    const units = [];
    const myUnits = o.units.filter(u => u.alive);
    const specs = {};
    for (const u of myUnits) specs[u.kind] = R.units[u.kind] || {};

    // contact memory (20 s)
    for (const c of o.contacts) {
      mem.set(c.id, { kind: c.kind, x: c.x, y: c.y, heading: c.heading, speed: c.speed, hpFrac: c.hpFrac, tick });
    }
    for (const [id, m] of mem) if (tick - m.tick > 400) mem.delete(id);

    // --- objective assignment for ground cappers (mbt, scout, apc, engineer) ---
    // Converge on the heavy objective when the enemy holds or contests it:
    // a dug-in APC scores double, and one unit feeding in alone loses the duel.
    const cappers = myUnits.filter(u => u.kind === "mbt" || u.kind === "scout" || u.kind === "apc" || u.kind === "engineer");
    let heavyIdx = -1, heavyW = -1;
    for (let i = 0; i < objList.length; i++) {
      const ob = o.objectives[i];
      if (!ob) continue;
      const w = ob.weight || 1;
      if (w > heavyW) { heavyW = w; heavyIdx = i; }
    }
    const heavyHot = heavyIdx >= 0 && o.objectives[heavyIdx] &&
      (o.objectives[heavyIdx].owner !== SIDE || o.objectives[heavyIdx].state === "contested");
    const heldByUs = new Set();
    for (let i = 0; i < objList.length; i++) {
      const ob = o.objectives[i];
      if (!ob) continue;
      for (const u of myUnits) {
        if (dist(u.x, u.y, ob.x, ob.y) <= (ob.radius || R.hill.radius)) { if (ob.owner === SIDE) heldByUs.add(i); }
      }
    }
    const taken = new Set();
    for (const u of cappers) {
      // converge on the hot heavy objective instead of spreading thin
      if (heavyHot && (u.kind === "mbt" || u.kind === "scout")) { assign[u.id] = heavyIdx; taken.add(heavyIdx); continue; }
      const cur = assign[u.id];
      let curScore = -1;
      if (cur !== undefined && objList[cur]) {
        const ob = o.objectives[cur];
        if (ob) {
          const w = (cur === centreIdx && tick < 500) ? 0 : (ob.weight || 1);
          curScore = w / (1 + dist(u.x, u.y, ob.x, ob.y) / (8 * FP)) * (ob.state === "contested" ? 1.5 : 1) * (heldByUs.has(cur) ? 1.2 : 1);
        }
      }
      let bestIdx = cur, bestScore = curScore;
      for (let i = 0; i < objList.length; i++) {
        if (taken.has(i) && i !== cur) continue;
        const ob = o.objectives[i];
        if (!ob) continue;
        const w = (i === centreIdx && tick < 500) ? 0 : (ob.weight || 1);
        if (w === 0) continue;
        let s = w / (1 + dist(u.x, u.y, ob.x, ob.y) / (8 * FP));
        if (ob.state === "contested") s *= 1.5;
        if (heldByUs.has(i) && cur !== i) s *= 0.6;
        if (s > bestScore * 1.5 || bestIdx === undefined) { bestScore = s; bestIdx = i; }
      }
      if (bestIdx !== undefined) { assign[u.id] = bestIdx; taken.add(bestIdx); }
    }

    // priority target overall (seen now) for missile positioning
    let prio = null;
    for (const c of o.contacts) {
      const v = targetValue(c);
      if (!prio || v > targetValue(prio)) prio = c;
    }
    let prioMem = prio;
    if (!prioMem) {
      let bv = -1;
      for (const m of mem.values()) { if (m.kind && (KIND_VALUE[m.kind] ?? 0) > bv) { bv = KIND_VALUE[m.kind] ?? 0; prioMem = m; } }
    }

    for (const u of myUnits) {
      const spec = specs[u.kind] || {};
      const gun = spec.gun || {};
      const order = { id: u.id };

      // --- artillery dodge: incoming shells override everything ---
      let dodge = null;
      for (const inc of o.incoming || []) {
        if (inc.ticks < 50 && dist(u.x, u.y, inc.x, inc.y) < 4 * FP) { dodge = inc; break; }
      }
      if (dodge && o.canMove) {
        const away = angleTo(dodge.x, dodge.y, u.x, u.y);
        const rad = (away / FULL) * 2 * Math.PI;
        const m = moveOrder(u, spec, u.x + Math.cos(rad) * FP * 5, u.y + Math.sin(rad) * FP * 5, true);
        Object.assign(order, m);
        units.push(order);
        continue;
      }

      if (u.kind === "drone") {
        // spotter: orbit the heavy objective (where the fight is) and stay out of trouble
        let threat = null, td = Infinity;
        for (const c of o.contacts) { const d = dist(u.x, u.y, c.x, c.y); if (d < td) { td = d; threat = c; } }
        if (threat && td < 12 * FP) {
          const away = angleTo(threat.x, threat.y, u.x, u.y);
          const rad = (away / FULL) * 2 * Math.PI;
          Object.assign(order, moveOrder(u, spec, u.x + Math.cos(rad) * FP * 6, u.y + Math.sin(rad) * FP * 6, o.canMove));
        } else {
          const anchor = (heavyIdx >= 0 && objList[heavyIdx]) ? [objList[heavyIdx].x, objList[heavyIdx].y] : centre;
          const orbit = (tick * 0.02) % (2 * Math.PI);
          const px = anchor[0] + Math.cos(orbit) * FP * 12, py = anchor[1] + Math.sin(orbit) * FP * 12;
          Object.assign(order, moveOrder(u, spec, px, py, o.canMove));
        }
        units.push(order);
        continue;
      }

      if (u.kind === "missile") {
        // keep a 22-tile standoff from the priority target; lock every tick
        const lockNeeded = gun.lockTicks || 50;
        let tgt = null;
        if (prio) {
          const d = dist(u.x, u.y, prio.x, prio.y);
          if (d >= (gun.minRange || 6 * FP) && d <= (gun.maxRange || 40 * FP)) tgt = prio;
        }
        if (tgt) order.target = tgt.id;
        const anchor = prioMem || prio;
        if (anchor) {
          const d = dist(u.x, u.y, anchor.x, anchor.y);
          const want = 22 * FP;
          if (d > 30 * FP) {
            Object.assign(order, moveOrder(u, spec, anchor.x, anchor.y, o.canMove));
          } else if (d < 14 * FP) {
            const away = angleTo(anchor.x, anchor.y, u.x, u.y);
            const rad = (away / FULL) * 2 * Math.PI;
            Object.assign(order, moveOrder(u, spec, u.x + Math.cos(rad) * FP * 6, u.y + Math.sin(rad) * FP * 6, o.canMove));
          }
          // else hold still: better lock stability
        } else {
          const step = flowStep(u, assign[u.id] ?? 0);
          if (step) Object.assign(order, moveOrder(u, spec, step[0], step[1], o.canMove));
        }
        if (tgt && u.lockTarget === tgt.id && (u.lockTicks || 0) >= lockNeeded && u.reload === 0 && u.ammo !== 0) {
          order.fire = true;
        }
        units.push(order);
        continue;
      }

      if (u.kind === "artillery") {
        // indirect: shell the best remembered target, keep range
        let tgt = prioMem;
        if (tgt) {
          const d = dist(u.x, u.y, tgt.x, tgt.y);
          const minR = gun.minRange || 10 * FP, maxR = gun.maxRange || 60 * FP;
          if (d < minR * 1.2) {
            const away = angleTo(tgt.x, tgt.y, u.x, u.y);
            const rad = (away / FULL) * 2 * Math.PI;
            Object.assign(order, moveOrder(u, spec, u.x + Math.cos(rad) * FP * 5, u.y + Math.sin(rad) * FP * 5, o.canMove));
          } else if (u.reload === 0 && u.ammo !== 0 && d >= minR && d <= maxR) {
            order.fire = [tgt.x, tgt.y];
          }
        }
        units.push(order);
        continue;
      }

      // --- direct fighters: mbt, scout, apc, engineer ---
      const maxR = gun.maxRange || 30 * FP;
      const tgt = pickTarget(o.contacts, u.x, u.y, maxR);
      const myObj = assign[u.id];
      const ob = myObj !== undefined ? o.objectives[myObj] : null;

      // drones are the scout's prey (anti-air); MBT ignores them (cannot hit)
      let shoot = tgt;
      if (shoot && shoot.kind === "drone" && u.kind !== "scout" && !(spec.secondary && spec.secondary.antiAir)) shoot = null;

      const inObj = ob && dist(u.x, u.y, ob.x, ob.y) <= (ob.radius || R.hill.radius);
      const haltToFire = u.kind === "mbt" && shoot && dist(u.x, u.y, shoot.x, shoot.y) <= 26 * FP;

      // smoke on the objective: don't drive in blind. Hold 10 tiles out until it
      // clears, but push in anyway after 400 ticks of waiting (smoke expires).
      let smoked = false;
      if (ob) {
        for (const s of o.smokes || []) {
          if (dist(s.x, s.y, ob.x, ob.y) < (s.radius || 0) + (ob.radius || R.hill.radius)) { smoked = true; break; }
        }
      }
      let holdForSmoke = false;
      if (smoked && !inObj) {
        if (smokeWait[u.id] === undefined) smokeWait[u.id] = tick;
        if (tick - smokeWait[u.id] < 400 && dist(u.x, u.y, ob.x, ob.y) <= 10 * FP) holdForSmoke = true;
      } else {
        delete smokeWait[u.id];
      }

      if (!haltToFire && !holdForSmoke && myObj !== undefined && ob && !inObj && o.canMove) {
        const step = flowStep(u, myObj);
        if (step) Object.assign(order, moveOrder(u, spec, step[0], step[1], true));
        else Object.assign(order, moveOrder(u, spec, ob.x, ob.y, true));
      }
      // else: hold position (brake by omitting throttle)

      if (shoot && u.reload === 0 && u.ammo !== 0) {
        const d = dist(u.x, u.y, shoot.x, shoot.y);
        const lp = leadPoint(u, shoot, gun.shellSpeed || 2 * FP);
        const wantA = angleTo(u.x, u.y, lp[0], lp[1]);
        const aimed = Math.abs(angDiff(u.turret, wantA)) <= (gun.aimTolerance || 102);
        // MBT only fires halted (zero dispersion); scouts fire on the move
        const still = u.kind !== "mbt" || (u.speed || 0) < 0.15 * FP;
        if (aimed && still && d <= maxR && !friendlyInLine(u.x, u.y, lp[0], lp[1], u.id, myUnits)) {
          order.aimAt = lp;
          order.fire = true;
        } else if (aimed) {
          order.aimAt = lp;
        }
      } else if (shoot) {
        const lp = leadPoint(u, shoot, gun.shellSpeed || 2 * FP);
        order.aimAt = lp;
      }
      units.push(order);
    }
    return { units };
  },
};
