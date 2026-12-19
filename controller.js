// battle.training Armor controller (Season 3) — original bot, written for local testing.
// Strategy: three MBTs take the heavy centre (last MBT guards a weight-2+ home flank when
// there is no scout),
// stop-and-shoot (zero move dispersion), focus fire on the weakest ground target, hull facing
// the threat (front armour), lead moving targets, never waste MBT shells on drones (antiAir:false),
// friendly-fire lane check, artillery dodge, and pathfinding on precomputed Dijkstra distance
// fields that treat every terrain class with terrainSpeed == 0 as closed (buildings = class 8).
const FP = 65536, FULL = 4096;
let R, MAP, SIDE, FIELDS = [], CENTRE = 0, HOME_FLANK = -1, ENEMY_FLANK = -1;
let SPAWN, ESPAWN, memory = new Map(), lastContactTick = -9999, backoff = new Map(), COUNTS = {}, lastShellTick = -9999;

const dist = (ax, ay, bx, by) => Math.hypot(bx - ax, by - ay);
const angTo = (ax, ay, bx, by) => Math.round(Math.atan2(by - ay, bx - ax) / (2 * Math.PI) * FULL) & (FULL - 1);
const angDiff = (a, b) => { let d = (b - a) & (FULL - 1); return d > FULL / 2 ? d - FULL : d; };
const clamp = (v, lo, hi) => v < lo ? lo : v > hi ? hi : v;
function passableTile(tx, ty) {
  if (tx < 0 || ty < 0 || tx >= MAP.width || ty >= MAP.height) return false;
  return (R.terrainSpeed[MAP.terrain[ty * MAP.width + tx]] ?? 0) > 0;
}
// Dijkstra distance field from a goal point over passable tiles. Integer costs
// (10 = one plain tile, scaled by 1/terrainSpeed) with a bucket queue: fast in hello().
let PASS = null, COST = null;
function buildGrid() {
  const N = MAP.width * MAP.height;
  PASS = new Uint8Array(N); COST = new Uint8Array(N);
  for (let i = 0; i < N; i++) {
    const sp = R.terrainSpeed[MAP.terrain[i]] ?? 0;
    if (sp > 0) { PASS[i] = 1; COST[i] = Math.max(4, Math.round(10 * FP / sp)); }
  }
}
function makeField(gx, gy) {
  const W = MAP.width, H = MAP.height, N = W * H;
  const d = new Int32Array(N).fill(1e9);
  let sx = clamp(Math.floor(gx / FP), 0, W - 1), sy = clamp(Math.floor(gy / FP), 0, H - 1);
  if (!PASS[sy * W + sx]) { // nudge to nearest passable tile
    outer: for (let r = 1; r < 12; r++) for (let dy = -r; dy <= r; dy++) for (let dx = -r; dx <= r; dx++) {
      const nx = sx + dx, ny = sy + dy;
      if (nx >= 0 && ny >= 0 && nx < W && ny < H && PASS[ny * W + nx]) { sx = nx; sy = ny; break outer; }
    }
  }
  const MAXE = 40, buckets = [];
  for (let i = 0; i < MAXE + 1; i++) buckets.push([]);
  let cur = 0, pending = 1;
  d[sy * W + sx] = 0; buckets[0].push(sy * W + sx);
  while (pending > 0) {
    const b = buckets[cur % (MAXE + 1)];
    if (!b.length) { cur++; continue; }
    const i = b.pop(); pending--;
    if (d[i] !== cur) continue;
    const x = i % W, y = (i / W) | 0;
    for (let dy = -1; dy <= 1; dy++) for (let dx = -1; dx <= 1; dx++) {
      if (!dx && !dy) continue;
      const nx = x + dx, ny = y + dy;
      if (nx < 0 || ny < 0 || nx >= W || ny >= H) continue;
      const ni = ny * W + nx;
      if (!PASS[ni]) continue;
      if (dx && dy && (!PASS[y * W + nx] || !PASS[ny * W + x])) continue; // corner rule
      const nd = cur + (dx && dy ? (COST[ni] * 14 / 10 | 0) : COST[ni]);
      if (nd < d[ni]) { d[ni] = nd; buckets[nd % (MAXE + 1)].push(ni); pending++; }
    }
  }
  return d;
}
// Follow a distance field downhill; returns a waypoint a few tiles ahead.
function fieldWaypoint(field, u, lookTiles) {
  const W = MAP.width;
  let x = clamp(Math.floor(u.x / FP), 0, W - 1), y = clamp(Math.floor(u.y / FP), 0, MAP.height - 1);
  let best = field[y * W + x];
  if (best >= 1e9) return null;
  let px = x, py = y, travelled = 0;
  for (let step = 0; step < 40 && travelled < lookTiles; step++) {
    let bx = -1, by = -1, bd = best;
    for (let dy = -1; dy <= 1; dy++) for (let dx = -1; dx <= 1; dx++) {
      if (!dx && !dy) continue;
      const nx = px + dx, ny = py + dy;
      if (!passableTile(nx, ny)) continue;
      if (dx && dy && (!passableTile(px + dx, py) || !passableTile(px, py + dy))) continue;
      const nd = field[ny * W + nx];
      if (nd < bd) { bd = nd; bx = nx; by = ny; }
    }
    if (bx < 0) break;
    travelled += Math.hypot(bx - px, by - py); px = bx; py = by; best = bd;
    if (best < 6) break;
  }
  return [(px + 0.5) * FP, (py + 0.5) * FP, best];
}
function drive(order, u, spec, wx, wy, speedFrac) {
  const want = angTo(u.x, u.y, wx, wy);
  const d = angDiff(u.heading, want);
  order.steer = clamp(Math.round(d / Math.max(1, spec.turnRate) * FP), -FP, FP);
  const align = Math.abs(d) > 700 ? 0.15 : Math.abs(d) > 350 ? 0.55 : 1;
  order.throttle = Math.round(FP * (speedFrac ?? 1) * align);
  return d;
}
// Local steering to a dynamic point, fanning around impassable tiles (incl. buildings).
function driveLocal(order, u, spec, gx, gy, speedFrac) {
  let want = angTo(u.x, u.y, gx, gy);
  if (!spec.air) {
    const offs = [0, 256, -256, 512, -512, 768, -768, 1024, -1024, 1400, -1400];
    for (const off of offs) {
      const a = (want + off) & (FULL - 1), rad = a / FULL * 2 * Math.PI;
      const c = Math.cos(rad), s = Math.sin(rad);
      if (passableTile(Math.floor((u.x + c * FP * 1.6) / FP), Math.floor((u.y + s * FP * 1.6) / FP)) &&
          passableTile(Math.floor((u.x + c * FP * 3.2) / FP), Math.floor((u.y + s * FP * 3.2) / FP))) { want = a; break; }
    }
  }
  const d = angDiff(u.heading, want);
  order.steer = clamp(Math.round(d / Math.max(1, spec.turnRate) * FP), -FP, FP);
  const align = Math.abs(d) > 700 ? 0.15 : Math.abs(d) > 350 ? 0.55 : 1;
  order.throttle = Math.round(FP * (speedFrac ?? 1) * align);
}
function faceHull(order, u, spec, tx, ty) {
  const d = angDiff(u.heading, angTo(u.x, u.y, tx, ty));
  order.steer = clamp(Math.round(d / Math.max(1, spec.turnRate) * FP), -FP, FP);
  order.throttle = 0;
}
function predict(c, ticks) {
  const rad = c.heading / FULL * 2 * Math.PI;
  return [Math.round(c.x + Math.cos(rad) * c.speed * ticks), Math.round(c.y + Math.sin(rad) * c.speed * ticks)];
}
function laneBlocked(u, tx, ty, allies) {
  const dx = tx - u.x, dy = ty - u.y, len2 = dx * dx + dy * dy;
  if (len2 === 0) return false;
  for (const a of allies) {
    if (a.id === u.id || !a.alive || R.units[a.kind].air) continue;
    const t = ((a.x - u.x) * dx + (a.y - u.y) * dy) / len2;
    if (t < 0.05 || t > 0.95) continue;
    const px = u.x + dx * t, py = u.y + dy * t;
    if (dist(a.x, a.y, px, py) < FP * 1.15) return true;
  }
  return false;
}

globalThis.controller = {
  draft(h) {
    const d = h.draft; if (!d) return undefined;
    const pick = ["mbt", "mbt", "mbt"]; // 12 pts: three MBTs (tested best vs house bots; see README)
    const cost = pick.reduce((c, k) => c + (d.costs[k] ?? 99), 0);
    return cost <= d.budget && pick.every(k => d.roster.includes(k)) ? pick : undefined;
  },
  hello(h) {
    R = h.rules; MAP = h.map; SIDE = h.side;
    memory = new Map(); backoff = new Map(); lastContactTick = -9999; lastShellTick = -9999;
    COUNTS = {}; for (const u of h.units || []) COUNTS[u.kind] = (COUNTS[u.kind] ?? 0) + 1;
    const sp = MAP.spawns[SIDE], ep = MAP.spawns[1 - SIDE];
    SPAWN = [(sp[0] + 0.5) * FP, (sp[1] + 0.5) * FP];
    ESPAWN = [(ep[0] + 0.5) * FP, (ep[1] + 0.5) * FP];
    buildGrid();
    const objs = h.objectives || [];
    FIELDS = objs.map(o => makeField(o.x, o.y));
    CENTRE = 0; let bw = -1;
    objs.forEach((o, i) => { if (o.weight > bw) { bw = o.weight; CENTRE = i; } });
    HOME_FLANK = -1; ENEMY_FLANK = -1; let hd = Infinity, ed = Infinity;
    objs.forEach((o, i) => {
      if (i === CENTRE) return;
      const d1 = dist(SPAWN[0], SPAWN[1], o.x, o.y), d2 = dist(ESPAWN[0], ESPAWN[1], o.x, o.y);
      if (d1 < hd) { hd = d1; HOME_FLANK = i; }
      if (d2 < ed) { ed = d2; ENEMY_FLANK = i; }
    });
  },
  tick(o) {
    const orders = [];
    const allies = o.units.filter(u => u.alive);
    for (const c of o.contacts) { memory.set(c.id, { c, tick: o.tick }); lastContactTick = o.tick; }
    for (const [id, m] of memory) if (o.tick - m.tick > 300) memory.delete(id);
    const objs = o.objectives || [];
    const centre = objs[CENTRE];
    const centreHeld = centre && centre.owner === SIDE && centre.state === "held";
    const quiet = o.tick - lastContactTick > 250;
    // push the enemy flank only when centre + home flank are ours and nobody is shooting
    const home = HOME_FLANK >= 0 ? objs[HOME_FLANK] : null;
    const pushing = centreHeld && quiet && o.tick > 900 && (!home || home.owner === SIDE);
    const mainIdx = pushing && ENEMY_FLANK >= 0 ? ENEMY_FLANK : CENTRE;
    const main = objs[mainIdx];
    for (const inc of o.incoming || []) if (allies.some(u => dist(u.x, u.y, inc.x, inc.y) < FP * 7)) lastShellTick = o.tick;
    const shelling = o.tick - lastShellTick < 120;
    const groundContacts = o.contacts.filter(c => !R.units[c.kind]?.air);
    const airContacts = o.contacts.filter(c => R.units[c.kind]?.air);
    // focus target: weakest valuable ground unit (shared by all shooters)
    let focus = null, fs = -1e9;
    for (const c of groundContacts) {
      const val = { mbt: 50, missile: 46, artillery: 44, apc: 34, engineer: 30, scout: 22 }[c.kind] ?? 25;
      const s = val + (1 - c.hpFrac / FP) * 90;
      if (s > fs) { fs = s; focus = c; }
    }
    const kindIndex = {};
    for (const u of o.units) {
      if (!u.alive) continue;
      const spec = R.units[u.kind];
      const idx = kindIndex[u.kind] = (kindIndex[u.kind] ?? -1) + 1;
      const order = { id: u.id };
      // artillery dodge beats everything
      let dodge = null;
      for (const inc of o.incoming || []) if (dist(u.x, u.y, inc.x, inc.y) < FP * 4.2 && inc.ticks < 40) { dodge = inc; break; }
      const nearestGround = groundContacts.reduce((b, c) => (!b || dist(u.x, u.y, c.x, c.y) < dist(u.x, u.y, b.x, b.y)) ? c : b, null);
      const nd = nearestGround ? dist(u.x, u.y, nearestGround.x, nearestGround.y) : Infinity;

      if (o.canMove) {
        const bo = backoff.get(u.id);
        if (dodge && !spec.air) {
          const a = angTo(dodge.x, dodge.y, u.x, u.y) + 1024; // sideways out of the splash
          driveLocal(order, u, spec, u.x + Math.cos(a / FULL * 2 * Math.PI) * FP * 7, u.y + Math.sin(a / FULL * 2 * Math.PI) * FP * 7, 1);
        } else if (bo && o.tick < bo.until) {
          order.throttle = -Math.round(FP * 0.7); order.steer = bo.steer;
        } else if (u.kind === "drone") {
          // spotter: hover past the centre toward the enemy, keep standoff from contacts
          let gx = main ? main.x + (ESPAWN[0] - main.x) * 0.22 : ESPAWN[0];
          let gy = main ? main.y + (ESPAWN[1] - main.y) * 0.22 : ESPAWN[1];
          if (pushing && ENEMY_FLANK >= 0) { gx = objs[ENEMY_FLANK].x; gy = objs[ENEMY_FLANK].y; }
          const near = o.contacts.reduce((b, c) => (!b || dist(u.x, u.y, c.x, c.y) < dist(u.x, u.y, b.x, b.y)) ? c : b, null);
          if (near && dist(u.x, u.y, near.x, near.y) < FP * 23) {
            const a = angTo(near.x, near.y, u.x, u.y);
            gx = near.x + Math.cos(a / FULL * 2 * Math.PI) * FP * 27;
            gy = near.y + Math.sin(a / FULL * 2 * Math.PI) * FP * 27;
          }
          if (dist(u.x, u.y, gx, gy) > FP * 2.5) driveLocal(order, u, spec, gx, gy, 1);
          else { order.throttle = 0; order.steer = 0; }
        } else if (u.kind === "mbt" && !(COUNTS.scout > 0) && idx === (COUNTS.mbt ?? 1) - 1 &&
                   HOME_FLANK >= 0 && objs[HOME_FLANK].weight >= 2 && !pushing &&
                   !(centre && centre.state === "contested" && o.tick > 700)) {
          // no scout in the draft: last MBT guards the home flank (weight 2+) so the enemy
          // cannot win the score race with both flanks; rejoins if the centre is contested
          const fo = objs[HOME_FLANK];
          if (nearestGround && nd <= spec.gun.maxRange * 0.9) faceHull(order, u, spec, nearestGround.x, nearestGround.y);
          else if (dist(u.x, u.y, fo.x, fo.y) > fo.radius * 0.45) {
            const wp = fieldWaypoint(FIELDS[HOME_FLANK], u, 7);
            if (wp && wp[2] > 40) drive(order, u, spec, wp[0], wp[1], 1); else driveLocal(order, u, spec, fo.x, fo.y, 1);
          } else { order.throttle = 0; order.steer = 0; }
        } else if (u.kind === "scout" && idx === 0 && HOME_FLANK >= 0 && !pushing) {
          // home-flank holder / AA picket; flee MBTs, shoot drones
          const fo = objs[HOME_FLANK];
          if (nearestGround && nd < FP * 13 && nearestGround.kind === "mbt") {
            const a = angTo(nearestGround.x, nearestGround.y, SPAWN[0], SPAWN[1]);
            driveLocal(order, u, spec, u.x + Math.cos(a / FULL * 2 * Math.PI) * FP * 8, u.y + Math.sin(a / FULL * 2 * Math.PI) * FP * 8, 1);
          } else if (dist(u.x, u.y, fo.x, fo.y) > fo.radius * 0.45) {
            const wp = fieldWaypoint(FIELDS[HOME_FLANK], u, 7);
            if (wp) drive(order, u, spec, wp[0], wp[1], 1); else driveLocal(order, u, spec, fo.x, fo.y, 1);
          } else if (airContacts.length) faceHull(order, u, spec, airContacts[0].x, airContacts[0].y);
          else { order.throttle = 0; order.steer = 0; }
        } else {
          // main-body ground units
          const gun = spec.gun;
          const engageRange = gun.mode === "direct" ? gun.maxRange * 0.9 : gun.mode === "indirect" ? FP * 42 : FP * 10;
          const target = focus && dist(u.x, u.y, focus.x, focus.y) <= gun.maxRange * 1.25 ? focus : nearestGround;
          const td = target ? dist(u.x, u.y, target.x, target.y) : Infinity;
          if (u.kind === "artillery") {
            const back = main ? [main.x + (SPAWN[0] - main.x) * 0.45, main.y + (SPAWN[1] - main.y) * 0.45] : SPAWN;
            if (nearestGround && nd < FP * 16) driveLocal(order, u, spec, u.x * 2 - nearestGround.x, u.y * 2 - nearestGround.y, 1);
            else if (dist(u.x, u.y, back[0], back[1]) > FP * 4) driveLocal(order, u, spec, back[0], back[1], 1);
            else { order.throttle = 0; order.steer = 0; }
          } else if (target && td <= engageRange && gun.mode !== "none") {
            if (td < FP * 7 && u.kind !== "scout") { // too close: reverse out, keep front armour to threat
              faceHull(order, u, spec, target.x, target.y); order.throttle = -Math.round(FP * 0.6);
            } else if (u.reload > 18 && td > FP * 14 && (shelling || (main && dist(u.x, u.y, main.x, main.y) > main.radius * 0.8))) {
              // reload window: spend it moving (closing on the objective, or strafing under
              // artillery fire so shells land where we were), stop before the gun is ready
              if (shelling && main && dist(u.x, u.y, main.x, main.y) <= main.radius * 1.1) {
                const a = angTo(u.x, u.y, target.x, target.y) + (((o.tick >> 6) + idx) & 1 ? 1024 : -1024);
                driveLocal(order, u, spec, u.x + Math.cos(a / FULL * 2 * Math.PI) * FP * 6, u.y + Math.sin(a / FULL * 2 * Math.PI) * FP * 6, 0.85);
              } else {
                const wp = fieldWaypoint(FIELDS[mainIdx], u, 7);
                if (wp) drive(order, u, spec, wp[0], wp[1], 0.9); else faceHull(order, u, spec, target.x, target.y);
              }
            } else faceHull(order, u, spec, target.x, target.y); // stopped = no dispersion
          } else if (target && td <= gun.maxRange * 1.3 && gun.mode === "direct") {
            // close to comfortable range, straight at the target (front armour forward)
            const a = angTo(target.x, target.y, u.x, u.y);
            driveLocal(order, u, spec, target.x + Math.cos(a / FULL * 2 * Math.PI) * gun.maxRange * 0.72,
                       target.y + Math.sin(a / FULL * 2 * Math.PI) * gun.maxRange * 0.72, 1);
          } else if (main) {
            // formation slot inside the objective, own-side half, spread perpendicular
            const ax = SPAWN[0] - main.x, ay = SPAWN[1] - main.y, al = Math.hypot(ax, ay) || 1;
            const px = -ay / al, py = ax / al;
            const spread = (idx - ((COUNTS[u.kind] ?? 1) - 1) / 2) * FP * 3.6 + (u.kind === "scout" ? FP * 2 : 0);
            const gx = main.x + ax / al * main.radius * 0.35 + px * spread;
            const gy = main.y + ay / al * main.radius * 0.35 + py * spread;
            if (dist(u.x, u.y, gx, gy) > FP * 1.6) {
              const wp = fieldWaypoint(FIELDS[mainIdx], u, 7);
              // near the point, head for the slot itself; far away, follow the field
              if (wp && wp[2] > 40) drive(order, u, spec, wp[0], wp[1], 1);
              else driveLocal(order, u, spec, gx, gy, dist(u.x, u.y, gx, gy) > FP * 6 ? 1 : 0.55);
            } else if (focus) faceHull(order, u, spec, focus.x, focus.y);
            else { order.throttle = 0; order.steer = 0; }
          }
          if (u.blocked && (!bo || o.tick >= bo.until + 12))
            backoff.set(u.id, { until: o.tick + 13, steer: (u.id + (o.tick >> 4)) & 1 ? FP : -FP });
        }
      }
      // ---- weapons ----
      const gun = spec.gun;
      if (gun.mode === "direct" && !gun.lockTicks) {
        let t = null;
        if (gun.antiAir && airContacts.length) {
          const a = airContacts.reduce((b, c) => dist(u.x, u.y, c.x, c.y) < dist(u.x, u.y, b.x, b.y) ? c : b);
          if (dist(u.x, u.y, a.x, a.y) <= gun.maxRange) t = a;
        }
        if (!t && focus && dist(u.x, u.y, focus.x, focus.y) <= gun.maxRange * 1.05) t = focus;
        if (!t && nearestGround && nd <= gun.maxRange * 1.05) t = nearestGround;
        if (t && (gun.antiAir || !R.units[t.kind]?.air)) {
          const d = dist(u.x, u.y, t.x, t.y);
          const flight = Math.max(1, Math.round(d / Math.max(1, gun.shellSpeed)));
          const [tx, ty] = predict(t, flight);
          order.aimAt = [tx, ty];
          const aimed = Math.abs(angDiff(u.turret, angTo(u.x, u.y, tx, ty))) <= Math.max(6, gun.aimTolerance);
          const speedFrac = Math.abs(u.speed) / Math.max(1, spec.maxSpeed);
          const steady = speedFrac < 0.22 || d < FP * 11;
          const wasteful = u.kind === "mbt" && t.kind === "scout" && t.hpFrac > FP * 0.85 && d > FP * 24;
          if (u.reload === 0 && u.ammo !== 0 && aimed && steady && !wasteful && d <= gun.maxRange &&
              !laneBlocked(u, tx, ty, allies)) order.fire = true;
        } else if (focus) order.aimAt = [focus.x, focus.y];
        else { let bm = null; for (const m of memory.values()) if (!R.units[m.c.kind]?.air && (!bm || m.tick > bm.tick)) bm = m;
          if (bm) order.aimAt = [bm.c.x, bm.c.y]; }
      } else if (gun.lockTicks) { // missile carrier
        const t = focus || nearestGround;
        if (t) {
          const d = dist(u.x, u.y, t.x, t.y);
          if (d >= gun.minRange && d <= gun.maxRange) {
            order.target = t.id; order.aimAt = [t.x, t.y];
            if (u.lockTicks >= gun.lockTicks && u.reload === 0 && u.ammo !== 0) order.fire = true;
          }
        }
      } else if (gun.mode === "indirect") {
        const t = focus || nearestGround;
        if (t && u.reload === 0 && u.ammo !== 0) {
          const d = dist(u.x, u.y, t.x, t.y);
          if (d >= gun.minRange && d <= gun.maxRange) {
            const flight = Math.round(40 + d / FP * 1); // ~2s + 0.05s/tile at 20Hz
            order.fire = predict(t, flight);
          }
        }
      }
      if (spec.secondary && u.reload2 === 0) {
        const t = airContacts[0] || nearestGround;
        if (t && dist(u.x, u.y, t.x, t.y) <= spec.secondary.maxRange &&
            Math.abs(angDiff(u.heading, angTo(u.x, u.y, t.x, t.y))) <= (spec.secondary.aimTolerance ?? 128)) order.fire = true;
      }
      if (u.kind === "engineer" && u.charges) {
        if (nearestGround && nd < FP * 15 && u.charges.smoke > 0 && u.hp < u.maxHp * 0.75) order.ability = "smoke";
        else if (main && dist(u.x, u.y, main.x, main.y) < main.radius && u.charges.mine > 0 && o.tick % 50 === 0) order.ability = "mine";
      }
      orders.push(order);
    }
    return { units: orders };
  },
};
