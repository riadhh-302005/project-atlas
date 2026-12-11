/**
 * Collision-free path planner (lazy A* over a cylindrical grid of waypoints).
 *
 * Nodes are gripper-down poses around the robot base (angle, radius, height).
 * Edges are joint-space moves, costed by estimated move time. An edge is only
 * collision-checked when the search actually wants to use it, which keeps
 * planning fast. If the grid has no route, a seeded RRT-Connect search is used.
 * Both are fully deterministic.
 */

const RADII = [0.28, 0.38, 0.48, 0.58, 0.68];
const HEIGHTS = [0.22, 0.34, 0.46, 0.56, 0.66, 0.76];
const ANGLE_STEP = Math.PI / 12; // 15 degrees
const MAX_ANGLE = (150 * Math.PI) / 180;

/** Clearance to try first; smaller values are only used if no path exists. */
const MARGINS = [0.02, 0.01, 0];
const MAX_EDGE_CHECKS = 6000;
const RRT_STEP = 0.25; // rad
const RRT_ITERATIONS = 6000;

export function moveTime(spec, a, b) {
  let t = 0;
  for (let i = 0; i < 6; i++) {
    t = Math.max(t, Math.abs(b[i] - a[i]) / spec.joints[i].maxVelocity);
  }
  return t;
}

export function isFree(tools, from, to, margin = 0) {
  const res = tools.checkCollision({ fromJoints: from, toJoints: to }, { safetyMargin: margin });
  return res.ok && !res.data.colliding;
}

function buildNodes(tools) {
  const nodes = [];
  const steps = Math.round(MAX_ANGLE / ANGLE_STEP);
  for (let i = -steps; i <= steps; i++) {
    const angle = i * ANGLE_STEP;
    for (const r of RADII) {
      for (const z of HEIGHTS) {
        const position = [r * Math.cos(angle), r * Math.sin(angle), z];
        const seedJoints = [angle, 0, 0, 0, Math.PI / 2, 0];
        const ik = tools.solveIK({ position, yaw: angle }, { seedJoints });
        if (ik.ok) nodes.push({ joints: ik.data.joints, position });
      }
    }
  }
  return nodes;
}

/** Minimal binary heap ordered by `.f`. */
class Heap {
  items = [];

  push(item) {
    const a = this.items;
    let i = a.push(item) - 1;
    while (i > 0) {
      const p = (i - 1) >> 1;
      if (a[p].f <= item.f) break;
      a[i] = a[p];
      i = p;
    }
    a[i] = item;
  }

  pop() {
    const a = this.items;
    const top = a[0];
    const last = a.pop();
    if (a.length) {
      let i = 0;
      for (;;) {
        let c = 2 * i + 1;
        if (c >= a.length) break;
        if (c + 1 < a.length && a[c + 1].f < a[c].f) c++;
        if (a[c].f >= last.f) break;
        a[i] = a[c];
        i = c;
      }
      a[i] = last;
    }
    return top;
  }
}

const isClear = (tools, joints, margin) => isFree(tools, joints, joints, margin);

/** Lazy A* from `start` to whichever goal is cheapest to reach. */
function search(tools, nodes, start, goals, margin) {
  const spec = tools.getRobotSpec();
  const overhead = spec.timing.moveCommandOverhead + 0.35; // settle + accel/decel
  // Drop waypoints that are themselves in collision before searching.
  const free = nodes.filter((n) => isClear(tools, n.joints, margin));
  const all = [{ joints: start }, ...free, ...goals];
  const firstGoal = all.length - goals.length;
  const settled = new Map(); // node index -> parent index
  const open = new Heap();
  const bestG = new Array(all.length).fill(Infinity);
  const remaining = (i) => Math.min(...goals.map((g) => moveTime(spec, all[i].joints, g.joints)));

  const expand = (from, g) => {
    for (let to = 1; to < all.length; to++) {
      if (settled.has(to)) continue;
      const cost = g + moveTime(spec, all[from].joints, all[to].joints) + overhead;
      // Skip candidates much worse than one already queued for this node.
      if (cost > bestG[to] + 0.6) continue;
      bestG[to] = Math.min(bestG[to], cost);
      open.push({ f: cost + remaining(to), g: cost, from, to });
    }
  };

  settled.set(0, null);
  expand(0, 0);

  let checks = 0;
  while (open.items.length && checks < MAX_EDGE_CHECKS) {
    const { g, from, to } = open.pop();
    if (settled.has(to)) continue;
    checks++;
    if (!isFree(tools, all[from].joints, all[to].joints, margin)) continue;
    settled.set(to, from);
    if (to >= firstGoal) {
      const path = [];
      for (let i = to; i !== 0; i = settled.get(i)) path.unshift(all[i].joints);
      return { path, goal: all[to] };
    }
    expand(to, g);
  }
  return null;
}

/** Small seeded PRNG (mulberry32) so the fallback planner is repeatable. */
function makeRandom(seed) {
  let a = seed;
  return () => {
    a = (a + 0x6d2b79f5) | 0;
    let t = Math.imul(a ^ (a >>> 15), 1 | a);
    t = (t + Math.imul(t ^ (t >>> 7), 61 | t)) ^ t;
    return ((t ^ (t >>> 14)) >>> 0) / 4294967296;
  };
}

const distance = (a, b) => Math.hypot(...a.map((v, i) => v - b[i]));

/** Remove detours by joining non-adjacent waypoints that can see each other. */
function shortcut(tools, points) {
  const out = [points[0]];
  let i = 0;
  while (i < points.length - 1) {
    let j = points.length - 1;
    while (j > i + 1 && !isFree(tools, points[i], points[j])) j--;
    out.push(points[j]);
    i = j;
  }
  return out;
}

/**
 * RRT-Connect in joint space: grows one random tree from the start and one from
 * the goals until they meet. Slower and less tidy than the grid search, but it
 * can find gaps the grid misses. Used only when the grid search fails.
 */
function rrtConnect(tools, start, goals) {
  const limits = tools.getRobotSpec().joints;
  const random = makeRandom(1);
  const root = (joints, goal) => ({ joints, parent: null, goal });
  const startTree = [root(start)];
  const goalTree = goals.map((g) => root(g.joints, g));

  const extend = (tree, target) => {
    let near = tree[0];
    for (const node of tree) {
      if (distance(node.joints, target) < distance(near.joints, target)) near = node;
    }
    const d = distance(near.joints, target);
    const joints = d <= RRT_STEP
      ? target
      : near.joints.map((v, i) => v + ((target[i] - v) * RRT_STEP) / d);
    if (!isFree(tools, near.joints, joints)) return null;
    const node = { joints, parent: near, goal: near.goal };
    tree.push(node);
    return node;
  };

  const trace = (node) => (node ? [node, ...trace(node.parent)] : []);

  let a = startTree;
  let b = goalTree;
  for (let iteration = 0; iteration < RRT_ITERATIONS; iteration++) {
    const sample = limits.map((j) => j.min + (j.max - j.min) * random());
    const added = extend(a, sample);
    if (added) {
      let reached = extend(b, added.joints);
      while (reached && reached.joints !== added.joints) reached = extend(b, added.joints);
      if (reached) {
        const [fromStart, fromGoal] = a === startTree ? [added, reached] : [reached, added];
        const points = [
          ...trace(fromStart).reverse(),
          ...trace(fromGoal).slice(1),
        ].map((n) => n.joints);
        return { path: shortcut(tools, points).slice(1), goal: fromGoal.goal };
      }
    }
    [a, b] = [b, a];
  }
  return null;
}

/**
 * @param {number[]} start current joints
 * @param {{ joints: number[], cost: number }[]} goals acceptable end poses, cheapest first
 * @returns {{ path: number[][], goal: object } | null} waypoints (excluding start) and the goal reached
 */
export function planPath(tools, start, goals) {
  const nodes = buildNodes(tools);
  for (const margin of MARGINS) {
    const direct = goals.find((g) => isFree(tools, start, g.joints, margin));
    if (direct) return { path: [direct.joints], goal: direct };
    const clearGoals = goals.filter((g) => isClear(tools, g.joints, margin));
    if (!clearGoals.length) continue;
    const found = search(tools, nodes, start, clearGoals, margin);
    if (found) return found;
  }
  const clearGoals = goals.filter((g) => isClear(tools, g.joints, 0));
  return clearGoals.length ? rrtConnect(tools, start, clearGoals) : null;
}
