// Route planner: the robot's map of the building as a graph (nodes = outside / rooms / doors / stairs / windows /
// victims, undirected edges = ways between them) and the cheapest SAFE route over it. The cost is what the panel shows:
//   cost (s-equivalent) = length / mode speed + 10 · hazard   (flying with a payload costs more)
//   energy (Wh)         = mode power · time                    (a route the battery cannot afford is rejected)
// Blocked edges carry a reason string; plan() reports the blocked edges that stood on the route it would otherwise
// have taken, so the panel can say WHY it went another way.
import {P as ROBOT} from './morph.js';

export const MODE_SPEED = {drive: 1.0, crouch: 0.6, crawl: 0.055, fly: 1.0}; // m/s (matches sim.js / CRAWL)
const IDLE_W = {drive: 25, crouch: 30, crawl: 20}; // W
const G_PER_W = 9; // [A] hover thrust efficiency (sensors.js BATT.gPerW)
const HAZARD_S = 10; // seconds of cost per unit of hazard

const power = (e, ctx) => (e.mode === 'fly' ? ((ROBOT.mass + (ctx.payloadKg || 0)) * 1000) / G_PER_W : IDLE_W[e.mode]);
const seconds = (e) => e.len / MODE_SPEED[e.mode];

export function edgeCost(e, ctx) {
  let t = seconds(e);
  if (e.mode === 'fly') t *= 1 + (ctx.payloadKg || 0) / ROBOT.mass;
  return t + HAZARD_S * (e.hazard || 0);
}
export const edgeEnergyWh = (e, ctx) => (power(e, ctx) * seconds(e)) / 3600;

export function createPlanner() {
  const nodes = new Map();
  const edges = new Map();
  let route = null;
  let lastRej = [];

  // Dijkstra from `a` to `b` by weight w(e); `use(e)` says whether an edge may be used
  const dijkstra = (a, b, w, use) => {
    if (!nodes.has(a) || !nodes.has(b)) return null;
    const dist = new Map([[a, 0]]);
    const prev = new Map();
    const done = new Set();
    for (;;) {
      let u = null;
      for (const [id, d] of dist) if (!done.has(id) && (u === null || d < dist.get(u))) u = id;
      if (u === null) return null;
      if (u === b) break;
      done.add(u);
      for (const e of edges.values()) {
        if ((e.a !== u && e.b !== u) || !use(e)) continue;
        const v = e.a === u ? e.b : e.a;
        const nd = dist.get(u) + w(e);
        if (nd < (dist.get(v) ?? Infinity)) {
          dist.set(v, nd);
          prev.set(v, {u, e: e.id});
        }
      }
    }
    const path = [b];
    const ids = [];
    for (let c = b; c !== a; ) {
      const p = prev.get(c);
      ids.unshift(p.e);
      path.unshift(p.u);
      c = p.u;
    }
    return {path, edges: ids};
  };
  const sum = (ids, f) => ids.reduce((s, id) => s + f(edges.get(id)), 0);

  return {
    addNode(id, n) {
      nodes.set(id, {id, ...n});
    },
    addEdge(id, a, b, e) {
      const old = edges.get(id);
      edges.set(id, {id, a, b, hazard: 0, ...e, blocked: old ? old.blocked : null});
    },
    block(id, reason) {
      const e = edges.get(id);
      if (e) e.blocked = reason;
    },
    unblock(id) {
      const e = edges.get(id);
      if (e) e.blocked = null;
    },
    hasNode: (id) => nodes.has(id),
    hasEdge: (id) => edges.has(id),
    clear() {
      nodes.clear();
      edges.clear();
      route = null;
      lastRej = [];
    },
    plan(from, to, ctx) {
      const cost = (e) => edgeCost(e, ctx);
      // the route the robot would take if nothing were blocked: its blocked edges are the rejections
      const ideal = dijkstra(from, to, cost, () => true);
      lastRej = ideal ? ideal.edges.filter((id) => edges.get(id).blocked).map((id) => ({edge: id, reason: edges.get(id).blocked})) : [];
      let best = dijkstra(from, to, cost, (e) => !e.blocked);
      if (best && sum(best.edges, (e) => edgeEnergyWh(e, ctx)) > ctx.batteryWh) {
        // the cheapest route is too hungry: try the lowest-energy route, else give up
        const thrifty = dijkstra(from, to, (e) => edgeEnergyWh(e, ctx), (e) => !e.blocked);
        const hungry = best;
        best = thrifty && sum(thrifty.edges, (e) => edgeEnergyWh(e, ctx)) <= ctx.batteryWh ? thrifty : null;
        const worst = hungry.edges.reduce((m, id) => (edgeEnergyWh(edges.get(id), ctx) > edgeEnergyWh(edges.get(m), ctx) ? id : m), hungry.edges[0]);
        if (best !== hungry) lastRej.push({edge: worst, reason: 'battery'});
      }
      if (!best) {
        route = null;
        return null;
      }
      route = best.path;
      return {
        path: best.path,
        edges: best.edges,
        cost: sum(best.edges, cost),
        energyWh: sum(best.edges, (e) => edgeEnergyWh(e, ctx)),
        rejected: lastRej.filter((r) => !best.edges.includes(r.edge)),
      };
    },
    lastRejected: () => lastRej.slice(),
    snapshot() {
      return {
        nodes: [...nodes.values()],
        edges: [...edges.values()],
        route,
        rejected: [...edges.values()].filter((e) => e.blocked).map((e) => ({edge: e.id, reason: e.blocked})),
      };
    },
  };
}
