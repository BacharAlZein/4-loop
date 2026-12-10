// Static balance: support polygon of the feet on the ground, the centre of gravity's margin inside it, and the
// vertical contact forces that hold the robot up. Points are [x, z] on the ground plane. Pure functions.

const cross = (o, a, b) => (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0]);

// convex hull, counter-clockwise (Andrew's monotone chain), collinear points dropped
export function hull2(pts) {
  const p = [...pts].sort((a, b) => a[0] - b[0] || a[1] - b[1]);
  if (p.length < 3) return p;
  const lower = [];
  for (const q of p) {
    while (lower.length >= 2 && cross(lower[lower.length - 2], lower[lower.length - 1], q) <= 0) lower.pop();
    lower.push(q);
  }
  const upper = [];
  for (let i = p.length - 1; i >= 0; i--) {
    const q = p[i];
    while (upper.length >= 2 && cross(upper[upper.length - 2], upper[upper.length - 1], q) <= 0) upper.pop();
    upper.push(q);
  }
  return lower.slice(0, -1).concat(upper.slice(0, -1));
}

const segDist = (p, a, b) => {
  const dx = b[0] - a[0];
  const dz = b[1] - a[1];
  const L2 = dx * dx + dz * dz || 1e-12;
  const t = Math.min(1, Math.max(0, ((p[0] - a[0]) * dx + (p[1] - a[1]) * dz) / L2));
  return Math.hypot(p[0] - a[0] - t * dx, p[1] - a[1] - t * dz);
};

// signed distance from p to the polygon boundary: + inside, − outside (fewer than 3 points: always outside)
export function margin(hull, p) {
  const n = hull.length;
  if (n === 0) return -Infinity;
  if (n === 1) return -Math.hypot(p[0] - hull[0][0], p[1] - hull[0][1]);
  if (n === 2) return -segDist(p, hull[0], hull[1]);
  let inside = true;
  let dmin = Infinity;
  for (let i = 0; i < n; i++) {
    const a = hull[i];
    const b = hull[(i + 1) % n];
    if (cross(a, b, p) < 0) inside = false;
    dmin = Math.min(dmin, segDist(p, a, b));
  }
  return inside ? dmin : -dmin;
}

// solve the 3x3 system M x = r (Gaussian elimination with pivoting)
function solve3(M, r) {
  const A = M.map((row, i) => [...row, r[i]]);
  for (let c = 0; c < 3; c++) {
    let piv = c;
    for (let k = c + 1; k < 3; k++) if (Math.abs(A[k][c]) > Math.abs(A[piv][c])) piv = k;
    [A[c], A[piv]] = [A[piv], A[c]];
    if (Math.abs(A[c][c]) < 1e-12) return null;
    for (let k = 0; k < 3; k++) {
      if (k === c) continue;
      const f = A[k][c] / A[c][c];
      for (let j = c; j < 4; j++) A[k][j] -= f * A[c][j];
    }
  }
  return [A[0][3] / A[0][0], A[1][3] / A[1][1], A[2][3] / A[2][2]];
}

// vertical forces at the contacts that carry W with no net moment about the CG: exact for 3 contacts,
// minimum-norm for 4 or more; a contact that would have to pull is dropped and the rest re-solved
export function contactForces(contacts, cg, W) {
  let active = contacts.map((_, i) => i);
  const F = contacts.map(() => 0);
  while (active.length >= 3) {
    const A = [active.map(() => 1), active.map((i) => contacts[i][0] - cg[0]), active.map((i) => contacts[i][1] - cg[1])];
    const AAt = A.map((r1) => A.map((r2) => r1.reduce((s, v, k) => s + v * r2[k], 0)));
    const y = solve3(AAt, [W, 0, 0]);
    if (!y) break;
    const f = active.map((_, k) => A[0][k] * y[0] + A[1][k] * y[1] + A[2][k] * y[2]);
    const worst = f.reduce((m, v, k) => (v < f[m] ? k : m), 0);
    if (f[worst] >= -1e-9) {
      active.forEach((i, k) => (F[i] = Math.max(0, f[k])));
      return F;
    }
    active = active.filter((_, k) => k !== worst);
  }
  // fewer than three usable contacts: share the weight (the robot is tipping; margin() reports it)
  active.forEach((i) => (F[i] = W / active.length));
  return F;
}
