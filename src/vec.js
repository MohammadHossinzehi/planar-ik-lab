// Tiny immutable 2D vector helpers. Vectors are plain {x, y} objects so they
// serialise cleanly and never surprise you with hidden prototype state.

export const vec = (x = 0, y = 0) => ({ x, y });
export const add = (a, b) => ({ x: a.x + b.x, y: a.y + b.y });
export const sub = (a, b) => ({ x: a.x - b.x, y: a.y - b.y });
export const scale = (a, s) => ({ x: a.x * s, y: a.y * s });
export const dot = (a, b) => a.x * b.x + a.y * b.y;
export const cross = (a, b) => a.x * b.y - a.y * b.x;
export const len = (a) => Math.hypot(a.x, a.y);
export const dist = (a, b) => Math.hypot(a.x - b.x, a.y - b.y);
export const perp = (a) => ({ x: -a.y, y: a.x });
export const fromAngle = (t, r = 1) => ({ x: Math.cos(t) * r, y: Math.sin(t) * r });
export const angleOf = (a) => Math.atan2(a.y, a.x);

export function normalize(a, fallback = { x: 1, y: 0 }) {
  const l = len(a);
  return l > 1e-15 ? { x: a.x / l, y: a.y / l } : { ...fallback };
}

/** Wrap an angle into (-pi, pi]. */
export function wrapAngle(t) {
  if (t > -Math.PI && t <= Math.PI) return t; // exact for the common case
  const twoPi = 2 * Math.PI;
  let r = ((t + Math.PI) % twoPi + twoPi) % twoPi - Math.PI;
  if (r <= -Math.PI) r += twoPi;
  return r;
}

/** Signed angle that rotates direction a onto direction b, in (-pi, pi]. */
export const signedAngle = (a, b) => Math.atan2(cross(a, b), dot(a, b));

export const clamp = (v, lo, hi) => (v < lo ? lo : v > hi ? hi : v);

/**
 * Project an angle onto a joint limit interval [lo, hi] (a sub arc of
 * (-pi, pi] that never wraps). Outside the arc we return whichever end is
 * closer around the circle, which is the true nearest allowed rotation.
 * A plain clamp gets this wrong: for limits [0.5, 1] and a request of -2.9 rad
 * a clamp returns 0.5, but 1 is closer (2.38 rad away going through pi,
 * versus 2.88 rad the other way).
 */
export function limitAngle(a, lim) {
  const w = wrapAngle(a);
  if (!lim) return w;
  const [lo, hi] = lim;
  if (w >= lo && w <= hi) return w;
  const dLo = Math.abs(wrapAngle(w - lo));
  const dHi = Math.abs(wrapAngle(w - hi));
  return dLo <= dHi ? lo : hi;
}
