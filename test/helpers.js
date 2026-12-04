import assert from 'node:assert/strict';

export function close(actual, expected, tol, msg) {
  assert.ok(Math.abs(actual - expected) <= tol, `${msg ?? ''} expected ${expected}, got ${actual} (tol ${tol})`);
}

export function withinLimits(chain, angles) {
  return angles.every((a, i) => {
    const lim = chain.limits[i];
    return !lim || (a >= lim[0] - 1e-12 && a <= lim[1] + 1e-12);
  });
}
