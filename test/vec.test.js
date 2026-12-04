import test from 'node:test';
import assert from 'node:assert/strict';
import { wrapAngle, limitAngle, signedAngle, normalize } from '../src/vec.js';
import { close } from './helpers.js';

test('wrapAngle maps into (-pi, pi]', () => {
  close(wrapAngle(3 * Math.PI), Math.PI, 1e-12);
  close(wrapAngle(-Math.PI), Math.PI, 1e-12);
  close(wrapAngle(2 * Math.PI + 0.25), 0.25, 1e-12);
  close(wrapAngle(-7), -7 + 2 * Math.PI, 1e-12);
  for (let t = -20; t < 20; t += 0.37) {
    const w = wrapAngle(t);
    assert.ok(w > -Math.PI && w <= Math.PI);
    close(Math.cos(w), Math.cos(t), 1e-12);
    close(Math.sin(w), Math.sin(t), 1e-12);
  }
});

test('limitAngle picks the circularly nearest bound, not the clamped one', () => {
  assert.equal(limitAngle(-2.9, [0.5, 1]), 1);
  assert.equal(limitAngle(0.2, [0.5, 1]), 0.5);
  assert.equal(limitAngle(0.7, [0.5, 1]), 0.7);
  assert.equal(limitAngle(1.3, null), 1.3);
  close(limitAngle(4, null), 4 - 2 * Math.PI, 1e-12);
});

test('limitAngle agrees with brute force minimisation of the circular distance', () => {
  const lim = [-0.4, 1.9];
  for (let a = -10; a < 10; a += 0.013) {
    let best = Infinity;
    let arg = 0;
    for (let k = 0; k <= 2000; k++) {
      const c = lim[0] + ((lim[1] - lim[0]) * k) / 2000;
      const d = Math.abs(wrapAngle(a - c));
      if (d < best) {
        best = d;
        arg = c;
      }
    }
    const got = limitAngle(a, lim);
    // The grid only approximates the optimum, so the exact answer must be at
    // least as good as the grid's and within one grid cell of it.
    const mine = Math.abs(wrapAngle(a - got));
    assert.ok(mine <= best + 1e-12, `a=${a}: ${mine} worse than brute force ${best}`);
    assert.ok(best - mine <= (lim[1] - lim[0]) / 2000 + 1e-12, `a=${a}`);
    assert.ok(got >= lim[0] && got <= lim[1], `a=${a} -> ${got} (brute ${arg})`);
  }
});

test('signedAngle and normalize', () => {
  close(signedAngle({ x: 1, y: 0 }, { x: 0, y: 2 }), Math.PI / 2, 1e-15);
  close(signedAngle({ x: 1, y: 0 }, { x: 0, y: -2 }), -Math.PI / 2, 1e-15);
  assert.deepEqual(normalize({ x: 0, y: 0 }), { x: 1, y: 0 });
  close(Math.hypot(...Object.values(normalize({ x: 3, y: -4 }))), 1, 1e-15);
});
