import test from 'node:test';
import assert from 'node:assert/strict';
import { Chain, solve, twoBoneSolutions, mulberry32, randomPose } from '../src/index.js';
import { close, withinLimits } from './helpers.js';

test('every closed form branch lands exactly on reachable targets', () => {
  const rand = mulberry32(5);
  const c = new Chain({ lengths: [1.3, 0.8], base: { x: 0.5, y: -0.2 }, baseAngle: 0.9 });
  for (let k = 0; k < 500; k++) {
    const t = c.endEffector(randomPose(c, rand));
    const sols = twoBoneSolutions(1.3, 0.8, c.base, c.baseAngle, t);
    assert.ok(sols.length >= 1 && sols.length <= 2);
    for (const q of sols) {
      const e = c.endEffector(q);
      close(e.x, t.x, 1e-12);
      close(e.y, t.y, 1e-12);
    }
  }
});

test('unreachable targets give the least squares optimum', () => {
  const c = new Chain({ lengths: [1, 0.5] });
  // Too far: arm laid straight, residual is distance minus reach.
  const far = solve(c, { x: 3, y: 4 }, { solver: 'analytic' });
  close(far.error, 5 - 1.5, 1e-12);
  assert.equal(far.converged, false);
  assert.equal(far.reachable, false);
  // Too close: arm folded, residual is the inner radius minus distance.
  const near = solve(c, { x: 0.1, y: 0 }, { solver: 'analytic' });
  close(near.error, 0.5 - 0.1, 1e-12);
});

test('picks the branch nearest the current pose', () => {
  const t = { x: 1, y: 0.6 };
  const up = new Chain({ lengths: [1, 0.8], angles: [0, 1.5] });
  const down = new Chain({ lengths: [1, 0.8], angles: [1, -1.5] });
  assert.ok(solve(up, t, { solver: 'analytic' }).angles[1] > 0);
  assert.ok(solve(down, t, { solver: 'analytic' }).angles[1] < 0);
});

test('respects joint limits by rejecting the infeasible branch', () => {
  const c = new Chain({ lengths: [1, 0.8], angles: [0, -1], limits: [null, [0, Math.PI]] });
  const r = solve(c, { x: 1, y: 0.6 }, { solver: 'analytic' });
  assert.ok(r.converged);
  assert.ok(withinLimits(c, r.angles));
  assert.ok(r.angles[1] > 0);
});

test('three bones with a heading are solved in closed form through the wrist', () => {
  const rand = mulberry32(9);
  const c = new Chain({ lengths: [1, 0.9, 0.3] });
  for (let k = 0; k < 200; k++) {
    const q = randomPose(c, rand);
    const t = { ...c.endEffector(q), angle: c.endAngle(q) };
    const r = solve(c, t, { solver: 'analytic' });
    assert.ok(r.error < 1e-12 && r.orientationError < 1e-12, `trial ${k}`);
  }
});

test('rejects chains it cannot solve in closed form', () => {
  assert.throws(() => solve(new Chain({ lengths: [1, 1, 1] }), { x: 1, y: 1 }, { solver: 'analytic' }));
});
