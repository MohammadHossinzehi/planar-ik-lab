import test from 'node:test';
import assert from 'node:assert/strict';
import { Chain, mulberry32, randomPose } from '../src/index.js';
import { close } from './helpers.js';

test('forward kinematics of a known pose', () => {
  const c = new Chain({ lengths: [2, 1], angles: [Math.PI / 2, -Math.PI / 2], base: { x: 1, y: 1 } });
  const p = c.positions();
  close(p[1].x, 1, 1e-12);
  close(p[1].y, 3, 1e-12);
  close(p[2].x, 2, 1e-12);
  close(p[2].y, 3, 1e-12);
  close(c.endAngle(), 0, 1e-12);
  assert.equal(c.reach, 3);
});

test('base angle rotates the whole chain', () => {
  const c = new Chain({ lengths: [1, 1], baseAngle: Math.PI / 2 });
  const e = c.endEffector();
  close(e.x, 0, 1e-12);
  close(e.y, 2, 1e-12);
});

test('analytic Jacobian matches central finite differences, with and without orientation', () => {
  const rand = mulberry32(3);
  const c = new Chain({ lengths: [1.2, 0.7, 0.9, 0.3, 0.5], base: { x: -1, y: 2 }, baseAngle: 0.4 });
  const h = 1e-6;
  for (let trial = 0; trial < 50; trial++) {
    const q = randomPose(c, rand);
    const J = c.jacobian(q, true);
    for (let i = 0; i < q.length; i++) {
      const qp = q.slice();
      const qm = q.slice();
      qp[i] += h;
      qm[i] -= h;
      const ep = c.endEffector(qp);
      const em = c.endEffector(qm);
      close(J[0][i], (ep.x - em.x) / (2 * h), 1e-7, `dx/dq${i}`);
      close(J[1][i], (ep.y - em.y) / (2 * h), 1e-7, `dy/dq${i}`);
      const sp = qp.reduce((a, b) => a + b, 0);
      const sm = qm.reduce((a, b) => a + b, 0);
      close(J[2][i], (sp - sm) / (2 * h), 1e-7, `dphi/dq${i}`);
    }
  }
});

test('anglesFromPositions inverts forward kinematics', () => {
  const rand = mulberry32(11);
  const c = new Chain({ lengths: [1, 2, 0.5, 0.75], baseAngle: -1.1, base: { x: 3, y: -2 } });
  for (let k = 0; k < 100; k++) {
    const q = randomPose(c, rand);
    const back = c.anglesFromPositions(c.positions(q));
    back.forEach((a, i) => close(Math.cos(a - q[i]), 1, 1e-12));
  }
});

test('constructor validates its input and clamps the initial pose', () => {
  assert.throws(() => new Chain({ lengths: [] }));
  assert.throws(() => new Chain({ lengths: [1, -1] }));
  assert.throws(() => new Chain({ lengths: [1, 1], angles: [0] }));
  assert.throws(() => new Chain({ lengths: [1], limits: [[1, 0]] }));
  const c = new Chain({ lengths: [1], angles: [2], limits: [[-1, 1]] });
  assert.equal(c.angles[0], 1);
});
