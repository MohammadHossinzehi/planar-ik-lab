import test from 'node:test';
import assert from 'node:assert/strict';
import { Chain, solve, mulberry32, randomPose } from '../src/index.js';
import { close, withinLimits } from './helpers.js';

const ITERATIVE = ['ccd', 'fabrik', 'jacobian-transpose', 'dls'];
const lengths = [1, 0.9, 0.8, 0.6, 0.5, 0.4];

/** Reachable targets, built by forward kinematics from random in-limit poses. */
function cases(chain, count, seed, orientation = false) {
  const rand = mulberry32(seed);
  return Array.from({ length: count }, () => {
    const pose = randomPose(chain, rand);
    const target = { ...chain.endEffector(pose) };
    if (orientation) target.angle = chain.endAngle(pose);
    return { target, start: randomPose(chain, rand) };
  });
}

function successRate(chain, solver, list, opts = {}) {
  let ok = 0;
  for (const { target, start } of list) {
    const r = solve(chain.withAngles(start), target, { solver, ...opts });
    if (r.converged) {
      ok++;
      assert.ok(r.error <= 1e-6 * chain.reach * 1.0000001);
    }
    assert.ok(withinLimits(chain, r.angles), `${solver} left the joint limits`);
    assert.ok(r.angles.every(Number.isFinite));
  }
  return ok / list.length;
}

for (const solver of ITERATIVE) {
  test(`${solver}: reaches random reachable targets on a free 6 bone chain`, () => {
    const chain = new Chain({ lengths });
    assert.ok(successRate(chain, solver, cases(chain, 300, 1)) >= 0.98);
  });

  test(`${solver}: hits position and heading together`, () => {
    const chain = new Chain({ lengths });
    assert.ok(successRate(chain, solver, cases(chain, 200, 2, true)) >= 0.97);
  });

  test(`${solver}: never leaves the joint limits and mostly converges within them`, () => {
    const chain = new Chain({ lengths, limits: lengths.map(() => [-2, 2]) });
    assert.ok(successRate(chain, solver, cases(chain, 200, 3)) >= 0.9);
  });

  test(`${solver}: unreachable target ends at the distance minus reach optimum`, () => {
    const chain = new Chain({ lengths });
    const target = { x: 9, y: -4 };
    const r = solve(chain, target, { solver });
    close(r.error, Math.hypot(9, 4) - chain.reach, 1e-6);
    assert.equal(r.converged, false);
    assert.equal(r.reachable, false);
  });

  test(`${solver}: does not mutate the chain and is deterministic`, () => {
    const chain = new Chain({ lengths, angles: [0.1, 0.2, 0.3, 0.4, 0.5, 0.6] });
    const before = JSON.stringify(chain);
    const a = solve(chain, { x: 1.5, y: 2 }, { solver });
    const b = solve(chain, { x: 1.5, y: 2 }, { solver });
    assert.equal(JSON.stringify(chain), before);
    assert.deepEqual(a.angles, b.angles);
  });

  test(`${solver}: returns immediately when already at the target`, () => {
    const chain = new Chain({ lengths, angles: [0.3, -0.2, 0.5, 0.1, -0.4, 0.2] });
    const r = solve(chain, chain.endEffector(), { solver });
    assert.equal(r.iterations, 0);
    assert.ok(r.converged);
  });
}

test('restarts rescue solvers stuck in local minima under tight limits', () => {
  const chain = new Chain({ lengths, limits: lengths.map(() => [-1.5, 1.5]) });
  const list = cases(chain, 150, 4, true);
  const plain = successRate(chain, 'dls', list);
  const restarted = successRate(chain, 'dls', list, { restarts: 6 });
  assert.ok(restarted > plain);
  assert.ok(restarted >= 0.98);
});

test('CCD error trace is monotonically non increasing', () => {
  const chain = new Chain({ lengths, limits: lengths.map(() => [-1, 1]) });
  for (const { target, start } of cases(chain, 100, 5)) {
    const r = solve(chain.withAngles(start), target, { solver: 'ccd', trace: true });
    for (let i = 1; i < r.trace.length; i++) assert.ok(r.trace[i] <= r.trace[i - 1] + 1e-12);
  }
});

test('DLS converges much faster than the Jacobian transpose (quadratic vs linear)', () => {
  const chain = new Chain({ lengths });
  const list = cases(chain, 100, 6);
  let dls = 0;
  let jt = 0;
  for (const { target, start } of list) {
    dls += solve(chain.withAngles(start), target, { solver: 'dls' }).iterations;
    jt += solve(chain.withAngles(start), target, { solver: 'jacobian-transpose' }).iterations;
  }
  assert.ok(dls * 3 < jt, `dls ${dls} vs transpose ${jt}`);
});

test('DLS stays finite at a singular (fully stretched) configuration', () => {
  const chain = new Chain({ lengths: [1, 1, 1] });
  // Target straight up while the arm lies straight along x: J has rank 1.
  const r = solve(chain, { x: 0, y: 2.5 }, { solver: 'dls' });
  assert.ok(r.converged);
  assert.ok(r.angles.every(Number.isFinite));
});

test('unknown solver names are rejected', () => {
  assert.throws(() => solve(new Chain({ lengths: [1] }), { x: 1, y: 0 }, { solver: 'nope' }), /unknown solver/);
});
