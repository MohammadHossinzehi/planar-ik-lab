export { Chain } from './chain.js';
export { Skeleton, fabrikTree } from './tree.js';
export { ccd } from './solvers/ccd.js';
export { fabrik } from './solvers/fabrik.js';
export { jacobianTranspose, dampedLeastSquares } from './solvers/jacobian.js';
export { analytic, twoBoneSolutions } from './solvers/analytic.js';
export { mulberry32, randomPose } from './random.js';
export * as vec2 from './vec.js';

import { ccd } from './solvers/ccd.js';
import { fabrik } from './solvers/fabrik.js';
import { jacobianTranspose, dampedLeastSquares } from './solvers/jacobian.js';
import { analytic } from './solvers/analytic.js';
import { mulberry32, randomPose } from './random.js';

export const solvers = {
  ccd,
  fabrik,
  'jacobian-transpose': jacobianTranspose,
  dls: dampedLeastSquares,
  analytic,
};

/**
 * Solve IK with a named solver. The chain is never mutated; the result carries
 * the new relative angles, the joint positions, the residual error and
 * whether the tolerance was met.
 */
export function solve(chain, target, { solver = 'dls', restarts = 0, seed = 1, ...opts } = {}) {
  const fn = solvers[solver];
  if (!fn) throw new Error(`unknown solver "${solver}", expected one of ${Object.keys(solvers).join(', ')}`);
  let best = fn(chain, target, opts);
  // Iterative solvers can stall in local minima, especially with tight joint
  // limits. Restarting from seeded random poses is a cheap, deterministic fix.
  const rand = mulberry32(seed);
  let totalIterations = best.iterations;
  let attempts = 1;
  while (!best.converged && attempts <= restarts && solver !== 'analytic') {
    const r = fn(chain.withAngles(randomPose(chain, rand)), target, opts);
    attempts++;
    totalIterations += r.iterations;
    const better = r.converged || r.error + r.orientationError * chain.reach < best.error + best.orientationError * chain.reach;
    if (better) best = r;
  }
  return attempts > 1 ? { ...best, attempts, totalIterations } : best;
}
