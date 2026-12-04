import { wrapAngle, sub, limitAngle } from '../vec.js';
import { resolveOptions, Progress, withWrist } from './common.js';

/**
 * All closed form solutions of a two bone planar arm, in the chain's
 * relative angle convention. Reachable targets give the elbow up and elbow
 * down branches (identical at the workspace boundary); unreachable targets
 * give the single configuration that lays the arm straight towards (or, if
 * too close, folded back from) the target, which is the least squares optimum.
 */
export function twoBoneSolutions(L1, L2, base, baseAngle, target) {
  // Express the target in the base frame.
  const d = sub(target, base);
  const c = Math.cos(-baseAngle);
  const s = Math.sin(-baseAngle);
  const tx = c * d.x - s * d.y;
  const ty = s * d.x + c * d.y;
  const r2 = tx * tx + ty * ty;
  const cosQ2 = Math.max(-1, Math.min(1, (r2 - L1 * L1 - L2 * L2) / (2 * L1 * L2)));
  const q2 = Math.acos(cosQ2);
  const branches = q2 === 0 || q2 === Math.PI ? [q2] : [q2, -q2];
  return branches.map((b) => {
    const q1 = Math.atan2(ty, tx) - Math.atan2(L2 * Math.sin(b), L1 + L2 * Math.cos(b));
    return [wrapAngle(q1), wrapAngle(b)];
  });
}

const within = (a, lim) => !lim || (a >= lim[0] - 1e-12 && a <= lim[1] + 1e-12);
const angularDistance = (a, b) => a.reduce((s, v, i) => s + Math.abs(wrapAngle(v - b[i])), 0);

function twoBone(chain, target, opts = {}) {
  if (chain.size !== 2) {
    throw new Error(`analytic solver handles 2 bones (or 3 with a target angle), got ${chain.size}`);
  }
  const o = resolveOptions(chain, opts);
  const progress = new Progress(chain, target, o, 'analytic');
  const solutions = twoBoneSolutions(chain.lengths[0], chain.lengths[1], chain.base, chain.baseAngle, target);
  const feasible = solutions.filter((q) => q.every((a, i) => within(a, chain.limits[i])));
  const pool = feasible.length ? feasible : solutions;
  // Prefer the branch closest to the current pose so animation does not flip elbows.
  pool.sort((a, b) => angularDistance(a, chain.angles) - angularDistance(b, chain.angles));
  const angles = pool[0].map((a, i) => limitAngle(a, chain.limits[i]));
  progress.iterations = 1;
  return progress.result(angles, { solutions, withinLimits: feasible.length > 0 });
}

/** Closed form IK: 2 bones to a point, or 3 bones to a point plus heading. */
export const analytic = withWrist('analytic', twoBone);
