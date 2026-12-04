import { wrapAngle } from '../vec.js';
import { gram, solve, matVec, transpose } from '../linalg.js';
import { resolveOptions, Progress } from './common.js';

const hasAngle = (t) => t.angle !== undefined && t.angle !== null;

/**
 * Build the weighted task space error and Jacobian. Orientation errors are in
 * radians and positions in length units, so the orientation row is scaled by
 * `w` (a length) to keep the two commensurable.
 */
function taskSpace(chain, target, angles, w, maxStep) {
  const withOrientation = hasAngle(target);
  const J = chain.jacobian(angles, withOrientation);
  const end = chain.endEffector(angles);
  const e = [target.x - end.x, target.y - end.y];
  if (withOrientation) {
    e.push(w * wrapAngle(target.angle - chain.endAngle(angles)));
    J[2] = J[2].map((v) => v * w);
  }
  // Clamp the error (Buss and Kim): the linearisation is only good locally,
  // so asking for a huge displacement in one step just overshoots. Scaling
  // the whole vector keeps the step a descent direction.
  const m = Math.hypot(...e);
  if (maxStep > 0 && m > maxStep) {
    for (let i = 0; i < e.length; i++) e[i] *= maxStep / m;
  }
  return { J, e };
}

function score(progress, angles) {
  return progress.scoreOf(progress.chain.error(progress.target, angles));
}

const addStep = (angles, d, s = 1) => angles.map((a, i) => a + s * d[i]);

/**
 * Jacobian transpose (Wolovich and Elliott, 1984) with Buss's step size.
 *
 * dtheta = alpha J^T e, where alpha = <e, J J^T e> / |J J^T e|^2 is the step
 * that minimises the linearised error along the gradient direction. Cheap and
 * robust near singularities, but only linearly convergent. A short
 * backtracking search guarantees the true error never grows.
 */
export function jacobianTranspose(chain, target, opts = {}) {
  const o = resolveOptions(chain, { patience: 40, maxIterations: 2000, ...opts });
  const w = o.orientationWeight ?? chain.reach / Math.PI;
  const maxStep = o.maxStep ?? 0.25 * chain.reach;
  let angles = chain.clampAngles(chain.angles);
  const progress = new Progress(chain, target, o, 'jacobian-transpose');
  if (progress.converged()) return progress.result(angles);
  for (;;) {
    const { J, e } = taskSpace(chain, target, angles, w, maxStep);
    const g = matVec(transpose(J), e);
    const Jg = matVec(J, g);
    const denom = Jg.reduce((s, v) => s + v * v, 0);
    if (denom > 0) {
      const alpha = e.reduce((s, v, i) => s + v * Jg[i], 0) / denom;
      const current = score(progress, angles);
      let s = alpha;
      let candidate = chain.clampAngles(addStep(angles, g, s));
      for (let k = 0; k < 10 && score(progress, candidate) > current; k++) {
        s *= 0.5;
        candidate = chain.clampAngles(addStep(angles, g, s));
      }
      if (score(progress, candidate) <= current) angles = candidate;
    }
    if (progress.step(angles)) break;
  }
  return progress.result(angles);
}

/**
 * Damped least squares (Wampler 1986; Nakamura and Hanafusa 1986) with
 * Levenberg-Marquardt style adaptive damping and active set joint limits.
 *
 *   dtheta = J^T (J J^T + lambda^2 I)^-1 e
 *
 * Damping trades accuracy for stability: the step stays bounded even when J
 * loses rank (a fully stretched or folded arm), where the plain pseudoinverse
 * explodes. Lambda is adapted: an accepted step halves it, so near the
 * solution the method becomes Gauss-Newton and converges quadratically; a
 * rejected step quadruples it, pulling the step back towards a short gradient
 * move. Joints sitting on a limit and being pushed further out are frozen
 * (their Jacobian column is zeroed) and the step is recomputed, so the
 * remaining joints take up the slack instead of the step being clipped.
 */
export function dampedLeastSquares(chain, target, opts = {}) {
  const o = resolveOptions(chain, opts);
  const w = o.orientationWeight ?? chain.reach / Math.PI;
  const maxStep = o.maxStep ?? 0.5 * chain.reach;
  const adaptive = o.adaptive ?? true;
  const minDamping = o.minDamping ?? 1e-9 * chain.reach;
  let lambda = o.damping ?? 0.05 * chain.reach;
  let angles = chain.clampAngles(chain.angles);
  const progress = new Progress(chain, target, o, 'dls');
  if (progress.converged()) return progress.result(angles);
  const n = chain.size;
  let frozenTotal = 0;

  for (;;) {
    const { J, e } = taskSpace(chain, target, angles, w, maxStep);
    const frozen = new Array(n).fill(false);
    let step = null;
    for (let pass = 0; pass <= n; pass++) {
      const Jf = J.map((row) => row.map((v, i) => (frozen[i] ? 0 : v)));
      const G = gram(Jf);
      for (let i = 0; i < G.length; i++) G[i][i] += lambda * lambda;
      const y = solve(G, e);
      if (!y) break;
      step = matVec(transpose(Jf), y);
      let changed = false;
      for (let i = 0; i < n; i++) {
        const lim = chain.limits[i];
        if (!lim || frozen[i]) continue;
        const atLo = angles[i] <= lim[0] + 1e-12 && step[i] < 0;
        const atHi = angles[i] >= lim[1] - 1e-12 && step[i] > 0;
        if (atLo || atHi) {
          frozen[i] = true;
          changed = true;
          frozenTotal++;
        }
      }
      if (!changed) break;
    }

    if (step) {
      const candidate = chain.clampAngles(addStep(angles, step));
      if (score(progress, candidate) < score(progress, angles)) {
        angles = candidate;
        if (adaptive) lambda = Math.max(lambda * 0.5, minDamping);
      } else if (adaptive) {
        lambda *= 4;
      }
    } else if (adaptive) {
      lambda *= 4;
    }
    if (progress.step(angles)) break;
  }
  return progress.result(angles, { damping: lambda, frozenJointEvents: frozenTotal });
}
