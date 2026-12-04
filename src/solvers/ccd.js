import { sub, signedAngle, limitAngle, len } from '../vec.js';
import { resolveOptions, Progress, withWrist } from './common.js';

/**
 * Cyclic Coordinate Descent (Wang and Chen, 1991).
 *
 * One iteration sweeps the joints from the tip back to the root. Each joint is
 * rotated, in isolation, by the angle that swings the current end effector
 * onto the ray from that joint to the target, then clamped into its limits.
 * Each local move is optimal for its joint, so the distance to the target can
 * never increase; the price is that motion is dominated by the distal joints,
 * which gives the familiar "curling" look.
 */
function ccdPosition(chain, target, opts = {}) {
  const o = resolveOptions(chain, opts);
  const angles = chain.clampAngles(chain.angles);
  const progress = new Progress(chain, target, o, 'ccd');
  if (progress.converged()) return progress.result(angles);
  const n = chain.size;
  for (;;) {
    for (let i = n - 1; i >= 0; i--) {
      const pts = chain.positions(angles);
      const toEnd = sub(pts[n], pts[i]);
      const toTarget = sub(target, pts[i]);
      if (len(toEnd) < 1e-15 || len(toTarget) < 1e-15) continue;
      // Nearest allowed rotation to the ideal one: never increases the distance.
      angles[i] = limitAngle(angles[i] + signedAngle(toEnd, toTarget), chain.limits[i]);
    }
    if (progress.step(angles)) break;
  }
  return progress.result(angles);
}

export const ccd = withWrist('ccd', ccdPosition);
