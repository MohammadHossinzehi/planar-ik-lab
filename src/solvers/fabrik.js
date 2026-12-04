import { add, sub, scale, normalize, dist, fromAngle, angleOf, limitAngle } from '../vec.js';
import { resolveOptions, Progress, withWrist } from './common.js';

/**
 * FABRIK, Forward And Backward Reaching Inverse Kinematics (Aristidou and
 * Lasenby, 2011).
 *
 * FABRIK works on joint positions rather than angles. The backward pass pins
 * the tip to the target and walks to the root, sliding each joint along the
 * line to its child so the bone length is restored. The forward pass pins the
 * root back to the base and walks outwards doing the same. Every pass is a
 * sequence of exact nearest point projections, so bone lengths are preserved
 * to rounding error and there are no matrices and no singularities.
 *
 * Joint limits are enforced in both passes, as in the paper. Going forward,
 * the heading of the bone leaving a joint is projected into that joint's
 * allowed arc relative to the parent bone. Going backward the same limit is
 * read the other way round: the parent bone's heading is projected into the
 * arc that the already placed child bone permits. Constraining only one
 * pass leaves the other free to wander into poses the next pass must undo,
 * which noticeably lowers the success rate under tight limits.
 */
function fabrikPosition(chain, target, opts = {}) {
  const o = resolveOptions(chain, opts);
  const n = chain.size;
  const L = chain.lengths;
  const constrained = chain.limits.some(Boolean);
  let angles = chain.clampAngles(chain.angles);
  const progress = new Progress(chain, target, o, 'fabrik');
  if (progress.converged()) return progress.result(angles);

  let pts = chain.positions(angles);

  // Out of reach and unconstrained: the optimum is the chain laid straight
  // towards the target, which we can write down in one step.
  if (!constrained && dist(chain.base, target) >= chain.reach) {
    const dir = normalize(sub(target, chain.base));
    for (let i = 0; i < n; i++) pts[i + 1] = add(pts[i], scale(dir, L[i]));
    angles = chain.anglesFromPositions(pts);
    progress.step(angles);
    return progress.result(angles);
  }

  for (;;) {
    // Backward: tip to root.
    pts[n] = { x: target.x, y: target.y };
    for (let i = n - 1; i >= 0; i--) {
      const dir = normalize(sub(pts[i], pts[i + 1]), normalize(sub(pts[i], pts[n])));
      const lim = i + 1 < n ? chain.limits[i + 1] : null;
      if (constrained && lim) {
        // Joint i + 1 sits between bone i and bone i + 1, whose heading is
        // already fixed, so the heading of bone i must lie in
        // [h(i+1) - hi, h(i+1) - lo]. Project onto that arc.
        const childHeading = angleOf(sub(pts[i + 2], pts[i + 1]));
        const desired = angleOf(scale(dir, -1));
        const rel = limitAngle(childHeading - desired, lim);
        pts[i] = sub(pts[i + 1], fromAngle(childHeading - rel, L[i]));
      } else {
        pts[i] = add(pts[i + 1], scale(dir, L[i]));
      }
    }
    // Forward: root to tip, projecting each heading into its joint limit.
    pts[0] = { ...chain.base };
    let parentHeading = chain.baseAngle;
    for (let i = 0; i < n; i++) {
      const desired = angleOf(sub(pts[i + 1], pts[i]));
      const rel = constrained ? limitAngle(desired - parentHeading, chain.limits[i]) : desired - parentHeading;
      const heading = parentHeading + rel;
      pts[i + 1] = add(pts[i], fromAngle(heading, L[i]));
      parentHeading = heading;
    }
    angles = chain.anglesFromPositions(pts);
    if (progress.step(angles)) break;
    pts = chain.positions(angles);
  }
  return progress.result(angles);
}

export const fabrik = withWrist('fabrik', fabrikPosition);
