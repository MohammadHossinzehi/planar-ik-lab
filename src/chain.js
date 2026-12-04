import { vec, add, fromAngle, perp, sub, dist, wrapAngle, limitAngle } from './vec.js';

/**
 * A planar serial chain of revolute joints.
 *
 * Joint i sits at the start of bone i. Its angle is measured relative to the
 * previous bone (joint 0 is relative to `baseAngle`), which is the convention
 * every solver in this package speaks. Optional per joint limits are closed
 * intervals [min, max] on that relative angle, with -pi <= min <= max <= pi.
 */
export class Chain {
  constructor({ lengths, angles, limits, base = vec(0, 0), baseAngle = 0 }) {
    if (!Array.isArray(lengths) || lengths.length === 0) {
      throw new Error('Chain needs at least one bone');
    }
    for (const l of lengths) {
      if (!(l > 0) || !Number.isFinite(l)) throw new Error(`bone length must be a positive finite number, got ${l}`);
    }
    this.lengths = lengths.slice();
    this.angles = angles ? angles.slice() : lengths.map(() => 0);
    if (this.angles.length !== lengths.length) throw new Error('angles and lengths differ in size');
    this.limits = limits ? limits.map((l) => (l ? [l[0], l[1]] : null)) : lengths.map(() => null);
    if (this.limits.length !== lengths.length) throw new Error('limits and lengths differ in size');
    for (const l of this.limits) {
      if (l && !(l[0] <= l[1] && l[0] >= -Math.PI - 1e-12 && l[1] <= Math.PI + 1e-12)) {
        throw new Error(`invalid joint limit [${l}]`);
      }
    }
    this.base = { x: base.x, y: base.y };
    this.baseAngle = baseAngle;
    this.angles = this.clampAngles(this.angles);
  }

  get size() {
    return this.lengths.length;
  }

  /** Maximum distance from the base the end effector can ever be. */
  get reach() {
    return this.lengths.reduce((a, b) => a + b, 0);
  }

  clone() {
    return new Chain(this);
  }

  withAngles(angles) {
    return new Chain({ ...this, angles });
  }

  /** Wrap a vector of relative angles and project each into its joint limit. */
  clampAngles(angles) {
    return angles.map((a, i) => limitAngle(a, this.limits[i]));
  }

  /** Forward kinematics: the n + 1 joint positions, base first. */
  positions(angles = this.angles) {
    const pts = [{ ...this.base }];
    let heading = this.baseAngle;
    let p = this.base;
    for (let i = 0; i < this.lengths.length; i++) {
      heading += angles[i];
      p = add(p, fromAngle(heading, this.lengths[i]));
      pts.push(p);
    }
    return pts;
  }

  /** Absolute heading of every bone. */
  headings(angles = this.angles) {
    const out = [];
    let h = this.baseAngle;
    for (const a of angles) {
      h += a;
      out.push(h);
    }
    return out;
  }

  endEffector(angles = this.angles) {
    const pts = this.positions(angles);
    return pts[pts.length - 1];
  }

  /** Absolute orientation of the last bone, wrapped into (-pi, pi]. */
  endAngle(angles = this.angles) {
    return wrapAngle(this.baseAngle + angles.reduce((a, b) => a + b, 0));
  }

  /**
   * Analytic Jacobian of the end effector with respect to the joint angles.
   * Rotating joint i spins everything distal to it about joint i, so column i
   * is perp(end - p_i). With `withOrientation` a third row of ones is appended,
   * because the end orientation is just the sum of the relative angles.
   * Returned as an array of rows.
   */
  jacobian(angles = this.angles, withOrientation = false) {
    const pts = this.positions(angles);
    const end = pts[pts.length - 1];
    const n = this.lengths.length;
    const rx = new Array(n);
    const ry = new Array(n);
    for (let i = 0; i < n; i++) {
      const c = perp(sub(end, pts[i]));
      rx[i] = c.x;
      ry[i] = c.y;
    }
    const rows = [rx, ry];
    if (withOrientation) rows.push(new Array(n).fill(1));
    return rows;
  }

  /** Task space error measure shared by all solvers. */
  error(target, angles = this.angles) {
    const position = dist(this.endEffector(angles), target);
    const orientation = target.angle === undefined || target.angle === null
      ? 0
      : Math.abs(wrapAngle(this.endAngle(angles) - target.angle));
    return { position, orientation };
  }

  /** Recover relative angles from a set of joint positions (e.g. after FABRIK). */
  anglesFromPositions(pts) {
    const out = [];
    let prev = this.baseAngle;
    for (let i = 0; i < this.lengths.length; i++) {
      const d = sub(pts[i + 1], pts[i]);
      const h = Math.atan2(d.y, d.x);
      out.push(wrapAngle(h - prev));
      prev = h;
    }
    return out;
  }
}
