import { Chain } from '../chain.js';
import { fromAngle, sub, limitAngle } from '../vec.js';

/** Resolve solver options with defaults expressed relative to the chain's size. */
export function resolveOptions(chain, opts = {}) {
  return {
    ...opts,
    maxIterations: opts.maxIterations ?? 200,
    tolerance: opts.tolerance ?? 1e-6 * chain.reach,
    angleTolerance: opts.angleTolerance ?? 1e-6,
    // Stop early when the error has not improved by this much for `patience` iterations.
    stallTolerance: opts.stallTolerance ?? 1e-12 * chain.reach,
    patience: opts.patience ?? 12,
    trace: Boolean(opts.trace),
  };
}

const hasAngle = (target) => target.angle !== undefined && target.angle !== null;

/**
 * Tracks error, convergence and stalling for an iterative solver, so every
 * solver reports the same shape of result and stops by the same rules.
 */
export class Progress {
  constructor(chain, target, o, name) {
    this.chain = chain;
    this.target = target;
    this.o = o;
    this.name = name;
    this.iterations = 0;
    this.trace = o.trace ? [] : null;
    this.weight = o.orientationWeight ?? chain.reach / Math.PI;
    this.best = Infinity;
    this.sinceImprovement = 0;
    this.err = chain.error(target);
    this.score = this.scoreOf(this.err);
    if (this.trace) this.trace.push(this.err.position);
  }

  /**
   * Scalar objective used for stall detection and line searches: the weighted
   * task space norm, with radians converted to length by `orientationWeight`.
   */
  scoreOf(err) {
    if (!hasAngle(this.target)) return err.position;
    return Math.hypot(err.position, err.orientation * this.weight);
  }

  converged(err = this.err) {
    return err.position <= this.o.tolerance && err.orientation <= this.o.angleTolerance;
  }

  /** Record the state after one iteration. Returns true when the solver should stop. */
  step(angles) {
    this.iterations++;
    this.err = this.chain.error(this.target, angles);
    this.score = this.scoreOf(this.err);
    if (this.trace) this.trace.push(this.err.position);
    if (this.converged()) return true;
    if (this.score < this.best - this.o.stallTolerance) {
      this.best = this.score;
      this.sinceImprovement = 0;
    } else if (++this.sinceImprovement >= this.o.patience) {
      return true;
    }
    return this.iterations >= this.o.maxIterations;
  }

  result(angles, extra = {}) {
    const err = this.chain.error(this.target, angles);
    return {
      solver: this.name,
      angles,
      positions: this.chain.positions(angles),
      iterations: this.iterations,
      error: err.position,
      orientationError: err.orientation,
      converged: this.converged(err),
      reachable: Math.hypot(this.target.x - this.chain.base.x, this.target.y - this.chain.base.y) <= this.chain.reach,
      ...(this.trace ? { trace: this.trace } : {}),
      ...extra,
    };
  }
}

/**
 * Orientation support for purely positional solvers (CCD, FABRIK): place the
 * wrist one bone length behind the target along the requested heading, solve
 * the first n - 1 bones to the wrist, then set the final joint directly.
 */
export function withWrist(name, solvePosition) {
  return function solveWithWrist(chain, target, opts = {}) {
    if (!hasAngle(target) || chain.size < 2) {
      return solvePosition(chain, { x: target.x, y: target.y }, opts);
    }
    const n = chain.size;
    const wrist = sub(target, fromAngle(target.angle, chain.lengths[n - 1]));
    const arm = new Chain({
      lengths: chain.lengths.slice(0, n - 1),
      angles: chain.angles.slice(0, n - 1),
      limits: chain.limits.slice(0, n - 1),
      base: chain.base,
      baseAngle: chain.baseAngle,
    });
    const r = solvePosition(arm, wrist, opts);
    const heading = arm.baseAngle + r.angles.reduce((a, b) => a + b, 0);
    const last = limitAngle(target.angle - heading, chain.limits[n - 1]);
    const angles = [...r.angles, last];
    const o = resolveOptions(chain, opts);
    const progress = new Progress(chain, target, o, name);
    progress.iterations = r.iterations;
    return progress.result(angles, r.trace ? { trace: r.trace } : {});
  };
}
