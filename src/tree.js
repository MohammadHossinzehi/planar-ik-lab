import { add, sub, scale, normalize, dist } from './vec.js';

/**
 * A branching skeleton for multi end effector FABRIK: a rooted tree of points
 * where every non root node is joined to its parent by a rigid bone whose
 * length is taken from the initial pose.
 */
export class Skeleton {
  /**
   * @param {{name: string, parent?: string|null, x: number, y: number}[]} nodes
   */
  constructor(nodes) {
    this.names = nodes.map((n) => n.name);
    const index = new Map(this.names.map((n, i) => [n, i]));
    if (index.size !== nodes.length) throw new Error('node names must be unique');
    this.index = index;
    this.parent = nodes.map((n) => {
      if (n.parent === undefined || n.parent === null) return -1;
      if (!index.has(n.parent)) throw new Error(`unknown parent "${n.parent}" for node "${n.name}"`);
      return index.get(n.parent);
    });
    const roots = this.parent.map((p, i) => (p < 0 ? i : -1)).filter((i) => i >= 0);
    if (roots.length !== 1) throw new Error(`skeleton needs exactly one root, found ${roots.length}`);
    this.root = roots[0];
    this.children = nodes.map(() => []);
    this.parent.forEach((p, i) => p >= 0 && this.children[p].push(i));
    // Breadth first order: every parent appears before its children. A node
    // never reached from the root means the parent links contain a cycle.
    this.order = [this.root];
    for (let k = 0; k < this.order.length; k++) this.order.push(...this.children[this.order[k]]);
    if (this.order.length !== nodes.length) throw new Error('parent links contain a cycle');
    this.positions = nodes.map((n) => ({ x: n.x, y: n.y }));
    this.lengths = this.positions.map((p, i) => (this.parent[i] < 0 ? 0 : dist(p, this.positions[this.parent[i]])));
    this.lengths.forEach((l, i) => {
      if (this.parent[i] >= 0 && !(l > 0)) throw new Error(`bone into "${this.names[i]}" has zero length`);
    });
  }

  id(nameOrIndex) {
    if (typeof nameOrIndex === 'number') return nameOrIndex;
    if (!this.index.has(nameOrIndex)) throw new Error(`unknown node "${nameOrIndex}"`);
    return this.index.get(nameOrIndex);
  }

  /** Bone lengths implied by a set of positions (for verification). */
  boneLengths(positions) {
    return positions.map((p, i) => (this.parent[i] < 0 ? 0 : dist(p, positions[this.parent[i]])));
  }
}

/**
 * Multi end effector FABRIK (Aristidou and Lasenby, 2011, section 4).
 *
 * Backward pass: children are processed before parents. A node carrying a
 * target is pinned to it; any other node on a path to a target (a sub base)
 * is placed at the centroid of the positions each of its active child
 * branches asks for. Forward pass: the root is pinned to its original
 * location and every bone is re-extended outwards, which also drags branches
 * without targets along rigidly. When targets conflict the method settles on
 * a compromise rather than favouring one branch.
 *
 * @param {Skeleton} skeleton
 * @param {Record<string, {x:number,y:number}>} targets node name -> goal
 */
export function fabrikTree(skeleton, targets, opts = {}) {
  const maxIterations = opts.maxIterations ?? 500;
  const span = Math.max(1e-300, skeleton.lengths.reduce((a, b) => a + b, 0));
  const tolerance = opts.tolerance ?? 1e-6 * span;
  const patience = opts.patience ?? 25;
  const goal = new Map(Object.entries(targets).map(([k, v]) => [skeleton.id(k), v]));
  const { order, parent, children, lengths, root } = skeleton;

  // A node is active if it, or something below it, has a target.
  const active = new Array(order.length).fill(false);
  for (let k = order.length - 1; k >= 0; k--) {
    const i = order[k];
    active[i] = goal.has(i) || children[i].some((c) => active[c]);
  }

  const base = { ...skeleton.positions[root] };
  const p = (opts.positions ?? skeleton.positions).map((q) => ({ ...q }));
  const errorOf = () => {
    let m = 0;
    for (const [i, t] of goal) m = Math.max(m, dist(p[i], t));
    return m;
  };

  let error = errorOf();
  let best = error;
  let since = 0;
  let iterations = 0;
  while (error > tolerance && iterations < maxIterations) {
    for (let k = order.length - 1; k >= 0; k--) {
      const i = order[k];
      if (goal.has(i)) {
        p[i] = { ...goal.get(i) };
        continue;
      }
      if (!active[i]) continue;
      let sx = 0;
      let sy = 0;
      let count = 0;
      for (const c of children[i]) {
        if (!active[c]) continue;
        const q = add(p[c], scale(normalize(sub(p[i], p[c])), lengths[c]));
        sx += q.x;
        sy += q.y;
        count++;
      }
      p[i] = { x: sx / count, y: sy / count };
    }
    p[root] = { ...base };
    for (let k = 1; k < order.length; k++) {
      const i = order[k];
      const j = parent[i];
      p[i] = add(p[j], scale(normalize(sub(p[i], p[j])), lengths[i]));
    }
    iterations++;
    error = errorOf();
    if (error < best - 1e-12 * span) {
      best = error;
      since = 0;
    } else if (++since >= patience) {
      break;
    }
  }
  return { positions: p, iterations, error, converged: error <= tolerance };
}
