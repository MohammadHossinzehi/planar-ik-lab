import test from 'node:test';
import assert from 'node:assert/strict';
import { Skeleton, fabrikTree, mulberry32 } from '../src/index.js';
import { close } from './helpers.js';

// A torso with two arms and a head: root -> spine -> chest -> {l arm, r arm, head}
const NODES = [
  { name: 'root', x: 0, y: 0 },
  { name: 'spine', parent: 'root', x: 0, y: 1 },
  { name: 'chest', parent: 'spine', x: 0, y: 2 },
  { name: 'lElbow', parent: 'chest', x: -1, y: 2 },
  { name: 'lHand', parent: 'lElbow', x: -2, y: 2 },
  { name: 'rElbow', parent: 'chest', x: 1, y: 2 },
  { name: 'rHand', parent: 'rElbow', x: 2, y: 2 },
  { name: 'head', parent: 'chest', x: 0, y: 2.6 },
];

/** A random pose with the same bone lengths, so its hand positions are reachable together. */
function randomPose(sk, rand) {
  const p = sk.positions.map((q) => ({ ...q }));
  for (const i of sk.order.slice(1)) {
    const t = rand() * 2 * Math.PI;
    const j = sk.parent[i];
    p[i] = { x: p[j].x + Math.cos(t) * sk.lengths[i], y: p[j].y + Math.sin(t) * sk.lengths[i] };
  }
  return p;
}

test('two hands reach simultaneously reachable targets', () => {
  const sk = new Skeleton(NODES);
  const rand = mulberry32(21);
  let ok = 0;
  for (let k = 0; k < 100; k++) {
    const pose = randomPose(sk, rand);
    const goals = { lHand: pose[sk.id('lHand')], rHand: pose[sk.id('rHand')] };
    const r = fabrikTree(sk, goals, { tolerance: 1e-4, maxIterations: 2000 });
    if (r.converged) ok++;
  }
  assert.ok(ok >= 90, `${ok} / 100`);
});

test('bone lengths are preserved exactly and the root stays put', () => {
  const sk = new Skeleton(NODES);
  const rand = mulberry32(22);
  for (let k = 0; k < 100; k++) {
    const goals = {
      lHand: { x: rand() * 8 - 4, y: rand() * 8 - 4 },
      rHand: { x: rand() * 8 - 4, y: rand() * 8 - 4 },
      head: { x: rand() * 8 - 4, y: rand() * 8 - 4 },
    };
    const r = fabrikTree(sk, goals);
    const got = sk.boneLengths(r.positions);
    got.forEach((l, i) => close(l, sk.lengths[i], 1e-9));
    assert.deepEqual(r.positions[sk.root], sk.positions[sk.root]);
  }
});

test('an untargeted branch is carried along rigidly', () => {
  const sk = new Skeleton(NODES);
  const r = fabrikTree(sk, { rHand: { x: 2.5, y: 2.2 } }, { tolerance: 1e-8 });
  assert.ok(r.converged);
  const lens = sk.boneLengths(r.positions);
  close(lens[sk.id('lHand')], 1, 1e-12);
  close(lens[sk.id('head')], 0.6, 1e-12);
});

test('conflicting targets settle on a finite compromise', () => {
  const sk = new Skeleton(NODES);
  const r = fabrikTree(sk, { lHand: { x: -50, y: 0 }, rHand: { x: 50, y: 0 } });
  assert.equal(r.converged, false);
  assert.ok(r.positions.every((p) => Number.isFinite(p.x) && Number.isFinite(p.y)));
  // Pulled equally both ways, the chest should stay roughly centred.
  assert.ok(Math.abs(r.positions[sk.id('chest')].x) < 1e-6);
});

test('skeleton validation', () => {
  assert.throws(() => new Skeleton([{ name: 'a', x: 0, y: 0 }, { name: 'b', x: 1, y: 0 }]), /exactly one root/);
  assert.throws(() => new Skeleton([{ name: 'a', x: 0, y: 0 }, { name: 'a', parent: 'a', x: 1, y: 0 }]), /unique/);
  assert.throws(() => new Skeleton([{ name: 'a', x: 0, y: 0 }, { name: 'b', parent: 'zzz', x: 1, y: 0 }]), /unknown parent/);
  assert.throws(
    () => new Skeleton([
      { name: 'r', x: 0, y: 0 },
      { name: 'a', parent: 'b', x: 1, y: 0 },
      { name: 'b', parent: 'a', x: 2, y: 0 },
    ]),
    /cycle/,
  );
  assert.throws(() => new Skeleton([{ name: 'r', x: 0, y: 0 }, { name: 'a', parent: 'r', x: 0, y: 0 }]), /zero length/);
});
