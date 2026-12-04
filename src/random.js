/** mulberry32: a tiny seeded PRNG so tests and benchmarks are reproducible. */
export function mulberry32(seed) {
  let a = seed >>> 0;
  return function next() {
    a = (a + 0x6d2b79f5) >>> 0;
    let t = a;
    t = Math.imul(t ^ (t >>> 15), t | 1);
    t ^= t + Math.imul(t ^ (t >>> 7), t | 61);
    return ((t ^ (t >>> 14)) >>> 0) / 4294967296;
  };
}

/** A uniformly random pose inside the joint limits (full circle if unlimited). */
export function randomPose(chain, rand) {
  return chain.limits.map((lim) => {
    const [lo, hi] = lim ?? [-Math.PI, Math.PI];
    return lo + (hi - lo) * rand();
  });
}
