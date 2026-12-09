// 2D vector helpers on plain {x, y} objects.

export const vec = (x = 0, y = 0) => ({ x, y });
export const add = (a, b) => ({ x: a.x + b.x, y: a.y + b.y });
export const sub = (a, b) => ({ x: a.x - b.x, y: a.y - b.y });
export const scale = (a, s) => ({ x: a.x * s, y: a.y * s });
export const dot = (a, b) => a.x * b.x + a.y * b.y;
/** z-component of the 3D cross product a x b */
export const cross = (a, b) => a.x * b.y - a.y * b.x;
/** s x v for a scalar (an angular velocity) and a vector */
export const crossSV = (s, v) => ({ x: -s * v.y, y: s * v.x });
export const length = (a) => Math.hypot(a.x, a.y);
export const lengthSq = (a) => a.x * a.x + a.y * a.y;
export const neg = (a) => ({ x: -a.x, y: -a.y });
export const perp = (a) => ({ x: -a.y, y: a.x });
export const normalize = (a) => {
  const l = Math.hypot(a.x, a.y);
  return l > 0 ? { x: a.x / l, y: a.y / l } : { x: 0, y: 0 };
};
/** rotate v by the angle whose cosine and sine are c, s */
export const rotate = (v, c, s) => ({ x: c * v.x - s * v.y, y: s * v.x + c * v.y });
export const rotateInv = (v, c, s) => ({ x: c * v.x + s * v.y, y: -s * v.x + c * v.y });
export const clamp = (x, lo, hi) => Math.max(lo, Math.min(hi, x));

/** A small seeded random number generator (mulberry32) so scenes and tests are reproducible. */
export function rng(seed) {
  let a = seed >>> 0;
  return () => {
    a = (a + 0x6d2b79f5) >>> 0;
    let t = a;
    t = Math.imul(t ^ (t >>> 15), t | 1);
    t ^= t + Math.imul(t ^ (t >>> 7), t | 61);
    return ((t ^ (t >>> 14)) >>> 0) / 4294967296;
  };
}

/** Complete elliptic integral of the first kind K(k), by the arithmetic-geometric mean. */
export function ellipticK(k) {
  let a = 1;
  let b = Math.sqrt(1 - k * k);
  for (let i = 0; i < 30; i++) [a, b] = [(a + b) / 2, Math.sqrt(a * b)];
  return Math.PI / (2 * a);
}
