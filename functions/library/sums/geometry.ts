// Sums with places and turns.

export const radians = (degrees: number) => degrees * Math.PI / 180;
export const degrees = (radians: number) => radians * 180 / Math.PI;
export const clamp = (x: number, least: number, most: number) => Math.min(most, Math.max(least, x));

export const plus = (a: Vector, b: Vector): Vector => [a[0] + b[0], a[1] + b[1], a[2] + b[2]];
export const minus = (a: Vector, b: Vector): Vector => [a[0] - b[0], a[1] - b[1], a[2] - b[2]];
export const times = (a: Vector, n: number): Vector => [a[0] * n, a[1] * n, a[2] * n];
export const length = (a: Vector) => Math.sqrt(a[0] * a[0] + a[1] * a[1] + a[2] * a[2]);
export const up = (n: number): Vector => [0, 0, n];

/** A turn of so many degrees about an axis (of length 1). */
export const turned = (degrees: number, about: Vector): Turn => {
  const half = radians(degrees) / 2, s = Math.sin(half);
  return [Math.cos(half), about[0] * s, about[1] * s, about[2] * s];
};

/** The turn b, then the turn a. */
export const after = ([w, x, y, z]: Turn, [W, X, Y, Z]: Turn): Turn => {
  return [w * W - x * X - y * Y - z * Z, w * X + x * W + y * Z - z * Y, w * Y - x * Z + y * W + z * X, w * Z + x * Y - y * X + z * W];
};

export const back = ([w, x, y, z]: Turn): Turn => [w, -x, -y, -z];

/** Where a point comes, turned so about the origin. */
export const rotated = (turn: Turn, v: Vector): Vector => {
  const [, x, y, z] = after(after(turn, [0, ...v]), back(turn));
  return [x, y, z];
};
