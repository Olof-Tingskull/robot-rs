// What touches a thing just now, and from which way.

/** Rotates a vector by a turn. */
export function rot(q: number[], v: number[]): number[] {
  const [w, x, y, z] = q; const [a, b, c] = v;
  const ix = w * a + y * c - z * b, iy = w * b + z * a - x * c, iz = w * c + x * b - y * a, iw = -x * a - y * b - z * c;
  return [ix * w - iw * x - iy * z + iz * y, iy * w - iw * y - iz * x + ix * z, iz * w - iw * z - ix * y + iy * x];
}

/** Prints, for every touch of the hand on the thing, where it lies on that part (its own x, y, z, mm) and the force. */
export function touches(thing: string) {
  const k = world.body(thing), mine = new Set(world.names().filter(part => part.motors.length > 0).flatMap(part => part.bodies));
  for (const t of k.touches) {
    if (!mine.has(t.by)) continue;
    const B = world.body(t.by);
    const d = t.at.map((v, i) => v - B.at[i]);
    const q = [B.turn[0], -B.turn[1], -B.turn[2], -B.turn[3]];
    const l = rot(q, d).map(v => (v * 1000).toFixed(1));
    const f = rot(q, t.force).map(v => v.toFixed(1));
    print("  ", t.by, "at", l.join(","), "force(own)", f.join(","), B.shape);
  }
}

/** What a thing stands on, or lies over the edge of: the highest of what stands still under its middle. */
export function stands_on(thing: string): string {
  const [x, y, z] = world.body(thing).at;
  let best = "", high = -Infinity;
  for (const part of world.names()) {
    if (part.motors.length > 0) continue;
    for (const name of part.bodies) {
      const { kg, corners } = world.body(name);
      if (name === thing || kg !== null || !corners) continue;
      const covers = ([x, y] as const).every((v, i) => v >= Math.min(...corners.map(c => c[i])) && v <= Math.max(...corners.map(c => c[i])));
      const top = Math.max(...corners.map(c => c[2]));
      if (covers && top < z && top > high) [best, high] = [name, top];
    }
  }
  if (!best) throw new Error(`there is nothing under the ${thing}`);
  return best;
}
