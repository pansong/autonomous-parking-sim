// Path utilities. A path is a dense array of waypoints
//   { x, z, theta, direction, v?, delta?, t? }
// where direction is +1 (forward) or -1 (reverse). The v/δ/t fields are
// optional — present on optimizer output, absent on raw HA* output.

// Resample a sparse list of waypoints to roughly uniform spacing in
// arc length. Direction is carried from the source point we're advancing
// toward. Optional v/δ/t are linearly interpolated in arc-length parameter
// (which equals linear-in-`t` since the optimizer makes time monotone
// within each direction segment).
export function resample(points, spacing = 0.05) {
  if (points.length < 2) return points.map((p) => ({ ...p }));
  const out = [{ ...points[0] }];
  let acc = 0;
  for (let i = 1; i < points.length; i++) {
    const a = points[i - 1];
    const b = points[i];
    const dx = b.x - a.x;
    const dz = b.z - a.z;
    const d = Math.hypot(dx, dz);
    if (a.direction !== b.direction || d < 1e-9) {
      // Cusp transition (direction sign-flip) OR co-located pair. The
      // optimiser anchors `v = 0` at BOTH endpoints of every cusp and the
      // gear-dwell `dt` is carried on these samples. Linearly interpolating
      // through them at fixed spatial spacing destroys the v=0 anchors and
      // the dt jump, leaving the tracker to integrate phantom motion
      // ~v_pre·dt across what should be the dwell. Push *both* `a` and `b`
      // verbatim so the cusp's v=0 + dt + direction transition survives
      // intact (the interpolated sample approaching `a` from the previous
      // iteration may be slightly off `a`; the exact `a` overrides that).
      out.push({ ...a });
      out.push({ ...b });
      acc = 0;
      continue;
    }
    let t = (spacing - acc) / d;
    while (t <= 1) {
      const wp = {
        x: a.x + dx * t,
        z: a.z + dz * t,
        theta: lerpAngle(a.theta, b.theta, t),
        direction: b.direction,
      };
      // Carry optional kinematic + time fields if present on both endpoints.
      if (a.v !== undefined && b.v !== undefined) wp.v = a.v + (b.v - a.v) * t;
      if (a.delta !== undefined && b.delta !== undefined) wp.delta = a.delta + (b.delta - a.delta) * t;
      if (a.t !== undefined && b.t !== undefined) wp.t = a.t + (b.t - a.t) * t;
      out.push(wp);
      t += spacing / d;
    }
    acc = (acc + d) % spacing;
  }
  out.push({ ...points[points.length - 1] });
  return out;
}

function lerpAngle(a, b, t) {
  // shortest-arc lerp
  let d = b - a;
  while (d > Math.PI) d -= 2 * Math.PI;
  while (d < -Math.PI) d += 2 * Math.PI;
  return a + d * t;
}
