export type Vec3 = [number, number, number];
export type Mat3 = [Vec3, Vec3, Vec3];
export type ScreenPoint = { x: number; y: number };

const NEAR_PLANE_M = 0.5;
const DEG_TO_RAD = Math.PI / 180;

/**
 * Transpose of the 3-2-1 aerospace body-to-NED matrix (R_b2n^T).
 * Converts any vector in World NED into aircraft camera frame:
 *   [+forward, +right, +down]
 */
export function rotationNedToBody(rollDeg: number, pitchDeg: number, headingDeg: number): Mat3 {
  const phi = rollDeg * DEG_TO_RAD;
  const theta = pitchDeg * DEG_TO_RAD;
  const psi = headingDeg * DEG_TO_RAD;

  const cp = Math.cos(phi);
  const sp = Math.sin(phi);
  const ct = Math.cos(theta);
  const st = Math.sin(theta);
  const cy = Math.cos(psi);
  const sy = Math.sin(psi);

  // Columns of R_b2n become rows of R_n2b
  return [
    [cy * ct, sy * ct, -st],
    [cy * st * sp - sy * cp, sy * st * sp + cy * cp, ct * sp],
    [cy * st * cp + sy * sp, sy * st * cp - cy * sp, ct * cp],
  ];
}

export function mat3MulVec(m: Mat3, v: Vec3): Vec3 {
  return [
    m[0][0] * v[0] + m[0][1] * v[1] + m[0][2] * v[2],
    m[1][0] * v[0] + m[1][1] * v[1] + m[1][2] * v[2],
    m[2][0] * v[0] + m[2][1] * v[1] + m[2][2] * v[2],
  ];
}

export function nedToBody(pNed: Vec3, eyeNed: Vec3, rN2B: Mat3): Vec3 {
  return mat3MulVec(rN2B, [pNed[0] - eyeNed[0], pNed[1] - eyeNed[1], pNed[2] - eyeNed[2]]);
}

export function projectBodyPoint(
  bodyPt: Vec3,
  cx: number,
  cy: number,
  focalPx: number,
): ScreenPoint | null {
  if (bodyPt[0] <= NEAR_PLANE_M) return null;
  return {
    x: cx + (bodyPt[1] / bodyPt[0]) * focalPx,
    y: cy + (bodyPt[2] / bodyPt[0]) * focalPx,
  };
}

export function projectPoint(
  pNed: Vec3,
  eyeNed: Vec3,
  rN2B: Mat3,
  cx: number,
  cy: number,
  focalPx: number,
): ScreenPoint | null {
  return projectBodyPoint(nedToBody(pNed, eyeNed, rN2B), cx, cy, focalPx);
}

/**
 * Clips a 3D world segment against the camera near plane before projecting,
 * preventing inverted polygons when zooming right over the stern ramp.
 */
export function clipAndProjectSegment(
  p1Ned: Vec3,
  p2Ned: Vec3,
  eyeNed: Vec3,
  rN2B: Mat3,
  cx: number,
  cy: number,
  focalPx: number,
): [ScreenPoint, ScreenPoint] | null {
  let b1 = nedToBody(p1Ned, eyeNed, rN2B);
  let b2 = nedToBody(p2Ned, eyeNed, rN2B);

  if (b1[0] <= NEAR_PLANE_M && b2[0] <= NEAR_PLANE_M) return null;

  if (b1[0] < NEAR_PLANE_M) {
    const t = (NEAR_PLANE_M - b1[0]) / (b2[0] - b1[0]);
    b1 = [
      NEAR_PLANE_M,
      b1[1] + t * (b2[1] - b1[1]),
      b1[2] + t * (b2[2] - b1[2]),
    ];
  } else if (b2[0] < NEAR_PLANE_M) {
    const t = (NEAR_PLANE_M - b2[0]) / (b1[0] - b2[0]);
    b2 = [
      NEAR_PLANE_M,
      b2[1] + t * (b1[1] - b2[1]),
      b2[2] + t * (b1[2] - b2[2]),
    ];
  }

  return [
    { x: cx + (b1[1] / b1[0]) * focalPx, y: cy + (b1[2] / b1[0]) * focalPx },
    { x: cx + (b2[1] / b2[0]) * focalPx, y: cy + (b2[2] / b2[0]) * focalPx },
  ];
}

/**
 * Sutherland-Hodgman near-plane clip for a 3D polygon so deck fills never break close up.
 */
export function clipAndProjectPolygon(
  pointsNed: Vec3[],
  eyeNed: Vec3,
  rN2B: Mat3,
  cx: number,
  cy: number,
  focalPx: number,
): ScreenPoint[] {
  const input = pointsNed.map((p) => nedToBody(p, eyeNed, rN2B));
  const clipped: Vec3[] = [];

  for (let i = 0; i < input.length; i++) {
    const curr = input[i];
    const prev = input[(i + input.length - 1) % input.length];
    const currIn = curr[0] >= NEAR_PLANE_M;
    const prevIn = prev[0] >= NEAR_PLANE_M;

    if (currIn !== prevIn) {
      const t = (NEAR_PLANE_M - prev[0]) / (curr[0] - prev[0]);
      clipped.push([
        NEAR_PLANE_M,
        prev[1] + t * (curr[1] - prev[1]),
        prev[2] + t * (curr[2] - prev[2]),
      ]);
    }
    if (currIn) {
      clipped.push(curr);
    }
  }

  return clipped.map((b) => ({
    x: cx + (b[1] / b[0]) * focalPx,
    y: cy + (b[2] / b[0]) * focalPx,
  }));
}