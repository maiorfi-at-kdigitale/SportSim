/**
 * Cinematica inversa analitica del braccio, coerente con la catena di `athlete.xml`:
 * abduzione (asse X, primo giunto) -> flessione (asse -Y) -> gomito (asse -Y).
 * Con il braccio a riposo diretto verso -Z, flessione θ porta la direzione a (sinθ, 0, -cosθ).
 */
export const UPPER_ARM = 0.3;
export const FOREARM = 0.27;
/** Offset palmo rispetto al polso con mano verticale: verso l'alto e verso la linea mediana. */
export const HAND_PALM = 0.065;
export const HAND_PALM_INWARD = 0.09;

export interface ArmAngles {
  abd: number;
  flex: number;
  elbow: number;
  wrist: number;
  /** true se il bersaglio è stato avvicinato perché fuori portata. */
  clamped: boolean;
}

/**
 * Angoli che portano il POLSO a (dx, dy, dz) rispetto alla spalla, con la mano verticale.
 * `side` = +1 braccio sinistro (asse abd +X), -1 destro (asse abd -X).
 */
export function armIK(dx: number, dy: number, dz: number, side: 1 | -1): ArmAngles {
  // L'abduzione ruota il piano del braccio attorno a X: dy = -c·sinφ, dz = c·cosφ (con asse speculare a destra).
  const sdy = side * dy;
  const up = dz >= 0;
  const abd = up ? Math.atan2(-sdy, dz) : Math.atan2(sdy, -dz);
  const c = up ? Math.hypot(sdy, dz) : -Math.hypot(sdy, dz);
  let a = dx;
  let cc = c;
  let r = Math.hypot(a, cc);
  const rMax = UPPER_ARM + FOREARM - 1e-3;
  const rMin = Math.abs(UPPER_ARM - FOREARM) + 0.05;
  let clamped = false;
  if (r > rMax || r < rMin) {
    const s = (r > rMax ? rMax : rMin) / Math.max(r, 1e-6);
    a *= s;
    cc *= s;
    r = Math.hypot(a, cc);
    clamped = true;
  }
  const cosE = (r * r - UPPER_ARM * UPPER_ARM - FOREARM * FOREARM) / (2 * UPPER_ARM * FOREARM);
  const elbow = Math.acos(Math.min(1, Math.max(-1, cosE)));
  // Direzione spalla->polso nel piano del braccio, in [-π/2, 3π/2): continua sopra la testa.
  let beta = Math.atan2(a, -cc);
  if (beta < -Math.PI / 2) beta += 2 * Math.PI;
  const flex = beta - Math.atan2(FOREARM * Math.sin(elbow), UPPER_ARM + FOREARM * Math.cos(elbow));
  // Mano verticale verso l'alto: angolo totale = π.
  const wrist = Math.PI - flex - elbow;
  return { abd, flex, elbow, wrist, clamped };
}

export type V3 = [number, number, number];
/** Rotazione attorno a +X (abduzione, braccio sinistro). */
const rotX = (a: number, [x, y, z]: V3): V3 => [x, y * Math.cos(a) - z * Math.sin(a), y * Math.sin(a) + z * Math.cos(a)];
/** Rotazione attorno a -Y (flessione di spalla, gomito, polso). */
const rotNegY = (f: number, [x, y, z]: V3): V3 => [x * Math.cos(f) - z * Math.sin(f), y, x * Math.sin(f) + z * Math.cos(f)];
/** Rotazione attorno a +Z (rotazione dell'omero, braccio sinistro). */
const rotZ = (r: number, [x, y, z]: V3): V3 => [x * Math.cos(r) - y * Math.sin(r), x * Math.sin(r) + y * Math.cos(r), z];
const norm = (v: V3): V3 => {
  const n = Math.hypot(...v) || 1;
  return [v[0] / n, v[1] / n, v[2] / n];
};
const dot = (a: V3, b: V3) => a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
const cross = (a: V3, b: V3): V3 => [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]];

export interface ArmAngles4 {
  abd: number;
  flex: number;
  rot: number;
  elbow: number;
  clamped: boolean;
}

/**
 * IK a 4 gradi di libertà (abduzione, flessione, rotazione dell'omero, gomito) con angolo di
 * "swivel": il gomito ruota attorno alla retta spalla-polso di `swivel` rad rispetto alla
 * soluzione planare di `armIK` (positivo = gomito verso l'esterno). Il polso resta sul bersaglio.
 * Calcolo nel riferimento del braccio sinistro; il destro è speculare in Y con gli stessi angoli.
 */
export function armIKSwivel(dx: number, dy: number, dz: number, side: 1 | -1, swivel: number): ArmAngles4 {
  const base = armIK(dx, dy, dz, side);
  if (swivel === 0) return { abd: base.abd, flex: base.flex, rot: 0, elbow: base.elbow, clamped: base.clamped };
  // Polso effettivo (eventualmente avvicinato) e gomito della soluzione planare, nel riferimento sinistro.
  const w = armFK4({ abd: base.abd, flex: base.flex, rot: 0, elbow: base.elbow }, 1);
  const e0 = rotX(base.abd, rotNegY(base.flex, [0, 0, -UPPER_ARM]));
  const axis = norm(w);
  const c = dot(e0, axis);
  const center: V3 = [axis[0] * c, axis[1] * c, axis[2] * c];
  const b: V3 = [e0[0] - center[0], e0[1] - center[1], e0[2] - center[2]];
  // Rodrigues: rotazione di b attorno all'asse spalla-polso.
  const k = cross(axis, b);
  const cs = Math.cos(swivel);
  const sn = Math.sin(swivel);
  const el: V3 = [center[0] + b[0] * cs + k[0] * sn, center[1] + b[1] * cs + k[1] * sn, center[2] + b[2] * cs + k[2] * sn];
  const u = norm(el);
  // Direzione omero u = Rx(a)·Ry'(f)·(0,0,-1) = (sin f, cos f·sin a, -cos f·cos a).
  const f1 = Math.asin(Math.max(-1, Math.min(1, u[0])));
  const f2 = Math.PI - f1;
  const flex = Math.abs(f1 - base.flex) <= Math.abs(f2 - base.flex) ? f1 : f2;
  const cf = Math.cos(flex);
  const abd = Math.atan2(u[1] / cf, -u[2] / cf);
  // Avambraccio nel riferimento dell'omero (prima della rotazione): (sin e·cos r, sin e·sin r, -cos e).
  const d: V3 = norm([w[0] - el[0], w[1] - el[1], w[2] - el[2]]);
  const l = rotNegY(-flex, rotX(-abd, d));
  const rot = base.elbow > 1e-3 ? Math.atan2(l[1], l[0]) : 0;
  return { abd, flex, rot, elbow: base.elbow, clamped: base.clamped };
}

/** Limiti entro cui l'apertura dei gomiti resta realizzabile (margine sui limiti di athlete.xml). */
export const SWIVEL_ROT_LIMIT = 0.85;
export const SWIVEL_ABD_MIN = -0.42;

/**
 * Massima apertura dei gomiti ≤ `swivel` che tiene rotazione dell'omero e adduzione entro i limiti
 * (bisezione: con il braccio molto in avanti l'apertura piena chiederebbe rotazioni oltre il fine corsa).
 */
export function feasibleSwivel(dx: number, dy: number, dz: number, side: 1 | -1, swivel: number): number {
  const ok = (s: number) => {
    const a = armIKSwivel(dx, dy, dz, side, s);
    return Math.abs(a.rot) <= SWIVEL_ROT_LIMIT && a.abd >= SWIVEL_ABD_MIN;
  };
  if (swivel <= 0 || ok(swivel)) return swivel;
  let lo = 0;
  let hi = swivel;
  for (let i = 0; i < 10; i++) {
    const mid = (lo + hi) / 2;
    if (ok(mid)) lo = mid;
    else hi = mid;
  }
  return lo;
}

/** Cinematica diretta del polso con rotazione dell'omero (riferimento sinistro, speculare a destra). */
export function armFK4(a: Omit<ArmAngles4, 'clamped'>, side: 1 | -1): V3 {
  const fore = rotZ(a.rot, rotNegY(a.elbow, [0, 0, -FOREARM]));
  const p = rotX(a.abd, rotNegY(a.flex, [fore[0], fore[1], fore[2] - UPPER_ARM]));
  return [p[0], side * p[1], p[2]];
}

/**
 * Flessione e deviazione del polso che mantengono la mano "verticale" (palmo sopra il polso di
 * HAND_PALM e verso la linea mediana di HAND_PALM_INWARD), dati gli angoli MISURATI del braccio.
 */
export function wristForVerticalHand(
  a: Omit<ArmAngles4, 'clamped'>,
  /** Offset desiderato del palmo nel riferimento del tronco (default: tronco eretto). */
  want: V3 = [0, -HAND_PALM_INWARD, HAND_PALM],
): { flex: number; dev: number } {
  // Offset del palmo nel riferimento della mano (sinistra).
  const oy = -HAND_PALM_INWARD;
  const oz = -HAND_PALM;
  // q = F^T·want, con F = Rx(abd)·R-y(flex)·Rz(rot)·R-y(elbow).
  const q = rotNegY(-a.elbow, rotZ(-a.rot, rotNegY(-a.flex, rotX(-a.abd, want))));
  // R-y(wf)·Rx(wd)·(0,oy,oz) = q: prima la deviazione (componente y), poi la flessione.
  // oy·cos(wd) - oz·sin(wd) = ρ·cos(wd + φ): ramo che dà wd = 0 con il braccio nel piano sagittale.
  const rho = Math.hypot(oy, oz);
  const dev = -Math.acos(Math.max(-1, Math.min(1, q[1] / rho))) - Math.atan2(oz, oy);
  const z1 = oy * Math.sin(dev) + oz * Math.cos(dev);
  const flex = Math.atan2(-q[0] / z1, q[2] / z1);
  return { flex, dev };
}

/** Cinematica diretta del polso (verifica dell'IK nei test). */
export function armFK(angles: Pick<ArmAngles, 'abd' | 'flex' | 'elbow'>, side: 1 | -1): [number, number, number] {
  const a = UPPER_ARM * Math.sin(angles.flex) + FOREARM * Math.sin(angles.flex + angles.elbow);
  const c = -UPPER_ARM * Math.cos(angles.flex) - FOREARM * Math.cos(angles.flex + angles.elbow);
  const dy = -c * Math.sin(angles.abd) * side;
  const dz = c * Math.cos(angles.abd);
  return [a, dy, dz];
}

/** Vettore del mondo espresso nel riferimento di un corpo con orientamento R (3×3 per righe): Rᵀ·v. */
export function toBodyFrame(R: ArrayLike<number>, [x, y, z]: V3): V3 {
  return [R[0] * x + R[3] * y + R[6] * z, R[1] * x + R[4] * y + R[7] * z, R[2] * x + R[5] * y + R[8] * z];
}

export function clamp(v: number, lo: number, hi: number): number {
  return v < lo ? lo : v > hi ? hi : v;
}
