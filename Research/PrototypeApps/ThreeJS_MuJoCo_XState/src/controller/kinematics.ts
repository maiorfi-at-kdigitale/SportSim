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

/** Cinematica diretta del polso (verifica dell'IK nei test). */
export function armFK(angles: Pick<ArmAngles, 'abd' | 'flex' | 'elbow'>, side: 1 | -1): [number, number, number] {
  const a = UPPER_ARM * Math.sin(angles.flex) + FOREARM * Math.sin(angles.flex + angles.elbow);
  const c = -UPPER_ARM * Math.cos(angles.flex) - FOREARM * Math.cos(angles.flex + angles.elbow);
  const dy = -c * Math.sin(angles.abd) * side;
  const dz = c * Math.cos(angles.abd);
  return [a, dy, dz];
}

export function clamp(v: number, lo: number, hi: number): number {
  return v < lo ? lo : v > hi ? hi : v;
}
