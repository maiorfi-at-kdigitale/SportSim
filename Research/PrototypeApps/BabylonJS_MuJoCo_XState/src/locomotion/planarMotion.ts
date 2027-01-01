/**
 * Moto generico di un corpo nel piano del suolo: modulo riutilizzabile, indipendente da Babylon,
 * da MuJoCo e dal palleggio.
 *
 * Convenzioni (coordinate del solver): piano XY, verticale Z, unità SI. Lo yaw è l'angolo [rad]
 * attorno a +Z, misurato da +X verso +Y; a yaw 0 il corpo guarda verso +X e la sua sinistra è +Y.
 * Le direzioni di traslazione sono angoli continui (qualsiasi valore reale, 360°) espressi in un
 * riferimento esplicito: `world` (assi del mondo) oppure `local` (assi del corpo, 0 = avanti,
 * π/2 = sinistra, π = indietro, -π/2 = destra).
 *
 * Traslazione e orientamento sono indipendenti: un'intenzione di moto chiede una velocità di
 * traslazione e, separatamente, una politica d'orientamento (`Heading`). Avanti, indietro e passi
 * laterali non obbligano a voltarsi.
 *
 * Il controllore integra un riferimento cinematico (posa, velocità, accelerazione) a passo fisso,
 * con velocità e accelerazioni limitate: arresti e cambi di direzione sono continui in velocità e la
 * rotazione segue sempre il percorso angolare breve. Chi realizza il moto (es. attuatori di un
 * solver fisico) insegue questo riferimento; la posa misurata serve solo a contenere la deriva.
 */

/** Identità di un corpo mobile (atleta, avversario, …). Tipo nominale: non confondibile con stringhe qualsiasi. */
export type BodyId = string & { readonly __brand: 'BodyId' };
export const bodyId = (name: string): BodyId => name as BodyId;

export interface PlanarVector {
  x: number;
  y: number;
}

/** Posa nel piano: posizione [m] e yaw [rad] (continuo, non riportato in (-π, π]). */
export interface PlanarPose {
  x: number;
  y: number;
  yaw: number;
}

/** Velocità lineare [m/s] e angolare [rad/s] nel riferimento mondo. */
export interface PlanarTwist {
  vx: number;
  vy: number;
  wz: number;
}

/** Accelerazione lineare [m/s²] e angolare [rad/s²] nel riferimento mondo. */
export interface PlanarAccel {
  ax: number;
  ay: number;
  alpha: number;
}

export type MotionFrame = 'local' | 'world';

export interface MotionLimits {
  /** Velocità di traslazione massima [m/s]. */
  maxSpeed: number;
  /** Accelerazione massima quando la velocità cresce o cambia direzione [m/s²]. */
  maxAcceleration: number;
  /** Decelerazione massima quando la velocità diminuisce (frenata) [m/s²]. */
  maxDeceleration: number;
  /** Velocità di rotazione massima [rad/s]. */
  maxYawRate: number;
  /** Accelerazione angolare massima [rad/s²]. */
  maxYawAcceleration: number;
}

/** Politica d'orientamento, indipendente dalla traslazione. */
export type Heading =
  /** Mantiene lo yaw corrente (frena l'eventuale rotazione in corso). */
  | { mode: 'hold' }
  /** Yaw assoluto nel mondo [rad]: si ruota lungo il percorso angolare breve. */
  /** `keep`: il busto resta così anche correndo (si corre di lato o all'indietro). */
  | { mode: 'yaw'; yaw: number; keep?: boolean }
  /** Guarda nella direzione di traslazione (se la velocità è apprezzabile; altrimenti mantiene). */
  | { mode: 'travel' }
  /** Guarda verso un punto del mondo. */
  | { mode: 'point'; point: PlanarVector }
  /** Ruota a velocità angolare costante [rad/s] (limitata da `maxYawRate`). */
  | { mode: 'rate'; rate: number };

/** Intenzione di moto per un tick. */
export type MotionIntent =
  /** Arresto continuo (frenata limitata). */
  | { kind: 'stop'; heading?: Heading }
  /**
   * Traslazione in una direzione continua `direction` [rad] del riferimento `frame`, alla velocità
   * `speed` [m/s] (limitata da `maxSpeed`). In `local` la direzione segue lo yaw del corpo.
   */
  | { kind: 'move'; direction: number; frame: MotionFrame; speed: number; heading?: Heading }
  /**
   * Raggiungi un punto del mondo e fermati: la velocità richiesta cala avvicinandosi al punto
   * (profilo di frenata compatibile con `maxDeceleration`), così l'arrivo è senza sorpasso.
   */
  | {
      kind: 'goTo';
      target: PlanarVector;
      arriveRadius?: number;
      /** Velocità di crociera massima richiesta [m/s] (facoltativa; comunque ≤ `maxSpeed`). */
      speed?: number;
      heading?: Heading;
    };

/**
 * Politica di moto associata a uno stato/postura dell'applicazione: limiti e movimenti ammessi.
 * Con `translate: false` qualsiasi intenzione diventa un arresto; con `rotate: false` lo yaw è mantenuto.
 */
export interface MotionPolicy {
  limits: MotionLimits;
  translate: boolean;
  rotate: boolean;
}

/** Applica la politica attiva a un'intenzione (senza modificarla). */
export function applyPolicy(intent: MotionIntent, policy: MotionPolicy): MotionIntent {
  const heading: Heading = policy.rotate ? (intent.heading ?? { mode: 'hold' }) : { mode: 'hold' };
  if (!policy.translate) return { kind: 'stop', heading };
  return { ...intent, heading };
}

export interface MotionOutput {
  body: BodyId;
  tick: number;
  /** Riferimento cinematico integrato in questo tick (da far inseguire agli attuatori). */
  pose: PlanarPose;
  twist: PlanarTwist;
  accel: PlanarAccel;
  /** Velocità di traslazione richiesta (dopo i limiti) nel mondo [m/s]. */
  desiredVelocity: PlanarVector;
  /** Ultima posa misurata ricevuta. */
  measured: PlanarPose;
  /** Il riferimento è stato riavvicinato alla posa misurata (inseguimento oltre la tolleranza). */
  leashed: boolean;
}

export interface BodyMotionOptions {
  /** Distanza massima ammessa tra riferimento e posa misurata [m] prima di riavvicinarlo. */
  positionLeash?: number;
  /** Scarto angolare massimo ammesso tra riferimento e yaw misurato [rad]. */
  yawLeash?: number;
}

/** Angolo riportato in (-π, π]. */
export function wrapAngle(a: number): number {
  const t = Math.PI * 2;
  let r = ((a + Math.PI) % t + t) % t - Math.PI;
  if (r === -Math.PI) r = Math.PI;
  return r;
}

/** Vettore del mondo espresso nel riferimento di un corpo con yaw `yaw`. */
export function worldToLocal(v: PlanarVector, yaw: number): PlanarVector {
  const c = Math.cos(yaw);
  const s = Math.sin(yaw);
  return { x: c * v.x + s * v.y, y: -s * v.x + c * v.y };
}

/** Vettore del riferimento di un corpo con yaw `yaw` espresso nel mondo. */
export function localToWorld(v: PlanarVector, yaw: number): PlanarVector {
  const c = Math.cos(yaw);
  const s = Math.sin(yaw);
  return { x: c * v.x - s * v.y, y: s * v.x + c * v.y };
}

/** Punto espresso nel riferimento del corpo (origine e yaw della posa) portato nel mondo. */
export function bodyPointToWorld(pose: PlanarPose, p: PlanarVector): PlanarVector {
  const w = localToWorld(p, pose.yaw);
  return { x: pose.x + w.x, y: pose.y + w.y };
}

/**
 * Tempo minimo per percorrere `distance` partendo e arrivando da fermi con velocità e accelerazione
 * limitate (profilo trapezoidale) [s]. Usato per valutare la raggiungibilità di un bersaglio.
 */
export function minTravelTime(distance: number, limits: Pick<MotionLimits, 'maxSpeed' | 'maxAcceleration' | 'maxDeceleration'>): number {
  const d = Math.max(0, distance);
  if (d === 0) return 0;
  const v = limits.maxSpeed;
  const a = limits.maxAcceleration;
  const b = limits.maxDeceleration;
  if (!(v > 0 && a > 0 && b > 0)) return Infinity;
  // Distanza per accelerare fino a v e frenare: v²/(2a) + v²/(2b).
  const dFull = (v * v) / (2 * a) + (v * v) / (2 * b);
  if (d >= dFull) return v / a + v / b + (d - dFull) / v;
  // Profilo triangolare: picco vp con vp²/(2a) + vp²/(2b) = d.
  const vp = Math.sqrt((2 * d * a * b) / (a + b));
  return vp / a + vp / b;
}

/**
 * Velocità di crociera minima [m/s] che percorre `distance` da fermo a fermo entro `time` con i limiti
 * dati (al più `maxSpeed`; `maxSpeed` se nemmeno così si arriva in tempo).
 */
export function cruiseSpeedFor(
  distance: number,
  time: number,
  limits: Pick<MotionLimits, 'maxSpeed' | 'maxAcceleration' | 'maxDeceleration'>,
): number {
  const vmax = Math.max(0, limits.maxSpeed);
  if (!(distance > 0)) return 0;
  if (!(time > 0) || minTravelTime(distance, limits) >= time) return vmax;
  let lo = 0;
  let hi = vmax;
  for (let k = 0; k < 40; k++) {
    const mid = (lo + hi) / 2;
    if (minTravelTime(distance, { ...limits, maxSpeed: mid }) > time) lo = mid;
    else hi = mid;
  }
  return hi;
}

const finite = (...xs: number[]) => xs.every(Number.isFinite);

/**
 * Stato e integratore del moto di UN corpo. Ogni corpo ha la propria istanza (nessuno stato condiviso):
 * più atleti si muovono in modo indipendente.
 */
export class BodyMotionController {
  private pose: PlanarPose;
  private twist: PlanarTwist = { vx: 0, vy: 0, wz: 0 };
  private accel: PlanarAccel = { ax: 0, ay: 0, alpha: 0 };
  private measured: PlanarPose;
  private last: MotionOutput | null = null;
  private readonly positionLeash: number;
  private readonly yawLeash: number;

  constructor(
    readonly id: BodyId,
    initial: PlanarPose,
    options: BodyMotionOptions = {},
  ) {
    this.pose = { ...initial };
    this.measured = { ...initial };
    this.positionLeash = options.positionLeash ?? 0.25;
    this.yawLeash = options.yawLeash ?? 0.5;
  }

  /** Riporta il corpo fermo nella posa data (reset esplicito). */
  reset(pose: PlanarPose): void {
    this.pose = { ...pose };
    this.measured = { ...pose };
    this.twist = { vx: 0, vy: 0, wz: 0 };
    this.accel = { ax: 0, ay: 0, alpha: 0 };
    this.last = null;
  }

  get reference(): PlanarPose {
    return { ...this.pose };
  }

  get velocity(): PlanarTwist {
    return { ...this.twist };
  }

  /** Ultima uscita calcolata (null prima del primo aggiornamento o dopo un reset). */
  get output(): MotionOutput | null {
    return this.last;
  }

  /**
   * Avanza il riferimento di un passo `dt` per il tick `tick`. Chiamate ripetute con lo stesso tick
   * (es. controllore ricalcolato dopo una transizione di stato) restituiscono il risultato già
   * calcolato: l'integrazione avviene una sola volta per tick fisso. Se non viene chiamato (pausa)
   * lo stato non cambia.
   */
  update(tick: number, measured: PlanarPose, intent: MotionIntent, limits: MotionLimits, dt: number): MotionOutput {
    if (this.last && this.last.tick === tick) return this.last;
    if (finite(measured.x, measured.y, measured.yaw)) this.measured = { ...measured };
    const p = this.pose;
    const v = this.twist;

    // --- Traslazione ----------------------------------------------------------------
    const want = this.desiredVelocity(intent, limits);
    const speedNow = Math.hypot(v.vx, v.vy);
    const speedWant = Math.hypot(want.x, want.y);
    // Frenata se il modulo diminuisce, altrimenti accelerazione (anche per i cambi di direzione).
    const aLim = speedWant < speedNow ? limits.maxDeceleration : limits.maxAcceleration;
    let dvx = want.x - v.vx;
    let dvy = want.y - v.vy;
    const dv = Math.hypot(dvx, dvy);
    const dvMax = Math.max(0, aLim) * dt;
    if (dv > dvMax && dv > 0) {
      dvx *= dvMax / dv;
      dvy *= dvMax / dv;
    }
    const vx = v.vx + dvx;
    const vy = v.vy + dvy;

    // --- Orientamento ---------------------------------------------------------------
    const heading = intent.heading ?? { mode: 'hold' };
    const wWant = this.desiredYawRate(heading, { x: vx, y: vy }, limits, dt);
    const dwMax = Math.max(0, limits.maxYawAcceleration) * dt;
    const dw = Math.max(-dwMax, Math.min(dwMax, wWant - v.wz));
    const wz = v.wz + dw;

    // Integrazione semi-implicita (velocità nuova, poi posizione).
    const next: PlanarPose = { x: p.x + vx * dt, y: p.y + vy * dt, yaw: p.yaw + wz * dt };
    let leashed = false;
    // Contenimento: se il corpo reale non segue (ostacolo, saturazione) il riferimento non fugge.
    const ex = next.x - this.measured.x;
    const ey = next.y - this.measured.y;
    const e = Math.hypot(ex, ey);
    if (e > this.positionLeash) {
      next.x = this.measured.x + (ex * this.positionLeash) / e;
      next.y = this.measured.y + (ey * this.positionLeash) / e;
      leashed = true;
    }
    const eyaw = next.yaw - this.measured.yaw;
    if (Math.abs(eyaw) > this.yawLeash) {
      next.yaw = this.measured.yaw + Math.sign(eyaw) * this.yawLeash;
      leashed = true;
    }
    if (!finite(next.x, next.y, next.yaw, vx, vy, wz)) {
      // Ingresso non valido: si resta fermi nella posa corrente (nessun NaN propagato).
      this.twist = { vx: 0, vy: 0, wz: 0 };
      this.accel = { ax: 0, ay: 0, alpha: 0 };
    } else {
      this.accel = { ax: dvx / dt, ay: dvy / dt, alpha: dw / dt };
      this.twist = { vx, vy, wz };
      this.pose = next;
    }
    this.last = {
      body: this.id,
      tick,
      pose: { ...this.pose },
      twist: { ...this.twist },
      accel: { ...this.accel },
      desiredVelocity: finite(want.x, want.y) ? want : { x: 0, y: 0 },
      measured: { ...this.measured },
      leashed,
    };
    return this.last;
  }

  private desiredVelocity(intent: MotionIntent, limits: MotionLimits): PlanarVector {
    const vmax = Math.max(0, limits.maxSpeed);
    switch (intent.kind) {
      case 'stop':
        return { x: 0, y: 0 };
      case 'move': {
        if (!finite(intent.direction, intent.speed)) return { x: 0, y: 0 };
        const angle = intent.direction + (intent.frame === 'local' ? this.pose.yaw : 0);
        const s = Math.min(vmax, Math.max(0, intent.speed));
        return { x: s * Math.cos(angle), y: s * Math.sin(angle) };
      }
      case 'goTo': {
        const t = intent.target;
        if (!finite(t.x, t.y)) return { x: 0, y: 0 };
        const dx = t.x - this.pose.x;
        const dy = t.y - this.pose.y;
        const dist = Math.hypot(dx, dy);
        const r = Math.max(0, intent.arriveRadius ?? 0.005);
        if (dist <= r) return { x: 0, y: 0 };
        // Velocità che consente di fermarsi sul punto con la decelerazione massima.
        const cruise = intent.speed !== undefined && Number.isFinite(intent.speed) ? Math.max(0, intent.speed) : Infinity;
        const s = Math.min(vmax, cruise, Math.sqrt(2 * Math.max(0, limits.maxDeceleration) * (dist - r)));
        return { x: (s * dx) / dist, y: (s * dy) / dist };
      }
    }
  }

  private desiredYawRate(h: Heading, v: PlanarVector, limits: MotionLimits, dt: number): number {
    const wmax = Math.max(0, limits.maxYawRate);
    if (h.mode === 'rate') return finite(h.rate) ? Math.max(-wmax, Math.min(wmax, h.rate)) : 0;
    let goal: number | null = null;
    if (h.mode === 'yaw' && finite(h.yaw)) goal = h.yaw;
    else if (h.mode === 'travel' && Math.hypot(v.x, v.y) > 0.05) goal = Math.atan2(v.y, v.x);
    else if (h.mode === 'point' && finite(h.point.x, h.point.y)) {
      const dx = h.point.x - this.pose.x;
      const dy = h.point.y - this.pose.y;
      if (Math.hypot(dx, dy) > 1e-3) goal = Math.atan2(dy, dx);
    }
    if (goal === null) return 0; // mantieni: frena la rotazione
    // Percorso angolare breve, con profilo di frenata compatibile con l'accelerazione angolare.
    const err = wrapAngle(goal - this.pose.yaw);
    const mag = Math.min(wmax, Math.sqrt(2 * Math.max(0, limits.maxYawAcceleration) * Math.abs(err)), Math.abs(err) / dt);
    return Math.sign(err) * mag;
  }
}

/**
 * Insieme dei corpi mobili di una scena: un controllore per identità, nessun singleton.
 */
export class BodyMotionSystem {
  private readonly bodies = new Map<BodyId, BodyMotionController>();

  add(id: BodyId, initial: PlanarPose, options?: BodyMotionOptions): BodyMotionController {
    if (this.bodies.has(id)) throw new Error(`Corpo "${id}" già registrato`);
    const c = new BodyMotionController(id, initial, options);
    this.bodies.set(id, c);
    return c;
  }

  get(id: BodyId): BodyMotionController {
    const c = this.bodies.get(id);
    if (!c) throw new Error(`Corpo "${id}" non registrato`);
    return c;
  }

  has(id: BodyId): boolean {
    return this.bodies.has(id);
  }

  remove(id: BodyId): void {
    this.bodies.delete(id);
  }

  ids(): BodyId[] {
    return [...this.bodies.keys()];
  }
}
