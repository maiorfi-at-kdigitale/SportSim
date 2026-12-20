import type { Vec3 } from '../physics/engine';
import {
  cruiseSpeedFor,
  localToWorld,
  minTravelTime,
  type MotionIntent,
  type MotionLimits,
  type PlanarPose,
  type PlanarVector,
} from '../locomotion/planarMotion';

/**
 * Esito dell'inseguimento:
 * - `tracking`: punto di ricezione previsto e raggiungibile in tempo;
 * - `unreachable`: previsto ma non raggiungibile entro i limiti (si insegue comunque al meglio, senza
 *   prese a distanza: la palla verrà persa e recuperata);
 * - `noPrediction`: nessuna radice futura valida (palla già sotto la quota di ricezione o dati non
 *   finiti): l'atleta si ferma.
 */
export type InterceptStatus = 'tracking' | 'unreachable' | 'noPrediction';

export interface InterceptInput {
  ballPosition: Vec3;
  ballVelocity: Vec3;
  /** Quota del centro pallone a cui le mani lo ricevono [m]. */
  catchHeight: number;
  gravity: number;
  /** Posa corrente del corpo (riferimento di locomozione). */
  pose: PlanarPose;
  /** Offset ideale di ricezione nel riferimento del corpo (bacino → punto sotto il pallone) [m]. */
  idealOffset: PlanarVector;
  limits: MotionLimits;
  arriveRadius: number;
}

export interface InterceptPlan {
  status: InterceptStatus;
  /** Tempo previsto alla quota di ricezione [s] (Infinity se non previsto). */
  timeToCatch: number;
  /** Punto orizzontale previsto del pallone alla quota di ricezione (mondo). */
  catchPoint: PlanarVector | null;
  /** Posizione del bacino che porta il punto ideale sotto il pallone (mondo). */
  bodyTarget: PlanarVector | null;
  /** Distanza residua dal bersaglio [m]. */
  distance: number;
  /** Tempo minimo per raggiungere il bersaglio da fermi con i limiti correnti [s]. */
  travelTime: number;
  intent: MotionIntent;
}

/** Frazione del tempo all'impatto entro cui l'inseguimento chiede di arrivare (margine). */
export const INTERCEPT_TIME_MARGIN = 0.7;

/**
 * Tempo futuro [s] a cui il centro del pallone, in volo balistico, scende alla quota `zc` (radice
 * discendente). Infinity se non esiste una radice futura valida.
 */
export function descendingRootTime(z: number, vz: number, zc: number, g: number): number {
  if (![z, vz, zc, g].every(Number.isFinite) || g <= 0) return Infinity;
  const disc = vz * vz + 2 * g * (z - zc);
  if (disc < 0) return Infinity;
  const t = (vz + Math.sqrt(disc)) / g;
  return t >= 0 ? t : Infinity;
}

/**
 * Controllore applicativo d'intercettazione: prevede il punto del pallone alla quota di ricezione,
 * gli sottrae l'offset ideale (portato nel mondo con lo yaw corrente) e chiede al modulo di moto di
 * portarvi il bacino, rallentando in prossimità (`goTo`). L'orientamento è mantenuto: ci si sposta
 * avanti, indietro o di lato senza voltarsi. Funzione pura, nessuno stato.
 */
export function planIntercept(inp: InterceptInput): InterceptPlan {
  const stop: MotionIntent = { kind: 'stop', heading: { mode: 'hold' } };
  const p = inp.ballPosition;
  const v = inp.ballVelocity;
  const t = descendingRootTime(p.z, v.z, inp.catchHeight, inp.gravity);
  const finite = [p.x, p.y, v.x, v.y, inp.pose.x, inp.pose.y, inp.pose.yaw].every(Number.isFinite);
  if (!finite || !Number.isFinite(t)) {
    return { status: 'noPrediction', timeToCatch: Infinity, catchPoint: null, bodyTarget: null, distance: 0, travelTime: 0, intent: stop };
  }
  const catchPoint = { x: p.x + v.x * t, y: p.y + v.y * t };
  const off = localToWorld(inp.idealOffset, inp.pose.yaw);
  const bodyTarget = { x: catchPoint.x - off.x, y: catchPoint.y - off.y };
  const distance = Math.hypot(bodyTarget.x - inp.pose.x, bodyTarget.y - inp.pose.y);
  const travelTime = minTravelTime(Math.max(0, distance - inp.arriveRadius), inp.limits);
  // Velocità richiesta: la crociera minima che arriva con margine (entro il 70% del tempo disponibile).
  // È questa a scegliere l'andatura: i piccoli spostamenti si camminano, il pallone lontano si corre.
  const speed = cruiseSpeedFor(Math.max(0, distance - inp.arriveRadius), INTERCEPT_TIME_MARGIN * t, inp.limits);
  return {
    status: travelTime <= t ? 'tracking' : 'unreachable',
    timeToCatch: t,
    catchPoint,
    bodyTarget,
    distance,
    travelTime,
    intent: { kind: 'goTo', target: bodyTarget, arriveRadius: inp.arriveRadius, speed, heading: { mode: 'hold' } },
  };
}
