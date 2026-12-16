import type { ArmIntentSolver, ArmPose, ArmReference, GazeSolver, GazeReference } from '../controller/controller';
import { HAND_PALM, HAND_PALM_INWARD } from '../controller/kinematics';
import type { Vec3 } from '../physics/engine';
import type { BodyIK, IKSolution } from './bodyIK';

const SIDES = ['sx', 'dx'] as const;
/** Componenti di `ArmPose` e prefisso del giunto corrispondente (il suffisso è il lato). */
const ARM_JOINTS = [
  ['abd', 'spalla_abd'],
  ['flex', 'spalla_flex'],
  ['rot', 'spalla_rot'],
  ['elbow', 'gomito'],
  ['wristFlex', 'polso_flex'],
  ['wristDev', 'polso_dev'],
] as const;

/**
 * Sguardo come volontà: l'asse +X della testa (la direzione della visiera) punta verso un punto del
 * mondo. Si muove solo il collo; la schiena resta alla postura della corsa e della ricezione.
 * Se il punto richiede un'estensione oltre il limite del collo, il risultato lo dichiara
 * (`limiteArticolare`) e il collo si ferma al limite.
 */
export class BodyIKGaze implements GazeSolver {
  last: IKSolution | null = null;

  constructor(private readonly ik: BodyIK) {}

  gaze(tick: number, eye: Vec3, target: Vec3, targetVelocity?: Vec3): GazeReference {
    const sol = this.ik.solve({
      tick,
      joints: ['collo'],
      intents: [
        {
          node: 'testa',
          axis: {
            local: { x: 1, y: 0, z: 0 },
            toward: { x: target.x - eye.x, y: target.y - eye.y, z: target.z - eye.z },
            towardRate: targetVelocity,
            weight: 1,
          },
        },
      ],
    });
    this.last = sol;
    const r = sol.joints.collo_flex;
    return { q: r.q, qd: r.qd, feasible: sol.feasible };
  }
}

/**
 * Braccia del palleggio espresse come volontà per la cinematica inversa generica (sperimentale:
 * vedi `ik.armSolver` in configurazione e README):
 * - palmo nel punto richiesto, con la velocità verticale richiesta (feedforward);
 * - accelerazione verticale dei palmi e reazione del pallone in presa in feedforward di coppia
 *   (dinamica inversa del modello), così le braccia non restano indietro sotto carico;
 * - mano «verticale»: il palmo sta sopra il polso e verso la linea mediana (asse polso→palmo);
 * - gomiti aperti come postura preferita (ramo della soluzione e spazio nullo);
 * - distanza minima dagli altri segmenti (incluse l'altra mano e la testa).
 * Si muovono solo i giunti delle braccia: schiena e collo restano alla corsa e alla postura.
 */
export class BodyIKArmSolver implements ArmIntentSolver {
  /** Ultima soluzione completa (diagnostica: realizzabilità, distanza minima, limiti). */
  last: IKSolution | null = null;
  /**
   * Forza che le mani esercitano sul pallone in presa (misurata dal solver al passo precedente) [N].
   * Le mani ne subiscono la reazione: gli attuatori la compensano in feedforward.
   */
  gripLoad: Vec3 = { x: 0, y: 0, z: 0 };
  /** Yaw corrente del corpo [rad]: la linea mediana verso cui puntano le mani ruota con il corpo. */
  bodyYaw = 0;

  constructor(
    private readonly ik: BodyIK,
    private readonly opts: { clearance: number; preferredArm: ArmPose },
  ) {}

  solve(
    tick: number,
    palms: [Vec3, Vec3],
    palmVz: number,
    palmAz: number,
    palmVxy: { x: number; y: number } = { x: 0, y: 0 },
  ): [ArmReference, ArmReference] {
    const velocity = { x: palmVxy.x, y: palmVxy.y, z: palmVz };
    const acceleration = { x: 0, y: 0, z: palmAz };
    // Reazione del pallone sulle mani: metà per palmo, verso opposto alla forza sul pallone.
    const half = { x: -this.gripLoad.x / 2, y: -this.gripLoad.y / 2, z: -this.gripLoad.z / 2 };
    const posture: Record<string, number> = {};
    for (const side of SIDES) for (const [k, n] of ARM_JOINTS) posture[`${n}_${side}`] = this.opts.preferredArm[k];
    const sol = this.ik.solve({
      tick,
      joints: ['braccio_sx', 'braccio_dx'],
      clearance: this.opts.clearance,
      posture,
      feedforward: 'dynamics',
      loads: SIDES.map((side) => ({ node: `palmo_${side}`, force: half })),
      intents: SIDES.map((side, i) => {
        return {
          node: `palmo_${side}`,
          position: palms[i],
          velocity,
          acceleration,
          // Asse polso→palmo della mano (riferimento locale) verso l'alto e la linea mediana nel mondo.
          axis: handAxis(side, this.bodyYaw),
        };
      }),
    });
    // Mano verticale rispetto al braccio MISURATO: solo i polsi sono liberi, spalla e gomito restano
    // dove sono davvero (in ritardo sotto carico), così la mano non si inclina quando il braccio cede.
    const wrists = this.ik.solve({
      tick,
      joints: SIDES.flatMap((side) => [`polso_flex_${side}`, `polso_dev_${side}`]),
      clearance: this.opts.clearance,
      intents: SIDES.map((side) => ({ node: `mano_${side}`, id: `mano_${side}`, axis: handAxis(side, this.bodyYaw, 1) })),
    });
    for (const side of SIDES) for (const n of ['polso_flex', 'polso_dev']) sol.joints[`${n}_${side}`] = wrists.joints[`${n}_${side}`];
    this.last = sol;
    return [toArm(sol, 'sx'), toArm(sol, 'dx')];
  }
}

/**
 * Asse polso→palmo della mano (riferimento locale) verso l'alto e la linea mediana nel mondo; la linea
 * mediana segue lo yaw del corpo (asse laterale = (-sin yaw, cos yaw)).
 */
function handAxis(side: 'sx' | 'dx', yaw: number, weight?: number) {
  const inward = side === 'sx' ? -1 : 1;
  return {
    local: { x: 0, y: inward * HAND_PALM_INWARD, z: -HAND_PALM },
    toward: { x: -Math.sin(yaw) * inward * HAND_PALM_INWARD, y: Math.cos(yaw) * inward * HAND_PALM_INWARD, z: HAND_PALM },
    weight,
  };
}

function toArm(sol: IKSolution, side: 'sx' | 'dx'): ArmReference {
  const q = {} as ArmPose;
  const qd = {} as ArmPose;
  const bias = {} as ArmPose;
  for (const [k, n] of ARM_JOINTS) {
    const r = sol.joints[`${n}_${side}`];
    q[k] = r.q;
    qd[k] = r.qd;
    bias[k] = r.ctrlBias;
  }
  return { q, qd, bias };
}
