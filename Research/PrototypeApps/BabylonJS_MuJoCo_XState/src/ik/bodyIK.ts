import type { DoubleBuffer, MjData, MjModel } from '@mujoco/mujoco';
import type { PhysicsEngine, Vec3 } from '../physics/engine';
import { BufferView, FieldViews } from '../physics/views';

/**
 * Cinematica inversa generica del corpo dell'atleta, calcolata con il modello MuJoCo stesso.
 *
 * Il codice applicativo esprime una «volontà» su un nodo (sito o corpo): posizione, velocità
 * o accelerazione nel mondo, e facoltativamente l'orientamento di un suo asse. Il solutore la
 * traduce in riferimenti articolari (q*, q̇*, q̈*) e quindi in comandi per gli attuatori PD.
 *
 * Il solutore NON scrive mai lo stato del solver fisico (`qpos`/`qvel` della simulazione): lavora
 * su una copia (`MjData` di lavoro) e produce solo `ctrl`. Gravità, contatti, urti, reazioni
 * vincolari e limiti di forza restano quindi interamente a carico di MuJoCo: se la richiesta non è
 * fisicamente realizzabile il corpo semplicemente non ci arriva, e il risultato lo dichiara.
 *
 * Nel calcolo dei riferimenti il solutore rispetta in anticipo i vincoli noti:
 * - limiti articolari del modello (con margine);
 * - distanza minima tra i segmenti del corpo che nel modello collidono (niente pose compenetranti);
 * - velocità articolari massime.
 */

/** Gruppi di giunti utilizzabili in `IKRequest.joints` (oltre ai nomi dei singoli giunti). */
export const JOINT_GROUPS: Record<string, readonly string[]> = {
  /** Root del bacino (stabilizzazione assistita): esclusi dai giunti liberi di default dell'IK. */
  bacino: ['root_x', 'root_y', 'root_z', 'root_yaw'],
  /** Adduzione orizzontale delle braccia, usata solo dal piano del bagher (IK analitica): esclusa di default. */
  spalle: ['spalla_add_sx', 'spalla_add_dx'],
  schiena: ['lombare_flex', 'lombare_lat'],
  collo: ['collo_flex'],
  braccio_sx: ['spalla_abd_sx', 'spalla_flex_sx', 'spalla_rot_sx', 'gomito_sx', 'polso_flex_sx', 'polso_dev_sx'],
  braccio_dx: ['spalla_abd_dx', 'spalla_flex_dx', 'spalla_rot_dx', 'gomito_dx', 'polso_flex_dx', 'polso_dev_dx'],
  gamba_sx: ['anca_flex_sx', 'anca_abd_sx', 'anca_rot_sx', 'ginocchio_sx', 'caviglia_flex_sx', 'caviglia_inv_sx'],
  gamba_dx: ['anca_flex_dx', 'anca_abd_dx', 'anca_rot_dx', 'ginocchio_dx', 'caviglia_flex_dx', 'caviglia_inv_dx'],
};

/** Volontà di moto per un nodo del corpo. Almeno uno tra position, velocity, acceleration, axis. */
export interface MotionIntent {
  /** Nome di un sito o di un corpo del modello (prima si cerca il sito). */
  node: string;
  /** Punto nel riferimento locale del corpo (solo per i corpi; default origine). */
  point?: Vec3;
  /** Posizione desiderata nel mondo [m]. */
  position?: Vec3;
  /**
   * Velocità desiderata nel mondo [m/s]. Con `position` è il feedforward della traiettoria;
   * senza `position` il solutore integra la posizione di riferimento a ogni tick.
   */
  velocity?: Vec3;
  /**
   * Accelerazione desiderata nel mondo [m/s²]. Senza `position`/`velocity` il solutore integra
   * velocità e posizione di riferimento a ogni tick, partendo dallo stato misurato.
   */
  acceleration?: Vec3;
  /**
   * Allinea l'asse `local` del nodo alla direzione `toward` del mondo (es. sguardo, mano verticale).
   * `towardRate` è la derivata nel tempo di `toward` (bersaglio in movimento): diventa il feedforward
   * di velocità angolare ω = toward × towardRate / |toward|².
   */
  axis?: { local: Vec3; toward: Vec3; towardRate?: Vec3; weight?: number };
  /** Peso relativo della volontà (default 1). Più alto = più prioritaria nel compromesso. */
  weight?: number;
  /** Errore di posizione residuo accettato per dichiarare la volontà realizzabile [m] (default 0,01). */
  tolerance?: number;
  /** Identificatore stabile del riferimento integrato (default: `node`). */
  id?: string;
}

export interface IKRequest {
  /** Tick simulato corrente: gli integratori avanzano una sola volta per tick. */
  tick: number;
  intents: MotionIntent[];
  /**
   * Giunti che il solutore può muovere (nomi o gruppi di `JOINT_GROUPS`). Default: tutti i giunti
   * attuati sulle catene cinematiche dei nodi richiesti, escluso il root assistito del bacino (`bacino`).
   * Gli altri giunti restano al valore misurato e non ricevono comandi.
   */
  joints?: readonly string[];
  /**
   * Postura preferita per i gradi di libertà ridondanti (nome giunto -> angolo; default: posa misurata).
   * È anche il punto di partenza della soluzione a freddo: sceglie il ramo (es. gomiti aperti).
   */
  posture?: Record<string, number>;
  /** Peso della postura preferita (default 0,02). */
  postureWeight?: number;
  /**
   * Feedforward di coppia aggiunto al comando: 'none' (default), 'gravity' (compensazione della
   * gravità) o 'dynamics' (dinamica inversa completa con q̈*). Calcolato con mj_rne sul modello.
   */
  feedforward?: 'none' | 'gravity' | 'dynamics';
  /**
   * Carichi esterni noti che agiscono SUL corpo in un nodo (forza nel mondo [N], es. la reazione di
   * un oggetto tenuto in mano, misurata dal solver). Con feedforward attivo gli attuatori li
   * compensano: τ -= Jᵀ·f. Non sono forze applicate alla simulazione.
   */
  loads?: { node: string; force: Vec3 }[];
  /** Distanza minima tra segmenti del corpo da mantenere [m] (default 0,01). */
  clearance?: number;
}

export type IntentIssue = 'fuoriPortata' | 'limiteArticolare' | 'contatto' | 'saturazione';

export interface IntentResult {
  node: string;
  /** Posizione e velocità di riferimento effettivamente inseguite (dopo l'integrazione). */
  targetPosition: Vec3 | null;
  targetVelocity: Vec3 | null;
  /** Posizione raggiunta dalla soluzione cinematica (non dal corpo fisico) [m]. */
  solvedPosition: Vec3;
  positionError: number;
  /** Errore angolare residuo dell'asse [rad]. */
  axisError: number;
  feasible: boolean;
  issues: IntentIssue[];
}

export interface JointReference {
  q: number;
  qd: number;
  qdd: number;
  /** Coppia di feedforward [N·m o N]. */
  tau: number;
  /** La stessa coppia come scostamento del riferimento dell'attuatore PD: τ/kp [rad o m]. */
  ctrlBias: number;
}

export interface IKSolution {
  /** Riferimenti per giunto mosso dal solutore. */
  joints: Record<string, JointReference>;
  /** Comandi per gli attuatori: ctrl = q* + (kv/kp)·q̇* + τ/kp. */
  jointTargets: Record<string, number>;
  intents: IntentResult[];
  /** Tutte le volontà sono realizzabili (cinematicamente, entro limiti e distanze minime). */
  feasible: boolean;
  /** Giunti fermati al limite articolare. */
  limitedJoints: string[];
  /** Distanza minima tra segmenti del corpo nella soluzione [m] (Infinity se nessuna coppia vicina). */
  minClearance: number;
  /** Coppia di segmenti più vicina nella soluzione. */
  closestPair: [string, string] | null;
  /** Attuatori il cui comando supererebbe la forza massima con lo stato misurato. */
  saturatedActuators: string[];
  iterations: number;
}

interface Dof {
  joint: string;
  jointId: number;
  qadr: number;
  dadr: number;
  lo: number;
  hi: number;
  actuator: string | null;
  kp: number;
  ffRatio: number;
  fmin: number;
  fmax: number;
}

interface GeomPair {
  g1: number;
  g2: number;
  b1: number;
  b2: number;
}

interface Row {
  j: Float64Array;
  e: number;
  w: number;
}

interface IntegratorState {
  tick: number;
  p: Vec3;
  v: Vec3;
}

const LIMIT_MARGIN = 0.02;
const MAX_JOINT_SPEED = 25;
const DAMPING = 1e-5;
/** Peso delle distanze minime: di fatto vincoli rigidi rispetto alle volontà (peso ~1). */
const COLLISION_WEIGHT = 1e4;
const STEP_LIMIT = 0.15;
/** Massima variazione di un giunto in una iterazione [rad o m]. */
const JOINT_STEP_LIMIT = 0.15;

const v3 = (x = 0, y = 0, z = 0): Vec3 => ({ x, y, z });
const sub = (a: Vec3, b: Vec3): Vec3 => v3(a.x - b.x, a.y - b.y, a.z - b.z);
const len = (a: Vec3) => Math.hypot(a.x, a.y, a.z);
const unit = (a: Vec3): Vec3 => {
  const n = len(a) || 1;
  return v3(a.x / n, a.y / n, a.z / n);
};
const cross = (a: Vec3, b: Vec3): Vec3 => v3(a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x);

export class BodyIK {
  private readonly m: MjModel;
  private readonly s: MjData;
  private readonly jacp: DoubleBuffer;
  private readonly jacr: DoubleBuffer;
  private readonly fromto: DoubleBuffer;
  private readonly rneOut: DoubleBuffer;
  /** Viste in cache su dati di lavoro e buffer (evitano una vista embind nuova a ogni accesso). */
  private readonly sv: FieldViews;
  private readonly jacpV: BufferView;
  private readonly jacrV: BufferView;
  private readonly fromtoV: BufferView;
  private readonly rneOutV: BufferView;
  private readonly dofs = new Map<string, Dof>();
  private readonly pairs: GeomPair[] = [];
  private readonly geomNames: string[] = [];
  /** Raggi delle sfere che racchiudono le geometrie (costanti del modello, copiati una volta). */
  private readonly rbound: Float64Array;
  /** Dimensioni del modello lette una volta (le proprietà dei binding passano per WASM a ogni accesso). */
  private readonly nv: number;
  private readonly dt: number;
  private readonly integrators = new Map<string, IntegratorState>();
  /** movesBody[jointId][body] = il giunto muove il corpo (precalcolato dall'albero cinematico). */
  private readonly movesBody: Uint8Array[] = [];
  /** Coppie rilevanti per l'ultimo insieme di giunti liberi (cache). */
  private pairCache: { key: string; pairs: GeomPair[] } = { key: '', pairs: [] };
  /** Ultima soluzione per giunto (partenza «a caldo» del tick successivo). */
  private readonly warm = new Map<string, { tick: number; q: number }>();
  private disposed = false;
  /** Nodi già risolti per nome (gli identificatori del modello compilato non cambiano). */
  private readonly nodeCache = new Map<string, { site: number; body: number }>();

  /** Corpi dell'atleta servito (sottoalbero del suo bacino): giunti, coppie e nodi sono solo suoi. */
  private readonly ownBodies: Uint8Array;

  /**
   * @param prefix prefisso dei nomi dell'atleta nel modello di squadra (`''` = atleta senza prefisso,
   *   l'unico del modello singolo). Giunti, attuatori e nodi sono esposti con il nome senza prefisso.
   */
  constructor(
    private readonly engine: PhysicsEngine,
    readonly prefix = '',
  ) {
    const mj = engine.mj;
    const m = (this.m = engine.model);
    this.s = new mj.MjData(m);
    this.jacp = new mj.DoubleBuffer(3 * m.nv);
    this.jacr = new mj.DoubleBuffer(3 * m.nv);
    this.fromto = new mj.DoubleBuffer(6);
    this.rneOut = new mj.DoubleBuffer(m.nv);
    this.sv = new FieldViews(this.s);
    this.jacpV = new BufferView(this.jacp);
    this.jacrV = new BufferView(this.jacr);
    this.fromtoV = new BufferView(this.fromto);
    this.rneOutV = new BufferView(this.rneOut);
    const o = mj.mjtObj;
    const trn = m.actuator_trnid as Int32Array;
    const trnType = m.actuator_trntype as Int32Array;
    const gain = m.actuator_gainprm as Float64Array;
    const bias = m.actuator_biasprm as Float64Array;
    const frange = m.actuator_forcerange as Float64Array;
    const gstride = gain.length / Math.max(m.nu, 1);
    const actOf = new Map<number, number>();
    for (let a = 0; a < m.nu; a++) if (trnType[a] === mj.mjtTrn.mjTRN_JOINT.value) actOf.set(trn[a * 2], a);
    const range = m.jnt_range as Float64Array;
    const type = m.jnt_type as Int32Array;
    const parent0 = m.body_parentid as Int32Array;
    const rootBody = engine.bodyId(`${prefix}bacino`);
    this.ownBodies = new Uint8Array(m.nbody);
    for (let b = 1; b < m.nbody; b++) for (let a = b; a > 0; a = parent0[a]) if (a === rootBody) this.ownBodies[b] = 1;
    const jbody = m.jnt_bodyid as Int32Array;
    const strip = (n: string) => (n.startsWith(prefix) ? n.slice(prefix.length) : n);
    for (let j = 0; j < m.njnt; j++) {
      // Solo cerniere e guide: il giunto libero del pallone non appartiene al corpo.
      if (type[j] !== mj.mjtJoint.mjJNT_HINGE.value && type[j] !== mj.mjtJoint.mjJNT_SLIDE.value) continue;
      // Solo i giunti dell'atleta servito (nel modello di squadra ci sono anche quelli degli altri).
      if (!this.ownBodies[jbody[j]]) continue;
      const name = strip(mj.mj_id2name(m, o.mjOBJ_JOINT.value, j));
      const a = actOf.get(j);
      const kp = a === undefined ? 0 : gain[a * gstride];
      this.dofs.set(name, {
        joint: name,
        jointId: j,
        qadr: m.jnt_qposadr[j],
        dadr: m.jnt_dofadr[j],
        lo: range[j * 2],
        hi: range[j * 2 + 1],
        actuator: a === undefined ? null : strip(mj.mj_id2name(m, o.mjOBJ_ACTUATOR.value, a)),
        kp,
        ffRatio: a === undefined || kp <= 0 ? 0 : -bias[a * gstride + 2] / kp,
        fmin: a === undefined ? 0 : frange[a * 2],
        fmax: a === undefined ? 0 : frange[a * 2 + 1],
      });
    }
    const parent = m.body_parentid as Int32Array;
    const jb = m.jnt_bodyid as Int32Array;
    for (let j = 0; j < m.njnt; j++) {
      const row = new Uint8Array(m.nbody);
      for (let b = 1; b < m.nbody; b++) for (let a = b; a > 0; a = parent[a]) if (a === jb[j]) row[b] = 1;
      this.movesBody.push(row);
    }
    this.rbound = Float64Array.from(m.geom_rbound as Float64Array);
    this.nv = m.nv;
    this.dt = m.opt.timestep;
    for (let g = 0; g < m.ngeom; g++) this.geomNames.push(mj.mj_id2name(m, o.mjOBJ_GEOM.value, g) ?? `geom${g}`);
    this.collectPairs();
  }

  /**
   * Coppie di segmenti del corpo che il modello fa collidere (stessi filtri del solver: contype/
   * conaffinity, padre-figlio, esclusioni esplicite). Pallone, palloni a terra e pavimento non sono inclusi:
   * il contatto con loro è voluto (presa, appoggio) ed è gestito dal solver fisico.
   */
  private collectPairs(): void {
    const m = this.m;
    const gb = m.geom_bodyid as Int32Array;
    const ct = m.geom_contype as Int32Array;
    const ca = m.geom_conaffinity as Int32Array;
    const parent = m.body_parentid as Int32Array;
    const excl = new Set<number>();
    const sig = m.exclude_signature as Int32Array;
    for (let i = 0; i < m.nexclude; i++) excl.add(sig[i]);
    const ball = this.engine.ballBodyId;
    // Solo segmenti dell'atleta servito: i contatti con gli altri atleti sono gestiti dal solver fisico.
    const notBody = (b: number) => b === 0 || b === ball || this.engine.isGroundBallBody(b) || !this.ownBodies[b];
    for (let a = 0; a < m.ngeom; a++) {
      for (let b = a + 1; b < m.ngeom; b++) {
        const A = gb[a];
        const B = gb[b];
        if (notBody(A) || notBody(B) || A === B) continue;
        if (!((ct[a] & ca[b]) || (ct[b] & ca[a]))) continue;
        if (parent[A] === B || parent[B] === A) continue;
        const lo = Math.min(A, B);
        const hi = Math.max(A, B);
        if (excl.has((lo << 16) + hi)) continue;
        this.pairs.push({ g1: a, g2: b, b1: A, b2: B });
      }
    }
  }

  /** Coppie di geometrie sorvegliate (per test e diagnostica). */
  get monitoredPairs(): [string, string][] {
    return this.pairs.map((p) => [this.geomNames[p.g1], this.geomNames[p.g2]]);
  }

  /** Dimentica integratori e partenze a caldo (da chiamare al reset della simulazione). */
  reset(): void {
    this.integrators.clear();
    this.warm.clear();
  }

  /** Risolve le volontà rispetto allo stato misurato attuale del solver. */
  solve(req: IKRequest): IKSolution {
    if (this.disposed) throw new Error('BodyIK eliminato');
    const mj = this.engine.mj;
    const m = this.m;
    const s = this.s;
    const dt = this.dt;
    const nv = this.nv;
    const measuredQ = Float64Array.from(this.engine.dv.f64('qpos'));
    const measuredV = Float64Array.from(this.engine.dv.f64('qvel'));
    this.sv.f64('qpos').set(measuredQ);
    this.sv.f64('qvel').set(measuredV);
    mj.mj_kinematics(m, s);

    const nodes = req.intents.map((it) => this.resolveNode(it.node));
    const free = this.freeDofs(req, nodes.map((n) => n.body));
    const n = free.length;
    const clearance = req.clearance ?? 0.01;

    // --- Riferimenti nel mondo: posizione/velocità/accelerazione, integrati se necessario -------
    const refs = req.intents.map((it, i) => this.reference(it, req.tick, nodes[i], dt));

    // --- Posizione: minimi quadrati smorzati iterati, con limiti e distanze minime --------------
    const q = new Float64Array(n);
    let warmStart = n > 0;
    free.forEach((d, k) => {
      const w = this.warm.get(d.joint);
      const hot = !!w && req.tick - w.tick <= 1 && req.tick >= w.tick;
      warmStart &&= hot;
      // A freddo si parte dalla postura preferita (sceglie il ramo della soluzione), se indicata.
      q[k] = hot ? w.q : (req.posture?.[d.joint] ?? measuredQ[d.qadr]);
    });
    // A caldo bastano poche iterazioni (il bersaglio si sposta poco tra due tick).
    const maxIter = warmStart ? 10 : 60;
    // Postura preferita (default: quella misurata = minimo movimento), inseguita solo nello spazio
    // nullo delle volontà: risolve la ridondanza senza lasciare errore residuo sul compito.
    const posture = Float64Array.from(free, (d) => req.posture?.[d.joint] ?? measuredQ[d.qadr]);
    const postureGain = req.postureWeight ?? 0.2;
    const zero = new Float64Array(n);
    const limited = new Set<number>();
    let iterations = 0;
    let anyContactRow = false;
    // Cinematica e distanze dipendono solo da `q`: si ricalcolano solo quando `q` è cambiato davvero
    // (nel caso tipico, a caldo, la prima soluzione è già valida e i controlli finali la riusano).
    let posed: Float64Array | null = null;
    let contacts: Row[] | null = null;
    const pose = () => {
      if (posed && posed.every((x, k) => x === q[k])) return;
      posed = Float64Array.from(q);
      contacts = null;
      this.setFree(free, q);
      mj.mj_kinematics(m, s);
      mj.mj_comPos(m, s);
    };
    const contactsAtPose = () => (contacts ??= this.collisionRows(free, clearance));
    for (; iterations < maxIter; iterations++) {
      pose();
      const rows: Row[] = [];
      let maxErr = 0;
      req.intents.forEach((it, i) => {
        const r = refs[i];
        const node = nodes[i];
        if (r.p) {
          const x = this.nodePosition(node, it.point);
          let e = sub(r.p, x);
          const el = len(e);
          maxErr = Math.max(maxErr, el);
          if (el > STEP_LIMIT) e = v3((e.x * STEP_LIMIT) / el, (e.y * STEP_LIMIT) / el, (e.z * STEP_LIMIT) / el);
          this.pushPointRows(rows, free, node, it.point, e, it.weight ?? 1);
        }
        if (it.axis) {
          const a = this.nodeAxis(node, it.axis.local);
          const e = cross(a, unit(it.axis.toward));
          maxErr = Math.max(maxErr, len(e) * 0.1);
          this.pushRotRows(rows, free, node, e, (it.axis.weight ?? 0.3) * (it.weight ?? 1));
        }
      });
      const contactRows = contactsAtPose();
      anyContactRow ||= contactRows.length > 0;
      rows.push(...contactRows);
      if (maxErr < 1e-4 && contactRows.every((r) => r.e < 1e-4)) break;
      const z = Float64Array.from(q, (qk, k) => postureGain * (posture[k] - qk));
      const before = Float64Array.from(q);
      this.applyStep(q, this.activeSetStep(rows, z, q, free), free, limited);
      // Stallo (es. richiesta oltre i limiti): ulteriori iterazioni non cambierebbero la soluzione.
      let moved = 0;
      for (let k = 0; k < n; k++) moved = Math.max(moved, Math.abs(q[k] - before[k]));
      if (moved < 1e-6) {
        iterations++;
        break;
      }
    }
    // Proiezione finale sulle sole distanze minime: la posa restituita non compenetra mai.
    for (let k = 0; k < 6; k++) {
      pose();
      const rows = contactsAtPose();
      if (rows.every((r) => r.e < 1e-4)) break;
      this.applyStep(q, this.activeSetStep(rows, zero, q, free), free, limited);
    }
    pose();

    // --- Velocità: q̇* = J⁺·v* (stesso compromesso pesato), fermata ai limiti ---------------------
    const vrows: Row[] = [];
    // I giunti non liberi (es. il tronco mosso da altri) trascinano il nodo con la velocità misurata:
    // i giunti liberi devono fornire solo la differenza.
    const isFree = new Uint8Array(nv);
    free.forEach((d) => (isFree[d.dadr] = 1));
    req.intents.forEach((it, i) => {
      const r = refs[i];
      if (r.v) {
        const J = this.pointJacobian(nodes[i], it.point);
        const drag = [0, 0, 0];
        for (let row = 0; row < 3; row++)
          for (let c = 0; c < nv; c++) if (!isFree[c]) drag[row] += J[row * nv + c] * measuredV[c];
        const ev = v3(r.v.x - drag[0], r.v.y - drag[1], r.v.z - drag[2]);
        this.pushPointRows(vrows, free, nodes[i], it.point, ev, it.weight ?? 1);
      }
      if (it.axis) {
        // Velocità angolare richiesta (nulla o quella del bersaglio): i giunti liberi forniscono la
        // differenza rispetto alla rotazione portata dagli altri giunti.
        this.pointJacobian(nodes[i]);
        const Jr = this.jacrV.view;
        const spin = [0, 0, 0];
        for (let row = 0; row < 3; row++)
          for (let c = 0; c < nv; c++) if (!isFree[c]) spin[row] += Jr[row * nv + c] * measuredV[c];
        let w = v3();
        if (it.axis.towardRate) {
          const t = it.axis.toward;
          const c = cross(t, it.axis.towardRate);
          const t2 = t.x * t.x + t.y * t.y + t.z * t.z || 1;
          w = v3(c.x / t2, c.y / t2, c.z / t2);
        }
        this.pushRotRows(vrows, free, nodes[i], v3(w.x - spin[0], w.y - spin[1], w.z - spin[2]), (it.axis.weight ?? 0.3) * (it.weight ?? 1));
      }
    });
    // Nessuna velocità relativa verso un altro segmento già alla distanza minima.
    for (const row of contactsAtPose()) vrows.push({ j: row.j, e: 0, w: row.w });
    const qd = vrows.length ? this.activeSetStep(vrows, zero, q, free) : new Float64Array(n);
    for (let k = 0; k < n; k++) {
      const d = free[k];
      if ((q[k] <= d.lo + LIMIT_MARGIN && qd[k] < 0) || (q[k] >= d.hi - LIMIT_MARGIN && qd[k] > 0)) qd[k] = 0;
      qd[k] = Math.max(-MAX_JOINT_SPEED, Math.min(MAX_JOINT_SPEED, qd[k]));
    }

    // --- Accelerazione: q̈* = J⁺·(a* - J̇·q̇*) -----------------------------------------------------
    const qdd = new Float64Array(n);
    const wantsAcc = req.intents.some((it) => it.acceleration);
    if (wantsAcc || req.feedforward === 'dynamics') {
      // Viste rilette: una chiamata WASM può far crescere l'heap e staccare le viste precedenti.
      const sv = this.sv.f64('qvel');
      sv.fill(0);
      free.forEach((d, k) => (sv[d.dadr] = qd[k]));
      mj.mj_comVel(m, s);
      const arows: Row[] = [];
      req.intents.forEach((it, i) => {
        const a = it.acceleration ?? v3();
        this.pushPointRows(arows, free, nodes[i], it.point, sub(a, this.jacDotQdot(nodes[i], it.point)), it.weight ?? 1);
      });
      if (arows.length) qdd.set(this.activeSetStep(arows, zero, q, free));
    }

    // --- Feedforward di coppia (dinamica inversa del modello sulla posa risolta) -----------------
    const tau = new Float64Array(n);
    if (req.feedforward && req.feedforward !== 'none') {
      const full = req.feedforward === 'dynamics';
      const sv = this.sv.f64('qvel');
      sv.fill(0);
      const sa = this.sv.f64('qacc');
      sa.fill(0);
      if (full) {
        free.forEach((d, k) => {
          sv[d.dadr] = qd[k];
          sa[d.dadr] = qdd[k];
        });
      }
      mj.mj_comVel(m, s);
      mj.mj_rne(m, s, full ? 1 : 0, this.rneOut);
      const out = this.rneOutV.view;
      free.forEach((d, k) => (tau[k] = out[d.dadr]));
      for (const load of req.loads ?? []) {
        const J = this.pointJacobian(this.resolveNode(load.node));
        const f = [load.force.x, load.force.y, load.force.z];
        free.forEach((d, k) => {
          for (let r = 0; r < 3; r++) tau[k] -= J[r * nv + d.dadr] * f[r];
        });
      }
    }

    // --- Comandi agli attuatori e diagnostica di realizzabilità -----------------------------------
    const joints: Record<string, JointReference> = {};
    const jointTargets: Record<string, number> = {};
    const saturated: string[] = [];
    free.forEach((d, k) => {
      const t = Math.min(d.fmax, Math.max(d.fmin, tau[k]));
      joints[d.joint] = { q: q[k], qd: qd[k], qdd: qdd[k], tau: t, ctrlBias: d.kp > 0 ? t / d.kp : 0 };
      this.warm.set(d.joint, { tick: req.tick, q: q[k] });
      if (!d.actuator || d.kp <= 0) return;
      const ctrl = q[k] + d.ffRatio * qd[k] + t / d.kp;
      jointTargets[d.actuator] = ctrl;
      const force = d.kp * (ctrl - measuredQ[d.qadr]) - d.kp * d.ffRatio * measuredV[d.dadr];
      if (force > d.fmax || force < d.fmin) saturated.push(d.actuator);
    });

    const { min: minClearance, pair } = this.closest(free);
    const limitedJoints = [...limited].map((k) => free[k].joint);
    const intents: IntentResult[] = req.intents.map((it, i) => {
      const r = refs[i];
      const x = this.nodePosition(nodes[i], it.point);
      const perr = r.p ? len(sub(r.p, x)) : 0;
      const aerr = it.axis ? Math.asin(Math.min(1, len(cross(this.nodeAxis(nodes[i], it.axis.local), unit(it.axis.toward))))) : 0;
      const ok = perr <= (it.tolerance ?? 0.01) && aerr <= 0.05;
      const chain = free.filter((d) => this.moves(d, nodes[i].body));
      const issues: IntentIssue[] = [];
      if (!ok) {
        if (chain.some((d) => limitedJoints.includes(d.joint))) issues.push('limiteArticolare');
        if (anyContactRow && minClearance < clearance + 0.005) issues.push('contatto');
        if (!issues.length) issues.push('fuoriPortata');
      }
      if (chain.some((d) => d.actuator && saturated.includes(d.actuator))) issues.push('saturazione');
      return {
        node: it.node,
        targetPosition: r.p,
        targetVelocity: r.v,
        solvedPosition: x,
        positionError: perr,
        axisError: aerr,
        feasible: ok,
        issues,
      };
    });
    // Lo stato di lavoro torna a coincidere con quello misurato (nessun effetto collaterale visibile).
    this.sv.f64('qpos').set(measuredQ);
    this.sv.f64('qvel').set(measuredV);
    return {
      joints,
      jointTargets,
      intents,
      feasible: intents.every((r) => r.feasible),
      limitedJoints,
      minClearance,
      closestPair: pair,
      saturatedActuators: saturated,
      iterations,
    };
  }

  dispose(): void {
    if (this.disposed) return;
    this.disposed = true;
    this.jacp.delete();
    this.jacr.delete();
    this.fromto.delete();
    this.rneOut.delete();
    this.s.delete();
  }

  // ---------------------------------------------------------------------------------------------

  /**
   * Riferimento nel mondo della volontà al tick corrente. Con `position` è usato così com'è;
   * con sola velocità o sola accelerazione viene integrato a passo fisso (una volta per tick),
   * partendo dallo stato misurato del nodo alla prima richiesta o dopo un'interruzione.
   */
  private reference(it: MotionIntent, tick: number, node: { site: number; body: number }, dt: number): { p: Vec3 | null; v: Vec3 | null } {
    const key = it.id ?? it.node;
    if (it.position) {
      this.integrators.delete(key);
      return { p: it.position, v: it.velocity ?? v3() };
    }
    if (!it.velocity && !it.acceleration) return { p: null, v: null };
    let st = this.integrators.get(key);
    if (!st || tick - st.tick > 1 || tick < st.tick) {
      st = { tick, p: this.nodePosition(node, it.point), v: it.velocity ?? this.measuredNodeVelocity(node, it.point) };
      this.integrators.set(key, st);
    } else if (tick > st.tick) {
      const a = it.acceleration;
      st.v = it.velocity ?? v3(st.v.x + (a?.x ?? 0) * dt, st.v.y + (a?.y ?? 0) * dt, st.v.z + (a?.z ?? 0) * dt);
      st.p = v3(st.p.x + st.v.x * dt, st.p.y + st.v.y * dt, st.p.z + st.v.z * dt);
      st.tick = tick;
    }
    return { p: { ...st.p }, v: { ...st.v } };
  }

  /** Velocità misurata del nodo: J(q)·q̇ con lo stato del solver. */
  private measuredNodeVelocity(node: { site: number; body: number }, point?: Vec3): Vec3 {
    this.engine.mj.mj_comPos(this.m, this.s);
    const J = this.pointJacobian(node, point);
    const v = this.sv.f64('qvel');
    const nv = this.nv;
    const out = [0, 0, 0];
    for (let r = 0; r < 3; r++) for (let c = 0; c < nv; c++) out[r] += J[r * nv + c] * v[c];
    return v3(out[0], out[1], out[2]);
  }

  private resolveNode(name: string): { site: number; body: number } {
    let node = this.nodeCache.get(name);
    if (!node) {
      node = this.lookupNode(name);
      this.nodeCache.set(name, node);
    }
    return node;
  }

  private lookupNode(name: string): { site: number; body: number } {
    const mj = this.engine.mj;
    name = this.prefix + name;
    const site = mj.mj_name2id(this.m, mj.mjtObj.mjOBJ_SITE.value, name);
    if (site >= 0) return { site, body: this.engine.mv.i32('site_bodyid')[site] };
    const body = mj.mj_name2id(this.m, mj.mjtObj.mjOBJ_BODY.value, name);
    if (body < 0) throw new Error(`Nodo "${name}" assente nel modello`);
    if (body === this.engine.ballBodyId || this.engine.isGroundBallBody(body)) throw new Error('Il pallone non appartiene al corpo');
    return { site: -1, body };
  }

  /** Il giunto `d` muove il corpo `body` (è su un suo antenato o sul corpo stesso). */
  private moves(d: Dof, body: number): boolean {
    return this.movesBody[d.jointId][body] === 1;
  }

  /** Coppie il cui moto relativo dipende dai giunti liberi (le altre non cambiano distanza). */
  private relevantPairs(free: Dof[]): GeomPair[] {
    const key = free.map((d) => d.jointId).join(',');
    if (this.pairCache.key !== key) {
      this.pairCache = { key, pairs: this.pairs.filter((p) => free.some((d) => this.moves(d, p.b1) !== this.moves(d, p.b2))) };
    }
    return this.pairCache.pairs;
  }

  private freeDofs(req: IKRequest, bodies: number[]): Dof[] {
    if (req.joints) {
      const names = req.joints.flatMap((g) => JOINT_GROUPS[g] ?? [g]);
      return names.map((nm) => {
        const d = this.dofs.get(nm);
        if (!d) throw new Error(`Giunto "${nm}" assente nel modello`);
        return d;
      });
    }
    // Default: giunti attuati sulle catene dei nodi, esclusi bacino (stabilizzazione dichiarata) e adduzione delle spalle.
    return [...this.dofs.values()].filter(
      (d) => d.actuator && !JOINT_GROUPS.bacino.includes(d.joint) && !JOINT_GROUPS.spalle.includes(d.joint) && bodies.some((b) => this.moves(d, b)),
    );
  }

  /** q ← q + Δq, fermando ai limiti articolari (con margine) i giunti che li supererebbero. */
  private applyStep(q: Float64Array, dq: Float64Array, free: Dof[], limited: Set<number>): void {
    // Passo articolare limitato (scala uniforme): niente salti tra rami diversi della soluzione.
    let big = 0;
    for (let k = 0; k < dq.length; k++) big = Math.max(big, Math.abs(dq[k]));
    if (big > JOINT_STEP_LIMIT) for (let k = 0; k < dq.length; k++) dq[k] *= JOINT_STEP_LIMIT / big;
    for (let k = 0; k < q.length; k++) {
      const d = free[k];
      let v = q[k] + dq[k];
      const lo = d.lo + LIMIT_MARGIN;
      const hi = d.hi - LIMIT_MARGIN;
      if (v < lo || v > hi) {
        v = Math.min(hi, Math.max(lo, v));
        limited.add(k);
      }
      q[k] = v;
    }
  }

  private setFree(free: Dof[], q: Float64Array): void {
    const sq = this.sv.f64('qpos');
    free.forEach((d, k) => (sq[d.qadr] = q[k]));
  }

  private nodePosition(node: { site: number; body: number }, point?: Vec3): Vec3 {
    if (node.site >= 0) {
      const p = this.sv.f64('site_xpos');
      return v3(p[node.site * 3], p[node.site * 3 + 1], p[node.site * 3 + 2]);
    }
    const p = this.sv.f64('xpos');
    const R = this.sv.f64('xmat');
    const o = node.body * 9;
    const l = point ?? v3();
    const b = node.body * 3;
    return v3(
      p[b] + R[o] * l.x + R[o + 1] * l.y + R[o + 2] * l.z,
      p[b + 1] + R[o + 3] * l.x + R[o + 4] * l.y + R[o + 5] * l.z,
      p[b + 2] + R[o + 6] * l.x + R[o + 7] * l.y + R[o + 8] * l.z,
    );
  }

  private nodeAxis(node: { site: number; body: number }, local: Vec3): Vec3 {
    const R = this.sv.f64(node.site >= 0 ? 'site_xmat' : 'xmat');
    const o = (node.site >= 0 ? node.site : node.body) * 9;
    const l = unit(local);
    return v3(
      R[o] * l.x + R[o + 1] * l.y + R[o + 2] * l.z,
      R[o + 3] * l.x + R[o + 4] * l.y + R[o + 5] * l.z,
      R[o + 6] * l.x + R[o + 7] * l.y + R[o + 8] * l.z,
    );
  }

  /** Jacobiano traslazionale (3 × nv) del punto del nodo, calcolato da MuJoCo. */
  private pointJacobian(node: { site: number; body: number }, point?: Vec3): Float64Array {
    const mj = this.engine.mj;
    if (node.site >= 0) mj.mj_jacSite(this.m, this.s, this.jacp, this.jacr, node.site);
    else {
      const p = this.nodePosition(node, point);
      mj.mj_jac(this.m, this.s, this.jacp, this.jacr, [p.x, p.y, p.z], node.body);
    }
    return Float64Array.from(this.jacpV.view);
  }

  private pushPointRows(rows: Row[], free: Dof[], node: { site: number; body: number }, point: Vec3 | undefined, e: Vec3, w: number): void {
    const J = this.pointJacobian(node, point);
    const nv = this.nv;
    const ev = [e.x, e.y, e.z];
    for (let r = 0; r < 3; r++) rows.push({ j: Float64Array.from(free, (d) => J[r * nv + d.dadr]), e: ev[r], w });
  }

  private pushRotRows(rows: Row[], free: Dof[], node: { site: number; body: number }, e: Vec3, w: number): void {
    this.pointJacobian(node);
    const J = this.jacrV.view;
    const nv = this.nv;
    const ev = [e.x, e.y, e.z];
    for (let r = 0; r < 3; r++) rows.push({ j: Float64Array.from(free, (d) => J[r * nv + d.dadr]), e: ev[r], w });
  }

  /** J̇·q̇ del punto (accelerazione di trascinamento) con lo stato di velocità del lavoro. */
  private jacDotQdot(node: { site: number; body: number }, point?: Vec3): Vec3 {
    const mj = this.engine.mj;
    const p = this.nodePosition(node, point);
    mj.mj_jacDot(this.m, this.s, this.jacp, this.jacr, [p.x, p.y, p.z], node.body);
    const J = this.jacpV.view;
    const v = this.sv.f64('qvel');
    const nv = this.nv;
    const out = [0, 0, 0];
    for (let r = 0; r < 3; r++) for (let c = 0; c < nv; c++) out[r] += J[r * nv + c] * v[c];
    return v3(out[0], out[1], out[2]);
  }

  /** Distanza firmata tra due geometrie (negativa se compenetrate) e normale da g1 a g2. */
  private pairDistance(p: GeomPair, cutoff: number, gx: Float64Array): { dist: number; n: Vec3; p1: Vec3; p2: Vec3 } | null {
    const rb = this.rbound;
    const c1 = v3(gx[p.g1 * 3], gx[p.g1 * 3 + 1], gx[p.g1 * 3 + 2]);
    const c2 = v3(gx[p.g2 * 3], gx[p.g2 * 3 + 1], gx[p.g2 * 3 + 2]);
    // Filtro rapido con le sfere che racchiudono le geometrie.
    if (len(sub(c2, c1)) - rb[p.g1] - rb[p.g2] > cutoff) return null;
    const dist = this.engine.mj.mj_geomDistance(this.m, this.s, p.g1, p.g2, cutoff, this.fromto);
    if (dist >= cutoff) return null;
    const f = this.fromtoV.view;
    const p1 = v3(f[0], f[1], f[2]);
    const p2 = v3(f[3], f[4], f[5]);
    // (to - from)/dist punta da g1 a g2 sia a distanza positiva sia in compenetrazione.
    const n = Math.abs(dist) > 1e-6 ? v3((p2.x - p1.x) / dist, (p2.y - p1.y) / dist, (p2.z - p1.z) / dist) : unit(sub(c2, c1));
    return { dist, n: unit(n), p1, p2 };
  }

  /** Righe di vincolo «allontana» per le coppie sotto la distanza minima: n·(J₂ - J₁)·Δq ≥ d_min - d. */
  private collisionRows(free: Dof[], clearance: number): Row[] {
    const rows: Row[] = [];
    if (!free.length) return rows;
    const mj = this.engine.mj;
    const nv = this.nv;
    const gx = this.sv.f64('geom_xpos');
    for (const p of this.relevantPairs(free)) {
      const r = this.pairDistance(p, clearance, gx);
      if (!r) continue;
      mj.mj_jac(this.m, this.s, this.jacp, this.jacr, [r.p1.x, r.p1.y, r.p1.z], p.b1);
      const J1 = Float64Array.from(this.jacpV.view);
      mj.mj_jac(this.m, this.s, this.jacp, this.jacr, [r.p2.x, r.p2.y, r.p2.z], p.b2);
      const J2 = this.jacpV.view;
      const j = Float64Array.from(free, (d) => {
        const c = d.dadr;
        return (
          r.n.x * (J2[c] - J1[c]) + r.n.y * (J2[nv + c] - J1[nv + c]) + r.n.z * (J2[2 * nv + c] - J1[2 * nv + c])
        );
      });
      rows.push({ j, e: clearance - r.dist, w: COLLISION_WEIGHT });
    }
    return rows;
  }

  private closest(free: Dof[]): { min: number; pair: [string, string] | null } {
    let min = Infinity;
    let pair: [string, string] | null = null;
    const gx = this.sv.f64('geom_xpos');
    for (const p of this.relevantPairs(free)) {
      const r = this.pairDistance(p, 0.05, gx);
      if (r && r.dist < min) {
        min = r.dist;
        pair = [this.geomNames[p.g1], this.geomNames[p.g2]];
      }
    }
    return { min, pair };
  }

  /**
   * Passo con insieme attivo dei limiti: i giunti già al limite che il passo spingerebbe oltre
   * vengono bloccati e il passo ricalcolato, così lo sforzo passa agli altri giunti della catena.
   */
  private activeSetStep(rows: Row[], z: Float64Array, q: Float64Array, free: Dof[]): Float64Array {
    const frozen = new Set<number>();
    let dq = this.dls(rows, z, frozen);
    for (let pass = 0; pass < 4; pass++) {
      let changed = false;
      for (let k = 0; k < q.length; k++) {
        if (frozen.has(k)) continue;
        const d = free[k];
        if ((q[k] <= d.lo + LIMIT_MARGIN + 1e-9 && dq[k] < 0) || (q[k] >= d.hi - LIMIT_MARGIN - 1e-9 && dq[k] > 0)) {
          frozen.add(k);
          changed = true;
        }
      }
      if (!changed) break;
      dq = this.dls(rows, z, frozen);
    }
    return dq;
  }

  /**
   * Minimi quadrati pesati e smorzati con termine nello spazio nullo:
   * Δq = z + (JᵀWJ + λ²I)⁻¹·JᵀW·(e - J·z). I giunti `frozen` non si muovono.
   */
  private dls(rows: Row[], z: Float64Array, frozen: Set<number>): Float64Array {
    const n = z.length;
    const zz = Float64Array.from(z, (v, k) => (frozen.has(k) ? 0 : v));
    const A = new Float64Array(n * n);
    const b = new Float64Array(n);
    for (const r of rows) {
      let jz = 0;
      for (let i = 0; i < n; i++) jz += r.j[i] * zz[i];
      const e = r.e - jz;
      for (let i = 0; i < n; i++) {
        if (frozen.has(i)) continue;
        const wi = r.w * r.j[i];
        if (wi === 0) continue;
        b[i] += wi * e;
        for (let k = 0; k < n; k++) if (!frozen.has(k)) A[i * n + k] += wi * r.j[k];
      }
    }
    for (let i = 0; i < n; i++) A[i * n + i] += frozen.has(i) ? 1 : DAMPING;
    const x = solveSPD(A, b, n);
    for (let i = 0; i < n; i++) x[i] += zz[i];
    return x;
  }
}

/** Risolve A·x = b con A simmetrica definita positiva (Cholesky). */
export function solveSPD(A: Float64Array, b: Float64Array, n: number): Float64Array {
  const L = new Float64Array(n * n);
  for (let i = 0; i < n; i++) {
    for (let k = 0; k <= i; k++) {
      let sum = A[i * n + k];
      for (let p = 0; p < k; p++) sum -= L[i * n + p] * L[k * n + p];
      if (i === k) L[i * n + i] = Math.sqrt(Math.max(sum, 1e-12));
      else L[i * n + k] = sum / L[k * n + k];
    }
  }
  const y = new Float64Array(n);
  for (let i = 0; i < n; i++) {
    let sum = b[i];
    for (let p = 0; p < i; p++) sum -= L[i * n + p] * y[p];
    y[i] = sum / L[i * n + i];
  }
  const x = new Float64Array(n);
  for (let i = n - 1; i >= 0; i--) {
    let sum = y[i];
    for (let p = i + 1; p < n; p++) sum -= L[p * n + i] * x[p];
    x[i] = sum / L[i * n + i];
  }
  return x;
}
