import type { MainModule, MjData, MjModel, DoubleBuffer } from '@mujoco/mujoco';
import { BufferView, FieldViews } from './views';

export interface Vec3 {
  x: number;
  y: number;
  z: number;
}

export interface BodyPose {
  name: string;
  position: [number, number, number];
  /** Quaternione MuJoCo (w, x, y, z). */
  quaternion: [number, number, number, number];
}

export interface ContactSample {
  tick: number;
  bodyA: string;
  bodyB: string;
  /** Distanza firmata delle superfici [m]: negativa = compenetrazione (contatto morbido MuJoCo). */
  distance?: number;
}

export interface SimulationSnapshot {
  tick: number;
  time: number;
  bodyPoses: BodyPose[];
  ballPosition: Vec3;
  ballVelocity: Vec3;
}

export interface ActuationCommand {
  tick: number;
  /** Riferimenti per attuatore (nome attuatore -> ctrl). */
  jointTargets: Record<string, number>;
}

/** Osservazioni di contatto riferite all'istante del passo appena eseguito. */
export interface ContactObservation {
  handBall: boolean;
  handBallCount: number;
  /** Contatti mani-pallone per atleta (indice in `PhysicsEngine.athletes`). */
  handBallBy?: number[];
  /** Contatti tra il piano degli avambracci (bagher) e il pallone, per atleta. */
  platformBallBy?: number[];
  /** Contatti di una qualunque parte del corpo (mani, palmi, avambracci, busto…) con il pallone, per atleta. */
  bodyBallBy?: number[];
  ballFloor: boolean;
  /** Forza totale (mondo) esercitata dalle mani sul pallone [N]. */
  handForceOnBall: Vec3;
  samples: ContactSample[];
}


/**
 * Elementi di un atleta nel modello (risolti per nome con il suo prefisso, vedi `model/team.ts`):
 * mani, vincolo di presa, sommità della testa e corpi del suo sottoalbero.
 */
export interface AthleteBinding {
  index: number;
  prefix: string;
  handGeomIds: ReadonlySet<number>;
  grip: { eqId: number; tendonId: number };
  /** Piani degli avambracci (sinistro, destro) attivi solo nel bagher. */
  platformGeomIds: readonly number[];
  /** Superfici dei palmi (sinistro, destro), attive solo durante un colpo di partita. */
  palmGeomIds: readonly number[];
  headTopSiteId: number;
  rootBodyId: number;
}

/** Corpo del deposito dei palloni a terra (vedi `athlete.xml`). */
export interface GroundBallSlot {
  name: string;
  bodyId: number;
  geomId: number;
  qposAdr: number;
  dofAdr: number;
}

/** Stato di un pallone a terra attivo (in moto libero nel mondo). */
export interface GroundBallState {
  name: string;
  /** Generazione della palla persa che il corpo sta continuando. */
  generation: number;
  position: Vec3;
  velocity: Vec3;
}

/** Parametri di contatto di un geom (copiati tra pallone attivo e classe `pallone_rimbalzo`). */
interface GeomContactParams {
  priority: number;
  condim: number;
  friction: number[];
  solref: number[];
  solimp: number[];
}

/** Bit di collisione del piano del bagher (vedi filtri in athlete.xml). */
const PLATFORM_CONTYPE = 32;

/**
 * Involucro del solver MuJoCo WASM: caricamento modello, passo fisso, contatti,
 * attuazione e snapshot. Tutti gli indici sono risolti per nome dal modello compilato.
 */
export class PhysicsEngine {
  readonly model: MjModel;
  readonly data: MjData;
  readonly bodyNames: string[];
  readonly ballBodyId: number;
  readonly ballQposAdr: number;
  readonly ballDofAdr: number;
  readonly handGeomIds: ReadonlySet<number>;
  readonly ballGeomId: number;
  readonly floorGeomId: number;
  readonly headTopSiteId: number;
  /** Atleti del modello, nell'ordine dei prefissi passati al costruttore. */
  readonly athletes: readonly AthleteBinding[];
  /** Indice dell'atleta proprietario di ogni corpo (-1: mondo, palloni). */
  readonly bodyAthlete: Int16Array;
  private readonly handAthlete = new Map<number, number>();
  private readonly platformAthlete = new Map<number, number>();
  private readonly ballConaffinity: number;
  /** Vincolo di presa (equality sul tendine palmo-pallone-palmo), risolto per nome. */
  readonly grips: { eqId: number; tendonId: number }[];
  private readonly actuatorIds = new Map<string, number>();
  private readonly forceBuf: DoubleBuffer;
  private readonly forceView: BufferView;
  /** Viste in cache sui campi di MjData e MjModel (vedi `FieldViews`). */
  readonly dv: FieldViews;
  readonly mv: FieldViews;
  /** Gravità del modello (costante: il prototipo non modifica `opt`). */
  private readonly gravity: Float64Array;
  private disposed = false;
  /** Deposito dei palloni a terra, nell'ordine del modello. */
  readonly groundSlots: readonly GroundBallSlot[];
  /** Slot attivi, dal più vecchio al più recente, con la generazione della palla che continuano. */
  private groundActive: { slot: number; generation: number }[] = [];
  /** Parametri di contatto del pallone in palleggio e del pallone libero (classe `pallone_rimbalzo`). */
  private readonly ballContactHeld: GeomContactParams;
  private readonly ballContactLoose: GeomContactParams;
  private ballLoose = false;
  /**
   * Ultimo conteggio degli avvisi di instabilità, valido finché il solver avanza regolarmente.
   * Leggere `data.warning` costa 8 chiamate embind: si rilegge solo quando serve (vedi `step`).
   */
  private warnCache: { count: number; text: string } | null = null;
  private readonly dt: number;
  tick = 0;

  /**
   * @param prefixes prefissi dei nomi degli atleti del modello (`['']` = modello singolo).
   */
  constructor(
    readonly mj: MainModule,
    xml: string,
    prefixes: readonly string[] = [''],
  ) {
    this.model = mj.MjModel.from_xml_string(xml);
    this.data = new mj.MjData(this.model);
    this.forceBuf = new mj.DoubleBuffer(6);
    this.forceView = new BufferView(this.forceBuf);
    this.dv = new FieldViews(this.data);
    this.mv = new FieldViews(this.model);
    this.gravity = Float64Array.from(this.model.opt.gravity as Float64Array);
    this.dt = this.model.opt.timestep;
    const m = this.model;
    const o = mj.mjtObj;
    const MJOBJ_BODY = o.mjOBJ_BODY.value;
    const MJOBJ_JOINT = o.mjOBJ_JOINT.value;
    const MJOBJ_GEOM = o.mjOBJ_GEOM.value;
    const MJOBJ_SITE = o.mjOBJ_SITE.value;
    const MJOBJ_ACTUATOR = o.mjOBJ_ACTUATOR.value;
    this.bodyNames = [];
    for (let i = 0; i < m.nbody; i++) this.bodyNames.push(mj.mj_id2name(m, MJOBJ_BODY, i) ?? `body${i}`);
    this.ballBodyId = this.requireId(MJOBJ_BODY, 'pallone');
    const ballJoint = this.requireId(MJOBJ_JOINT, 'pallone_libero');
    this.ballQposAdr = m.jnt_qposadr[ballJoint];
    this.ballDofAdr = m.jnt_dofadr[ballJoint];
    const MJOBJ_EQUALITY = o.mjOBJ_EQUALITY.value;
    const MJOBJ_TENDON = o.mjOBJ_TENDON.value;
    if (!prefixes.length) throw new Error('Il modello deve contenere almeno un atleta');
    const parent = m.body_parentid as Int32Array;
    this.bodyAthlete = new Int16Array(m.nbody).fill(-1);
    this.athletes = prefixes.map((prefix, index) => {
      const rootBodyId = this.requireId(MJOBJ_BODY, `${prefix}bacino`);
      for (let b = 1; b < m.nbody; b++) for (let a = b; a > 0; a = parent[a]) if (a === rootBodyId) this.bodyAthlete[b] = index;
      const hands = [this.requireId(MJOBJ_GEOM, `${prefix}g_mano_sx`), this.requireId(MJOBJ_GEOM, `${prefix}g_mano_dx`)];
      const platforms = [this.requireId(MJOBJ_GEOM, `${prefix}g_piano_sx`), this.requireId(MJOBJ_GEOM, `${prefix}g_piano_dx`)];
      const palms = [this.requireId(MJOBJ_GEOM, `${prefix}g_palmo_sx`), this.requireId(MJOBJ_GEOM, `${prefix}g_palmo_dx`)];
      for (const h of hands) this.handAthlete.set(h, index);
      for (const h of [...platforms, ...palms]) this.platformAthlete.set(h, index);
      return {
        index,
        prefix,
        handGeomIds: new Set(hands),
        platformGeomIds: platforms,
        palmGeomIds: palms,
        grip: { eqId: this.requireId(MJOBJ_EQUALITY, `${prefix}presa`), tendonId: this.requireId(MJOBJ_TENDON, `${prefix}t_presa`) },
        headTopSiteId: this.requireId(MJOBJ_SITE, `${prefix}sommita_testa`),
        rootBodyId,
      };
    });
    this.handGeomIds = new Set(this.athletes.flatMap((a) => [...a.handGeomIds]));
    this.ballGeomId = this.requireId(MJOBJ_GEOM, 'g_pallone');
    this.floorGeomId = this.requireId(MJOBJ_GEOM, 'pavimento');
    this.ballConaffinity = (m.geom_conaffinity as Int32Array)[this.ballGeomId];
    this.headTopSiteId = this.athletes[0].headTopSiteId;
    this.grips = this.athletes.map((a) => a.grip);
    for (let i = 0; i < m.nu; i++) this.actuatorIds.set(mj.mj_id2name(m, MJOBJ_ACTUATOR, i), i);
    const slots: GroundBallSlot[] = [];
    for (let k = 1; ; k++) {
      const name = `pallone_a_terra_${k}`;
      const bodyId = mj.mj_name2id(m, MJOBJ_BODY, name);
      if (bodyId < 0) break;
      const j = this.requireId(MJOBJ_JOINT, name);
      slots.push({ name, bodyId, geomId: this.requireId(MJOBJ_GEOM, `g_${name}`), qposAdr: m.jnt_qposadr[j], dofAdr: m.jnt_dofadr[j] });
    }
    this.groundSlots = slots;
    this.ballContactHeld = this.readContactParams(this.ballGeomId);
    this.ballContactLoose = slots.length ? this.readContactParams(slots[0].geomId) : this.ballContactHeld;
    this.reset();
  }

  requireId(type: number, name: string): number {
    const id = this.mj.mj_name2id(this.model, type, name);
    if (id < 0) throw new Error(`Elemento "${name}" assente nel modello`);
    return id;
  }

  bodyId(name: string): number {
    return this.requireId(this.mj.mjtObj.mjOBJ_BODY.value, name);
  }

  siteId(name: string): number {
    return this.requireId(this.mj.mjtObj.mjOBJ_SITE.value, name);
  }

  jointId(name: string): number {
    return this.requireId(this.mj.mjtObj.mjOBJ_JOINT.value, name);
  }

  get time(): number {
    return this.data.time;
  }

  get timestep(): number {
    return this.model.opt.timestep;
  }

  private readContactParams(g: number): GeomContactParams {
    const mv = this.mv;
    return {
      priority: mv.i32('geom_priority')[g],
      condim: mv.i32('geom_condim')[g],
      friction: Array.from(mv.f64('geom_friction').subarray(g * 3, g * 3 + 3)),
      solref: Array.from(mv.f64('geom_solref').subarray(g * 2, g * 2 + 2)),
      solimp: Array.from(mv.f64('geom_solimp').subarray(g * 5, g * 5 + 5)),
    };
  }

  private writeContactParams(g: number, p: GeomContactParams): void {
    const mv = this.mv;
    mv.i32('geom_priority')[g] = p.priority;
    mv.i32('geom_condim')[g] = p.condim;
    mv.f64('geom_friction').set(p.friction, g * 3);
    mv.f64('geom_solref').set(p.solref, g * 2);
    mv.f64('geom_solimp').set(p.solimp, g * 5);
  }

  /**
   * Pallone libero (palla persa) o in palleggio. Da libero il pallone attivo usa in tutti i contatti
   * i parametri della classe `pallone_rimbalzo` (rimbalzo elastico di un pallone da pallavolo); in
   * palleggio quelli originali, su cui sono tarati contatto e presa con le mani. Il contatto col
   * pavimento è sempre elastico (coppia esplicita nel modello).
   */
  setBallLoose(on: boolean): void {
    if (on === this.ballLoose) return;
    this.ballLoose = on;
    this.writeContactParams(this.ballGeomId, on ? this.ballContactLoose : this.ballContactHeld);
  }

  get isBallLoose(): boolean {
    return this.ballLoose;
  }

  /**
   * Stato iniziale del modello; il pallone (fermo) può essere posto in (ballX, ballY, ballHeight).
   * `joints` (nome giunto -> valore, velocità nulla) è applicato prima del calcolo delle pose: nel
   * modello di squadra colloca gli atleti in formazione senza mai calcolare pose sovrapposte.
   */
  reset(ballHeight?: number, ballX?: number, ballY?: number, joints?: Record<string, number>): void {
    this.mj.mj_resetData(this.model, this.data);
    if (joints) this.writeJoints(joints);
    // Deposito: tutti i palloni a terra tornano parcheggiati (qpos0 del modello, gravità compensata).
    const gravcomp = this.mv.f64('body_gravcomp');
    for (const s of this.groundSlots) gravcomp[s.bodyId] = 1;
    this.groundActive = [];
    this.setBallLoose(false);
    this.athletes?.forEach((_, i) => {
      this.setPlatform(false, i);
      this.setPalm(false, false, i);
    });
    if (ballHeight !== undefined) this.dv.f64('qpos')[this.ballQposAdr + 2] = ballHeight;
    if (ballX !== undefined) this.dv.f64('qpos')[this.ballQposAdr] = ballX;
    if (ballY !== undefined) this.dv.f64('qpos')[this.ballQposAdr + 1] = ballY;
    this.dv.f64('xfrc_applied').fill(0);
    if (this.grips) {
      this.setGrip(false);
      this.restoreHandContact();
    }
    this.mj.mj_forward(this.model, this.data);
    this.warnCache = null;
    this.tick = 0;
  }

  /**
   * La palla persa resta nel mondo: il suo stato fisico completo (posizione, orientamento, velocità
   * lineare e angolare) passa a un corpo del deposito, identico per massa, raggio, inerzia e
   * parametri di contatto, che da qui continua il moto libero (rimbalzi, effetto, rotolamento). Usa il
   * primo corpo parcheggiato; con il deposito pieno ricicla il pallone a terra più vecchio.
   * Restituisce il nome del corpo che continua la palla.
   */
  retireBall(generation: number): string | null {
    if (!this.groundSlots.length) return null;
    const used = new Set(this.groundActive.map((a) => a.slot));
    let slot = this.groundSlots.findIndex((_, i) => !used.has(i));
    if (slot < 0) slot = this.groundActive.shift()!.slot;
    else this.groundActive = this.groundActive.filter((a) => a.slot !== slot);
    const s = this.groundSlots[slot];
    const q = this.dv.f64('qpos');
    const v = this.dv.f64('qvel');
    for (let k = 0; k < 7; k++) q[s.qposAdr + k] = q[this.ballQposAdr + k];
    for (let k = 0; k < 6; k++) v[s.dofAdr + k] = v[this.ballDofAdr + k];
    this.mv.f64('body_gravcomp')[s.bodyId] = 0;
    this.groundActive.push({ slot, generation });
    return s.name;
  }

  /**
   * Resistenza aerodinamica dei palloni a terra attivi: F = -½·ρ·Cd·A·|v|·v sul centro di massa
   * (forza esterna ricalcolata a ogni passo dalla velocità corrente). I corpi parcheggiati e il
   * pallone attivo non ricevono forze (il palleggio resta balistico, come da specifica).
   */
  applyGroundBallDrag(airDensity: number, dragCoefficient: number, radius: number): void {
    const v = this.dv.f64('qvel');
    const x = this.dv.f64('xfrc_applied');
    const k = 0.5 * airDensity * dragCoefficient * Math.PI * radius * radius;
    for (const { slot } of this.groundActive) {
      const s = this.groundSlots[slot];
      const vx = v[s.dofAdr];
      const vy = v[s.dofAdr + 1];
      const vz = v[s.dofAdr + 2];
      const c = -k * Math.hypot(vx, vy, vz);
      const o = s.bodyId * 6;
      x[o] = c * vx;
      x[o + 1] = c * vy;
      x[o + 2] = c * vz;
    }
  }

  /** Palloni a terra attivi (dal più vecchio), con posizione e velocità correnti. */
  groundBalls(): GroundBallState[] {
    const q = this.dv.f64('qpos');
    const v = this.dv.f64('qvel');
    return this.groundActive.map(({ slot, generation }) => {
      const s = this.groundSlots[slot];
      return {
        name: s.name,
        generation,
        position: { x: q[s.qposAdr], y: q[s.qposAdr + 1], z: q[s.qposAdr + 2] },
        velocity: { x: v[s.dofAdr], y: v[s.dofAdr + 1], z: v[s.dofAdr + 2] },
      };
    });
  }

  /** Il corpo appartiene al deposito ed è attivo (in moto nel mondo). */
  isGroundBallActive(bodyId: number): boolean {
    return this.groundActive.some((a) => this.groundSlots[a.slot].bodyId === bodyId);
  }

  /** Il corpo appartiene al deposito dei palloni a terra. */
  isGroundBallBody(bodyId: number): boolean {
    return this.groundSlots.some((s) => s.bodyId === bodyId);
  }

  /**
   * Nuova palla (confine di respawn): la palla persa è già passata al deposito (`retireBall`); il
   * corpo `pallone` diventa la nuova palla, ferma in `p` con orientamento neutro e parametri di
   * contatto del palleggio. Presa e forze esterne disattivate, contatto mani-pallone ripristinato.
   * Con `retireBall`, unica scrittura diretta dello stato del solver fuori dal reset, documentata:
   * avviene solo quando la palla precedente è a terra e la macchina a stati è in `recovery.respawn`.
   */
  respawnBall(p: Vec3): void {
    const q = this.dv.f64('qpos');
    const v = this.dv.f64('qvel');
    this.setBallLoose(false);
    const a = this.ballQposAdr;
    q[a] = p.x;
    q[a + 1] = p.y;
    q[a + 2] = p.z;
    q[a + 3] = 1;
    q[a + 4] = 0;
    q[a + 5] = 0;
    q[a + 6] = 0;
    for (let k = 0; k < 6; k++) v[this.ballDofAdr + k] = 0;
    this.setGrip(false);
    this.setBallExternalForce({ x: 0, y: 0, z: 0 });
    this.restoreHandContact();
    this.mj.mj_forward(this.model, this.data);
  }

  /**
   * Posa iniziale esplicita (solo durante il reset, prima del primo passo): angoli per nome del giunto.
   * Serve a partire da una configurazione senza compenetrazioni tra i segmenti.
   */
  setInitialPose(pose: Record<string, number>): void {
    this.writeJoints(pose);
    this.mj.mj_forward(this.model, this.data);
    this.warnCache = null;
  }

  private writeJoints(pose: Record<string, number>): void {
    const q = this.dv.f64('qpos');
    const v = this.dv.f64('qvel');
    for (const [name, value] of Object.entries(pose)) {
      const j = this.jointId(name);
      q[this.mv.i32('jnt_qposadr')[j]] = value;
      v[this.mv.i32('jnt_dofadr')[j]] = 0;
    }
  }

  /**
   * Cambio del numero di atleti: copia nel modello appena compilato lo stato del solver di `old` per
   * tutto ciò che esiste in entrambi, risolto per nome (giunti: posizioni e velocità; attuatori: ctrl;
   * pallone attivo e deposito dei palloni a terra con il loro stato; presa dell'atleta che tiene il
   * pallone, se ancora presente; tempo e tick). Gli atleti nuovi restano nella posa impostata dal
   * reset. Nessuna posizione viene inventata: è lo stesso stato fisico, in un modello con più o meno
   * corpi. Se chi teneva il pallone non esiste più la presa è sciolta (il pallone è libero).
   */
  adoptState(old: PhysicsEngine): void {
    const mj = this.mj;
    const m = this.model;
    const om = old.model;
    const o = mj.mjtObj;
    const q = this.dv.f64('qpos');
    const v = this.dv.f64('qvel');
    const oq = old.dv.f64('qpos');
    const ov = old.dv.f64('qvel');
    const type = this.mv.i32('jnt_type');
    const qadr = this.mv.i32('jnt_qposadr');
    const dadr = this.mv.i32('jnt_dofadr');
    const oqadr = old.mv.i32('jnt_qposadr');
    const odadr = old.mv.i32('jnt_dofadr');
    const FREE = mj.mjtJoint.mjJNT_FREE.value;
    const BALL = mj.mjtJoint.mjJNT_BALL.value;
    for (let j = 0; j < m.njnt; j++) {
      const name = mj.mj_id2name(m, o.mjOBJ_JOINT.value, j);
      const oj = name ? mj.mj_name2id(om, o.mjOBJ_JOINT.value, name) : -1;
      if (oj < 0) continue;
      const [nq, nv] = type[j] === FREE ? [7, 6] : type[j] === BALL ? [4, 3] : [1, 1];
      for (let k = 0; k < nq; k++) q[qadr[j] + k] = oq[oqadr[oj] + k];
      for (let k = 0; k < nv; k++) v[dadr[j] + k] = ov[odadr[oj] + k];
    }
    const ctrl = this.dv.f64('ctrl');
    const octrl = old.dv.f64('ctrl');
    for (const [name, id] of this.actuatorIds) {
      const oid = old.actuatorIds.get(name);
      if (oid !== undefined) ctrl[id] = octrl[oid];
    }
    // Deposito dei palloni a terra: stessi nomi e stesso ordine in tutti i modelli.
    const gravcomp = this.mv.f64('body_gravcomp');
    const ogravcomp = old.mv.f64('body_gravcomp');
    this.groundSlots.forEach((s, i) => (gravcomp[s.bodyId] = ogravcomp[old.groundSlots[i].bodyId]));
    this.groundActive = old.groundActive.map((a) => ({ ...a }));
    this.setBallLoose(old.isBallLoose);
    this.dv.f64('xfrc_applied').fill(0);
    this.data.time = old.data.time;
    this.tick = old.tick;
    // Presa: l'atleta che tiene il pallone conserva il vincolo (stessa lunghezza del tendine).
    for (const a of this.athletes) this.dv.u8('eq_active')[a.grip.eqId] = 0;
    const holder = old.gripHolder;
    const kept = holder >= 0 ? this.athletes.find((a) => a.prefix === old.athletes[holder].prefix) : undefined;
    const eqData = this.mv.f64('eq_data');
    const oeqData = old.mv.f64('eq_data');
    const stride = eqData.length / Math.max(this.model.neq, 1);
    const ostride = oeqData.length / Math.max(old.model.neq, 1);
    if (kept) {
      const og = old.athletes[holder].grip;
      for (let k = 0; k < stride; k++) eqData[kept.grip.eqId * stride + k] = oeqData[og.eqId * ostride + k];
      this.dv.u8('eq_active')[kept.grip.eqId] = 1;
    }
    // Contatto mani-pallone sospeso (presa o rilascio in corso): resta sospeso, lo ripristina il simulatore.
    this.mv.i32('geom_conaffinity')[this.ballGeomId] = old.mv.i32('geom_conaffinity')[old.ballGeomId];
    this.mj.mj_forward(this.model, this.data);
    this.warnCache = null;
  }

  actuatorNames(): string[] {
    return [...this.actuatorIds.keys()];
  }

  applyActuation(cmd: ActuationCommand): void {
    this.writeActuators(cmd.jointTargets, this.actuatorIds);
  }

  /** Attuatori il cui nome comincia con `prefix`, indicizzati per nome senza prefisso. */
  actuatorsOf(prefix: string): ReadonlyMap<string, number> {
    const out = new Map<string, number>();
    for (const [name, id] of this.actuatorIds) if (name.startsWith(prefix)) out.set(name.slice(prefix.length), id);
    return out;
  }

  /** Scrive i riferimenti `targets` sugli attuatori risolti con `ids` (nome → indice). */
  writeActuators(targets: Record<string, number>, ids: ReadonlyMap<string, number>): void {
    const ctrl = this.dv.f64('ctrl');
    for (const name in targets) {
      const id = ids.get(name);
      if (id === undefined) throw new Error(`Attuatore sconosciuto: ${name}`);
      ctrl[id] = targets[name];
    }
  }

  /**
   * Impatto assistito (schiacciata e difesa della schiacciata): assegna la velocità d'uscita calcolata
   * dalla legge d'impatto dopo un contatto reale, senza rotazione, e sospende il contatto con gli atleti
   * (salvo quanto indicato da `platforms`) finché le superfici non sono separate (come dopo un rilascio). La posizione del pallone non cambia.
   */
  strikeBall(v: Vec3, platforms = false): void {
    const qvel = this.dv.f64('qvel');
    qvel.set([v.x, v.y, v.z, 0, 0, 0], this.ballDofAdr);
    // `platforms`: i piani del bagher restano attivi (una schiacciata li raggiunge in poche decine di ms).
    this.mv.i32('geom_conaffinity')[this.ballGeomId] = platforms ? PLATFORM_CONTYPE : 0;
  }

  /** Attiva le superfici dei palmi (sinistro, destro) dell'atleta `who`. */
  setPalm(left: boolean, right: boolean, who = 0): void {
    const contype = this.mv.i32('geom_contype');
    const [l, r] = this.athletes[who].palmGeomIds;
    contype[l] = left ? PLATFORM_CONTYPE : 0;
    contype[r] = right ? PLATFORM_CONTYPE : 0;
  }

  /** Normale della superficie del palmo (0 sinistro, 1 destro) nel mondo: asse −x del geom. */
  palmNormal(who: number, hand: 0 | 1): [number, number, number] {
    const m = this.dv.f64('geom_xmat');
    const o = this.athletes[who].palmGeomIds[hand] * 9;
    return [-m[o], -m[o + 3], -m[o + 6]];
  }

  /** Angoli delle articolazioni `names` dell'atleta `who`. */
  jointAngles(who: number, names: readonly string[]): number[] {
    const qpos = this.dv.f64('qpos');
    const adr = this.mv.i32('jnt_qposadr');
    return names.map((n) => qpos[adr[this.requireId(this.mj.mjtObj.mjOBJ_JOINT.value, `${this.athletes[who].prefix}${n}`)]]);
  }

  /** Forza esterna (mondo) sul centro di massa del pallone: contatto di palleggio o rete. */
  setBallExternalForce(f: Vec3): void {
    const x = this.dv.f64('xfrc_applied');
    const o = this.ballBodyId * 6;
    x[o] = f.x;
    x[o + 1] = f.y;
    x[o + 2] = f.z;
    x[o + 3] = 0;
    x[o + 4] = 0;
    x[o + 5] = 0;
  }

  ballExternalForce(): Vec3 {
    const x = this.dv.f64('xfrc_applied');
    const o = this.ballBodyId * 6;
    return { x: x[o], y: x[o + 1], z: x[o + 2] };
  }

  get gripActive(): boolean {
    const act = this.dv.u8('eq_active');
    return this.grips.some((g) => act[g.eqId] !== 0);
  }

  /** La presa dell'atleta `who` è attiva. */
  gripActiveFor(who: number): boolean {
    const g = this.grips[who];
    return g !== undefined && this.dv.u8('eq_active')[g.eqId] !== 0;
  }

  /** Indice dell'atleta che tiene il pallone in presa (-1 se nessuno). La presa è esclusiva. */
  get gripHolder(): number {
    const act = this.dv.u8('eq_active');
    return this.grips.findIndex((g) => act[g.eqId] !== 0);
  }

  /**
   * Attiva/disattiva la presa temporanea dell'atleta `who` (default: il primo). All'attivazione la
   * lunghezza di riferimento del tendine palmo-pallone-palmo è la lunghezza corrente (nessun salto di
   * posizione imposto). La presa è ESCLUSIVA: se un altro atleta tiene già il pallone l'attivazione è
   * rifiutata (restituisce false). `setGrip(false)` senza atleta scioglie qualsiasi presa.
   */
  setGrip(on: boolean, who?: number): boolean {
    const act = this.dv.u8('eq_active');
    if (!on) {
      for (const [i, g] of this.grips.entries()) if (who === undefined || who === i) act[g.eqId] = 0;
      return true;
    }
    const i = who ?? 0;
    const g = this.grips[i];
    if (!g) throw new Error(`Atleta ${i} assente nel modello`);
    const holder = this.gripHolder;
    if (holder === i) return true;
    if (holder >= 0) return false;
    const eqData = this.mv.f64('eq_data');
    const stride = eqData.length / this.model.neq;
    const len = this.dv.f64('ten_length');
    const len0 = this.mv.f64('tendon_length0');
    const o = g.eqId * stride;
    // Vincolo MuJoCo: L - L0 = polycoef[0] (L0 = lunghezza a qpos0) -> mantiene la lunghezza attuale.
    eqData[o] = len[g.tendonId] - len0[g.tendonId];
    for (let k = 1; k < 5; k++) eqData[o + k] = 0;
    act[g.eqId] = 1;
    // Durante la presa il vincolo sostituisce il contatto mani-pallone (niente doppio conteggio).
    this.mv.i32('geom_conaffinity')[this.ballGeomId] = 0;
    return true;
  }

  /**
   * Attiva o disattiva il piano di rimbalzo del bagher dell'atleta `who`: collide solo con il pallone
   * attivo (contype 32) e solo mentre lo storyboard tiene le mani giunte sotto la palla.
   */
  setPlatform(on: boolean, who = 0): void {
    const contype = this.mv.i32('geom_contype');
    for (const g of this.athletes[who].platformGeomIds) contype[g] = on ? PLATFORM_CONTYPE : 0;
  }

  platformActive(who = 0): boolean {
    return this.mv.i32('geom_contype')[this.athletes[who].platformGeomIds[0]] !== 0;
  }

  /** Il contatto mani-pallone è sospeso (presa attiva o appena rilasciata). */
  get handContactSuspended(): boolean {
    return this.mv.i32('geom_conaffinity')[this.ballGeomId] !== this.ballConaffinity;
  }

  /** Ripristina il contatto mani-pallone dopo il rilascio. */
  restoreHandContact(): void {
    this.mv.i32('geom_conaffinity')[this.ballGeomId] = this.ballConaffinity;
  }

  /** Distanza minima tra la superficie del pallone e quella delle mani (di tutti o dell'atleta `who`) [m]. */
  handBallClearance(who?: number): number {
    const gx = this.dv.f64('geom_xpos');
    const size = this.mv.f64('geom_size');
    const b = this.ballGeomId;
    let best = Infinity;
    for (const h of who === undefined ? this.handGeomIds : this.athletes[who].handGeomIds) {
      const d = Math.hypot(gx[b * 3] - gx[h * 3], gx[b * 3 + 1] - gx[h * 3 + 1], gx[b * 3 + 2] - gx[h * 3 + 2]);
      best = Math.min(best, d - size[b * 3] - size[h * 3]);
    }
    return best;
  }

  /**
   * Forza totale non gravitazionale sul pallone (contatti + presa + esterne) [N],
   * ricavata dall'accelerazione calcolata dal solver nell'ultimo passo: F = m·(a - g).
   */
  ballNonGravityForce(): Vec3 {
    const a = this.dv.f64('qacc');
    const o = this.ballDofAdr;
    const m = this.mv.f64('body_mass')[this.ballBodyId];
    const g = this.gravity;
    return { x: m * (a[o] - g[0]), y: m * (a[o + 1] - g[1]), z: m * (a[o + 2] - g[2]) };
  }

  step(): void {
    const t0 = this.data.time;
    this.mj.mj_step(this.model, this.data);
    this.tick++;
    // Gli avvisi BADQPOS/BADQVEL/BADQACC si accompagnano sempre al reset automatico di MjData, che
    // riporta il tempo a 0 (poi +dt): se il tempo non è avanzato esattamente di dt (stessa somma in
    // doppia precisione del solver) gli avvisi vanno riletti. Il primo passo si verifica sempre.
    if (t0 === 0 || this.data.time !== t0 + this.dt) this.warnCache = null;
  }

  ballPosition(): Vec3 {
    const q = this.dv.f64('qpos');
    const a = this.ballQposAdr;
    return { x: q[a], y: q[a + 1], z: q[a + 2] };
  }

  /** Velocità lineare del pallone nel riferimento mondo (giunto libero). */
  ballVelocity(): Vec3 {
    const v = this.dv.f64('qvel');
    const a = this.ballDofAdr;
    return { x: v[a], y: v[a + 1], z: v[a + 2] };
  }

  /** Sommità della testa dell'atleta `who` (default il primo). */
  headTop(who = 0): Vec3 {
    const s = this.dv.f64('site_xpos');
    const o = this.athletes[who].headTopSiteId * 3;
    return { x: s[o], y: s[o + 1], z: s[o + 2] };
  }

  sitePosition(id: number): Vec3 {
    const s = this.dv.f64('site_xpos');
    return { x: s[id * 3], y: s[id * 3 + 1], z: s[id * 3 + 2] };
  }

  /** Orientamento del corpo nel mondo (matrice 3×3 per righe). */
  bodyRotation(id: number): Float64Array {
    return this.dv.f64('xmat').slice(id * 9, id * 9 + 9);
  }

  bodyPosition(id: number): Vec3 {
    const p = this.dv.f64('xpos');
    return { x: p[id * 3], y: p[id * 3 + 1], z: p[id * 3 + 2] };
  }

  qpos(): Float64Array {
    return this.dv.f64('qpos');
  }

  qvel(): Float64Array {
    return this.dv.f64('qvel');
  }

  qacc(): Float64Array {
    return this.dv.f64('qacc');
  }

  /**
   * Contatti calcolati dal solver nell'ultimo passo. La forza mani->pallone è ricavata con
   * mj_contactForce e ruotata nel riferimento mondo (la normale va da geom1 a geom2).
   */
  observeContacts(collectSamples: boolean): ContactObservation {
    const m = this.model;
    const d = this.data;
    const obs: ContactObservation = {
      handBall: false,
      handBallCount: 0,
      ballFloor: false,
      handForceOnBall: { x: 0, y: 0, z: 0 },
      samples: [],
      handBallBy: this.athletes.map(() => 0),
      platformBallBy: this.athletes.map(() => 0),
      bodyBallBy: this.athletes.map(() => 0),
    };
    if (d.ncon === 0) return obs;
    const contacts = d.contact;
    try {
      const n = contacts.size();
      const geomBody = this.mv.i32('geom_bodyid');
      for (let i = 0; i < n; i++) {
        const c = contacts.get(i);
        if (!c) continue;
        const g1 = c.geom1;
        const g2 = c.geom2;
        const dist = c.dist;
        const ballIdx = g1 === this.ballGeomId ? 1 : g2 === this.ballGeomId ? 2 : 0;
        // Il riferimento del contatto serve solo per la forza delle mani sul pallone.
        const onHand = ballIdx !== 0 && this.handGeomIds.has(ballIdx === 1 ? g2 : g1);
        const frame = onHand ? Float64Array.from(c.frame as Float64Array) : null;
        c.delete();
        if (collectSamples) {
          obs.samples.push({ tick: this.tick, bodyA: this.bodyNames[geomBody[g1]], bodyB: this.bodyNames[geomBody[g2]], distance: dist });
        }
        if (!ballIdx) continue;
        const other = ballIdx === 1 ? g2 : g1;
        const owner = this.bodyAthlete[geomBody[other]];
        if (owner >= 0) obs.bodyBallBy![owner]++;
        if (other === this.floorGeomId) {
          obs.ballFloor = true;
        } else if (this.platformAthlete.has(other)) {
          obs.platformBallBy![this.platformAthlete.get(other)!]++;
        } else if (frame) {
          obs.handBall = true;
          obs.handBallCount++;
          obs.handBallBy![this.handAthlete.get(other)!]++;
          this.mj.mj_contactForce(m, d, i, this.forceBuf);
          const f = this.forceView.view;
          // Forza su geom2 = frame^T * f (righe del frame: normale, tangente1, tangente2).
          const sign = ballIdx === 2 ? 1 : -1;
          obs.handForceOnBall.x += sign * (frame[0] * f[0] + frame[3] * f[1] + frame[6] * f[2]);
          obs.handForceOnBall.y += sign * (frame[1] * f[0] + frame[4] * f[1] + frame[7] * f[2]);
          obs.handForceOnBall.z += sign * (frame[2] * f[0] + frame[5] * f[1] + frame[8] * f[2]);
        }
      }
    } finally {
      contacts.delete();
    }
    return obs;
  }

  /**
   * Conteggio degli avvisi MuJoCo di instabilità (BADQPOS/BADQVEL/BADQACC). Quando li emette,
   * MuJoCo azzera autonomamente lo stato: il simulatore li tratta come divergenza, mai come reset.
   */
  instabilityWarnings(): { count: number; text: string } {
    if (this.warnCache) return this.warnCache;
    const w = this.data.warning;
    const ids = [
      this.mj.mjtWarning.mjWARN_BADQPOS.value,
      this.mj.mjtWarning.mjWARN_BADQVEL.value,
      this.mj.mjtWarning.mjWARN_BADQACC.value,
    ];
    // `data.warning` è una vista sulla memoria di MjData (non una copia): non va eliminata.
    // Ogni `get(id)` crea invece un wrapper nell'heap WASM che va liberato (altrimenti l'heap
    // cresce di continuo: misurato, una crescita ogni ~20 s simulati).
    let count = 0;
    let text = '';
    for (const id of ids) {
      const stat = w.get(id);
      if (!stat) continue;
      try {
        if (stat.number > 0) {
          count += stat.number;
          text ||= this.mj.mju_warningText(id, stat.lastinfo);
        }
      } finally {
        stat.delete();
      }
    }
    this.warnCache = { count, text };
    return this.warnCache;
  }

  /** Verifica numerica dello stato: restituisce la prima grandezza non finita, se presente. */
  findNonFinite(): string | null {
    const check = (arr: Float64Array, label: string): string | null => {
      // x·0 vale 0 per ogni x finito, NaN altrimenti: una somma basta a escludere valori non finiti.
      let sum = 0;
      for (let i = 0; i < arr.length; i++) sum += arr[i] * 0;
      if (sum === 0) return null;
      for (let i = 0; i < arr.length; i++) if (!Number.isFinite(arr[i])) return `${label}[${i}]=${arr[i]}`;
      return null;
    };
    return (
      check(this.dv.f64('qpos'), 'qpos') ??
      check(this.dv.f64('qvel'), 'qvel') ??
      check(this.dv.f64('qacc'), 'qacc')
    );
  }

  snapshot(): SimulationSnapshot {
    const xpos = this.dv.f64('xpos');
    const xquat = this.dv.f64('xquat');
    const bodyPoses: BodyPose[] = [];
    for (let i = 1; i < this.model.nbody; i++) {
      bodyPoses.push({
        name: this.bodyNames[i],
        position: [xpos[i * 3], xpos[i * 3 + 1], xpos[i * 3 + 2]],
        quaternion: [xquat[i * 4], xquat[i * 4 + 1], xquat[i * 4 + 2], xquat[i * 4 + 3]],
      });
    }
    return {
      tick: this.tick,
      time: this.data.time,
      bodyPoses,
      ballPosition: this.ballPosition(),
      ballVelocity: this.ballVelocity(),
    };
  }

  dispose(): void {
    if (this.disposed) return;
    this.disposed = true;
    this.forceBuf.delete();
    this.data.delete();
    this.model.delete();
  }

  get isDisposed(): boolean {
    return this.disposed;
  }
}
