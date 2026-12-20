/**
 * Misure del passo NEL SOLVER (non sui bersagli analitici), condivise da test e validazione.
 *
 * Slittamento del piede in appoggio: per ogni piede in contatto con il pavimento in due tick
 * consecutivi si prende il vertice più basso della suola (box `g_piede_*` di athlete.xml: centro
 * (0,05; 0; −0,045) dalla caviglia, semi-assi 0,12 × 0,045 × 0,035) e se ne misura lo spostamento
 * orizzontale tra i due tick. Il vertice più basso è il punto su cui il piede fa perno: rullare dal
 * tallone alla punta (spinta) non conta come slittamento, scorrere sul suolo sì. Lo stesso vertice
 * deve restare il più basso nei due tick (altrimenti il campione è un cambio di perno, scartato).
 *
 * Grandezze per scenario: velocità di slittamento (mediana, 95° percentile, massimo) [m/s],
 * scorrimento cumulato per appoggio (somma degli spostamenti in un contatto continuo; massimo e
 * media) [m], compenetrazione massima piede-pavimento [m], valori finiti, velocità articolare
 * massima delle gambe [rad/s] e salto massimo del riferimento articolare tra due tick [rad].
 */
import type { Simulation } from '../src/sim/simulation';

const CORNERS: [number, number, number][] = [];
for (const sx of [-1, 1]) for (const sy of [-1, 1]) CORNERS.push([0.05 + 0.12 * sx, 0.045 * sy, -0.08]);

const LEG_JOINTS = ['anca_flex', 'anca_abd', 'anca_rot', 'ginocchio', 'caviglia_flex', 'caviglia_inv'];

interface FootTrack {
  inContact: boolean;
  corner: number;
  point: { x: number; y: number } | null;
  stancePath: number;
  stanceTicks: number;
}

const quantile = (a: number[], q: number) => {
  if (!a.length) return 0;
  const s = [...a].sort((x, y) => x - y);
  return s[Math.min(s.length - 1, Math.floor(q * (s.length - 1)))];
};

export interface SlipReport {
  samples: number;
  medianSlipSpeed: number;
  p95SlipSpeed: number;
  maxSlipSpeed: number;
  stances: number;
  meanStanceSlip: number;
  maxStanceSlip: number;
  maxPenetration: number;
  maxLegJointSpeed: number;
  maxLegTargetStep: number;
  finite: boolean;
  /** Scorrimento per appoggio raggruppato per etichetta (es. andatura alla fine dell'appoggio). */
  byTag: Record<string, { stances: number; mean: number; max: number }>;
}

export class FootSlipMeter {
  private readonly tracks: Record<'sx' | 'dx', FootTrack> = {
    sx: { inContact: false, corner: -1, point: null, stancePath: 0, stanceTicks: 0 },
    dx: { inContact: false, corner: -1, point: null, stancePath: 0, stanceTicks: 0 },
  };
  private readonly speeds: number[] = [];
  /** Slittamento dell'ultimo campione per piede [m/s] (null se il piede non era in appoggio continuo). */
  lastSlip: Record<'sx' | 'dx', number | null> = { sx: null, dx: null };
  private readonly stanceSlips: number[] = [];
  private readonly tagged: Record<string, number[]> = {};
  private tag = '';
  private maxPen = 0;
  private maxJointSpeed = 0;
  private maxTargetStep = 0;
  private finite = true;
  private prevTargets: number[] | null = null;
  private readonly footIds: Record<'sx' | 'dx', number>;
  private readonly footNames: Record<'sx' | 'dx', string>;
  private readonly dofs: number[];
  private readonly actuators: number[];

  constructor(
    private readonly sim: Simulation,
    playerIndex = 0,
  ) {
    const e = sim.engine;
    const p = sim.players[playerIndex].prefix;
    this.footNames = { sx: `${p}piede_sx`, dx: `${p}piede_dx` };
    this.footIds = { sx: e.bodyId(this.footNames.sx), dx: e.bodyId(this.footNames.dx) };
    const m = e.model;
    this.dofs = [];
    this.actuators = [];
    const names = e.actuatorNames();
    for (const side of ['sx', 'dx']) {
      for (const j of LEG_JOINTS) {
        this.dofs.push(m.jnt_dofadr[e.jointId(`${p}${j}_${side}`)]);
        this.actuators.push(names.indexOf(`${p}a_${j}_${side}`));
      }
    }
  }

  /** Tick escluso dalla misura (es. gambe del fondamentale): interrompe le serie consecutive. */
  skip(): void {
    for (const side of ['sx', 'dx'] as const) {
      const t = this.tracks[side];
      t.inContact = false;
      t.point = null;
      t.stancePath = 0;
      t.stanceTicks = 0;
    }
    this.prevTargets = null;
  }

  /** Da chiamare dopo ogni tick; `tag` etichetta gli appoggi che terminano in questo tick. */
  sample(tag = ''): void {
    this.tag = tag;
    const e = this.sim.engine;
    const dt = this.sim.config.dt;
    const contacts = e.observeContacts(true).samples;
    for (const side of ['sx', 'dx'] as const) {
      const name = this.footNames[side];
      const mine = contacts.filter((c) => (c.bodyA === name && c.bodyB === 'world') || (c.bodyB === name && c.bodyA === 'world'));
      for (const c of mine) this.maxPen = Math.max(this.maxPen, -(c.distance ?? 0));
      const on = mine.length > 0;
      const pos = e.bodyPosition(this.footIds[side]);
      const R = e.bodyRotation(this.footIds[side]);
      let best = -1;
      let bestZ = Infinity;
      let bx = 0;
      let by = 0;
      CORNERS.forEach(([x, y, z], k) => {
        const wz = pos.z + R[6] * x + R[7] * y + R[8] * z;
        if (wz < bestZ) {
          bestZ = wz;
          best = k;
          bx = pos.x + R[0] * x + R[1] * y + R[2] * z;
          by = pos.y + R[3] * x + R[4] * y + R[5] * z;
        }
      });
      const t = this.tracks[side];
      this.lastSlip[side] = null;
      if (on && t.inContact && t.point && t.corner === best) {
        const d = Math.hypot(bx - t.point.x, by - t.point.y);
        this.speeds.push(d / dt);
        this.lastSlip[side] = d / dt;
        t.stancePath += d;
        t.stanceTicks++;
      }
      if (!on && t.inContact) {
        if (t.stanceTicks > 20) {
          this.stanceSlips.push(t.stancePath);
          (this.tagged[this.tag] ??= []).push(t.stancePath);
        }
        t.stancePath = 0;
        t.stanceTicks = 0;
      }
      t.inContact = on;
      t.corner = best;
      t.point = { x: bx, y: by };
    }
    const qv = e.qvel();
    for (const d of this.dofs) this.maxJointSpeed = Math.max(this.maxJointSpeed, Math.abs(qv[d]));
    const ctrl = e.data.ctrl as Float64Array;
    const targets = this.actuators.map((a) => ctrl[a]);
    if (this.prevTargets) targets.forEach((v, k) => (this.maxTargetStep = Math.max(this.maxTargetStep, Math.abs(v - this.prevTargets![k]))));
    this.prevTargets = targets;
    if (e.findNonFinite()) this.finite = false;
  }

  report(): SlipReport {
    const stances = [...this.stanceSlips];
    for (const side of ['sx', 'dx'] as const) if (this.tracks[side].stanceTicks > 20) stances.push(this.tracks[side].stancePath);
    return {
      samples: this.speeds.length,
      medianSlipSpeed: quantile(this.speeds, 0.5),
      p95SlipSpeed: quantile(this.speeds, 0.95),
      maxSlipSpeed: this.speeds.length ? Math.max(...this.speeds) : 0,
      stances: stances.length,
      meanStanceSlip: stances.length ? stances.reduce((s, x) => s + x, 0) / stances.length : 0,
      maxStanceSlip: stances.length ? Math.max(...stances) : 0,
      maxPenetration: this.maxPen,
      maxLegJointSpeed: this.maxJointSpeed,
      maxLegTargetStep: this.maxTargetStep,
      finite: this.finite,
      byTag: Object.fromEntries(
        Object.entries(this.tagged).map(([k, a]) => [k, { stances: a.length, mean: a.reduce((x, y) => x + y, 0) / a.length, max: Math.max(...a) }]),
      ),
    };
  }
}
