/** Buffer circolare a capacità fissa: le voci più vecchie vengono sovrascritte. */
export class RingBuffer<T> {
  private readonly items: (T | undefined)[];
  private head = 0;
  private count = 0;

  constructor(readonly capacity: number) {
    if (!Number.isInteger(capacity) || capacity <= 0) throw new Error('Capacità non valida');
    this.items = new Array<T | undefined>(capacity);
  }

  push(item: T): void {
    this.items[this.head] = item;
    this.head = (this.head + 1) % this.capacity;
    if (this.count < this.capacity) this.count++;
  }

  get size(): number {
    return this.count;
  }

  last(): T | undefined {
    return this.count ? this.items[(this.head - 1 + this.capacity) % this.capacity] : undefined;
  }

  /** Le ultime `n` voci, dalla più vecchia alla più recente, senza copiare l'intero buffer. */
  lastN(n: number): T[] {
    const k = Math.min(Math.max(0, Math.floor(n)), this.count);
    const out: T[] = [];
    for (let i = k; i > 0; i--) out.push(this.items[(this.head - i + this.capacity) % this.capacity] as T);
    return out;
  }

  toArray(): T[] {
    const out: T[] = [];
    const start = (this.head - this.count + this.capacity) % this.capacity;
    for (let i = 0; i < this.count; i++) out.push(this.items[(start + i) % this.capacity] as T);
    return out;
  }

  clear(): void {
    this.items.fill(undefined);
    this.head = 0;
    this.count = 0;
  }
}

export interface TelemetrySample {
  tick: number;
  time: number;
  ballZ: number;
  ballVz: number;
  /** Distanza orizzontale del centro pallone dal punto ideale di ricezione corrente [m]. */
  horizontalError: number;
  handBallContacts: number;
  /** Durata del contatto in corso [s] (0 se assente). */
  contactDuration: number;
  phase: string;
  state: string;
  /** Stato della sottomacchina della locomozione: andatura e appoggio (es. `walking.leftStance`). */
  locomotion: string | null;
  /** Andatura realizzata dallo stato locomotorio e velocità richiesta dopo la politica [m/s]. */
  gait?: string;
  requestedSpeed?: number;
  /** Scarto dei limiti d'escursione sulle caviglie in appoggio (bersaglio analitico) [m]. */
  stanceClamp?: number;
  /** Stato balistico del pallone (`rising`, `falling`, `held`). */
  ball: string | null;
  /** Piedi al suolo misurati dai contatti del solver. */
  feet: 'none' | 'sx' | 'dx' | 'both';
  /** Quota target del rilancio corrente [m]. */
  targetZ: number;
  /** Presa temporanea attiva nel passo. */
  grip: boolean;
  /** Modulo dell'assistenza orizzontale applicata nel passo [N]. */
  assistForce: number;
  /** Modulo della forza non gravitazionale sul pallone durante contatto/presa [N]. */
  handForce: number;
  /** Posa misurata del bacino nel piano [m, m, rad] e velocità di riferimento [m/s]. */
  bodyX: number;
  bodyY: number;
  bodyYaw: number;
  bodySpeed: number;
  /** Postura che seleziona la politica di moto (`run`, `receive`, `hold`). */
  posture: string;
  /** Esito dell'inseguimento del pallone (null se non richiesto). */
  intercept: string | null;
  /** Generazione (identità) della palla attiva. */
  ballGeneration: number;
  /** Squadra: uomo descritto dai campi `body*`, ricevitore e lanciatore correnti (assenti nella modalità singola). */
  player?: number;
  interceptor?: number | null;
  thrower?: number | null;
}

/** Evento del ciclo di vita della palla. */
export interface BallEvent {
  tick: number;
  time: number;
  generation: number;
  /** `retired`: la palla persa passa al deposito dei palloni a terra (`reason` = corpo che la continua). */
  event: 'lost' | 'grounded' | 'retired' | 'respawned' | 'pass' | 'spike' | 'dig' | 'formation' | 'technique';
  reason?: string;
  /** Squadra: lanciatore e destinatario del rilancio (`pass`), numero di uomini (`formation`). */
  thrower?: number;
  destination?: number;
  players?: number;
  /** Scelta del fondamentale (`technique`): ricevitore, gesto; `reason` = classe della ricezione. */
  player?: number;
  technique?: 'palleggio' | 'bagher' | 'schiacciata';
  grounded?: boolean;
  probability?: number;
  position: { x: number; y: number; z: number };
}

export interface CycleMetrics {
  index: number;
  /** Quota target estratta per questo rilancio [m]. */
  target: number;
  /** Quota massima del centro pallone nel volo successivo al rilascio [m]. */
  apex: number;
  apexError: number;
  /** Durata del contatto mani-pallone (contatti del solver o presa attiva) [s]. */
  contactDuration: number;
  /** Durata della presa temporanea (vincolo attivo) [s]. */
  gripDuration: number;
  /** Forza massima mani->pallone (contatto + presa) [N]. */
  peakHandForce: number;
  /** Impulso dell'assistenza orizzontale nel contatto [N·s]. */
  assistImpulse: number;
  /**
   * Distanza orizzontale tra pallone e punto ideale di ricezione al contatto che chiude il volo [m]
   * (precisione dell'inseguimento); per un ciclo perso, alla perdita.
   */
  horizontalError: number;
  /** Deriva orizzontale estratta per il rilancio [m/s] e se imposta dallo scenario forzato. */
  drift: { x: number; y: number };
  forcedDrift: boolean;
  /** Velocità orizzontale misurata del pallone al rilascio [m/s]. */
  releaseVelocityXY: { x: number; y: number };
  /** Perturbazione effettiva: velocità di rilascio meno la componente di ricentraggio [m/s]. */
  effectiveDrift: { x: number; y: number };
  /** Spostamento del corpo durante il volo [m]. */
  bodyTravel: number;
  /** Il volo si è concluso con la perdita del pallone (nessuna ricezione). */
  lost: boolean;
  /** Generazione della palla del ciclo. */
  generation: number;
  /** Il ciclo ha usato la presa temporanea. */
  assisted: boolean;
  releaseSpeed: number;
  releaseHeight: number;
  /** Tick di volo con presa attiva (deve essere 0). */
  flightAssistTicks: number;
  /** Le braccia hanno raggiunto la posa di riposo durante il volo. */
  restReached: boolean;
  /** Quota minima dei palmi durante il volo [m] (braccia lungo i fianchi). */
  minPalmZ: number;
  /** Anticipo con cui le braccia erano pronte in ricezione prima del contatto successivo [s]. */
  readyLead: number;
  startTick: number;
  endTick: number;
  /** Squadra: chi ha rilanciato, il destinatario estratto e chi ha effettivamente ricevuto (null se persa). */
  thrower?: number;
  destination?: number | null;
  receiver?: number | null;
  /** Fondamentale con cui è stato eseguito il rilancio che apre il ciclo. */
  technique?: 'palleggio' | 'bagher' | 'schiacciata';
}

export interface CycleInProgress {
  firstContactTick: number;
  lastContactTick: number;
  gripTicks: number;
  peakHandForce: number;
  assistImpulse: number;
  releaseSpeed: number;
  releaseHeight: number;
  apex: number;
  flightAssistTicks: number;
  drift: { x: number; y: number };
  forcedDrift: boolean;
  recenter: { x: number; y: number };
  releaseVelocityXY: { x: number; y: number };
  bodyAtRelease: { x: number; y: number };
  generation: number;
  inFlight: boolean;
  target: number;
  restReached: boolean;
  minPalmZ: number;
  /** Tempo d'ingresso in `load` (o `anticipate` senza salto) durante il volo (NaN se non raggiunto). */
  readyAt: number;
  /** Squadra: lanciatore, destinatario e posa di tutti gli uomini al rilascio. */
  thrower?: number;
  destination?: number | null;
  technique: 'palleggio' | 'bagher' | 'schiacciata';
  bodiesAtRelease?: Record<number, { x: number; y: number }>;
}

/** Transizione di una regione della macchina a stati. */
export interface TransitionRecord {
  tick: number;
  time: number;
  region: string;
  from: string | null;
  to: string | null;
  event: string;
  /** Squadra: uomo a cui appartiene la macchina a stati (assente nella modalità singola). */
  player?: number;
}

export class Telemetry {
  readonly samples: RingBuffer<TelemetrySample>;
  readonly cycles: RingBuffer<CycleMetrics>;
  readonly transitions: RingBuffer<TransitionRecord>;
  readonly ballEvents: RingBuffer<BallEvent>;
  /** Tick trascorsi in ciascuno stato foglia attivo (percorso completo) e numero di ingressi. */
  readonly stateTicks = new Map<string, number>();
  readonly stateEntries = new Map<string, number>();
  private cycleIndex = 0;
  tickDurationsMs: RingBuffer<number>;

  constructor(capacity: number, cycleCapacity: number, transitionCapacity = 4096) {
    this.samples = new RingBuffer(capacity);
    this.cycles = new RingBuffer(cycleCapacity);
    this.transitions = new RingBuffer(transitionCapacity);
    this.ballEvents = new RingBuffer(1024);
    this.tickDurationsMs = new RingBuffer(4096);
  }

  record(s: TelemetrySample): void {
    this.samples.push(s);
  }

  recordTransition(t: TransitionRecord): void {
    this.transitions.push(t);
    if (t.to) this.stateEntries.set(`${t.region}:${t.to}`, (this.stateEntries.get(`${t.region}:${t.to}`) ?? 0) + 1);
  }

  /** Conta un tick per ciascuno stato foglia attivo. */
  countStates(paths: readonly string[]): void {
    for (const p of paths) this.stateTicks.set(p, (this.stateTicks.get(p) ?? 0) + 1);
  }

  closeCycle(c: Omit<CycleMetrics, 'index'>): CycleMetrics {
    const m = { ...c, index: ++this.cycleIndex };
    this.cycles.push(m);
    return m;
  }

  clear(): void {
    this.samples.clear();
    this.cycles.clear();
    this.transitions.clear();
    this.ballEvents.clear();
    this.stateTicks.clear();
    this.stateEntries.clear();
    this.tickDurationsMs.clear();
    this.cycleIndex = 0;
  }

  export(extra: Record<string, unknown> = {}): string {
    return JSON.stringify(
      {
        generatedAt: new Date().toISOString(),
        ...extra,
        tickDurationMs: percentiles(this.tickDurationsMs.toArray()),
        cycles: this.cycles.toArray(),
        stateTicks: Object.fromEntries(this.stateTicks),
        stateEntries: Object.fromEntries(this.stateEntries),
        transitions: this.transitions.toArray(),
        ballEvents: this.ballEvents.toArray(),
        samples: this.samples.toArray(),
      },
      null,
      0,
    );
  }
}

export function percentiles(values: number[]): { p50: number; p95: number; n: number } {
  if (!values.length) return { p50: NaN, p95: NaN, n: 0 };
  const s = [...values].sort((a, b) => a - b);
  const q = (p: number) => s[Math.min(s.length - 1, Math.floor(p * (s.length - 1)))];
  return { p50: q(0.5), p95: q(0.95), n: s.length };
}
