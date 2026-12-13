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
  /** Distanza orizzontale del centro pallone dalla verticale della sommità della testa [m]. */
  horizontalError: number;
  handBallContacts: number;
  /** Durata del contatto in corso [s] (0 se assente). */
  contactDuration: number;
  phase: string;
  state: string;
  /** Presa temporanea attiva nel passo. */
  grip: boolean;
  /** Modulo dell'assistenza orizzontale applicata nel passo [N]. */
  assistForce: number;
  /** Modulo della forza non gravitazionale sul pallone durante contatto/presa [N]. */
  handForce: number;
}

export interface CycleMetrics {
  index: number;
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
  /** Errore orizzontale massimo durante il volo [m]. */
  horizontalError: number;
  /** Il ciclo ha usato la presa temporanea. */
  assisted: boolean;
  releaseSpeed: number;
  releaseHeight: number;
  /** Tick di volo con presa attiva (deve essere 0). */
  flightAssistTicks: number;
  startTick: number;
  endTick: number;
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
  maxHorizontal: number;
  flightAssistTicks: number;
  inFlight: boolean;
}

export class Telemetry {
  readonly samples: RingBuffer<TelemetrySample>;
  readonly cycles: RingBuffer<CycleMetrics>;
  private cycleIndex = 0;
  tickDurationsMs: RingBuffer<number>;

  constructor(capacity: number, cycleCapacity: number) {
    this.samples = new RingBuffer(capacity);
    this.cycles = new RingBuffer(cycleCapacity);
    this.tickDurationsMs = new RingBuffer(4096);
  }

  record(s: TelemetrySample): void {
    this.samples.push(s);
  }

  closeCycle(c: Omit<CycleMetrics, 'index'>): CycleMetrics {
    const m = { ...c, index: ++this.cycleIndex };
    this.cycles.push(m);
    return m;
  }

  clear(): void {
    this.samples.clear();
    this.cycles.clear();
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
