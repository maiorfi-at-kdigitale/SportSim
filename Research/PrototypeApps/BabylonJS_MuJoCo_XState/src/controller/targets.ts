/** Generatore pseudo-casuale riproducibile (mulberry32): stessi target a ogni reset con lo stesso seme. */
export function mulberry32(seed: number): () => number {
  let a = seed >>> 0;
  return () => {
    a = (a + 0x6d2b79f5) >>> 0;
    let t = a;
    t = Math.imul(t ^ (t >>> 15), t | 1);
    t ^= t + Math.imul(t ^ (t >>> 7), t | 61);
    return ((t ^ (t >>> 14)) >>> 0) / 4294967296;
  };
}

/**
 * Quote target dei rilanci: nominale + N(0, σ²), gaussiana troncata a ±maxDeviation
 * (con σ = maxDeviation/3 i campioni scartati sono lo 0,27 %). Box-Muller con rifiuto.
 */
export class TargetSampler {
  private rand: () => number;

  constructor(
    readonly nominal: number,
    readonly sigma: number,
    readonly maxDeviation: number,
    private readonly seed: number,
  ) {
    this.rand = mulberry32(seed);
  }

  reset(): void {
    this.rand = mulberry32(this.seed);
  }

  /** Scostamento gaussiano troncato [m]. */
  deviation(): number {
    if (this.sigma <= 0) return 0;
    for (;;) {
      const u1 = Math.max(this.rand(), Number.EPSILON);
      const u2 = this.rand();
      const z = Math.sqrt(-2 * Math.log(u1)) * Math.cos(2 * Math.PI * u2);
      const d = z * this.sigma;
      if (Math.abs(d) <= this.maxDeviation) return d;
    }
  }

  next(): number {
    return this.nominal + this.deviation();
  }

  get max(): number {
    return this.nominal + this.maxDeviation;
  }
}

/**
 * Deriva orizzontale per rilancio [m/s]: componenti x/y gaussiane indipendenti N(0, σ²), con modulo
 * troncato a `max` (rifiuto). Generatore riproducibile, separato da quello delle quote target.
 */
export class DriftSampler {
  private rand: () => number;

  constructor(
    readonly sigma: number,
    readonly max: number,
    private readonly seed: number,
  ) {
    this.rand = mulberry32(seed);
  }

  reset(): void {
    this.rand = mulberry32(this.seed);
  }

  next(): { x: number; y: number } {
    if (this.sigma <= 0 || this.max <= 0) return { x: 0, y: 0 };
    for (;;) {
      const u1 = Math.max(this.rand(), Number.EPSILON);
      const u2 = this.rand();
      const r = Math.sqrt(-2 * Math.log(u1)) * this.sigma;
      const x = r * Math.cos(2 * Math.PI * u2);
      const y = r * Math.sin(2 * Math.PI * u2);
      if (Math.hypot(x, y) <= this.max) return { x, y };
    }
  }
}
