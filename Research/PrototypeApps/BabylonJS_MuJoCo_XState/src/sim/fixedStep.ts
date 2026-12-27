/**
 * Accumulatore a passo fisso. Il tempo reale del frame (limitato a `maxFrameDelta`) viene
 * scalato per la velocità di riproduzione e consumato in passi di durata `dt` invariata.
 * Oltre `maxSubsteps` passi per frame, o oltre il tempo di calcolo concesso, il tempo residuo viene
 * scartato: niente recuperi illimitati (la simulazione rallenta, il frame rate no).
 */
export class FixedStepAccumulator {
  private acc = 0;
  /** Velocità di riproduzione (es. 0,25 o 1). Non modifica `dt`. */
  speed = 1;
  /** Tempo simulato scartato in totale per evitare recuperi illimitati [s]. */
  droppedTime = 0;

  constructor(
    readonly dt: number,
    readonly maxSubsteps: number,
    readonly maxFrameDelta: number,
  ) {}

  /**
   * Avanza di `realDelta` secondi reali invocando `step` a passo fisso.
   * `step` restituisce false per interrompere (es. simulazione non più in esecuzione); `withinBudget`,
   * controllato dopo ogni passo, restituisce false quando il tempo di calcolo del frame è esaurito.
   */
  advance(realDelta: number, step: () => boolean, withinBudget: () => boolean = () => true): number {
    const d = Math.min(Math.max(Number.isFinite(realDelta) ? realDelta : 0, 0), this.maxFrameDelta);
    this.acc += d * this.speed;
    let steps = 0;
    // Tolleranza per l'errore di arrotondamento della somma di delta in virgola mobile.
    const eps = this.dt * 1e-6;
    while (this.acc >= this.dt - eps && steps < this.maxSubsteps) {
      if (!step()) {
        this.acc = 0;
        return steps;
      }
      this.acc -= this.dt;
      steps++;
      if (!withinBudget()) break;
    }
    if (this.acc >= this.dt - eps) {
      const keep = Math.max(this.acc - Math.floor((this.acc + eps) / this.dt) * this.dt, 0);
      this.droppedTime += this.acc - keep;
      this.acc = keep;
    }
    return steps;
  }

  reset(): void {
    this.acc = 0;
    this.droppedTime = 0;
  }
}
