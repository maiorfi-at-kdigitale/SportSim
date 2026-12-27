/**
 * Regole che limitano il lavoro chiesto alla GPU senza toccare la simulazione: quanti pixel disegnare e
 * quanti fotogrammi al secondo (vedi ../../../PROFILAZIONE_FRAME_RATE.md).
 */

/** Densità massima del canvas rispetto ai pixel CSS: oltre, la differenza è minima. */
export const MAX_PIXEL_RATIO = 1.5;
/** Pixel massimi del canvas: una finestra 1920×1200 passa intatta, le più grandi sono ridotte. */
export const MAX_CANVAS_PIXELS = 2_500_000;
/** Frequenza di disegno sotto cui non si scende mai volontariamente [Hz]. */
export const TARGET_FPS = 60;

/** Pixel del canvas per pixel CSS, dati densità dello schermo e dimensioni CSS della scena. */
export function pixelRatio(devicePixelRatio: number, cssWidth: number, cssHeight: number, maxRatio = MAX_PIXEL_RATIO): number {
  const wanted = Math.min(devicePixelRatio > 0 ? devicePixelRatio : 1, maxRatio);
  const area = cssWidth * cssHeight;
  return area > 0 ? Math.min(wanted, Math.sqrt(MAX_CANVAS_PIXELS / area)) : wanted;
}

/**
 * Schermi oltre 60 Hz: salta un frame se anche il successivo arriverebbe entro 1/60 s dall'ultimo
 * disegnato. La cadenza resta regolare e mai sotto 60 Hz: 60→60, 75→75, 120→60, 144→72, 240→60.
 */
export class FrameLimiter {
  private lastCall: number | null = null;
  private lastDrawn: number | null = null;

  /** `t` = istante del frame [ms]; true se va disegnato. */
  accept(t: number): boolean {
    const interval = this.lastCall === null ? Infinity : t - this.lastCall;
    this.lastCall = t;
    if (this.lastDrawn !== null && t - this.lastDrawn + interval <= 1000 / TARGET_FPS + 1) return false;
    this.lastDrawn = t;
    return true;
  }
}

/** Antialiasing 4× solo a densità normale: con pixel già fitti raddoppierebbe il lavoro senza vantaggi visibili. */
export function needsAntialias(devicePixelRatio: number): boolean {
  return !(devicePixelRatio >= 1.5);
}

export interface QualityLevel {
  maxPixelRatio: number;
  /** Riduzione ulteriore della risoluzione per lato. */
  scale: number;
  /** Ombre calcolate; altrimenti una macchia a terra sotto ogni uomo. */
  shadows: boolean;
}

/** Livelli di qualità, dal migliore al più leggero. */
export const QUALITY_LEVELS: readonly QualityLevel[] = [
  { maxPixelRatio: MAX_PIXEL_RATIO, scale: 1, shadows: true },
  { maxPixelRatio: 1, scale: 1, shadows: false },
  { maxPixelRatio: 1, scale: 0.7, shadows: false },
];

/** Tempo per fotogramma, esclusa la fisica, oltre cui è il disegno a impedire 45 fotogrammi al secondo [ms]. */
const SLOW_RENDER_MS = 22;
/** Fotogrammi di assestamento dopo un cambio di livello (compilazione degli shader) e durata della misura [ms]. */
const SETTLE_FRAMES = 20;
const WINDOW_MS = 1500;
/** Pausa più lunga di un fotogramma lento (scheda nascosta, cambio di formazione): non si conta [ms]. */
const MAX_FRAME_MS = 1000;

/**
 * Riduce la qualità grafica se è il disegno, non la fisica, a tenere basso il frame rate. Se nemmeno il
 * livello più leggero migliora almeno del 15 % (es. schermo limitato a 30 Hz) torna alla qualità piena e si ferma.
 */
export class QualityGovernor {
  level = 0;
  private done = false;
  private skip = SETTLE_FRAMES;
  private time = 0;
  private physics = 0;
  private frames = 0;
  private initialMs = 0;

  /** Un fotogramma disegnato: intervallo dal precedente e tempo della fisica [ms]. Restituisce il livello da usare. */
  sample(intervalMs: number, physicsMs: number): number {
    if (this.done || !(intervalMs > 0) || intervalMs > MAX_FRAME_MS) return this.level;
    if (this.skip > 0) {
      this.skip--;
      return this.level;
    }
    this.time += intervalMs;
    this.physics += physicsMs;
    this.frames++;
    if (this.time < WINDOW_MS || this.frames < 5) return this.level;
    const mean = (this.time - this.physics) / this.frames;
    this.time = this.physics = this.frames = 0;
    if (this.level === 0) this.initialMs = mean;
    const lightest = this.level === QUALITY_LEVELS.length - 1;
    if (mean > SLOW_RENDER_MS && !lightest) this.level++;
    else if (lightest) {
      this.done = true;
      if (mean * 1.15 > this.initialMs) this.level = 0;
    }
    this.skip = SETTLE_FRAMES;
    return this.level;
  }
}
