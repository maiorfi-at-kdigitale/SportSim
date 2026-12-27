/**
 * Regole che limitano il lavoro chiesto alla GPU senza toccare la simulazione: quanti pixel disegnare e
 * quanti fotogrammi al secondo (vedi ../../../PROFILAZIONE_FRAME_RATE.md).
 */

/** Densità massima del canvas rispetto ai pixel CSS: oltre, con l'antialiasing 4×, la differenza è minima. */
export const MAX_PIXEL_RATIO = 1.5;
/** Pixel massimi del canvas: 2560×1440 pieno passa quasi intatto, una finestra 4K viene ridotta. */
export const MAX_CANVAS_PIXELS = 3_200_000;
/** Frequenza di disegno sotto cui non si scende mai volontariamente [Hz]. */
export const TARGET_FPS = 60;

/** Pixel del canvas per pixel CSS, dati densità dello schermo e dimensioni CSS della scena. */
export function pixelRatio(devicePixelRatio: number, cssWidth: number, cssHeight: number): number {
  const wanted = Math.min(devicePixelRatio > 0 ? devicePixelRatio : 1, MAX_PIXEL_RATIO);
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
