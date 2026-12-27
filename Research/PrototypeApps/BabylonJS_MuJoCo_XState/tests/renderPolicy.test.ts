import { describe, expect, it } from 'vitest';
import { FrameLimiter, MAX_CANVAS_PIXELS, MAX_PIXEL_RATIO, pixelRatio } from '../src/view/renderPolicy';

/** Frequenza di disegno risultante su uno schermo a `hz`, con un po' di irregolarità dei frame. */
function drawnRate(hz: number): { fps: number; maxGapMs: number } {
  const limiter = new FrameLimiter();
  const seconds = 4;
  let drawn = 0;
  let last = 0;
  let maxGapMs = 0;
  for (let i = 0; i < hz * seconds; i++) {
    const t = (i * 1000) / hz + (i % 3) * 0.1;
    if (!limiter.accept(t)) continue;
    maxGapMs = Math.max(maxGapMs, t - last);
    last = t;
    drawn++;
  }
  return { fps: drawn / seconds, maxGapMs };
}

describe('limite della frequenza di disegno', () => {
  it.each([
    [30, 30],
    [60, 60],
    [75, 75],
    [120, 60],
    [144, 72],
    [165, 82.5],
    [240, 60],
  ])('schermo a %i Hz: circa %f fotogrammi al secondo, a cadenza regolare', (hz, fps) => {
    const r = drawnRate(hz);
    expect(Math.abs(r.fps - fps)).toBeLessThan(1);
    expect(r.maxGapMs).toBeLessThan(1000 / fps + 0.5);
  });
});

describe('risoluzione del canvas', () => {
  it('non riduce una finestra normale e limita densità e pixel totali', () => {
    expect(pixelRatio(1, 1200, 840)).toBe(1);
    expect(pixelRatio(1.25, 1200, 840)).toBe(1.25);
    expect(pixelRatio(2, 1200, 840)).toBe(MAX_PIXEL_RATIO);
    const big = pixelRatio(2, 3400, 2000);
    expect(big * big * 3400 * 2000).toBeCloseTo(MAX_CANVAS_PIXELS, 0);
  });

  it('resta valida con densità o dimensioni non ancora note', () => {
    expect(pixelRatio(0, 0, 0)).toBe(1);
    expect(pixelRatio(NaN, 800, 600)).toBe(1);
  });
});
