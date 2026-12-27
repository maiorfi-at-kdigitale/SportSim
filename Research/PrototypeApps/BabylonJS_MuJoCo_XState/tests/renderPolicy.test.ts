import { describe, expect, it } from 'vitest';
import { FrameLimiter, MAX_CANVAS_PIXELS, MAX_PIXEL_RATIO, QUALITY_LEVELS, QualityGovernor, pixelRatio } from '../src/view/renderPolicy';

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

describe('qualità adattiva', () => {
  /** Simula `frames` fotogrammi: durata del disegno per livello, più la fisica. */
  const run = (render: readonly number[], physics = 5, frames = 2000) => {
    const g = new QualityGovernor();
    for (let i = 0; i < frames; i++) g.sample(render[g.level] + physics, physics);
    return g.level;
  };

  it('resta piena se il disegno è veloce, anche quando è la fisica a pesare', () => {
    expect(run([12, 8, 6])).toBe(0);
    expect(run([12, 8, 6], 60)).toBe(0);
  });

  it('scende solo quanto basta', () => {
    expect(run([40, 15, 10])).toBe(1);
    expect(run([80, 50, 30])).toBe(QUALITY_LEVELS.length - 1);
  });

  it('torna piena se ridurre non serve (schermo a 30 Hz)', () => {
    expect(run([33, 33, 33])).toBe(0);
  });

  it('ignora le pause lunghe (scheda nascosta)', () => {
    const g = new QualityGovernor();
    for (let i = 0; i < 200; i++) g.sample(5000, 0);
    expect(g.level).toBe(0);
  });
});
