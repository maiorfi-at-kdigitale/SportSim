import { describe, expect, it } from 'vitest';
import { percentiles, RingBuffer } from '../src/telemetry/telemetry';
import { FixedStepAccumulator } from '../src/sim/fixedStep';

describe('ring buffer', () => {
  it('mantiene solo le ultime N voci in ordine', () => {
    const r = new RingBuffer<number>(3);
    for (let i = 1; i <= 5; i++) r.push(i);
    expect(r.size).toBe(3);
    expect(r.toArray()).toEqual([3, 4, 5]);
    expect(r.last()).toBe(5);
    r.clear();
    expect(r.toArray()).toEqual([]);
  });
  it('rifiuta capacità non valide', () => {
    expect(() => new RingBuffer(0)).toThrow();
  });
  it('percentili', () => {
    expect(percentiles([5, 1, 3, 2, 4])).toMatchObject({ p50: 3, n: 5 });
  });
});

describe('accumulatore a passo fisso', () => {
  it('dt invariato: la velocità 0,25x riduce i passi, non la loro durata', () => {
    const a = new FixedStepAccumulator(0.001, 1000, 0.1);
    let n = 0;
    a.advance(0.05, () => (n++, true));
    expect(n).toBe(50);
    a.speed = 0.25;
    n = 0;
    a.advance(0.04, () => (n++, true));
    expect(n).toBe(10);
    expect(a.dt).toBe(0.001);
  });
  it('limita i sottopassi e scarta il recupero oltre il limite', () => {
    const a = new FixedStepAccumulator(0.001, 20, 0.1);
    let n = 0;
    a.advance(5, () => (n++, true)); // frame enorme (tab rimasta in background)
    expect(n).toBe(20);
    expect(a.droppedTime).toBeCloseTo(0.08, 6);
    n = 0;
    a.advance(0, () => (n++, true));
    expect(n).toBe(0);
  });
  it('si ferma quando il passo segnala che la simulazione non è più in esecuzione', () => {
    const a = new FixedStepAccumulator(0.001, 100, 0.1);
    let n = 0;
    expect(a.advance(0.05, () => ++n < 3)).toBe(2);
  });
  it('ignora delta non finiti o negativi', () => {
    const a = new FixedStepAccumulator(0.001, 100, 0.1);
    let n = 0;
    a.advance(Number.NaN, () => (n++, true));
    a.advance(-1, () => (n++, true));
    expect(n).toBe(0);
  });
});
