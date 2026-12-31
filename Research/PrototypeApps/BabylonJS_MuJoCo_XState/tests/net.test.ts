import { describe, expect, it } from 'vitest';
import { ElasticNet } from '../src/sim/net';

const DT = 0.001;
const MASS = 0.27;

/** Pallone lanciato orizzontalmente (senza gravità) contro la rete, finché torna o la supera. */
function shoot(tension: number, speed: number, z = 1.9, height = 2.4) {
  const net = new ElasticNet();
  net.tension = tension;
  net.height = height;
  const p = { x: -0.5, y: 0, z };
  const v = { x: speed, y: 0, z: 0 };
  let deflection = 0;
  let deepest = -Infinity;
  for (let i = 0; i < 1500; i++) {
    const f = net.step(p, v, DT);
    v.x += (f.x / MASS) * DT;
    v.z += (f.z / MASS) * DT;
    p.x += v.x * DT;
    p.z += v.z * DT;
    deflection = Math.max(deflection, net.maxDeflection());
    deepest = Math.max(deepest, p.x);
  }
  return { p, v, deflection, deepest, net };
}

describe('rete elastica', () => {
  it('cede e respinge il pallone perdendo energia, senza lasciarlo passare', () => {
    const r = shoot(400, 10);
    expect(r.deflection).toBeGreaterThan(0.03);
    expect(r.deflection).toBeLessThan(1);
    expect(r.p.x).toBeLessThan(0);
    expect(r.v.x).toBeLessThan(0);
    expect(Math.abs(r.v.x)).toBeLessThan(8);
  });

  it('con meno tensione si deforma di più', () => {
    expect(shoot(100, 10).deflection).toBeGreaterThan(shoot(1000, 10).deflection * 1.3);
  });

  it.each([100, 1000])('resta stabile e torna piatta a tensione %i', (tension) => {
    const r = shoot(tension, 30);
    expect(Number.isFinite(r.p.x + r.v.x + r.deflection)).toBe(true);
    expect(r.p.x).toBeLessThan(0);
    for (let i = 0; i < 4000; i++) r.net.step({ x: 5, y: 0, z: 0 }, { x: 0, y: 0, z: 0 }, DT);
    expect(r.net.maxDeflection()).toBe(0);
  });

  it('segue l’altezza configurata: sopra il nastro e sotto il bordo il pallone passa', () => {
    expect(shoot(400, 10, 2.6).p.x).toBeGreaterThan(1);
    expect(shoot(400, 10, 2.6, 3).p.x).toBeLessThan(0);
    expect(shoot(400, 10, 1.2).p.x).toBeGreaterThan(1);
  });
});
