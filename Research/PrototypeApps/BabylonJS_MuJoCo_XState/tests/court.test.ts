import { describe, expect, it } from 'vitest';
import {
  BALL_RADIUS,
  COURT,
  NET,
  chooseAttackTarget,
  drawSet,
  insideCourt,
  launchOverNet,
  launchToApex,
  launchToCatch,
  readAttack,
  sideSlots,
  touchesAntenna,
} from '../src/sim/court';
import { mulberry32 } from '../src/sim/passing';

const G = 9.81;

describe('campo e schieramento', () => {
  it('misure FIVB di campo, rete e antenne', () => {
    expect([COURT.halfLength * 2, COURT.halfWidth * 2, COURT.attackLine]).toEqual([18, 9, 3]);
    expect([NET.width, NET.depth, NET.mesh, NET.antennaLength, NET.antennaAbove, NET.stripe]).toEqual([9.5, 1, 0.1, 1.8, 0.8, 0.1]);
  });

  it.each([1, 2, 3, 4, 5, 6])('%i uomini per lato: seconda linea (3–9 m) coperta in modo uniforme', (n) => {
    for (const side of [0, 1] as const) {
      const slots = sideSlots(n, side);
      expect(slots).toHaveLength(n);
      const sign = side === 0 ? -1 : 1;
      const back = n >= 3 ? slots.slice(1) : slots;
      for (const p of back) {
        expect(sign * p.x).toBeGreaterThanOrEqual(3);
        expect(sign * p.x).toBeLessThanOrEqual(9);
        expect(Math.abs(p.y)).toBeLessThanOrEqual(COURT.halfWidth);
        // rivolti alla rete
        expect(Math.cos(p.yaw)).toBeCloseTo(-sign, 9);
      }
      // baricentro al centro della seconda linea (entro 1 m) e simmetria laterale
      expect(Math.abs(back.reduce((a, p) => a + Math.abs(p.x), 0) / back.length - 6)).toBeLessThanOrEqual(1);
      expect(back.reduce((a, p) => a + p.y, 0)).toBeCloseTo(0, 9);
    }
  });

  it('con almeno 3 uomini uno alza a 1 m dalla rete, spalle alla rete', () => {
    const [a] = sideSlots(3, 0);
    const [b] = sideSlots(3, 1);
    expect([a.x, a.y, b.x, b.y]).toEqual([-1, 0, 1, 0]);
    expect(Math.cos(a.yaw)).toBeCloseTo(-1);
    expect(Math.cos(b.yaw)).toBeCloseTo(1);
    expect(Math.abs(sideSlots(2, 0)[0].x)).toBeGreaterThan(2);
  });
});

describe('traiettorie', () => {
  it('alzata: apice alto fra 5 e 6 m (media 5,5) dentro il rettangolo della propria metà campo', () => {
    const rng = mulberry32(1);
    let apex = 0;
    let depth = 0;
    for (let i = 0; i < 4000; i++) {
      const s = drawSet(0, rng);
      expect(s.apex).toBeGreaterThanOrEqual(5);
      expect(s.apex).toBeLessThanOrEqual(6);
      expect(s.depth).toBeGreaterThanOrEqual(0);
      expect(s.depth).toBeLessThanOrEqual(4);
      expect(s.x).toBeLessThan(0);
      expect(-s.x).toBeLessThanOrEqual(Math.max(0.45, s.depth));
      expect(Math.abs(s.y)).toBeLessThanOrEqual(COURT.halfWidth);
      apex += s.apex / 4000;
      depth += s.depth / 4000;
    }
    expect(apex).toBeCloseTo(5.5, 1);
    expect(depth).toBeCloseTo(2, 1);
  });

  it('il lancio raggiunge l’apice richiesto sopra il punto, o la quota di ricezione dopo l’apice', () => {
    const from = { x: -1, y: 0, z: 2 };
    const v = launchToApex(from, { x: -2, y: 1 }, 3.5, G);
    const t = v.z / G;
    expect(from.x + v.x * t).toBeCloseTo(-2);
    expect(from.y + v.y * t).toBeCloseTo(1);
    expect(from.z + (v.z * v.z) / (2 * G)).toBeCloseTo(3.5);
    const c = launchToCatch(from, { x: -3, y: -1 }, 5, 2.2, G);
    expect(from.x + c.v.x * c.time).toBeCloseTo(-3);
    expect(from.z + c.v.z * c.time - (G * c.time ** 2) / 2).toBeCloseTo(2.2);
  });

  it('l’attacco scavalca la rete e cade sul bersaglio; il bersaglio sta lontano dai difensori', () => {
    const rng = mulberry32(2);
    const defenders = [{ x: 3, y: 3 }];
    for (const from of [{ x: -1, y: 0, z: 3.2 }, { x: -4, y: 2, z: 2.6 }, { x: -6, y: -3, z: 1 }]) {
      const target = chooseAttackTarget(from, 1, defenders, 2.4, G, 16, rng);
      expect(insideCourt(target)).toBe(true);
      expect(target.x).toBeGreaterThan(0);
      const { v, time } = launchOverNet(from, target, 2.4, G, 16);
      const atNet = -from.x / v.x;
      expect(from.z + v.z * atNet - (G * atNet ** 2) / 2).toBeGreaterThan(2.4 + BALL_RADIUS);
      expect(from.z + v.z * time - (G * time ** 2) / 2).toBeCloseTo(BALL_RADIUS);
    }
  });

  it('antenne: tocco sull’asticella, non al centro né sopra la sua cima', () => {
    expect(touchesAntenna({ x: 0.05, y: 4.5, z: 3 }, 2.4)).toBe(true);
    expect(touchesAntenna({ x: 0, y: -4.42, z: 1.5 }, 2.4)).toBe(true);
    expect(touchesAntenna({ x: 0, y: 0, z: 3 }, 2.4)).toBe(false);
    expect(touchesAntenna({ x: 0, y: 4.5, z: 3.4 }, 2.4)).toBe(false);
  });
});

describe('lettura della rincorsa', () => {
  const homes = [
    { x: 6, y: -2.25 },
    { x: 6, y: 2.25 },
  ];
  const contact = { x: -1, y: 0 };

  it('i difensori si spostano dalla parte verso cui è girato il busto, a profondità diverse', () => {
    const left = readAttack(contact, 0.4, 1, homes);
    const right = readAttack(contact, -0.4, 1, homes);
    expect(left[0].y).toBeGreaterThan(right[0].y);
    expect(left[1].y).toBeGreaterThan(right[1].y);
    expect(left[0].x).not.toBeCloseTo(left[1].x);
    for (const p of [...left, ...right]) {
      expect(insideCourt(p)).toBe(true);
      expect(p.x).toBeGreaterThan(COURT.attackLine);
      expect(p.yaw).toBeCloseTo(Math.atan2(contact.y - p.y, contact.x - p.x));
    }
  });

  it('non si incrociano e le due metà campo sono simmetriche per rotazione', () => {
    const a = readAttack({ x: -1, y: 2 }, 0.2, 1, homes);
    const b = readAttack({ x: 1, y: -2 }, 0.2, 0, homes.map((p) => ({ x: -p.x, y: -p.y })));
    expect(a[0].y).toBeLessThan(a[1].y);
    b.forEach((p, i) => {
      expect(p.x).toBeCloseTo(-a[i].x);
      expect(p.y).toBeCloseTo(-a[i].y);
    });
  });
});

describe('tiri che il braccio sa eseguire', () => {
  it('il bersaglio della schiacciata resta profondo, entro l’angolo e lontano dalle linee', () => {
    const rng = mulberry32(3);
    const from = { x: -1, y: 1, z: 3.5 };
    for (let i = 0; i < 100; i++) {
      const t = chooseAttackTarget(from, 1, [{ x: 6, y: 0 }], 2.4, 9.81, 12, rng, { minDepth: 3.5, sideMargin: 1.5, maxAngle: 0.65, margin: 0.3 });
      expect(t.x).toBeGreaterThanOrEqual(3.5);
      expect(Math.abs(t.y)).toBeLessThanOrEqual(COURT.halfWidth - 1.5);
      expect(Math.abs(Math.atan2(t.y - from.y, t.x - from.x))).toBeLessThanOrEqual(0.65);
    }
  });
});
