import { describe, expect, it } from 'vitest';
import { COURT, insideCourt, sideSlots } from '../src/sim/court';
import { mulberry32 } from '../src/sim/passing';
import { ballAt, forecastBall, type GameState, type PlayerView } from '../src/sim/volley/perception';
import {
  SET_AHEAD,
  SET_APEX,
  chooseReceiver,
  chooseSetter,
  planSet,
  rankAttackers,
  readAttack,
  receptionTechnique,
  teamPhase,
} from '../src/sim/volley/tactics';

const G = 9.81;
const limits = { maxSpeed: 5, maxAcceleration: 10, maxDeceleration: 10, maxYawRate: 6, maxYawAcceleration: 25 };
const players: PlayerView[] = [...sideSlots(3, 0), ...sideSlots(3, 1)].map((p, i) => ({ id: i + 1, side: i < 3 ? 0 : 1, x: p.x, y: p.y, vx: 0, vy: 0, airborne: false }));
const state = (p: { x: number; y: number; z: number }, v: { x: number; y: number; z: number }, more: Partial<GameState> = {}): GameState => ({
  time: 0,
  ball: forecastBall(p, v, 2.4, G),
  players,
  possession: 0,
  touches: 0,
  lastToucher: null,
  netHeight: 2.4,
  ...more,
});

describe('percezione del pallone e della rete', () => {
  it('prevede se passa sopra il nastro, tocca la maglia o passa sotto', () => {
    const over = forecastBall({ x: -2, y: 0, z: 3 }, { x: 6, y: 0, z: 2 }, 2.4, G);
    expect([over.net.outcome, over.side]).toEqual(['clears', 1]);
    const net = forecastBall({ x: -1, y: 0, z: 2 }, { x: 6, y: 0, z: 1 }, 2.4, G);
    expect([net.net.outcome, net.side]).toEqual(['net', 0]);
    // Rimbalzo atteso: il pallone ricade nel proprio campo.
    expect(net.landing.x).toBeLessThan(0);
    expect(forecastBall({ x: -1, y: 0, z: 1 }, { x: 6, y: 0, z: 0 }, 2.4, G).net.outcome).toBe('under');
    expect(forecastBall({ x: -1, y: 5, z: 3 }, { x: 6, y: 0, z: 2 }, 2.4, G).net.outcome).toBe('outside');
    expect(forecastBall({ x: -5, y: 0, z: 2 }, { x: 0, y: 0, z: 4 }, 2.4, G).net.outcome).toBe('none');
  });

  it('dice quando e dove il pallone scende a una quota', () => {
    const at = ballAt({ x: -5, y: 1, z: 2 }, { x: 1, y: 0, z: 5 }, 2, G)!;
    expect(at.time).toBeCloseTo(10 / G);
    expect(at.x).toBeCloseTo(-5 + 10 / G);
  });
});

describe('decisioni', () => {
  it('fase di squadra: ricezione, alzata, attacco, difesa, copertura', () => {
    const own = state({ x: -5, y: 0, z: 3 }, { x: 0, y: 0, z: 3 });
    expect([teamPhase(own, 0), teamPhase(own, 1)]).toEqual(['reception', 'defence']);
    expect(teamPhase({ ...own, touches: 1 }, 0)).toBe('setting');
    expect(teamPhase({ ...own, touches: 2 }, 0)).toBe('attack');
    expect(teamPhase(state({ x: -1, y: 0, z: 2 }, { x: 6, y: 0, z: 1 }), 0)).toBe('cover');
  });

  it('riceve in bagher, in palleggio se il pallone scende a campanile; non chi ha appena toccato', () => {
    expect(receptionTechnique(state({ x: -5, y: 0, z: 3 }, { x: 0.3, y: 0, z: 7 }))).toBe('palleggio');
    expect(receptionTechnique(state({ x: -5, y: 0, z: 3 }, { x: -5, y: 0, z: 2 }))).toBe('bagher');
    const s = state({ x: -5, y: 0, z: 3 }, { x: 0, y: 0, z: 3 }, { lastToucher: 2, touches: 1 });
    expect(chooseReceiver(s, 0, players[1], 1, limits, 2)!.id).not.toBe(2);
    expect(chooseSetter(s, 0, 2)).toBe(1);
    expect(chooseSetter(s, 0, 1)).not.toBe(1);
  });

  it('attacca chi non alza e parte dietro la linea dei tre metri', () => {
    const s = state({ x: -5, y: 0, z: 3 }, { x: 0, y: 0, z: 3 });
    const order = rankAttackers(s, 0, 1, { x: -1, y: -1 });
    expect(order).not.toContain(1);
    expect(order[0]).toBe(2);
  });

  it('alzata: apice medio 3,5 m entro i 3 m del proprio campo, davanti allo schiacciatore', () => {
    const rng = mulberry32(5);
    let apex = 0;
    let ahead = 0;
    const n = 2000;
    for (let i = 0; i < n; i++) {
      const side = (i % 2) as 0 | 1;
      const s = side === 0 ? -1 : 1;
      const release = { x: s, y: 0, z: 2.2 };
      const set = planSet(side, release, { x: s * 4.5, y: s * 2 }, 3.1, G, rng);
      expect(s * set.apex.x).toBeGreaterThan(0);
      expect(s * set.apex.x).toBeLessThanOrEqual(COURT.attackLine);
      expect(set.apex.z).toBeGreaterThanOrEqual(SET_APEX.min);
      expect(set.apex.z).toBeLessThanOrEqual(SET_APEX.max);
      expect(set.ahead).toBeGreaterThanOrEqual(SET_AHEAD.min);
      expect(set.ahead).toBeLessThanOrEqual(SET_AHEAD.max);
      // La parabola ha il culmine sull'apice e scende alla quota d'impatto nel punto previsto, lontano dalla rete.
      const up = set.velocity.z / G;
      expect(release.x + set.velocity.x * up).toBeCloseTo(set.apex.x);
      expect(release.z + (set.velocity.z * set.velocity.z) / (2 * G)).toBeCloseTo(set.apex.z);
      expect(s * set.contact.x).toBeGreaterThanOrEqual(1.2);
      expect(Math.hypot(set.velocity.x, set.velocity.y)).toBeLessThanOrEqual(3.8 + 1e-9);
      apex += set.apex.z / n;
      ahead += set.ahead / n;
    }
    expect(apex).toBeCloseTo(3.5, 1);
    expect(ahead).toBeCloseTo(1.5, 1);
  });

  const homes = [
    { x: 6, y: -2.25 },
    { x: 6, y: 2.25 },
  ];

  it('la difesa si sposta dove è girato il busto dell’attaccante, a profondità diverse e senza incrociarsi', () => {
    const contact = { x: -1.5, y: 0 };
    const left = readAttack(contact, 0.4, 1, homes);
    const right = readAttack(contact, -0.4, 1, homes);
    expect(left[0].y).toBeGreaterThan(right[0].y);
    expect(left[0].y).toBeLessThan(left[1].y);
    expect(left[0].x).not.toBeCloseTo(left[1].x);
    for (const p of [...left, ...right]) {
      expect(insideCourt(p)).toBe(true);
      expect(p.x).toBeGreaterThan(COURT.attackLine);
      expect(p.yaw).toBeCloseTo(Math.atan2(contact.y - p.y, contact.x - p.x));
    }
  });
});
