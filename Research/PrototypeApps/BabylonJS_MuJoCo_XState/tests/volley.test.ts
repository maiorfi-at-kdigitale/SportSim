import { describe, expect, it } from 'vitest';
import { COURT, insideCourt, sideSlots } from '../src/sim/court';
import { mulberry32 } from '../src/sim/passing';
import { ballAt, forecastBall, type GameState, type PlayerView } from '../src/sim/volley/perception';
import {
  LANE_WIDTH,
  SET_APEX,
  HIT_DEPTH,
  SET_LIMIT_Y,
  drawSetCall,
  laneY,
  chooseReceiver,
  chooseSetter,
  planSet,
  rankAttackers,
  readAttack,
  receptionTechnique,
  setApexHeight,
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

  it('attacca chi non alza ed è più vicino all’inizio della rincorsa chiamata', () => {
    const s = state({ x: -5, y: 0, z: 3 }, { x: 0, y: 0, z: 3 });
    for (const lane of [-5, 5]) {
      const order = rankAttackers(s, 0, 1, { speed: 5, lane, row: 'R', depth: HIT_DEPTH.R.mean });
      expect(order).not.toContain(1);
      expect(Math.sign(players[order[0] - 1].y)).toBe(Math.sign(laneY(lane, 0)));
    }
  });

  it('chiamata: velocità 1–10, posizione da −5 a 5, sotto rete o pipe', () => {
    const rng = mulberry32(3);
    const calls = Array.from({ length: 2000 }, () => drawSetCall(rng));
    expect(new Set(calls.map((c) => c.speed))).toEqual(new Set([1, 2, 3, 4, 5, 6, 7, 8, 9, 10]));
    expect(new Set(calls.map((c) => c.lane)).size).toBe(11);
    expect(new Set(calls.map((c) => c.row))).toEqual(new Set(['R', 'P']));
    for (const row of ['R', 'P'] as const) {
      const d = calls.filter((c) => c.row === row).map((c) => c.depth);
      expect(d.reduce((a, b) => a + b, 0) / d.length).toBeCloseTo(HIT_DEPTH[row].mean, 1);
      expect(Math.min(...d)).toBeGreaterThanOrEqual(HIT_DEPTH[row].min);
      expect(Math.max(...d)).toBeLessThanOrEqual(HIT_DEPTH[row].max);
    }
  });

  it('la velocità 1 alza a 6 m, la 10 appena sopra la quota d’impatto', () => {
    expect(setApexHeight(1, 3.1)).toBeCloseTo(SET_APEX.slow);
    expect(setApexHeight(10, 3.1)).toBeCloseTo(3.1 + SET_APEX.overContact);
    for (let v = 2; v <= 10; v++) expect(setApexHeight(v, 3.1)).toBeLessThan(setApexHeight(v - 1, 3.1));
  });

  it('la destra di chi guarda la rete è −y in A e +y in B', () => {
    expect(laneY(5, 0)).toBeCloseTo(-5 * LANE_WIDTH);
    expect(laneY(5, 1)).toBeCloseTo(5 * LANE_WIDTH);
  });

  it('alzata: la parabola culmina sulla posizione chiamata e scende alla quota d’impatto in campo', () => {
    for (const side of [0, 1] as const) {
      const s = side === 0 ? -1 : 1;
      const release = { x: s, y: 0, z: 2.3 };
      for (const row of ['R', 'P'] as const) {
        for (let speed = 1; speed <= 10; speed++) {
          for (let lane = -5; lane <= 5; lane++) {
            const depth = HIT_DEPTH[row].mean;
            const set = planSet(side, release, { speed, lane, row, depth }, 3.1, G);
            const up = set.velocity.z / G;
            expect(release.x + set.velocity.x * up).toBeCloseTo(set.apex.x);
            expect(release.y + set.velocity.y * up).toBeCloseTo(set.apex.y);
            expect(release.z + set.velocity.z ** 2 / (2 * G)).toBeCloseTo(set.apex.z);
            expect(s * set.contact.x).toBeCloseTo(depth);
            expect(Math.abs(set.contact.y)).toBeLessThanOrEqual(SET_LIMIT_Y + 1e-9);
            // L'apice è quello chiamato, salvo quando il pallone scenderebbe oltre le antenne.
            if (Math.abs(set.contact.y) < SET_LIMIT_Y - 1e-6) expect(set.apex.y).toBeCloseTo(laneY(lane, side));
          }
        }
      }
    }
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
