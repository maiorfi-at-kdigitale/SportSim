import { describe, expect, it } from 'vitest';
import { createActor } from 'xstate';
import {
  activePaths,
  ballPhase,
  jugglePhase,
  locomotionPhase,
  regionStates,
  simMachine,
  stateTree,
  topState,
  type TickObservation,
} from '../src/machine/simMachine';

const INPUT = { timeoutTicks: 200, missHeight: 1.6, lowerTicks: 450, raiseTicks: 450, raiseLead: 0.7 };

const obs = (o: Partial<TickObservation>): TickObservation => ({
  tick: 0,
  time: 0,
  ballZ: 3,
  ballVz: -1,
  handBall: false,
  grip: false,
  ballFloor: false,
  releaseReady: false,
  timeToCatch: 1,
  gait: { support: 'sx', stanceProgress: 0.1 },
  ...o,
});

function running() {
  const a = createActor(simMachine, { input: INPUT });
  a.start();
  a.send({ type: 'LOADED' });
  a.send({ type: 'START' });
  return a;
}
type A = ReturnType<typeof running>;
const phase = (a: A) => jugglePhase(a.getSnapshot().value);
const top = (a: A) => topState(a.getSnapshot().value);
const tick = (a: A, o: Partial<TickObservation>) => a.send({ type: 'TICK', obs: obs(o) });

describe('macchina XState', () => {
  it('loading -> ready -> running con sottomacchine concorrenti corsa + gestione del pallone', () => {
    const a = running();
    expect(top(a)).toBe('running');
    expect(a.getSnapshot().value).toEqual({
      running: {
        locomotion: { leftStance: 'absorb' },
        juggle: { free: { ball: 'falling', arms: 'raising' } },
      },
    });
    expect(activePaths(a.getSnapshot().value)).toEqual([
      'running.locomotion.leftStance.absorb',
      'running.juggle.free.ball.falling',
      'running.juggle.free.arms.raising',
    ]);
  });

  it('corsa: appoggio sx (ammortizzazione -> spinta) -> volo -> appoggio dx -> volo -> appoggio sx', () => {
    const a = running();
    const seq: (string | null)[] = [];
    const step = (support: 'sx' | 'dx' | null, stanceProgress: number | null) => {
      tick(a, { gait: { support, stanceProgress }, timeToCatch: 5 });
      seq.push(locomotionPhase(a.getSnapshot().value));
    };
    step('sx', 0.6);
    step(null, null);
    step('dx', 0.1);
    step('dx', 0.5);
    step(null, null);
    step('sx', 0.0);
    expect(seq).toEqual([
      'leftStance.pushOff',
      'flightAfterLeft',
      'rightStance.absorb',
      'rightStance.pushOff',
      'flightAfterRight',
      'leftStance.absorb',
    ]);
  });

  it('palleggio: raising -> anticipate -> contact -> push -> release -> lowering -> rest -> raising', () => {
    const a = running();
    const seq: (string | null)[] = [];
    const send = (o: Partial<TickObservation>) => {
      tick(a, o);
      seq.push(phase(a));
    };
    send({ tick: 449, ballVz: -3 }); // risalita non ancora completa
    send({ tick: 450, ballVz: -3 }); // braccia in posa di ricezione
    send({ tick: 451, handBall: true, ballVz: -5 }); // contatto reale
    send({ tick: 452, grip: true, ballVz: 0.1 }); // inversione
    send({ tick: 453, grip: true, ballVz: 8, releaseReady: true });
    send({ tick: 454, ballVz: 8, timeToCatch: 1.8 }); // nessun contatto né presa: volo, braccia giù
    send({ tick: 903, ballVz: 4, timeToCatch: 1.4 }); // discesa non ancora completa
    send({ tick: 904, ballVz: 4, timeToCatch: 1.4 }); // 450 tick dopo: braccia a riposo
    send({ tick: 1000, ballVz: -1, timeToCatch: 0.71 });
    send({ tick: 1001, ballVz: -1, timeToCatch: 0.7 }); // impatto previsto entro raiseLead: risalita
    expect(seq).toEqual([
      'raising',
      'anticipate',
      'contact',
      'push',
      'release',
      'lowering',
      'lowering',
      'rest',
      'rest',
      'raising',
    ]);
    expect(a.getSnapshot().context.armStartTick).toBe(1001);
  });

  it('regione balistica del pallone: in mano -> salita -> apice -> discesa', () => {
    const a = running();
    tick(a, { tick: 1, handBall: true });
    expect(ballPhase(a.getSnapshot().value)).toBeNull();
    expect(regionStates(a.getSnapshot().value).ball).toBe('held');
    tick(a, { tick: 2, grip: true, ballVz: 1 });
    tick(a, { tick: 3, ballVz: 7 }); // fine presa senza rilascio pianificato: volo
    expect(ballPhase(a.getSnapshot().value)).toBe('rising');
    expect(regionStates(a.getSnapshot().value).arms).toBe('lowering');
    tick(a, { tick: 4, ballVz: -0.01, timeToCatch: 2 });
    expect(ballPhase(a.getSnapshot().value)).toBe('falling');
  });

  it('volo breve: la risalita delle braccia interrompe la discesa', () => {
    const a = running();
    tick(a, { tick: 450 });
    tick(a, { tick: 451, handBall: true });
    tick(a, { tick: 452, grip: true, ballVz: 1 });
    tick(a, { tick: 453, ballVz: 5, timeToCatch: 0.9 });
    expect(phase(a)).toBe('lowering');
    tick(a, { tick: 600, ballVz: 2, timeToCatch: 0.65 });
    expect(phase(a)).toBe('raising');
  });

  it('il contatto ha la precedenza sulle transizioni delle braccia nello stesso tick', () => {
    const a = running();
    tick(a, { tick: 450, handBall: true }); // risalita completa ma contatto reale: contact
    expect(phase(a)).toBe('contact');
  });

  it('pausa e ripresa conservano le fasi di entrambe le sottomacchine (history profonda)', () => {
    const a = running();
    tick(a, { tick: 1, gait: { support: 'sx', stanceProgress: 0.7 } });
    tick(a, { tick: 2, handBall: true, gait: { support: null, stanceProgress: null } });
    expect(phase(a)).toBe('contact');
    expect(locomotionPhase(a.getSnapshot().value)).toBe('flightAfterLeft');
    a.send({ type: 'PAUSE' });
    expect(top(a)).toBe('paused');
    tick(a, { tick: 3, ballFloor: true }); // ignorato in pausa
    expect(top(a)).toBe('paused');
    a.send({ type: 'START' });
    expect(phase(a)).toBe('contact');
    expect(locomotionPhase(a.getSnapshot().value)).toBe('flightAfterLeft');
  });

  it('timeout del contatto calcolato in tick simulati', () => {
    const a = running();
    tick(a, { tick: 10, handBall: true });
    tick(a, { tick: 210, handBall: true, ballVz: -0.1 });
    expect(phase(a)).toBe('contact');
    tick(a, { tick: 211, handBall: true, ballVz: -0.1 });
    expect(top(a)).toBe('halted');
    expect(a.getSnapshot().context.fault).toBe('contactTimeout');
  });

  it.each([
    [{ ballFloor: true }, 'ballOnGround'],
    [{ ballZ: 1.0, ballVz: -3 }, 'ballMissed'],
  ] as const)('anomalia leggibile %o -> %s, reset solo esplicito', (o, fault) => {
    const a = running();
    tick(a, { tick: 1, ballVz: -5 });
    tick(a, { tick: 2, ...o });
    expect(top(a)).toBe('halted');
    expect(a.getSnapshot().context.fault).toBe(fault);
    a.send({ type: 'START' });
    expect(top(a)).toBe('halted');
    a.send({ type: 'RESET' });
    expect(top(a)).toBe('ready');
    expect(a.getSnapshot().context.fault).toBeNull();
  });

  it('divergenza -> error con diagnostica; errore di caricamento fatale senza reset', () => {
    const a = running();
    a.send({ type: 'DIVERGED', message: 'qvel[3]=NaN' });
    expect(top(a)).toBe('error');
    expect(a.getSnapshot().context.errorMessage).toContain('NaN');
    a.send({ type: 'RESET' });
    expect(top(a)).toBe('ready');

    const b = createActor(simMachine, { input: INPUT });
    b.start();
    b.send({ type: 'LOAD_FAILED', message: 'wasm 404' });
    b.send({ type: 'RESET' });
    expect(topState(b.getSnapshot().value)).toBe('error');
  });

  it('START ripetuti non duplicano lo stato running', () => {
    const a = running();
    a.send({ type: 'START' });
    a.send({ type: 'START' });
    expect(top(a)).toBe('running');
  });

  it('albero degli stati ricavato dalla definizione (senza nodi history)', () => {
    const tree = stateTree();
    const running = tree.children.find((c) => c.key === 'running')!;
    expect(running.type).toBe('parallel');
    expect(running.children.map((c) => c.key)).toEqual(['locomotion', 'juggle']);
    const juggle = running.children[1];
    expect(juggle.children.map((c) => c.key)).toEqual(['free', 'handling']);
    const free = juggle.children[0];
    expect(free.type).toBe('parallel');
    expect(free.children.find((c) => c.key === 'arms')!.children.map((c) => c.key)).toEqual([
      'lowering',
      'rest',
      'raising',
      'anticipate',
    ]);
    const all: string[] = [];
    const walk = (n: typeof tree) => {
      all.push(n.type);
      n.children.forEach(walk);
    };
    walk(tree);
    expect(all).not.toContain('history');
  });
});
