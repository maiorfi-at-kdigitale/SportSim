import { describe, expect, it } from 'vitest';
import { createActor } from 'xstate';
import { jugglePhase, simMachine, topState, type TickObservation } from '../src/machine/simMachine';

const obs = (o: Partial<TickObservation>): TickObservation => ({
  tick: 0,
  time: 0,
  ballZ: 3,
  ballVz: -1,
  handBall: false,
  grip: false,
  ballFloor: false,
  releaseReady: false,
  ...o,
});

function running() {
  const a = createActor(simMachine, { input: { timeoutTicks: 200, missHeight: 1.6 } });
  a.start();
  a.send({ type: 'LOADED' });
  a.send({ type: 'START' });
  return a;
}
const phase = (a: ReturnType<typeof running>) => jugglePhase(a.getSnapshot().value);
const top = (a: ReturnType<typeof running>) => topState(a.getSnapshot().value);

describe('macchina XState', () => {
  it('loading -> ready -> running con regioni concorrenti corsa + palleggio', () => {
    const a = running();
    expect(top(a)).toBe('running');
    expect(a.getSnapshot().value).toEqual({ running: { locomotion: 'runningInPlace', juggle: 'recover' } });
  });

  it('ciclo completo anticipate -> contact -> push -> release -> flight -> recover', () => {
    const a = running();
    const seq: string[] = [];
    const send = (o: Partial<TickObservation>) => {
      a.send({ type: 'TICK', obs: obs(o) });
      seq.push(phase(a)!);
    };
    send({ tick: 1, ballVz: -5 }); // recover -> anticipate (discesa)
    send({ tick: 2, handBall: true, ballVz: -5 }); // contatto reale
    send({ tick: 3, grip: true, ballVz: 0.1 }); // inversione
    send({ tick: 4, grip: true, ballVz: 8, releaseReady: true });
    send({ tick: 5, ballVz: 8 }); // nessun contatto ne' presa
    send({ tick: 6, ballVz: -0.01 }); // apice superato
    expect(seq).toEqual(['anticipate', 'contact', 'push', 'release', 'flight', 'recover']);
  });

  it('pausa e ripresa conservano la fase (history profonda)', () => {
    const a = running();
    a.send({ type: 'TICK', obs: obs({ tick: 1, ballVz: -5 }) });
    a.send({ type: 'TICK', obs: obs({ tick: 2, handBall: true }) });
    expect(phase(a)).toBe('contact');
    a.send({ type: 'PAUSE' });
    expect(top(a)).toBe('paused');
    a.send({ type: 'TICK', obs: obs({ tick: 3, ballFloor: true }) }); // ignorato in pausa
    expect(top(a)).toBe('paused');
    a.send({ type: 'START' });
    expect(phase(a)).toBe('contact');
  });

  it('timeout del contatto calcolato in tick simulati', () => {
    const a = running();
    a.send({ type: 'TICK', obs: obs({ tick: 1, ballVz: -5 }) });
    a.send({ type: 'TICK', obs: obs({ tick: 10, handBall: true }) });
    a.send({ type: 'TICK', obs: obs({ tick: 210, handBall: true, ballVz: -0.1 }) });
    expect(phase(a)).toBe('contact');
    a.send({ type: 'TICK', obs: obs({ tick: 211, handBall: true, ballVz: -0.1 }) });
    expect(top(a)).toBe('halted');
    expect(a.getSnapshot().context.fault).toBe('contactTimeout');
  });

  it.each([
    [{ ballFloor: true }, 'ballOnGround'],
    [{ ballZ: 1.0, ballVz: -3 }, 'ballMissed'],
  ] as const)('anomalia leggibile %o -> %s, reset solo esplicito', (o, fault) => {
    const a = running();
    a.send({ type: 'TICK', obs: obs({ tick: 1, ballVz: -5 }) });
    a.send({ type: 'TICK', obs: obs({ tick: 2, ...o }) });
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

    const b = createActor(simMachine, { input: { timeoutTicks: 200, missHeight: 1.6 } });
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
});
