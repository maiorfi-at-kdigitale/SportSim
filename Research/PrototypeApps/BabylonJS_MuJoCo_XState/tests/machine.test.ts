import { describe, expect, it } from 'vitest';
import { createActor } from 'xstate';
import { DEFAULT_CONFIG } from '../src/model/config';
import { createSimActor } from '../src/sim/simulation';
import {
  activePaths,
  ballPhase,
  jugglePhase,
  LOCOMOTION_SUPPORTS,
  locomotionPhase,
  recoveryPhase,
  regionStates,
  simMachine,
  stateTree,
  topState,
  type GaitObservation,
  type TickObservation,
} from '../src/machine/simMachine';

const INPUT = {
  timeoutTicks: 200,
  missHeight: 1.6,
  durationTicks: { lowerDuration: 450, raiseDuration: 450, loadDuration: 240, highHold: 450 },
  raiseLead: 0.7,
  jumpLead: 0.37,
  restWindow: 1.15,
  groundTicks: 300,
};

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
  catchUnreachable: false,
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
  it('loading -> ready -> running con sottomacchine concorrenti locomozione + gestione del pallone', () => {
    const a = running();
    expect(top(a)).toBe('running');
    expect(a.getSnapshot().value).toEqual({
      running: {
        locomotion: { ready: 'doubleSupport' },
        juggle: { free: { ball: 'falling', arms: 'raising' } },
      },
    });
    expect(activePaths(a.getSnapshot().value)).toEqual([
      'running.locomotion.ready.doubleSupport',
      'running.juggle.free.ball.falling',
      'running.juggle.free.arms.raising',
    ]);
  });

  it('locomozione: andatura e appoggio dallo stato locomotorio; volo solo in corsa, frenata e salto', () => {
    const a = running();
    const seq: (string | null)[] = [];
    const step = (mode: GaitObservation['mode'], support: GaitObservation['support']) => {
      tick(a, { gait: { mode, support, stanceProgress: null }, timeToCatch: 5 });
      seq.push(locomotionPhase(a.getSnapshot().value));
    };
    step('ready', 'sx');
    step('ready', 'both');
    step('ready', null); // l'attesa non ha volo: osservazione incoerente ignorata
    step('walking', 'dx');
    step('walking', 'both');
    step('turning', 'sx');
    step('running', 'sx');
    step('running', null);
    step('running', 'dx');
    step('braking', null);
    step('braking', 'sx');
    step('walking', 'both');
    step('jumping', null);
    step('jumping', 'both');
    step(undefined, 'dx'); // andatura assente = attesa
    expect(seq).toEqual([
      'ready.leftStance',
      'ready.doubleSupport',
      'ready.doubleSupport',
      'walking.rightStance',
      'walking.doubleSupport',
      'turning.leftStance',
      'running.leftStance',
      'running.flight',
      'running.rightStance',
      'braking.flight',
      'braking.leftStance',
      'walking.doubleSupport',
      'jumping.flight',
      'jumping.doubleSupport',
      'ready.rightStance',
    ]);
    // Nessuno stato di volo nelle andature a piedi.
    for (const m of ['ready', 'walking', 'turning'] as const) expect(LOCOMOTION_SUPPORTS[m]).not.toContain('flight');
  });

  it('palleggio in salto: raising -> load -> anticipate -> contact -> push -> release -> land -> raising -> lowering -> rest -> raising', () => {
    const a = running();
    const seq: (string | null)[] = [];
    const send = (o: Partial<TickObservation>) => {
      tick(a, o);
      seq.push(phase(a));
    };
    send({ tick: 100, ballVz: -3, timeToCatch: 0.5 }); // impatto non ancora entro jumpLead
    send({ tick: 101, ballVz: -3, timeToCatch: 0.37 }); // jumpSoon: caricamento delle gambe
    send({ tick: 340, ballVz: -4, timeToCatch: 0.13 }); // caricamento non ancora concluso
    send({ tick: 341, ballVz: -4, timeToCatch: 0.13 }); // 240 tick dopo: stacco, volo
    send({ tick: 342, handBall: true, ballVz: -5 }); // contatto reale (in volo)
    send({ tick: 343, grip: true, ballVz: 0.1 }); // inversione
    send({ tick: 344, grip: true, ballVz: 8, releaseReady: true });
    send({ tick: 345, ballVz: 8, timeToCatch: 1.8 }); // nessun contatto né presa: atterraggio a mani alte
    send({ tick: 794, ballVz: 4, timeToCatch: 1.4 }); // mani alte per highHold
    send({ tick: 795, ballVz: 4, timeToCatch: 1.4 }); // fine atterraggio: attesa a mani alte
    send({ tick: 796, ballVz: 4, timeToCatch: 1.4 }); // restWindow: c'è tempo per scendere a riposo
    send({ tick: 1246, ballVz: 1, timeToCatch: 1.0 }); // 450 tick dopo: braccia a riposo
    send({ tick: 1300, ballVz: -1, timeToCatch: 0.7 }); // impatto entro raiseLead: risalita
    expect(seq).toEqual([
      'raising',
      'load',
      'load',
      'anticipate',
      'contact',
      'push',
      'release',
      'land',
      'land',
      'raising',
      'lowering',
      'rest',
      'raising',
    ]);
    expect(a.getSnapshot().context.armStartTick).toBe(1300);
  });

  it('ripetizione ravvicinata: dopo l\'atterraggio le mani restano alte fino al nuovo caricamento', () => {
    const a = running();
    tick(a, { tick: 1, handBall: true });
    tick(a, { tick: 2, grip: true, ballVz: 1 });
    tick(a, { tick: 3, ballVz: 3, timeToCatch: 0.9 });
    expect(phase(a)).toBe('land');
    tick(a, { tick: 453, ballVz: 0.5, timeToCatch: 0.6 }); // fine atterraggio, impatto vicino
    expect(phase(a)).toBe('raising');
    tick(a, { tick: 454, ballVz: 0.4, timeToCatch: 0.6 }); // restWindow falso: nessuna discesa
    expect(phase(a)).toBe('raising');
    tick(a, { tick: 600, ballVz: -1, timeToCatch: 0.36 });
    expect(phase(a)).toBe('load');
    // Ripetizione ancora più ravvicinata: il caricamento parte direttamente dall'atterraggio.
    const b = running();
    tick(b, { tick: 1, handBall: true });
    tick(b, { tick: 2, grip: true, ballVz: 1 });
    tick(b, { tick: 3, ballVz: 2, timeToCatch: 0.5 });
    expect(phase(b)).toBe('land');
    tick(b, { tick: 150, ballVz: -0.5, timeToCatch: 0.37 });
    expect(phase(b)).toBe('load');
  });

  it('regione balistica del pallone: in mano -> salita -> apice -> discesa', () => {
    const a = running();
    tick(a, { tick: 1, handBall: true });
    expect(ballPhase(a.getSnapshot().value)).toBeNull();
    expect(regionStates(a.getSnapshot().value).ball).toBe('held');
    tick(a, { tick: 2, grip: true, ballVz: 1 });
    tick(a, { tick: 3, ballVz: 7 }); // fine presa senza rilascio pianificato: volo
    expect(ballPhase(a.getSnapshot().value)).toBe('rising');
    expect(regionStates(a.getSnapshot().value).arms).toBe('land');
    tick(a, { tick: 4, ballVz: -0.01, timeToCatch: 2 });
    expect(ballPhase(a.getSnapshot().value)).toBe('falling');
  });

  it('volo breve dopo la discesa: la risalita delle braccia interrompe la discesa', () => {
    const a = running();
    tick(a, { tick: 1, handBall: true });
    tick(a, { tick: 2, grip: true, ballVz: 1 });
    tick(a, { tick: 3, ballVz: 5, timeToCatch: 1.6 });
    tick(a, { tick: 453, ballVz: 3, timeToCatch: 1.6 });
    tick(a, { tick: 454, ballVz: 3, timeToCatch: 1.6 });
    expect(phase(a)).toBe('lowering');
    tick(a, { tick: 600, ballVz: 2, timeToCatch: 0.65 });
    expect(phase(a)).toBe('raising');
  });

  it('pallone destinato a essere irraggiungibile: braccia giù e corsa, nessuna risalita', () => {
    const a = running();
    tick(a, { tick: 1, handBall: true });
    tick(a, { tick: 2, grip: true, ballVz: 1 });
    tick(a, { tick: 3, ballVz: 5, timeToCatch: 1.5 });
    expect(phase(a)).toBe('land');
    // L'inseguimento lo prevede irraggiungibile: le mani non restano alte, si corre (chase).
    tick(a, { tick: 4, ballVz: 5, timeToCatch: 1.5, catchUnreachable: true });
    expect(phase(a)).toBe('lowering');
    // Impatto entro raiseLead ma irraggiungibile: la discesa si completa e le braccia non risalgono.
    tick(a, { tick: 300, ballVz: -2, timeToCatch: 0.65, catchUnreachable: true });
    expect(phase(a)).toBe('lowering');
    tick(a, { tick: 454, ballVz: -4, timeToCatch: 0.4, catchUnreachable: true });
    expect(phase(a)).toBe('rest');
    tick(a, { tick: 455, ballVz: -5, timeToCatch: 0.3, catchUnreachable: true });
    expect(phase(a)).toBe('rest');
    // Se l'inseguimento torna a prevederlo raggiungibile, la risalita riparte.
    tick(a, { tick: 456, ballVz: -5, timeToCatch: 0.3, catchUnreachable: false });
    expect(phase(a)).toBe('raising');
  });

  it('il contatto ha la precedenza sulle transizioni delle braccia nello stesso tick', () => {
    const a = running();
    tick(a, { tick: 450, handBall: true }); // risalita completa ma contatto reale: contact
    expect(phase(a)).toBe('contact');
  });

  it('pausa e ripresa conservano le fasi di entrambe le sottomacchine (history profonda)', () => {
    const a = running();
    tick(a, { tick: 1, gait: { mode: 'running', support: 'sx', stanceProgress: 0.7 } });
    tick(a, { tick: 2, handBall: true, gait: { mode: 'running', support: null, stanceProgress: null } });
    expect(phase(a)).toBe('contact');
    expect(locomotionPhase(a.getSnapshot().value)).toBe('running.flight');
    a.send({ type: 'PAUSE' });
    expect(top(a)).toBe('paused');
    tick(a, { tick: 3, ballFloor: true }); // ignorato in pausa
    expect(top(a)).toBe('paused');
    a.send({ type: 'START' });
    expect(phase(a)).toBe('contact');
    expect(locomotionPhase(a.getSnapshot().value)).toBe('running.flight');
  });

  it('timeout del contatto calcolato in tick simulati: rilancio fallito -> palla persa (recupero)', () => {
    const a = running();
    tick(a, { tick: 10, handBall: true });
    tick(a, { tick: 210, handBall: true, ballVz: -0.1 });
    expect(phase(a)).toBe('contact');
    tick(a, { tick: 211, handBall: true, ballVz: -0.1 });
    // Non un arresto: la presa viene rilasciata e il pallone cade (recupero), motivo registrato.
    expect(top(a)).toBe('running');
    expect(phase(a)).toBe('recover');
    expect(recoveryPhase(a.getSnapshot().value)).toBe('dropping');
    expect(a.getSnapshot().context.lossReason).toBe('contactTimeout');
    expect(a.getSnapshot().context.fault).toBeNull();
  });

  it.each([
    [{ ballFloor: true }, 'floor', 'grounded'],
    [{ ballZ: 1.0, ballVz: -3 }, 'missed', 'dropping'],
  ] as const)('palla persa %o -> recupero (%s, %s) senza arresto né reset', (o, reason, sub) => {
    const a = running();
    tick(a, { tick: 1, ballVz: -5 });
    tick(a, { tick: 2, ...o });
    expect(top(a)).toBe('running');
    expect(phase(a)).toBe('recover');
    expect(recoveryPhase(a.getSnapshot().value)).toBe(sub);
    expect(regionStates(a.getSnapshot().value).ball).toBe(`lost.${sub}`);
    expect(regionStates(a.getSnapshot().value).arms).toBe('recover');
    const ctx = a.getSnapshot().context;
    expect(ctx.lossReason).toBe(reason);
    expect(ctx.losses).toBe(1);
    expect(ctx.fault).toBeNull();
    expect(ctx.contactStartTick).toBe(-1);
  });

  it('ciclo di vita: persa -> caduta -> pavimento -> attesa -> nuova palla -> ricezione', () => {
    const a = running();
    tick(a, { tick: 100, ballZ: 1.2, ballVz: -4 }); // sotto la quota minima senza mani: persa
    expect(recoveryPhase(a.getSnapshot().value)).toBe('dropping');
    tick(a, { tick: 150, ballZ: 0.5, ballVz: -6, handBall: true }); // contatto con le mani ignorato: nessuna presa
    expect(recoveryPhase(a.getSnapshot().value)).toBe('dropping');
    tick(a, { tick: 200, ballZ: 0.1, ballFloor: true });
    expect(recoveryPhase(a.getSnapshot().value)).toBe('grounded');
    expect(a.getSnapshot().context.groundTick).toBe(200);
    tick(a, { tick: 499, ballZ: 0.1, ballFloor: true }); // attesa non ancora trascorsa
    expect(recoveryPhase(a.getSnapshot().value)).toBe('grounded');
    tick(a, { tick: 500, ballZ: 0.1, ballFloor: true });
    expect(recoveryPhase(a.getSnapshot().value)).toBe('respawn');
    tick(a, { tick: 501, ballZ: 0.1, ballFloor: true }); // attende la conferma del simulatore
    expect(recoveryPhase(a.getSnapshot().value)).toBe('respawn');
    a.send({ type: 'BALL_RESPAWNED', generation: 2 });
    expect(a.getSnapshot().value).toEqual({
      running: { locomotion: { ready: 'leftStance' }, juggle: { free: { ball: 'falling', arms: 'rest' } } },
    });
    expect(a.getSnapshot().context.respawns).toBe(1);
    // La nuova palla viene ricevuta: risalita, ricezione, contatto.
    tick(a, { tick: 900, ballZ: 4, ballVz: -5, timeToCatch: 0.6 });
    expect(phase(a)).toBe('raising');
    tick(a, { tick: 1400, handBall: true });
    expect(phase(a)).toBe('contact');
  });

  it('palla persa senza contatto col pavimento: nessun respawn per solo tempo, poi pavimento/attesa/respawn', () => {
    const a = running();
    tick(a, { tick: 10, ballZ: 1.2, ballVz: -1 }); // persa (mancata)
    expect(recoveryPhase(a.getSnapshot().value)).toBe('dropping');
    // Ben oltre 3 s simulati (dt = 1 ms) senza ballFloor: la palla resta persa, nessuna nuova palla.
    for (const t of [3010, 3011, 6000, 20_000]) {
      tick(a, { tick: t, ballZ: 1.0, ballVz: 0 });
      expect(recoveryPhase(a.getSnapshot().value)).toBe('dropping');
    }
    a.send({ type: 'BALL_RESPAWNED', generation: 2 }); // conferma spuria: ignorata fuori da respawn
    expect(recoveryPhase(a.getSnapshot().value)).toBe('dropping');
    expect(a.getSnapshot().context.respawns).toBe(0);
    expect(a.getSnapshot().context.groundTick).toBe(-1);
    // Contatto reale col pavimento: attesa groundDwell, poi respawn regolare.
    tick(a, { tick: 20_100, ballZ: 0.1, ballFloor: true });
    expect(recoveryPhase(a.getSnapshot().value)).toBe('grounded');
    expect(a.getSnapshot().context.groundTick).toBe(20_100);
    tick(a, { tick: 20_399, ballZ: 0.1, ballFloor: true });
    expect(recoveryPhase(a.getSnapshot().value)).toBe('grounded');
    tick(a, { tick: 20_400, ballZ: 0.1, ballFloor: true });
    expect(recoveryPhase(a.getSnapshot().value)).toBe('respawn');
    a.send({ type: 'BALL_RESPAWNED', generation: 2 });
    expect(jugglePhase(a.getSnapshot().value)).not.toBe('recover');
    expect(regionStates(a.getSnapshot().value).ball).toBe('falling');
    expect(a.getSnapshot().context.respawns).toBe(1);
    expect(a.getSnapshot().context.losses).toBe(1);
  });

  it('pausa durante la caduta e il respawn: la history profonda conserva la fase del recupero', () => {
    const a = running();
    tick(a, { tick: 10, ballZ: 1.2, ballVz: -4 });
    a.send({ type: 'PAUSE' });
    tick(a, { tick: 11, ballFloor: true }); // ignorato in pausa
    a.send({ type: 'BALL_RESPAWNED', generation: 2 }); // ignorato in pausa
    expect(top(a)).toBe('paused');
    a.send({ type: 'START' });
    expect(recoveryPhase(a.getSnapshot().value)).toBe('dropping');
    tick(a, { tick: 12, ballFloor: true });
    tick(a, { tick: 312, ballFloor: true });
    expect(recoveryPhase(a.getSnapshot().value)).toBe('respawn');
    a.send({ type: 'PAUSE' });
    a.send({ type: 'START' });
    expect(recoveryPhase(a.getSnapshot().value)).toBe('respawn');
    // Reset esplicito: torna pronto e azzera i conteggi del ciclo di vita.
    a.send({ type: 'RESET' });
    expect(top(a)).toBe('ready');
    expect(a.getSnapshot().context.losses).toBe(0);
    expect(a.getSnapshot().context.lossReason).toBeNull();
  });

  it('target irraggiungibile resta un arresto leggibile, reset solo esplicito', () => {
    const a = running();
    a.send({ type: 'FAULT', reason: 'targetUnreachable' });
    expect(top(a)).toBe('halted');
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
    expect(juggle.children.map((c) => c.key)).toEqual(['free', 'handling', 'recovery']);
    expect(juggle.children[2].children.map((c) => c.key)).toEqual(['dropping', 'grounded', 'respawn']);
    const free = juggle.children[0];
    expect(free.type).toBe('parallel');
    expect(free.children.find((c) => c.key === 'arms')!.children.map((c) => c.key)).toEqual([
      'lowering',
      'rest',
      'raising',
      'load',
      'anticipate',
      'land',
      'approach',
      'takeoff',
      'cock',
      'swing',
      'finish',
      'platform',
      'crouch',
      'strike',
      'follow',
    ]);
    expect(juggle.children[1].children.map((c) => c.key)).toEqual(['contact', 'push', 'impact', 'hit', 'release']);
    const all: string[] = [];
    const walk = (n: typeof tree) => {
      all.push(n.type);
      n.children.forEach(walk);
    };
    walk(tree);
    expect(all).not.toContain('history');
  });
});

describe('macchina XState: osservazioni di squadra (assenti nella modalità singola)', () => {
  it('standDown: chi non è il ricevitore non alza le braccia e, se le aveva alzate, torna a riposo', () => {
    const a = running();
    tick(a, { tick: 10, standDown: true, timeToCatch: 0.5 });
    expect(phase(a)).toBe('lowering'); // dalla risalita iniziale verso il riposo
    expect(a.getSnapshot().context.armStartTick).toBe(10);
    tick(a, { tick: 460, standDown: true, timeToCatch: 5 });
    expect(phase(a)).toBe('rest');
    tick(a, { tick: 461, standDown: true, timeToCatch: 0.3 }); // impatto vicino ma è di un altro
    expect(phase(a)).toBe('rest');
    tick(a, { tick: 462, timeToCatch: 0.3 }); // diventa ricevitore: risalita
    expect(phase(a)).toBe('raising');
    tick(a, { tick: 463, timeToCatch: 0.3 });
    expect(phase(a)).toBe('load');
    tick(a, { tick: 464, standDown: true, timeToCatch: 0.3 }); // ricevitore cambiato: braccia giù
    expect(phase(a)).toBe('lowering');
  });

  it('ballHeld: il pallone basso in mano a un altro non è una palla persa; libero sì', () => {
    const a = running();
    tick(a, { tick: 1, ballZ: 1.5, ballHeld: true, standDown: true });
    expect(phase(a)).not.toBe('recover');
    tick(a, { tick: 2, ballZ: 1.5 });
    expect(phase(a)).toBe('recover');
    expect(recoveryPhase(a.getSnapshot().value)).toBe('dropping');
  });

  it('senza i campi di squadra il comportamento è quello della modalità singola', () => {
    const a = running();
    tick(a, { tick: 450, timeToCatch: 0.3 });
    expect(phase(a)).toBe('load');
    tick(a, { tick: 690, timeToCatch: 0.1 });
    expect(phase(a)).toBe('anticipate');
    tick(a, { tick: 691, timeToCatch: 0.1 });
    expect(phase(a)).toBe('anticipate');
  });
});

describe('bagher nella macchina a stati', () => {
  const start = () => {
    const actor = createSimActor(DEFAULT_CONFIG);
    actor.send({ type: 'LOADED' });
    actor.send({ type: 'START' });
    let tick = 0;
    return {
      actor,
      send: (o: Partial<TickObservation>) => {
        tick++;
        const obs: TickObservation = {
          tick,
          time: tick * DEFAULT_CONFIG.dt,
          ballZ: 4,
          ballVz: -1,
          handBall: false,
          grip: false,
          ballFloor: false,
          releaseReady: false,
          timeToCatch: 0.2,
          catchUnreachable: false,
          gait: { mode: 'ready', support: 'both', stanceProgress: null },
          ...o,
        };
        actor.send({ type: 'TICK', obs });
        return jugglePhase(actor.getSnapshot().value);
      },
    };
  };

  it('platform → crouch → strike → impact → follow → lowering, in base al tempo all\'impatto', () => {
    const { send } = start();
    const low = { bagher: true, lowPlay: true };
    expect(send({ ...low, timeToPlatform: 1.5 })).toBe('raising');
    expect(send({ ...low, timeToPlatform: 0.9 })).toBe('platform');
    expect(send({ ...low, timeToPlatform: 0.7 })).toBe('platform');
    expect(send({ ...low, timeToPlatform: 0.55 })).toBe('crouch');
    expect(send({ ...low, timeToPlatform: 0.17 })).toBe('strike');
    // Sotto la quota di perdita del palleggio la palla è ancora giocabile in bagher.
    expect(send({ ...low, ballZ: 1.45, ballVz: -8, timeToPlatform: 0 })).toBe('strike');
    expect(send({ ...low, ballZ: 1.42, ballVz: -8, handBall: true, platformBall: true })).toBe('impact');
    expect(send({ lowPlay: true, ballZ: 1.42, ballVz: 8 })).toBe('follow');
    let phase: string | null = 'follow';
    for (let k = 0; k < 301; k++) phase = send({ timeToCatch: 1.2, ballVz: 8 });
    expect(phase).toBe('lowering');
  });

  it('senza la scelta del bagher le sue fasi non partono; palla mancata e ricevitore cambiato escono dal gesto', () => {
    const a = start();
    expect(a.send({ timeToCatch: 1.5, timeToPlatform: 0.1 })).not.toBe('platform');
    const b = start();
    b.send({ bagher: true, lowPlay: true, timeToPlatform: 0.9 });
    expect(b.send({ standDown: true })).toBe('lowering');
    const c = start();
    c.send({ bagher: true, lowPlay: true, timeToPlatform: 0.9 });
    expect(c.send({ bagher: true, lowPlay: true, ballZ: 0.8, ballVz: -9 })).toBe('recover');
  });
});
