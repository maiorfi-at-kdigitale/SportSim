import { assign, setup, type AnyStateMachine } from 'xstate';

/** Fasi delle braccia con il pallone libero (sottomacchina `juggle.free.arms`). */
export type ArmPhase = 'lowering' | 'rest' | 'raising' | 'anticipate';
/** Fasi con il pallone nelle mani (sottomacchina `juggle.handling`). */
export type HandlingPhase = 'contact' | 'push' | 'release';
/** Fase che guida il controllore delle braccia. */
export type JugglePhase = ArmPhase | HandlingPhase;
/** Stato balistico del pallone libero (sottomacchina `juggle.free.ball`). */
export type BallPhase = 'rising' | 'falling';
/** Stato della corsa sul posto (sottomacchina `locomotion`): appoggio sx/dx con sottofasi, voli. */
export type LocomotionPhase =
  | 'leftStance.absorb'
  | 'leftStance.pushOff'
  | 'flightAfterLeft'
  | 'rightStance.absorb'
  | 'rightStance.pushOff'
  | 'flightAfterRight';

export const FREE_PHASES: readonly JugglePhase[] = ['lowering', 'rest', 'raising', 'anticipate'];
export const isFreePhase = (p: JugglePhase | null): boolean => p !== null && FREE_PHASES.includes(p);

/** Fase della corsa di riferimento nel tick, calcolata dal generatore di passo. */
export interface GaitObservation {
  support: 'sx' | 'dx' | null;
  /** Avanzamento dell'appoggio [0, 1), null in volo. */
  stanceProgress: number | null;
}

/** Osservazione per tick simulato: tutte le transizioni derivano da qui. */
export interface TickObservation {
  tick: number;
  time: number;
  ballZ: number;
  ballVz: number;
  handBall: boolean;
  /** Presa temporanea attiva (vincolo nel solver). */
  grip: boolean;
  ballFloor: boolean;
  releaseReady: boolean;
  /** Tempo balistico previsto fino alla quota di presa (Infinity se non la raggiunge) [s]. */
  timeToCatch: number;
  gait: GaitObservation;
}

export type FaultReason = 'ballOnGround' | 'ballMissed' | 'contactTimeout' | 'targetUnreachable';

export interface SimContext {
  /** Parametri dei guard, espressi in tick, secondi e metri. */
  timeoutTicks: number;
  missHeight: number;
  lowerTicks: number;
  raiseTicks: number;
  /** La risalita delle braccia parte quando l'impatto previsto è entro questo tempo [s]. */
  raiseLead: number;
  /** Tick del primo contatto del ciclo corrente (-1 se assente). */
  contactStartTick: number;
  /** Tick d'ingresso nella fase corrente delle braccia (discesa o risalita). */
  armStartTick: number;
  fault: FaultReason | null;
  errorMessage: string | null;
  fatal: boolean;
}

export type SimEvent =
  | { type: 'LOADED' }
  | { type: 'LOAD_FAILED'; message: string }
  | { type: 'START' }
  | { type: 'PAUSE' }
  | { type: 'RESET' }
  | { type: 'TICK'; obs: TickObservation }
  | { type: 'FAULT'; reason: FaultReason }
  | { type: 'DIVERGED'; message: string };

export interface SimMachineInput {
  timeoutTicks: number;
  missHeight: number;
  lowerTicks: number;
  raiseTicks: number;
  raiseLead: number;
}

type Tick = Extract<SimEvent, { type: 'TICK' }>;
const isTick = (e: SimEvent): e is Tick => e.type === 'TICK';
const contactTimedOut = (ctx: SimContext, e: SimEvent) =>
  isTick(e) && ctx.contactStartTick >= 0 && e.obs.tick - ctx.contactStartTick > ctx.timeoutTicks;
/** Nessun evento del pallone che abbia precedenza (contatto o pallone perso): le regioni possono avanzare. */
const calm = (ctx: SimContext, e: Tick) => !e.obs.handBall && !(e.obs.ballZ < ctx.missHeight);
const armElapsed = (ctx: SimContext, e: Tick) => e.obs.tick - ctx.armStartTick;

const FREE = '#sim.running.juggle.free';
/** Rilascio o rimbalzo: il pallone sale e le braccia scendono a riposo. */
const TO_FREE_AFTER_THROW = [`${FREE}.ball.rising`, `${FREE}.arms.lowering`];

/**
 * Statechart dell'applicazione: loading/ready/running/paused/halted/error.
 * `running` ha due sottomacchine concorrenti:
 *  - `locomotion` (corsa saltellata): leftStance{absorb→pushOff} → flightAfterLeft →
 *    rightStance{absorb→pushOff} → flightAfterRight → …, guidata dalla fase del passo di riferimento;
 *  - `juggle` (gestione del pallone):
 *     - `free` (pallone libero, regioni parallele): `ball` rising→falling (balistica) e
 *       `arms` lowering → rest → raising → anticipate (braccia a riposo durante il volo e
 *       risalita anticipata in base al tempo d'impatto previsto, con margine);
 *     - `handling` (pallone nelle mani): contact (frenata) → push (spinta) → release.
 * `paused` torna a `running` tramite history profonda (ripristina entrambe le sottomacchine).
 */
export const simMachine = setup({
  types: {
    context: {} as SimContext,
    events: {} as SimEvent,
    input: {} as SimMachineInput,
  },
  guards: {
    ballOnGround: ({ event }) => isTick(event) && event.obs.ballFloor,
    contactTimedOut: ({ context, event }) => contactTimedOut(context, event),
    handBall: ({ event }) => isTick(event) && event.obs.handBall,
    noHandBall: ({ event }) => isTick(event) && !event.obs.handBall && !event.obs.grip,
    ballRising: ({ event }) => isTick(event) && event.obs.ballVz >= 0,
    ballRisingNoContact: ({ event }) => isTick(event) && event.obs.ballVz > 0 && !event.obs.handBall && !event.obs.grip,
    releaseReady: ({ event }) => isTick(event) && event.obs.releaseReady,
    missed: ({ context, event }) =>
      isTick(event) && event.obs.ballZ < context.missHeight && !event.obs.handBall && !event.obs.grip,
    // Regione `ball` del pallone libero.
    pastApex: ({ context, event }) => isTick(event) && calm(context, event) && event.obs.ballVz < 0,
    // Regione `arms` del pallone libero.
    catchSoon: ({ context, event }) => isTick(event) && calm(context, event) && event.obs.timeToCatch <= context.raiseLead,
    loweringDone: ({ context, event }) => isTick(event) && calm(context, event) && armElapsed(context, event) >= context.lowerTicks,
    raisingDone: ({ context, event }) => isTick(event) && calm(context, event) && armElapsed(context, event) >= context.raiseTicks,
    // Sottomacchina della corsa (fase del passo di riferimento).
    gaitPushOff: ({ event }) =>
      isTick(event) && event.obs.gait.stanceProgress !== null && event.obs.gait.stanceProgress >= 0.5,
    gaitAirborne: ({ event }) => isTick(event) && event.obs.gait.support === null,
    gaitLeftStance: ({ event }) => isTick(event) && event.obs.gait.support === 'sx',
    gaitRightStance: ({ event }) => isTick(event) && event.obs.gait.support === 'dx',
  },
  actions: {
    markContactStart: assign({ contactStartTick: ({ event }) => (isTick(event) ? event.obs.tick : -1) }),
    markArmStart: assign({ armStartTick: ({ event }) => (isTick(event) ? event.obs.tick : 0) }),
    clearContact: assign({ contactStartTick: -1 }),
    setFault: assign({
      fault: ({ event }, params: { reason: FaultReason }) => (event.type === 'FAULT' ? event.reason : params.reason),
    }),
    setError: assign({
      errorMessage: ({ event }) =>
        event.type === 'DIVERGED' || event.type === 'LOAD_FAILED' ? event.message : 'Errore sconosciuto',
      fatal: ({ event }) => event.type === 'LOAD_FAILED',
    }),
    // Dopo un reset il solver riparte dal tick 0: la prima risalita delle braccia parte da lì.
    clearAll: assign({ fault: null, errorMessage: null, contactStartTick: -1, armStartTick: 0 }),
  },
}).createMachine({
  id: 'sim',
  initial: 'loading',
  context: ({ input }) => ({
    ...input,
    contactStartTick: -1,
    armStartTick: 0,
    fault: null,
    errorMessage: null,
    fatal: false,
  }),
  states: {
    loading: {
      on: {
        LOADED: 'ready',
        LOAD_FAILED: { target: 'error', actions: 'setError' },
      },
    },
    ready: {
      entry: 'clearAll',
      on: {
        START: 'running',
        FAULT: { target: 'halted', actions: { type: 'setFault', params: { reason: 'targetUnreachable' } } },
      },
    },
    running: {
      type: 'parallel',
      on: {
        PAUSE: 'paused',
        RESET: 'ready',
        DIVERGED: { target: 'error', actions: 'setError' },
        FAULT: { target: 'halted', actions: { type: 'setFault', params: { reason: 'targetUnreachable' } } },
      },
      states: {
        locomotion: {
          initial: 'leftStance',
          states: {
            leftStance: {
              initial: 'absorb',
              on: { TICK: { guard: 'gaitAirborne', target: 'flightAfterLeft' } },
              states: {
                absorb: { on: { TICK: { guard: 'gaitPushOff', target: 'pushOff' } } },
                pushOff: {},
              },
            },
            flightAfterLeft: { on: { TICK: { guard: 'gaitRightStance', target: 'rightStance' } } },
            rightStance: {
              initial: 'absorb',
              on: { TICK: { guard: 'gaitAirborne', target: 'flightAfterRight' } },
              states: {
                absorb: { on: { TICK: { guard: 'gaitPushOff', target: 'pushOff' } } },
                pushOff: {},
              },
            },
            flightAfterRight: { on: { TICK: { guard: 'gaitLeftStance', target: 'leftStance' } } },
          },
        },
        juggle: {
          initial: 'free',
          on: {
            TICK: [
              {
                guard: 'ballOnGround',
                target: '#sim.halted',
                actions: { type: 'setFault', params: { reason: 'ballOnGround' } },
              },
            ],
          },
          states: {
            free: {
              type: 'parallel',
              on: {
                TICK: [
                  { guard: 'handBall', target: 'handling', actions: 'markContactStart' },
                  { guard: 'missed', target: '#sim.halted', actions: { type: 'setFault', params: { reason: 'ballMissed' } } },
                ],
              },
              states: {
                ball: {
                  // All'avvio il pallone viene lasciato cadere da fermo.
                  initial: 'falling',
                  states: {
                    rising: { on: { TICK: { guard: 'pastApex', target: 'falling' } } },
                    falling: {},
                  },
                },
                arms: {
                  // All'avvio le braccia salgono subito in posa di ricezione.
                  initial: 'raising',
                  states: {
                    lowering: {
                      on: {
                        TICK: [
                          // Volo breve: la risalita ha la precedenza sul completamento della discesa.
                          { guard: 'catchSoon', target: 'raising', actions: 'markArmStart' },
                          { guard: 'loweringDone', target: 'rest' },
                        ],
                      },
                    },
                    rest: { on: { TICK: { guard: 'catchSoon', target: 'raising', actions: 'markArmStart' } } },
                    raising: { on: { TICK: { guard: 'raisingDone', target: 'anticipate' } } },
                    anticipate: {},
                  },
                },
              },
            },
            handling: {
              initial: 'contact',
              states: {
                contact: {
                  on: {
                    TICK: [
                      {
                        guard: 'contactTimedOut',
                        target: '#sim.halted',
                        actions: { type: 'setFault', params: { reason: 'contactTimeout' } },
                      },
                      { guard: 'missed', target: '#sim.halted', actions: { type: 'setFault', params: { reason: 'ballMissed' } } },
                      // Rimbalzo verso l'alto senza spinta: il ciclo prosegue come volo (apice registrato).
                      { guard: 'ballRisingNoContact', target: TO_FREE_AFTER_THROW, actions: ['clearContact', 'markArmStart'] },
                      { guard: 'ballRising', target: 'push' },
                    ],
                  },
                },
                push: {
                  on: {
                    TICK: [
                      {
                        guard: 'contactTimedOut',
                        target: '#sim.halted',
                        actions: { type: 'setFault', params: { reason: 'contactTimeout' } },
                      },
                      { guard: 'releaseReady', target: 'release' },
                      { guard: 'noHandBall', target: TO_FREE_AFTER_THROW, actions: ['clearContact', 'markArmStart'] },
                    ],
                  },
                },
                release: {
                  on: {
                    TICK: [
                      {
                        guard: 'contactTimedOut',
                        target: '#sim.halted',
                        actions: { type: 'setFault', params: { reason: 'contactTimeout' } },
                      },
                      { guard: 'noHandBall', target: TO_FREE_AFTER_THROW, actions: ['clearContact', 'markArmStart'] },
                    ],
                  },
                },
              },
            },
          },
        },
        // History profonda dello stato parallelo: ripristina insieme corsa e gestione del pallone.
        hist: { type: 'history', history: 'deep' },
      },
    },
    paused: {
      on: {
        START: '#sim.running.hist',
        RESET: 'ready',
      },
    },
    halted: {
      on: { RESET: 'ready' },
    },
    error: {
      on: {
        RESET: { guard: ({ context }) => !context.fatal, target: 'ready' },
      },
    },
  },
});

export type TopState = 'loading' | 'ready' | 'running' | 'paused' | 'halted' | 'error';

export function topState(value: unknown): TopState {
  if (typeof value === 'string') return value as TopState;
  return Object.keys(value as object)[0] as TopState;
}

/** Percorsi delle foglie attive, es. `running.juggle.free.arms.rest`. */
export function activePaths(value: unknown, prefix = ''): string[] {
  if (typeof value === 'string') return [prefix ? `${prefix}.${value}` : value];
  const out: string[] = [];
  for (const [k, v] of Object.entries(value as Record<string, unknown>)) {
    out.push(...activePaths(v, prefix ? `${prefix}.${k}` : k));
  }
  return out;
}

const leafAfter = (paths: string[], prefix: string): string | null => {
  const p = paths.find((x) => x.startsWith(`${prefix}.`));
  return p ? p.slice(prefix.length + 1) : null;
};

/** Fase che guida le braccia: fase di `arms` con pallone libero, oppure di `handling`. */
export function jugglePhase(value: unknown): JugglePhase | null {
  const paths = activePaths(value);
  return (leafAfter(paths, 'running.juggle.free.arms') ?? leafAfter(paths, 'running.juggle.handling')) as JugglePhase | null;
}

export function ballPhase(value: unknown): BallPhase | null {
  return leafAfter(activePaths(value), 'running.juggle.free.ball') as BallPhase | null;
}

export function locomotionPhase(value: unknown): LocomotionPhase | null {
  return leafAfter(activePaths(value), 'running.locomotion') as LocomotionPhase | null;
}

/** Regioni tracciate nel registro delle transizioni. */
export type Region = 'app' | 'locomotion' | 'ball' | 'arms';

/** Stato attivo per regione (null se la regione non è attiva). */
export function regionStates(value: unknown): Record<Region, string | null> {
  const paths = activePaths(value);
  const handling = leafAfter(paths, 'running.juggle.handling');
  return {
    app: topState(value),
    locomotion: leafAfter(paths, 'running.locomotion'),
    // Con il pallone nelle mani la regione balistica non esiste: lo stato è «in mano».
    ball: leafAfter(paths, 'running.juggle.free.ball') ?? (handling ? 'held' : null),
    arms: leafAfter(paths, 'running.juggle.free.arms') ?? (handling ? `handling.${handling}` : null),
  };
}

/** Albero statico degli stati (per la visualizzazione), ricavato dalla definizione della macchina. */
export interface StateTreeNode {
  key: string;
  path: string;
  type: string;
  children: StateTreeNode[];
}

export function stateTree(machine: AnyStateMachine = simMachine): StateTreeNode {
  const walk = (node: AnyStateMachine['root']): StateTreeNode => ({
    key: node.key,
    path: node.path.join('.'),
    type: node.type,
    children: Object.values(node.states)
      .filter((c) => c.type !== 'history')
      .map((c) => walk(c)),
  });
  return walk(machine.root);
}
