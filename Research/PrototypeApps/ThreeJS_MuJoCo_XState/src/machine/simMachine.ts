import { assign, setup } from 'xstate';
import type { JugglePhase } from '../controller/controller';

/** Osservazione per tick simulato: tutte le transizioni del palleggio derivano da qui. */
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
}

export type FaultReason = 'ballOnGround' | 'ballMissed' | 'contactTimeout' | 'targetUnreachable';

export interface SimContext {
  /** Parametri dei guard, espressi in tick e metri. */
  timeoutTicks: number;
  missHeight: number;
  /** Tick del primo contatto del ciclo corrente (-1 se assente). */
  contactStartTick: number;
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
}

const contactTimedOut = (ctx: SimContext, e: SimEvent) =>
  e.type === 'TICK' && ctx.contactStartTick >= 0 && e.obs.tick - ctx.contactStartTick > ctx.timeoutTicks;

/**
 * Statechart dell'applicazione: loading/ready/running/paused/error/halted.
 * `running` contiene due regioni concorrenti: locomozione (corsa) e palleggio
 * (anticipate → contact → push → release → flight → recover → anticipate).
 * `paused` torna a `running` tramite history profonda, senza perdere la fase.
 */
export const simMachine = setup({
  types: {
    context: {} as SimContext,
    events: {} as SimEvent,
    input: {} as SimMachineInput,
  },
  guards: {
    ballOnGround: ({ event }) => event.type === 'TICK' && event.obs.ballFloor,
    contactTimedOut: ({ context, event }) => contactTimedOut(context, event),
    handBall: ({ event }) => event.type === 'TICK' && event.obs.handBall,
    noHandBall: ({ event }) => event.type === 'TICK' && !event.obs.handBall && !event.obs.grip,
    ballRising: ({ event }) => event.type === 'TICK' && event.obs.ballVz >= 0,
    ballRisingNoContact: ({ event }) =>
      event.type === 'TICK' && event.obs.ballVz > 0 && !event.obs.handBall && !event.obs.grip,
    ballDescending: ({ event }) => event.type === 'TICK' && event.obs.ballVz < 0,
    releaseReady: ({ event }) => event.type === 'TICK' && event.obs.releaseReady,
    missed: ({ context, event }) =>
      event.type === 'TICK' && event.obs.ballZ < context.missHeight && !event.obs.handBall && !event.obs.grip,
  },
  actions: {
    markContactStart: assign({
      contactStartTick: ({ event }) => (event.type === 'TICK' ? event.obs.tick : -1),
    }),
    clearContact: assign({ contactStartTick: -1 }),
    setFault: assign({
      fault: ({ event }, params: { reason: FaultReason }) => (event.type === 'FAULT' ? event.reason : params.reason),
    }),
    setError: assign({
      errorMessage: ({ event }) =>
        event.type === 'DIVERGED' || event.type === 'LOAD_FAILED' ? event.message : 'Errore sconosciuto',
      fatal: ({ event }) => event.type === 'LOAD_FAILED',
    }),
    clearAll: assign({ fault: null, errorMessage: null, contactStartTick: -1 }),
  },
}).createMachine({
  id: 'sim',
  initial: 'loading',
  context: ({ input }) => ({
    timeoutTicks: input.timeoutTicks,
    missHeight: input.missHeight,
    contactStartTick: -1,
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
          initial: 'runningInPlace',
          states: { runningInPlace: {} },
        },
        juggle: {
          initial: 'recover',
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
            flight: {
              entry: 'clearContact',
              on: { TICK: { guard: 'ballDescending', target: 'recover' } },
            },
            recover: {
              on: {
                TICK: [
                  { guard: 'handBall', target: 'contact', actions: 'markContactStart' },
                  { guard: 'missed', target: '#sim.halted', actions: { type: 'setFault', params: { reason: 'ballMissed' } } },
                  { guard: 'ballDescending', target: 'anticipate' },
                ],
              },
            },
            anticipate: {
              on: {
                TICK: [
                  { guard: 'handBall', target: 'contact', actions: 'markContactStart' },
                  { guard: 'missed', target: '#sim.halted', actions: { type: 'setFault', params: { reason: 'ballMissed' } } },
                ],
              },
            },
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
                  { guard: 'ballRisingNoContact', target: 'flight' },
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
                  { guard: 'noHandBall', target: 'flight' },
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
                  { guard: 'noHandBall', target: 'flight' },
                ],
              },
            },
            hist: { type: 'history', history: 'deep' },
          },
        },
      },
    },
    paused: {
      on: {
        START: '#sim.running.juggle.hist',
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

export function jugglePhase(value: unknown): JugglePhase | null {
  if (typeof value !== 'object' || value === null) return null;
  const running = (value as Record<string, unknown>).running as Record<string, unknown> | undefined;
  if (!running) return null;
  return (running.juggle as JugglePhase) ?? null;
}
