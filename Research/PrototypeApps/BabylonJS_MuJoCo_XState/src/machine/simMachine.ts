import { and, assign, not, setup, stateIn, type AnyStateMachine } from 'xstate';
import { LOCOMOTION_MODES, type LocomotionMode } from '../controller/locomotionState';
import {
  PALLEGGIO,
  PALLEGGIO_FREE_PHASES,
  validatePalleggioStoryboard,
  type PalleggioDefinition,
  type PalleggioPhase,
} from '../fundamentals/palleggio';
import { validateFundamental } from '../fundamentals/contract';

/** Fasi delle braccia con il pallone libero (sottomacchina `juggle.free.arms`). */
export type ArmPhase = 'lowering' | 'rest' | 'raising' | 'load' | 'anticipate' | 'land';
/** Fasi con il pallone nelle mani (sottomacchina `juggle.handling`). */
export type HandlingPhase = 'contact' | 'push' | 'release';
/** Recupero della palla persa (sottomacchina `juggle.recovery`). */
export type RecoveryPhase = 'dropping' | 'grounded' | 'respawn';
/**
 * Fase che guida il controllore delle braccia: fase dello storyboard del palleggio
 * (`src/fundamentals/palleggio.ts`). `recover` = palla persa: braccia verso il riposo, nessuna presa e
 * nessuna forza sul pallone, finché non compare una nuova palla.
 */
export type JugglePhase = PalleggioPhase;
/** Stato balistico del pallone libero (sottomacchina `juggle.free.ball`). */
export type BallPhase = 'rising' | 'falling';
export type { LocomotionMode };
/** Appoggio nella sottomacchina `locomotion`: doppio, singolo sinistro/destro, volo. */
export type SupportPhase = 'doubleSupport' | 'leftStance' | 'rightStance' | 'flight';
/**
 * Appoggi ammessi per andatura: niente volo in attesa, camminata e rotazione (passi con doppio
 * appoggio); volo solo in corsa, in frenata dalla corsa e nel salto del fondamentale.
 */
export const LOCOMOTION_SUPPORTS: Record<LocomotionMode, readonly SupportPhase[]> = {
  ready: ['doubleSupport', 'leftStance', 'rightStance'],
  walking: ['doubleSupport', 'leftStance', 'rightStance'],
  turning: ['doubleSupport', 'leftStance', 'rightStance'],
  running: ['doubleSupport', 'leftStance', 'rightStance', 'flight'],
  braking: ['doubleSupport', 'leftStance', 'rightStance', 'flight'],
  jumping: ['doubleSupport', 'flight'],
};
/** Stato della sottomacchina `locomotion`: andatura realizzata e appoggio (es. `walking.leftStance`). */
export type LocomotionPhase = `${LocomotionMode}.${SupportPhase}`;
const supportPhase = (s: 'sx' | 'dx' | 'both' | null): SupportPhase =>
  s === 'both' ? 'doubleSupport' : s === 'sx' ? 'leftStance' : s === 'dx' ? 'rightStance' : 'flight';

export const FREE_PHASES: readonly JugglePhase[] = PALLEGGIO_FREE_PHASES;
export const isFreePhase = (p: JugglePhase | null): boolean => p !== null && FREE_PHASES.includes(p);

/** Andatura e appoggio dell'atleta nel tick, dal suo stato locomotorio (generatore di passo). */
export interface GaitObservation {
  /** Andatura realizzata (assente = attesa). */
  mode?: LocomotionMode;
  /** Piedi in appoggio: 'both' doppio appoggio, null volo. */
  support: 'sx' | 'dx' | 'both' | null;
  /** Avanzamento dell'appoggio singolo [0, 1], null altrimenti. */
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
  /**
   * L'inseguimento prevede che il pallone non sarà raggiungibile in tempo: le braccia non risalgono in
   * posa di ricezione e restano nell'oscillazione della corsa (fase `rest`).
   */
  catchUnreachable: boolean;
  /**
   * Pallone irraggiungibile anche oltre la portata delle mani (distanza dal bersaglio del corpo
   * maggiore di `reception.trackRange`): serve correre (`chase`). Assente = come `catchUnreachable`.
   */
  ballFar?: boolean;
  gait: GaitObservation;
  /**
   * Squadra: il pallone è in mano (contatto o presa) a un ALTRO uomo. Non è una perdita per nessuno
   * (guard `missed`). Assente o false nella modalità singola.
   */
  ballHeld?: boolean;
  /**
   * Squadra: questo uomo non è il ricevitore della palla in volo. Le braccia non risalgono in
   * ricezione e, se erano già su (il ricevitore è cambiato), tornano a riposo. Assente o false nella
   * modalità singola.
   */
  standDown?: boolean;
}

/**
 * Anomalie che fermano la simulazione (configurazione non realizzabile). La perdita del pallone NON è
 * un'anomalia: avvia il recupero. L'instabilità numerica porta allo stato `error`.
 */
export type FaultReason = 'targetUnreachable';
/**
 * Motivo della perdita del pallone: sceso sotto la quota minima senza mani (`missed`), a contatto col
 * pavimento (`floor`), o rilancio fallito perché il contatto ha superato il timeout (`contactTimeout`:
 * la presa viene rilasciata e il pallone cade).
 */
export type LossReason = 'missed' | 'floor' | 'contactTimeout';

export interface SimContext {
  /** Parametri dei guard, espressi in tick, secondi e metri. */
  timeoutTicks: number;
  missHeight: number;
  /** Tempi nominali del gesto in tick, per chiave (guard degli avanzamenti `elapsed` dello storyboard). */
  durationTicks: Readonly<Record<string, number>>;
  /** La risalita delle braccia parte quando l'impatto previsto è entro questo tempo [s]. */
  raiseLead: number;
  /** Il caricamento del salto parte quando l'impatto previsto è entro questo tempo [s]. */
  jumpLead: number;
  /** Le braccia scendono a riposo solo se l'impatto previsto è oltre questo tempo [s]. */
  restWindow: number;
  /** Permanenza della palla persa sul pavimento prima della comparsa della nuova [tick]. */
  groundTicks: number;
  /** Tick d'arrivo a terra della palla persa (-1 se assente). */
  groundTick: number;
  /** Motivo dell'ultima perdita del pallone (null se nessuna). */
  lossReason: LossReason | null;
  /** Palle perse e palle nuove comparse dall'ultimo reset. */
  losses: number;
  respawns: number;
  /** Tick del primo contatto del ciclo corrente (-1 se assente). */
  contactStartTick: number;
  /**
   * Tick d'ingresso nella fase corrente dello storyboard (inizio di blend e degli avanzamenti
   * `elapsed`). Il recupero (`recover`) è una sola fase: le sue sottofasi non lo aggiornano.
   */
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
  | { type: 'DIVERGED'; message: string }
  /** Il simulatore ha posto nel solver una nuova palla (identità/generazione nuova). */
  | { type: 'BALL_RESPAWNED'; generation: number };

export interface SimMachineInput {
  timeoutTicks: number;
  missHeight: number;
  durationTicks: Readonly<Record<string, number>>;
  raiseLead: number;
  /** Facoltativo per compatibilità: senza, `jumpSoon` non scatta mai (nessun salto). */
  jumpLead?: number;
  /** Facoltativo: senza, `restWindow` vale sempre (braccia libere di scendere). */
  restWindow?: number;
  groundTicks: number;
}

type Tick = Extract<SimEvent, { type: 'TICK' }>;
const isTick = (e: SimEvent): e is Tick => e.type === 'TICK';
const contactTimedOut = (ctx: SimContext, e: SimEvent) =>
  isTick(e) && ctx.contactStartTick >= 0 && e.obs.tick - ctx.contactStartTick > ctx.timeoutTicks;
/** Nessun evento del pallone che abbia precedenza (contatto o pallone perso): le regioni possono avanzare. */
const calm = (ctx: SimContext, e: Tick) => !e.obs.handBall && !(e.obs.ballZ < ctx.missHeight);
const phaseElapsed = (ctx: SimContext, e: Tick) => e.obs.tick - ctx.armStartTick;

const FREE = '#sim.running.juggle.free';
const RECOVERY = '#sim.running.juggle.recovery';
/** Rilascio o rimbalzo: il pallone sale e le braccia entrano nella fase libera indicata dallo storyboard. */
const toFreeAfterThrow = (arms: string) => [`${FREE}.ball.rising`, `${FREE}.arms.${arms}`];
/** Nuova palla in caduta dall'alto: le braccia (a riposo) risalgono quando l'impatto è vicino. */
const TO_FREE_AFTER_RESPAWN = [`${FREE}.ball.falling`, `${FREE}.arms.rest`];
/** Perdita del pallone: a terra (contatto col pavimento) o mancato dalle mani (ancora in caduta). */
const LOSE_ON_FLOOR = {
  guard: 'ballOnGround',
  target: `${RECOVERY}.grounded`,
  actions: [{ type: 'markLost', params: { reason: 'floor' } }, 'markGrounded', 'clearContact', 'markArmStart'],
} as const;
const LOSE_MISSED = {
  guard: 'missed',
  target: `${RECOVERY}.dropping`,
  actions: [{ type: 'markLost', params: { reason: 'missed' } }, 'clearContact', 'markArmStart'],
} as const;
/** Rilancio fallito: contatto oltre il timeout. La presa si rilascia e il pallone cade (recupero). */
const LOSE_TIMEOUT = {
  guard: 'contactTimedOut',
  target: `${RECOVERY}.dropping`,
  actions: [{ type: 'markLost', params: { reason: 'contactTimeout' } }, 'clearContact', 'markArmStart'],
} as const;

/**
 * Statechart dell'applicazione: loading/ready/running/paused/halted/error.
 * `running` ha due sottomacchine concorrenti:
 *  - `locomotion` (andatura dell'atleta): ready | walking | turning | running | braking | jumping, ognuna
 *    con l'appoggio corrente (doubleSupport | leftStance | rightStance | flight, volo solo in corsa,
 *    frenata e salto), guidata dallo stato locomotorio dell'atleta (`obs.gait`);
 *  - `juggle` (gestione del pallone):
 *     - `free` (pallone libero, regioni parallele): `ball` rising→falling (balistica) e
 *       `arms` lowering → rest → raising → anticipate (braccia a riposo durante il volo e
 *       risalita anticipata in base al tempo d'impatto previsto, con margine; se l'inseguimento
 *       prevede il pallone irraggiungibile le braccia restano in `rest`, nell'oscillazione della corsa);
 *       stato iniziale e uscite di `arms` sono compilati dallo storyboard (`createSimMachine`);
 *     - `handling` (pallone nelle mani): contact (frenata) → push (spinta) → release;
 *     - `recovery` (pallone perso): dropping (caduta fisica) → grounded (sul pavimento, attesa
 *       `groundTicks`) → respawn (il simulatore pone una nuova palla e invia BALL_RESPAWNED) → free.
 *       La perdita del pallone non ferma la simulazione e non azzera atleta, tempo o storico.
 * `paused` torna a `running` tramite history profonda (ripristina entrambe le sottomacchine).
 * Restano arresti espliciti: `halted` per target irraggiungibile (configurazione), `error` per divergenza
 * numerica. Un contatto oltre il timeout è un rilancio fallito: la palla è persa e recuperata.
 */
const machineSetup = setup({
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
      isTick(event) && event.obs.ballZ < context.missHeight && !event.obs.handBall && !event.obs.grip && !event.obs.ballHeld,
    // Regione `ball` del pallone libero.
    pastApex: ({ context, event }) => isTick(event) && calm(context, event) && event.obs.ballVz < 0,
    // Regione `arms` del pallone libero: la risalita parte solo se il pallone è raggiungibile.
    catchSoon: ({ context, event }) =>
      isTick(event) &&
      calm(context, event) &&
      event.obs.timeToCatch <= context.raiseLead &&
      !event.obs.catchUnreachable &&
      !event.obs.standDown,
    // Salto: caricamento quando l'impatto previsto (alla quota di contatto in volo) è entro `jumpLead`.
    // Le braccia sono già in ricezione: il salto parte anche se il corpo non arriva esattamente sotto il
    // pallone (le mani lo inseguono entro `trackRange`); un pallone lontano porta prima a `chase`.
    jumpSoon: ({ context, event }) =>
      isTick(event) && calm(context, event) && event.obs.timeToCatch <= context.jumpLead && !event.obs.standDown,
    // Pallone previsto irraggiungibile con la postura corrente: le braccia scendono per correre.
    // Previsione finita: con il pallone già sotto la quota di contatto (nessuna radice) non si scende.
    restWindow: ({ context, event }) =>
      isTick(event) && calm(context, event) && Number.isFinite(event.obs.timeToCatch) && event.obs.timeToCatch > context.restWindow,
    chase: ({ context, event }) =>
      isTick(event) && calm(context, event) && (event.obs.ballFar ?? event.obs.catchUnreachable) && !event.obs.standDown,
    // Squadra: un altro uomo è il ricevitore, le braccia tornano a riposo.
    standDown: ({ context, event }) => isTick(event) && calm(context, event) && event.obs.standDown === true,
    // Avanzamento `elapsed` dello storyboard: durata nominale (chiave dei tempi) dall'ingresso nella fase.
    elapsed: ({ context, event }, params: { duration: string }) =>
      isTick(event) && calm(context, event) && phaseElapsed(context, event) >= context.durationTicks[params.duration],
    // Recupero del pallone perso.
    groundDwellDone: ({ context, event }) =>
      isTick(event) && context.groundTick >= 0 && event.obs.tick - context.groundTick >= context.groundTicks,
    // Sottomacchina della locomozione: andatura e appoggio osservati.
    gaitIs: ({ event }, params: { mode: LocomotionMode; support: SupportPhase }) =>
      isTick(event) && (event.obs.gait.mode ?? 'ready') === params.mode && supportPhase(event.obs.gait.support) === params.support,
  },
  actions: {
    markContactStart: assign({ contactStartTick: ({ event }) => (isTick(event) ? event.obs.tick : -1) }),
    markArmStart: assign({ armStartTick: ({ event }) => (isTick(event) ? event.obs.tick : 0) }),
    clearContact: assign({ contactStartTick: -1 }),
    markLost: assign({
      lossReason: (_, params: { reason: LossReason }) => params.reason,
      losses: ({ context }) => context.losses + 1,
      groundTick: -1,
    }),
    markGrounded: assign({ groundTick: ({ event }) => (isTick(event) ? event.obs.tick : -1) }),
    markRespawned: assign({ respawns: ({ context }) => context.respawns + 1, groundTick: -1 }),
    setFault: assign({
      fault: ({ event }, params: { reason: FaultReason }) => (event.type === 'FAULT' ? event.reason : params.reason),
    }),
    setError: assign({
      errorMessage: ({ event }) =>
        event.type === 'DIVERGED' || event.type === 'LOAD_FAILED' ? event.message : 'Errore sconosciuto',
      fatal: ({ event }) => event.type === 'LOAD_FAILED',
    }),
    // Dopo un reset il solver riparte dal tick 0: la prima risalita delle braccia parte da lì.
    clearAll: assign({
      fault: null,
      errorMessage: null,
      contactStartTick: -1,
      armStartTick: 0,
      groundTick: -1,
      lossReason: null,
      losses: 0,
      respawns: 0,
    }),
  },
});

/** Guard nominali della regione `arms` compilati dagli avanzamenti dello storyboard. */
type ArmGuard = 'catchSoon' | 'standDown' | 'jumpSoon' | 'chase' | 'restWindow' | { type: 'elapsed'; params: { duration: string } };

/**
 * Regione `arms` (pallone libero) compilata dalla definizione: per ogni fase libera gli avanzamenti
 * nominali, nell'ordine dello storyboard. Ogni guard nominale include `calm`: contatto e perdita del
 * pallone (transizioni fisiche della regione `free` e della gestione) hanno sempre la precedenza.
 */
function armStates(def: PalleggioDefinition) {
  const states: Record<string, { on: { TICK: { guard: ArmGuard; target: string; actions: 'markArmStart' }[] } }> = {};
  for (const p of PALLEGGIO_FREE_PHASES) {
    const TICK: { guard: ArmGuard; target: string; actions: 'markArmStart' }[] = [];
    for (const a of def.phases[p].advance) {
      if (a.when.kind === 'elapsed') {
        TICK.push({ guard: { type: 'elapsed', params: { duration: a.when.duration } }, target: a.to, actions: 'markArmStart' });
      } else if (a.when.event === 'catchSoon' || a.when.event === 'standDown' || a.when.event === 'jumpSoon' || a.when.event === 'chase' || a.when.event === 'restWindow') {
        TICK.push({ guard: a.when.event, target: a.to, actions: 'markArmStart' });
      }
      // Gli eventi fisici (es. `handBall` → contact) sono transizioni strutturali della regione `free`.
    }
    states[p] = { on: { TICK } };
  }
  return states;
}

/**
 * Statechart per una definizione del palleggio: fase iniziale e avanzamenti nominali delle braccia sono
 * letti dallo storyboard; le transizioni fisiche (contatto, frenata, rilascio, perdite, nuova palla)
 * sono strutturali. Una definizione fuori dalle varianti supportate è rifiutata con un'eccezione.
 */
export function createSimMachine(def: PalleggioDefinition = PALLEGGIO) {
  const cached = machines.get(def);
  if (cached) return cached;
  const errors = [...validateFundamental(def), ...validatePalleggioStoryboard(def)];
  if (errors.length) throw new Error(`Storyboard del palleggio non supportato dalla statechart: ${errors.join('; ')}`);
  const machine = buildMachine(def);
  machines.set(def, machine);
  return machine;
}

/** Destinazione (fase libera) di un'uscita dalla gestione nello storyboard (validata da `validatePalleggioStoryboard`). */
function exitTarget(def: PalleggioDefinition, phase: 'contact' | 'push' | 'release', event: 'ballRisingNoContact' | 'noHandBall') {
  const a = def.phases[phase].advance.find((x) => x.when.kind === 'event' && x.when.event === event);
  return toFreeAfterThrow(a ? a.to : 'lowering');
}

/** Stati della regione `locomotion`: un composto per andatura con i suoi appoggi ammessi. */
const LOCOMOTION_STATES = Object.fromEntries(
  LOCOMOTION_MODES.map((m) => [
    m,
    { initial: 'doubleSupport' as const, states: Object.fromEntries(LOCOMOTION_SUPPORTS[m].map((s) => [s, {}])) },
  ]),
);
/** Transizioni della regione `locomotion`: verso la coppia (andatura, appoggio) osservata, se diversa. */
const LOCOMOTION_TRANSITIONS = LOCOMOTION_MODES.flatMap((mode) =>
  LOCOMOTION_SUPPORTS[mode].map((support) => ({
    guard: and([{ type: 'gaitIs' as const, params: { mode, support } }, not(stateIn(`#sim.running.locomotion.${mode}.${support}`))]),
    target: `.${mode}.${support}`,
  })),
);

const buildMachine = (def: PalleggioDefinition) => machineSetup.createMachine({
  id: 'sim',
  initial: 'loading',
  context: ({ input }) => ({
    ...input,
    jumpLead: input.jumpLead ?? -Infinity,
    restWindow: input.restWindow ?? 0,
    contactStartTick: -1,
    armStartTick: 0,
    groundTick: -1,
    lossReason: null,
    losses: 0,
    respawns: 0,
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
          initial: 'ready',
          on: { TICK: LOCOMOTION_TRANSITIONS },
          states: LOCOMOTION_STATES,
        },
        juggle: {
          initial: 'free',
          states: {
            free: {
              type: 'parallel',
              on: {
                TICK: [
                  LOSE_ON_FLOOR,
                  { guard: 'handBall', target: 'handling', actions: ['markContactStart', 'markArmStart'] },
                  LOSE_MISSED,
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
                  // Fase d'ingresso e avanzamenti nominali dallo storyboard (base: risalita immediata).
                  initial: def.initial,
                  states: armStates(def),
                },
              },
            },
            handling: {
              initial: 'contact',
              // Pallone a terra durante la gestione (es. scivolato dalle mani): recupero.
              on: { TICK: LOSE_ON_FLOOR },
              states: {
                contact: {
                  on: {
                    TICK: [
                      LOSE_TIMEOUT,
                      LOSE_MISSED,
                      // Rimbalzo verso l'alto senza spinta: il ciclo prosegue come volo (apice registrato).
                      { guard: 'ballRisingNoContact', target: exitTarget(def, 'contact', 'ballRisingNoContact'), actions: ['clearContact', 'markArmStart'] },
                      { guard: 'ballRising', target: 'push', actions: 'markArmStart' },
                    ],
                  },
                },
                push: {
                  on: {
                    TICK: [
                      LOSE_TIMEOUT,
                      { guard: 'releaseReady', target: 'release', actions: 'markArmStart' },
                      { guard: 'noHandBall', target: exitTarget(def, 'push', 'noHandBall'), actions: ['clearContact', 'markArmStart'] },
                    ],
                  },
                },
                release: {
                  on: {
                    TICK: [
                      LOSE_TIMEOUT,
                      { guard: 'noHandBall', target: exitTarget(def, 'release', 'noHandBall'), actions: ['clearContact', 'markArmStart'] },
                    ],
                  },
                },
              },
            },
            recovery: {
              initial: 'dropping',
              states: {
                // Caduta fisica della palla persa (solo gravità e contatti: niente presa, niente forze).
                // La nuova palla compare solo dopo il contatto reale col pavimento: nessun timeout.
                dropping: { on: { TICK: { guard: 'ballOnGround', target: 'grounded', actions: 'markGrounded' } } },
                grounded: { on: { TICK: { guard: 'groundDwellDone', target: 'respawn' } } },
                // Il simulatore pone la nuova palla nel solver e lo conferma con BALL_RESPAWNED.
                respawn: { on: { BALL_RESPAWNED: { target: TO_FREE_AFTER_RESPAWN, actions: ['markRespawned', 'markArmStart'] } } },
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

const machines = new WeakMap<PalleggioDefinition, ReturnType<typeof buildMachine>>();

/** Statechart della definizione di riferimento (tipi, albero degli stati, test). */
export const simMachine = createSimMachine(PALLEGGIO);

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

/** Fase che guida le braccia: fase di `arms` con pallone libero, di `handling`, o `recover`. */
export function jugglePhase(value: unknown): JugglePhase | null {
  const paths = activePaths(value);
  if (leafAfter(paths, 'running.juggle.recovery')) return 'recover';
  return (leafAfter(paths, 'running.juggle.free.arms') ?? leafAfter(paths, 'running.juggle.handling')) as JugglePhase | null;
}

/** Fase del recupero della palla persa (null se il pallone è in gioco). */
export function recoveryPhase(value: unknown): RecoveryPhase | null {
  return leafAfter(activePaths(value), 'running.juggle.recovery') as RecoveryPhase | null;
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
  const recovery = leafAfter(paths, 'running.juggle.recovery');
  return {
    app: topState(value),
    locomotion: leafAfter(paths, 'running.locomotion'),
    // Con il pallone nelle mani la regione balistica non esiste: lo stato è «in mano»;
    // con il pallone perso è la fase del recupero (`lost.dropping`, `lost.grounded`, `lost.respawn`).
    ball:
      leafAfter(paths, 'running.juggle.free.ball') ??
      (handling ? 'held' : recovery ? `lost.${recovery}` : null),
    arms: leafAfter(paths, 'running.juggle.free.arms') ?? (handling ? `handling.${handling}` : recovery ? 'recover' : null),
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
