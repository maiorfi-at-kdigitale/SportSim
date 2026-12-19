import type { MotionPosture } from './contract';
import type { PalleggioDefinition, PalleggioPhase, PalleggioTiming } from './palleggio';

/**
 * Adattatori del palleggio verso statechart, locomozione e inseguimento. Dipendono dalla definizione
 * (dati del gesto), mai il contrario: nessun import da controllore o statechart. La STRUTTURA dello
 * storyboard (fase iniziale e avanzamenti) è compilata nella statechart da `createSimMachine`.
 */

/** Parametri dei guard della statechart (stessa forma di `SimMachineInput`), in tick, secondi e metri. */
export interface PalleggioMachineParams {
  timeoutTicks: number;
  missHeight: number;
  /** Ogni tempo nominale del gesto in tick (guard degli avanzamenti `elapsed`). */
  durationTicks: Record<PalleggioTiming, number>;
  raiseLead: number;
}

/** Tempi e soglie del gesto tradotti per i guard della statechart, al passo fisso `dt`. */
export function palleggioMachineParams(def: PalleggioDefinition, dt: number): PalleggioMachineParams {
  const { timing, reception, stroke, interaction } = def.params;
  return {
    timeoutTicks: Math.round(timing.contactTimeout / dt),
    missHeight: reception.catchHeight - stroke.cushionDepth - interaction.missMargin,
    durationTicks: Object.fromEntries(Object.entries(timing).map(([k, v]) => [k, Math.round(v / dt)])) as Record<
      PalleggioTiming,
      number
    >,
    raiseLead: timing.raiseDuration + timing.prepMargin,
  };
}

/** Politica di moto richiesta dallo storyboard nella fase corrente. */
export function palleggioPosture(def: PalleggioDefinition, phase: PalleggioPhase): MotionPosture {
  return def.phases[phase].body.locomotion;
}

/** Parametri del fondamentale usati dall'inseguimento generico (`planIntercept`). */
export function palleggioInterceptParams(def: PalleggioDefinition): { catchHeight: number } {
  return { catchHeight: def.params.reception.catchHeight };
}
