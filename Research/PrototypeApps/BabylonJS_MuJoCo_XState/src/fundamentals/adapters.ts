import { bagherLeads, type BagherDefinition } from './bagher';
import type { MotionPosture } from './contract';
import { palleggioJump, type PalleggioDefinition, type PalleggioPhase, type PalleggioTiming } from './palleggio';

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
  /** Il caricamento del salto parte quando l'impatto previsto è entro questo tempo [s] (`jumpSoon`). */
  jumpLead: number;
  /** `restWindow`: impatto previsto oltre questo tempo (discesa a riposo + risalita) [s]. */
  restWindow: number;
}

/** Tempi e soglie del gesto tradotti per i guard della statechart, al passo fisso `dt`. */
export function palleggioMachineParams(def: PalleggioDefinition, dt: number, g = 9.81): PalleggioMachineParams {
  const { timing, reception, stroke, interaction } = def.params;
  return {
    timeoutTicks: Math.round(timing.contactTimeout / dt),
    missHeight: reception.catchHeight - stroke.cushionDepth - interaction.missMargin,
    durationTicks: Object.fromEntries(Object.entries(timing).map(([k, v]) => [k, Math.round(v / dt)])) as Record<
      PalleggioTiming,
      number
    >,
    raiseLead: timing.raiseDuration + timing.prepMargin,
    jumpLead: palleggioJump(def, g).lead,
    restWindow: timing.lowerDuration + timing.raiseDuration + timing.prepMargin,
  };
}

/** Politica di moto richiesta dallo storyboard nella fase corrente. */
export function palleggioPosture(def: PalleggioDefinition, phase: PalleggioPhase): MotionPosture {
  return def.phases[phase].body.locomotion;
}

/**
 * Quota del centro pallone al contatto previsto: quota di presa da fermi più l'elevazione del corpo
 * all'istante di contatto se lo storyboard esegue il salto. Usata da inseguimento, tempo d'impatto
 * (`catchSoon`/`jumpSoon`) e comparsa della nuova palla: corpo, mani e previsione restano coerenti.
 */
export function palleggioContactHeight(def: PalleggioDefinition, g: number): number {
  return def.params.reception.catchHeight + palleggioJump(def, g).contactLift;
}

/** Parametri del fondamentale usati dall'inseguimento generico (`planIntercept`). */
export function palleggioInterceptParams(def: PalleggioDefinition, g = 9.81): { catchHeight: number } {
  return { catchHeight: palleggioContactHeight(def, g) };
}

/** Parametri dei guard del bagher (parte di `SimMachineInput`), al passo fisso `dt`. */
export function bagherMachineParams(def: BagherDefinition, contactHeight: number, dt: number) {
  return {
    lowMissHeight: contactHeight - def.params.missMargin,
    bagherLeads: bagherLeads(def),
    durationTicks: Object.fromEntries(Object.entries(def.params.timing).map(([k, v]) => [`bagher.${k}`, Math.round(v / dt)])) as Record<string, number>,
  };
}
