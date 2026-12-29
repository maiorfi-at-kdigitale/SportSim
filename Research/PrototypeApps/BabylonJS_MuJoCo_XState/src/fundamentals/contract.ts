/**
 * Contratto generico di un fondamentale (gesto tecnico) descritto come storyboard di fasi.
 *
 * Il contratto contiene SOLO dati del gesto, immutabili e condivisibili tra atleti: nessuno stato per
 * atleta (vive nei controllori) e nessuna dipendenza da controllore, statechart o solver (gli adattatori
 * dipendono dal contratto, mai il contrario). Unità SI, riferimento del corpo: +x avanti, +y sinistra.
 */

/** Politica di moto (locomozione) richiesta dal corpo in una fase. */
export type MotionPosture = 'run' | 'receive' | 'hold';

/**
 * Intenzione delle mani in una fase:
 * - `toRest`: dalla posa d'ingresso (eventuale ritrazione sotto la quota di presa) verso il riposo;
 * - `rest`: braccia a riposo, oscillazione sincronizzata con la corsa;
 * - `toReady`: interpolazione in spazio giunti verso la posa di ricezione;
 * - `sync`: discesa sincronizzata con il pallone in arrivo (velocità relativa ridotta all'impatto);
 * - `carry`: pallone in presa, le mani seguono il riferimento integrato (frenata → spinta);
 * - `separate`: presa disattivata, le mani frenano e il pallone, più veloce, si separa;
 * - `high`: mani alte sopra la fronte, solidali con la quota del corpo (atterraggio e ripetizioni ravvicinate);
 * - `follow`: accompagnamento dopo il rilascio: dalla posa di rilascio le braccia si estendono sopra la
 *   testa (posa di estensione solidale con la quota del corpo), mai oltre la quota del pallone in uscita;
 * - `platform`: mani giunte e braccia tese; avambracci e spalle formano il piano di rimbalzo del bagher,
 *   orientato verso il bersaglio;
 * - `spike`: pose chiave delle braccia della schiacciata (una alza il bersaglio, l'altra colpisce).
 */
export type HandsIntent = 'toRest' | 'rest' | 'toReady' | 'sync' | 'carry' | 'separate' | 'high' | 'follow' | 'platform' | 'spike';

/**
 * Intenzione del tronco: eretto (sguardo a riposo), inclinato all'indietro in ricezione (schiena e
 * sguardo verso il pallone), prevalentemente verticale in salto (sguardo verso il pallone) oppure
 * inclinato in avanti sopra il piano degli avambracci (`forward`, sguardo verso il pallone).
 */
export type TrunkIntent = 'upright' | 'receive' | 'aerial' | 'forward';

/**
 * Intenzione delle gambe (quota verticale del corpo):
 * - `run`: corsa saltellata; se un salto è in corso si completa prima l'atterraggio (il volo non si interrompe);
 * - `load`: all'ingresso nella fase avvia un salto: caricamento (flessione) → spinta → stacco → volo →
 *   atterraggio ammortizzato → appoggio bipodale;
 * - `air`: prosegue il salto in corso senza avviarne uno nuovo; senza salto in corso, corsa;
 * - `absorb`: all'ingresso nella fase avvia piegata ed estensione a piedi pari, senza stacco;
 * - `stance`: piedi a terra larghi e sfalsati, piegata ed estensione delle gambe senza stacco.
 */
export type LegsIntent = 'run' | 'load' | 'air' | 'absorb' | 'stance';

/**
 * Eventi che fanno avanzare lo storyboard. Sono osservazioni del solver o dell'inseguimento, valutate
 * dalla statechart: hanno sempre precedenza sui tempi nominali (un contatto reale o una perdita del
 * pallone interrompono qualunque transizione temporizzata).
 */
export type FundamentalEvent =
  /** Impatto previsto entro il tempo di preparazione e pallone raggiungibile. */
  | 'catchSoon'
  /** Squadra: un altro uomo è il ricevitore. */
  | 'standDown'
  /** Impatto previsto entro il tempo di caricamento e salita del salto, pallone raggiungibile. */
  | 'jumpSoon'
  /** L'inseguimento prevede il pallone irraggiungibile con la postura corrente: serve correre. */
  | 'chase'
  /** Impatto previsto abbastanza lontano da abbassare le braccia a riposo e risalire in tempo. */
  | 'restWindow'
  /** Bagher: impatto sul piano previsto entro il tempo di unione delle mani, piegata e colpo. */
  | 'platformSoon'
  /** Bagher: impatto previsto entro il tempo di piegata e colpo. */
  | 'crouchSoon'
  /** Bagher: impatto previsto entro la durata del colpo (estensione di gambe e spalle). */
  | 'strikeSoon'
  /** Contatto reale tra il piano degli avambracci e il pallone rilevato dal solver. */
  | 'platformBall'
  /** Contatto reale mani-pallone rilevato dal solver. */
  | 'handBall'
  /** Pallone in salita durante il contatto (frenata completata). */
  | 'ballRising'
  /** Rimbalzo verso l'alto senza presa né contatto. */
  | 'ballRisingNoContact'
  /** Velocità di rilascio raggiunta (con anticipo di frazione di passo). */
  | 'releaseReady'
  /** Nessun contatto né presa: il pallone ha lasciato le mani. */
  | 'noHandBall'
  /** Schiacciata: impatto previsto entro il tempo di piegata e salita. */
  | 'takeoffSoon'
  /** Schiacciata: impatto previsto entro la salita residua (braccio da caricare). */
  | 'cockSoon'
  /** Schiacciata: impatto previsto entro la durata del colpo. */
  | 'swingSoon'
  /** Schiacciata: contatto reale mano-pallone durante il colpo. */
  | 'spikeBall'
  /** Nuova palla posta nel solver dopo una perdita. */
  | 'ballRespawned'
  /** Pallone perso: a terra, mancato o contatto oltre il timeout. */
  | 'ballLost';

/** Condizione di avanzamento: evento osservato oppure durata nominale (chiave dei tempi del gesto). */
export type AdvanceTrigger<D extends string> = { kind: 'event'; event: FundamentalEvent } | { kind: 'elapsed'; duration: D };

export interface PhaseAdvance<P extends string, D extends string> {
  to: P;
  when: AdvanceTrigger<D>;
}

/** Una tavola dello storyboard. */
export interface PhaseStep<P extends string, D extends string> {
  id: P;
  /** Etichetta leggibile (italiano). */
  label: string;
  body: {
    trunk: TrunkIntent;
    locomotion: MotionPosture;
    legs: LegsIntent;
  };
  hands: HandsIntent;
  /**
   * Durata nominale della transizione di braccia e tronco verso l'intenzione della fase (chiave dei
   * tempi). Assente = l'intenzione vale subito (fase non interpolata).
   */
  blend?: D;
  interaction: {
    /** Presa (vincolo mani-pallone) richiesta; il simulatore la attiva solo dopo un contatto reale. */
    grip: boolean;
    /** Assistenza orizzontale limitata ammessa (solo con presa attiva, mai in volo). */
    assist: boolean;
    /** In questa fase il rilascio scatta al raggiungimento della velocità necessaria. */
    releaseOnSpeed: boolean;
  };
  /** Transizioni in uscita, in ordine di precedenza (le perdite del pallone valgono in ogni fase). */
  advance: readonly PhaseAdvance<P, D>[];
}

/** Parametri minimi di ogni fondamentale: tempi nominali con nome (usati da `blend` e `elapsed`). */
export interface FundamentalParams {
  timing: Record<string, number>;
}

export type TimingKey<Params extends FundamentalParams> = Extract<keyof Params['timing'], string>;

/** Definizione completa di un fondamentale: storyboard ordinato + parametri del gesto. */
export interface FundamentalDefinition<P extends string, Params extends FundamentalParams> {
  id: string;
  name: string;
  /** Fase d'ingresso all'avvio. */
  initial: P;
  /** Ordine di lettura dello storyboard (ciclo nominale, poi fasi d'eccezione). */
  sequence: readonly P[];
  phases: Readonly<Record<P, PhaseStep<P, TimingKey<Params>>>>;
  params: Params;
}

export type DeepReadonly<T> = T extends (infer U)[]
  ? readonly DeepReadonly<U>[]
  : T extends object
    ? { readonly [K in keyof T]: DeepReadonly<T[K]> }
    : T;

export type DeepPartial<T> = T extends readonly unknown[] ? T : T extends object ? { [K in keyof T]?: DeepPartial<T[K]> } : T;

/** Congela ricorsivamente (la definizione è condivisa tra atleti: nessuna mutazione possibile). */
export function deepFreeze<T>(value: T): DeepReadonly<T> {
  if (value && typeof value === 'object' && !Object.isFrozen(value)) {
    for (const v of Object.values(value as object)) deepFreeze(v);
    Object.freeze(value);
  }
  return value as DeepReadonly<T>;
}

const isPlainObject = (v: unknown): v is Record<string, unknown> =>
  typeof v === 'object' && v !== null && !Array.isArray(v);

function merge(base: unknown, patch: unknown): unknown {
  if (patch === undefined) return structuredClone(base);
  if (!isPlainObject(base) || !isPlainObject(patch)) return structuredClone(patch);
  const out: Record<string, unknown> = {};
  for (const k of new Set([...Object.keys(base), ...Object.keys(patch)])) out[k] = merge(base[k], patch[k]);
  return out;
}

/** Forma strutturale (sola lettura) di qualunque definizione: base di validazione e varianti. */
export interface FundamentalShape {
  readonly id: string;
  readonly initial: string;
  readonly sequence: readonly string[];
  /** Fasi comuni esterne allo storyboard ammesse come destinazione (es. `lowering` per il bagher). */
  readonly exits?: readonly string[];
  readonly phases: {
    readonly [phase: string]: {
      readonly id: string;
      readonly blend?: string;
      readonly interaction: { readonly grip: boolean; readonly assist: boolean; readonly releaseOnSpeed: boolean };
      readonly advance: readonly {
        readonly to: string;
        readonly when: { readonly kind: 'event' } | { readonly kind: 'elapsed'; readonly duration: string };
      }[];
    };
  };
  readonly params: { readonly timing: { readonly [key: string]: number } };
}

/**
 * Variante di una definizione: fusione profonda di `patch` (parametri, fasi, etichette) su una COPIA
 * della base, che resta invariata. Gli array (es. `advance`, `sequence`) sono sostituiti per intero.
 * Il risultato è validato e congelato: un errore di coerenza lancia un'eccezione.
 */
export function deriveFundamental<D extends FundamentalShape>(
  base: D,
  patch: DeepPartial<D>,
  /** Verifiche specifiche del fondamentale (varianti supportate dai suoi adattatori). */
  validateSpecific: (def: D) => string[] = () => [],
): D {
  const def = merge(base, patch) as D;
  const errors = validateFundamental(def);
  if (!errors.length) errors.push(...validateSpecific(def));
  if (errors.length) throw new Error(`Definizione del fondamentale «${def.id}» non valida: ${errors.join('; ')}`);
  return deepFreeze(def) as D;
}

/** Verifiche di coerenza dello storyboard e dei parametri. Restituisce l'elenco degli errori. */
export function validateFundamental(def: FundamentalShape): string[] {
  const errors: string[] = [];
  const ids = Object.keys(def.phases);
  const timing = def.params.timing;
  if (!ids.includes(def.initial)) errors.push(`fase iniziale «${def.initial}» assente`);
  const seq = new Set<string>(def.sequence);
  if (seq.size !== def.sequence.length) errors.push('sequenza con fasi ripetute');
  for (const id of ids) if (!seq.has(id)) errors.push(`fase «${id}» assente dalla sequenza`);
  for (const id of def.sequence) if (!ids.includes(id)) errors.push(`sequenza: fase «${id}» non definita`);
  for (const [k, v] of Object.entries(timing)) {
    if (!Number.isFinite(v) || v < 0) errors.push(`tempo «${k}» non valido (${v})`);
  }
  for (const id of ids) {
    const s = def.phases[id];
    if (s.id !== id) errors.push(`fase «${id}» con id «${s.id}»`);
    if (s.blend !== undefined && !(s.blend in timing)) errors.push(`fase «${id}»: durata «${s.blend}» non definita`);
    if (s.interaction.assist && !s.interaction.grip) errors.push(`fase «${id}»: assistenza senza presa`);
    if (s.interaction.releaseOnSpeed && !s.interaction.grip) errors.push(`fase «${id}»: rilascio senza presa`);
    for (const a of s.advance) {
      if (!ids.includes(a.to) && !def.exits?.includes(a.to)) errors.push(`fase «${id}»: destinazione «${a.to}» non definita`);
      if (a.when.kind === 'elapsed' && !(a.when.duration in timing)) {
        errors.push(`fase «${id}»: durata «${a.when.duration}» non definita`);
      }
    }
  }
  return errors;
}

/** Durata nominale [s] della transizione di una fase (0 se la fase non è interpolata). */
export function blendDuration(def: FundamentalShape, phase: string): number {
  const key = def.phases[phase].blend;
  return key === undefined ? 0 : def.params.timing[key];
}
