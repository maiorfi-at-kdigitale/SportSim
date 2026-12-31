/**
 * Modello MJCF di squadra: N atleti identici e UN solo pallone attivo condiviso (più il deposito dei
 * palloni a terra), compilati nello stesso solver.
 *
 * Il modello è generato dal modello singolo (`athlete.xml`) replicando il blocco dell'atleta con un
 * prefisso per identità: l'uomo 1 conserva i nomi originali (prefisso vuoto), l'uomo k ≥ 2 usa
 * `u{k}_` (es. `u2_testa`, `u2_a_gomito_sx`, `u2_presa`). Le identità sono stabili: aggiungendo o
 * togliendo uomini i nomi di chi resta non cambiano, così lo stato fisico può essere trasferito fra
 * il vecchio e il nuovo modello per nome.
 *
 * Per N = 1 il testo restituito è identico al modello singolo (modalità singola invariata). Per N ≥ 2:
 * - il blocco `<body name="bacino">…</body>` è replicato per ogni uomo (stesso modello, posa iniziale
 *   impostata dal simulatore sui giunti del root, così il modello non cambia con la formazione);
 * - per ogni uomo sono replicati esclusioni di contatto, coppia mano-mano, tendine e vincolo di presa
 *   (palmi dell'uomo + centro del pallone condiviso) e attuatori;
 * - le guide orizzontali del root hanno un'escursione ampia (il cerchio supera i ±5,5 m del singolo);
 * - pavimento e memoria del solver crescono con N (la memoria fino a 6 uomini, sufficiente anche per 12).
 * Gli atleti collidono tra loro con gli stessi filtri dei segmenti del corpo (nessuna compenetrazione).
 */

/** Prefisso dei nomi dell'uomo con identità `id` (1 = nomi originali). */
export function athletePrefix(id: number): string {
  if (!Number.isInteger(id) || id < 1) throw new Error(`Identità non valida: ${id}`);
  return id === 1 ? '' : `u${id}_`;
}

/** Escursione delle guide orizzontali del root nel modello di squadra [m]. */
export const TEAM_ROOT_RANGE = 40;

/** Estrae il blocco XML di un elemento a partire dall'apertura indicata (gestisce l'annidamento). */
function extractElement(xml: string, open: string, tag: string): { start: number; end: number; text: string } {
  const start = indexOutsideComments(xml, open);
  if (start < 0) throw new Error(`Elemento "${open}" assente nel modello`);
  const re = new RegExp(`<${tag}\\b[^>]*?(/?)>|</${tag}>`, 'g');
  re.lastIndex = start;
  let depth = 0;
  for (let m = re.exec(xml); m; m = re.exec(xml)) {
    if (m[0].startsWith('</')) depth--;
    else if (m[1] !== '/') depth++;
    if (depth === 0) {
      const end = m.index + m[0].length;
      return { start, end, text: xml.slice(start, end) };
    }
  }
  throw new Error(`Elemento "${open}" non chiuso`);
}

/** Prima occorrenza di `text` fuori dai commenti XML (-1 se assente). */
function indexOutsideComments(xml: string, text: string): number {
  for (let i = xml.indexOf(text); i >= 0; i = xml.indexOf(text, i + 1)) {
    const open = xml.lastIndexOf('<!--', i);
    if (open < 0 || xml.lastIndexOf('-->', i) > open) return i;
  }
  return -1;
}

/** Antepone `prefix` ai valori degli attributi indicati (solo se il valore è nell'insieme `only`, se dato). */
function prefixAttrs(text: string, attrs: readonly string[], prefix: string, only?: ReadonlySet<string>): string {
  if (!prefix) return text;
  const re = new RegExp(`\\b(${attrs.join('|')})="([^"]*)"`, 'g');
  return text.replace(re, (all, attr: string, value: string) => (only && !only.has(value) ? all : `${attr}="${prefix}${value}"`));
}

const ROOT_SLIDE = /(<joint name="(?:[a-z0-9_]*)root_[xy]" type="slide" axis="[^"]*" range=")-5\.5 5\.5(")/g;

/**
 * Modello di squadra per le identità `ids` (ordinate, distinte, la prima deve essere 1).
 * Con `ids = [1]` restituisce `baseXml` invariato.
 */
export function buildTeamXml(baseXml: string, ids: readonly number[]): string {
  if (!ids.length || ids[0] !== 1) throw new Error("La squadra deve contenere l'uomo 1");
  for (let i = 1; i < ids.length; i++) {
    if (!(ids[i] > ids[i - 1])) throw new Error('Identità non ordinate o duplicate');
    athletePrefix(ids[i]);
  }
  if (ids.length === 1) return baseXml;

  const body = extractElement(baseXml, '<body name="bacino"', 'body');
  // Siti dei palmi dell'atleta (il centro del pallone nel tendine di presa è condiviso: niente prefisso).
  const palmSites = new Set(['palmo_sx', 'palmo_dx']);
  const ownGeoms = new Set(['g_mano_sx', 'g_mano_dx']);
  const tendonBlock = extractElement(baseXml, '<tendon>', 'tendon');
  const equalityBlock = extractElement(baseXml, '<equality>', 'equality');
  const actuatorBlock = extractElement(baseXml, '<actuator>', 'actuator');
  const contactBlock = extractElement(baseXml, '<contact>', 'contact');

  const inner = (block: string, tag: string) => block.slice(block.indexOf('>') + 1, block.lastIndexOf(`</${tag}>`));
  const spatial = /<spatial\b[\s\S]*?<\/spatial>/.exec(tendonBlock.text)?.[0];
  if (!spatial) throw new Error('Tendine di presa assente nel modello');
  const athleteContact = inner(contactBlock.text, 'contact')
    .split('\n')
    .filter((l) => /<exclude\b/.test(l) || (/<pair\b/.test(l) && /g_mano_sx/.test(l)));
  const sharedContact = inner(contactBlock.text, 'contact')
    .split('\n')
    .filter((l) => !athleteContact.includes(l));

  const bodies: string[] = [];
  const contacts: string[] = [];
  const tendons: string[] = [];
  const equalities: string[] = [];
  const actuators: string[] = [];
  for (const id of ids) {
    const p = athletePrefix(id);
    bodies.push(prefixAttrs(body.text, ['name'], p).replace(ROOT_SLIDE, `$1-${TEAM_ROOT_RANGE} ${TEAM_ROOT_RANGE}$2`));
    contacts.push(
      ...athleteContact.map((l) => prefixAttrs(prefixAttrs(l, ['body1', 'body2'], p), ['geom1', 'geom2'], p, ownGeoms)),
    );
    tendons.push(prefixAttrs(prefixAttrs(spatial, ['name'], p), ['site'], p, palmSites));
    equalities.push(prefixAttrs(inner(equalityBlock.text, 'equality'), ['name', 'tendon1'], p));
    actuators.push(prefixAttrs(inner(actuatorBlock.text, 'actuator'), ['name', 'joint'], p));
  }

  const n = ids.length;
  const floor = Math.max(6, Math.ceil((5 * n) / (2 * Math.PI) + 4));
  const pieces: [number, number, string][] = [
    [body.start, body.end, bodies.join('\n\n    ')],
    [contactBlock.start, contactBlock.end, `<contact>${sharedContact.join('\n')}\n${contacts.join('\n')}\n  </contact>`],
    [tendonBlock.start, tendonBlock.end, `<tendon>\n    ${tendons.join('\n    ')}\n  </tendon>`],
    [equalityBlock.start, equalityBlock.end, `<equality>${equalities.join('')}</equality>`],
    [actuatorBlock.start, actuatorBlock.end, `<actuator>${actuators.join('')}</actuator>`],
  ];
  pieces.sort((a, b) => b[0] - a[0]);
  let out = baseXml;
  for (const [s, e, text] of pieces) out = out.slice(0, s) + text + out.slice(e);
  return out
    .replace(/(<geom name="pavimento" type="plane" size=")6 6( 0\.1")/, `$1${floor} ${floor}$2`)
    .replace(/<size memory="(\d+)M"\/>/, (_, m: string) => `<size memory="${Number(m) * Math.min(n, 6)}M"/>`);
}
