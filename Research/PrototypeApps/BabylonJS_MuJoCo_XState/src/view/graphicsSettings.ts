/**
 * Impostazioni grafiche modificabili mentre la scena è in funzione. Lo schema è l'unica fonte: da qui derivano
 * i tipi, i valori predefiniti, la validazione e i controlli del pannello. Nessuna tocca fisica o controllo.
 * Per aggiungere un parametro: una voce qui, il testo in `i18n/it.ts`, l'effetto in `SceneView.applyAll`.
 */

export const GRAPHICS_GROUPS = ['performance', 'shadows', 'lights', 'materials', 'models', 'atmosphere', 'effects', 'elements'] as const;
export type GraphicsGroup = (typeof GRAPHICS_GROUPS)[number];

/** Il controllo ha effetto solo se un'altra impostazione ha uno dei valori indicati. */
interface Dependency {
  key: string;
  values: readonly unknown[];
}
interface Base {
  group: GraphicsGroup;
  needs?: Dependency;
}
export interface ToggleField extends Base {
  kind: 'toggle';
  default: boolean;
}
export interface RangeField extends Base {
  kind: 'range';
  default: number;
  min: number;
  max: number;
  step: number;
  unit?: string;
}
export interface SelectField<T extends string | number = string | number> extends Base {
  kind: 'select';
  default: T;
  options: readonly T[];
}
export interface ColorField extends Base {
  kind: 'color';
  default: string;
}
export type GraphicsField = ToggleField | RangeField | SelectField | ColorField;

const toggle = (group: GraphicsGroup, value: boolean, needs?: Dependency): ToggleField => ({ kind: 'toggle', group, default: value, needs });
const range = (group: GraphicsGroup, value: number, min: number, max: number, step: number, unit?: string, needs?: Dependency): RangeField => ({
  kind: 'range', group, default: value, min, max, step, unit, needs,
});
const select = <const T extends string | number>(group: GraphicsGroup, value: NoInfer<T>, options: readonly T[], needs?: Dependency): SelectField<T> => ({
  kind: 'select', group, default: value, options, needs,
});
const color = (group: GraphicsGroup, value: string, needs?: Dependency): ColorField => ({ kind: 'color', group, default: value, needs });

const on = (key: string): Dependency => ({ key, values: [true] });
const off = (key: string): Dependency => ({ key, values: [false] });
const REAL_SHADOWS: Dependency = { key: 'shadowMode', values: ['real'] };

export const GRAPHICS_SCHEMA = {
  // --- Risoluzione e fluidità ---
  adaptiveQuality: toggle('performance', true),
  renderScale: range('performance', 1, 0.25, 2, 0.05, '×'),
  maxPixelRatio: range('performance', 1.5, 0.5, 3, 0.25, '×'),
  maxMegapixels: range('performance', 2.5, 0.5, 12, 0.5, 'Mpx'),
  /** 0 = nessun limite. Limita solo il disegno: la fisica mantiene la sua cadenza. */
  fpsLimit: select('performance', 60, [20, 30, 60, 0]),
  /** `auto`: 4× solo su schermi a densità normale. */
  antialias: select('performance', 'auto', ['auto', 'none', 'fxaa', 'msaa']),
  gpuTimer: toggle('performance', false),

  // --- Ombre ---
  shadowMode: select('shadows', 'real', ['real', 'blob', 'none']),
  shadowMapSize: select('shadows', 1024, [256, 512, 1024, 2048, 4096], REAL_SHADOWS),
  shadowFilter: select('shadows', 'pcfLow', ['hard', 'pcfLow', 'pcfMedium', 'pcfHigh', 'poisson', 'pcss'], REAL_SHADOWS),
  shadowSoftness: range('shadows', 0.1, 0.01, 0.5, 0.01, '', { key: 'shadowFilter', values: ['pcss'] }),
  shadowStrength: range('shadows', 1, 0, 1, 0.05, '', REAL_SHADOWS),
  shadowBias: range('shadows', 0.0008, 0, 0.01, 0.0001, '', REAL_SHADOWS),
  shadowNormalBias: range('shadows', 0, 0, 0.05, 0.001, '', REAL_SHADOWS),
  /** Ricalcolo della mappa ogni N fotogrammi. */
  shadowRefresh: select('shadows', 1, [1, 2, 3, 4], REAL_SHADOWS),
  shadowPlayers: toggle('shadows', true, REAL_SHADOWS),
  shadowBalls: toggle('shadows', true, REAL_SHADOWS),
  selfShadows: toggle('shadows', false, REAL_SHADOWS),

  // --- Luci ---
  sun: toggle('lights', true),
  sunIntensity: range('lights', 1.1, 0, 3, 0.05, '', on('sun')),
  sunColor: color('lights', '#ffffff', on('sun')),
  sunAzimuth: range('lights', -37, -180, 180, 1, '°', on('sun')),
  sunElevation: range('lights', 61, 20, 90, 1, '°', on('sun')),
  sky: toggle('lights', true),
  skyIntensity: range('lights', 0.75, 0, 2, 0.05, '', on('sky')),
  skyColor: color('lights', '#ffffff', on('sky')),
  groundColor: color('lights', '#73665c', on('sky')),
  fillLight: range('lights', 0.35, 0, 1, 0.05),
  specular: toggle('lights', false),
  specularFloor: range('lights', 0.35, 0, 1, 0.05, '', on('specular')),
  specularPlayers: range('lights', 0.1, 0, 1, 0.05, '', on('specular')),
  specularBall: range('lights', 0.25, 0, 1, 0.05, '', on('specular')),
  specularPower: range('lights', 48, 4, 256, 4, '', on('specular')),

  // --- Superfici ---
  floorTexture: toggle('materials', true),
  floorColor: color('materials', '#d8a868', off('floorTexture')),
  playerTexture: toggle('materials', true),
  ballTexture: toggle('materials', true),
  reliefFloor: toggle('materials', false),
  reliefPlayers: toggle('materials', false),
  reliefBall: toggle('materials', false),
  reliefStrength: range('materials', 1, 0, 3, 0.1, '×'),
  textureFilter: select('materials', 'trilinear', ['nearest', 'bilinear', 'trilinear']),
  anisotropyFloor: select('materials', 4, [1, 2, 4, 8, 16]),
  anisotropyBodies: select('materials', 2, [1, 2, 4, 8, 16]),

  // --- Modelli ---
  playerDetail: select('models', 1, [0.5, 1, 1.5, 2, 3]),
  ballDetail: select('models', 1, [0.5, 1, 1.5, 2, 3]),
  playerTextureScale: select('models', 1, [0.5, 1, 2]),
  ballTextureScale: select('models', 1, [0.5, 1, 2]),
  floorTextureScale: select('models', 1, [0.25, 0.5, 1, 2]),
  wireframe: toggle('models', false),

  // --- Sfondo e colore ---
  background: color('atmosphere', '#dbe3eb'),
  fog: toggle('atmosphere', false),
  fogDensity: range('atmosphere', 0.02, 0.002, 0.1, 0.002, '', on('fog')),
  fogColor: color('atmosphere', '#dbe3eb', on('fog')),
  exposure: range('atmosphere', 1, 0.2, 3, 0.05),
  contrast: range('atmosphere', 1, 0.2, 3, 0.05),
  toneMapping: select('atmosphere', 'none', ['none', 'standard', 'aces', 'neutral']),

  // --- Effetti sull'immagine finita ---
  bloom: toggle('effects', false),
  bloomWeight: range('effects', 0.3, 0, 1, 0.05, '', on('bloom')),
  bloomThreshold: range('effects', 0.8, 0, 1, 0.05, '', on('bloom')),
  bloomKernel: range('effects', 48, 8, 128, 8, 'px', on('bloom')),
  sharpen: toggle('effects', false),
  sharpenAmount: range('effects', 0.3, 0, 2, 0.05, '', on('sharpen')),
  chromaticAberration: toggle('effects', false),
  chromaticAmount: range('effects', 20, 0, 100, 5, '', on('chromaticAberration')),
  grain: toggle('effects', false),
  grainIntensity: range('effects', 10, 0, 50, 1, '', on('grain')),

  // --- Elementi e inquadratura ---
  showPlayers: toggle('elements', true),
  showBall: toggle('elements', true),
  showGroundBalls: toggle('elements', true),
  showFloor: toggle('elements', true),
  showCourtLines: toggle('elements', true),
  showGuides: toggle('elements', true),
  showTargetRings: toggle('elements', true),
  showMotionMarkers: toggle('elements', true),
  showTeamMarkers: toggle('elements', true),
  showBallMarker: toggle('elements', true),
  cameraFov: range('elements', 40, 15, 90, 1, '°'),
  viewDistance: range('elements', 100, 20, 200, 5, 'm'),
} satisfies Record<string, GraphicsField>;

type Schema = typeof GRAPHICS_SCHEMA;
export type GraphicsKey = keyof Schema;
type ValueOf<F> = F extends ToggleField ? boolean : F extends RangeField ? number : F extends SelectField<infer T> ? T : string;
export type GraphicsSettings = { readonly [K in GraphicsKey]: ValueOf<Schema[K]> };

export const GRAPHICS_KEYS = Object.keys(GRAPHICS_SCHEMA) as GraphicsKey[];
export const graphicsField = (key: GraphicsKey): GraphicsField => GRAPHICS_SCHEMA[key];

export const DEFAULT_GRAPHICS = Object.freeze(
  Object.fromEntries(GRAPHICS_KEYS.map((k) => [k, GRAPHICS_SCHEMA[k].default])),
) as GraphicsSettings;

/** Valore valido per il campo, o `undefined` se non interpretabile. I numeri fuori scala sono riportati ai limiti. */
function validValue(field: GraphicsField, value: unknown): unknown {
  switch (field.kind) {
    case 'toggle':
      return typeof value === 'boolean' ? value : undefined;
    case 'range':
      return typeof value === 'number' && Number.isFinite(value) ? Math.min(field.max, Math.max(field.min, value)) : undefined;
    case 'select':
      return field.options.find((o) => o === value);
    case 'color':
      return typeof value === 'string' && /^#[0-9a-f]{6}$/i.test(value) ? value.toLowerCase() : undefined;
  }
}

/** Impostazioni complete da un oggetto qualsiasi (memoria del browser, console): ciò che non è valido viene da `base`. */
export function normalizeGraphics(raw: unknown, base: GraphicsSettings = DEFAULT_GRAPHICS): GraphicsSettings {
  const source = typeof raw === 'object' && raw !== null ? (raw as Record<string, unknown>) : {};
  return Object.fromEntries(GRAPHICS_KEYS.map((k) => [k, validValue(GRAPHICS_SCHEMA[k], source[k]) ?? base[k]])) as GraphicsSettings;
}

/** Il controllo ha effetto con le impostazioni correnti? */
export function isRelevant(key: GraphicsKey, settings: GraphicsSettings): boolean {
  const needs = graphicsField(key).needs;
  if (!needs) return true;
  const parent = needs.key as GraphicsKey;
  return needs.values.includes(settings[parent]) && isRelevant(parent, settings);
}

/** Preset: differenze dai valori predefiniti. */
export const GRAPHICS_PRESETS = {
  minimal: {
    renderScale: 0.5, maxPixelRatio: 1, antialias: 'none', shadowMode: 'none', floorTexture: false, playerTexture: false, ballTexture: false,
    playerDetail: 0.5, ballDetail: 0.5, showGuides: false, showTargetRings: false, showCourtLines: false,
  },
  light: {
    renderScale: 0.8, maxPixelRatio: 1, antialias: 'none', shadowMode: 'blob', textureFilter: 'bilinear', anisotropyFloor: 1, anisotropyBodies: 1,
    playerDetail: 0.5, floorTextureScale: 0.5,
  },
  standard: {},
  high: {
    maxPixelRatio: 2, maxMegapixels: 4, shadowMapSize: 2048, shadowFilter: 'pcfMedium', specular: true, reliefFloor: true, reliefPlayers: true,
    reliefBall: true, anisotropyFloor: 8, anisotropyBodies: 4, playerDetail: 1.5, ballDetail: 2,
  },
  ultra: {
    maxPixelRatio: 3, maxMegapixels: 12, antialias: 'msaa', shadowMapSize: 4096, shadowFilter: 'pcfHigh', specular: true, reliefFloor: true,
    reliefPlayers: true, reliefBall: true, anisotropyFloor: 16, anisotropyBodies: 16, playerDetail: 3, ballDetail: 3, playerTextureScale: 2,
    ballTextureScale: 2, floorTextureScale: 2, bloom: true,
  },
} satisfies Record<string, Partial<GraphicsSettings>>;
export type GraphicsPreset = keyof typeof GRAPHICS_PRESETS;
export const PRESET_NAMES = Object.keys(GRAPHICS_PRESETS) as GraphicsPreset[];

export const presetSettings = (name: GraphicsPreset): GraphicsSettings => ({ ...DEFAULT_GRAPHICS, ...GRAPHICS_PRESETS[name] });

/** Preset corrispondente alle impostazioni, `null` se personalizzate. */
export function matchingPreset(settings: GraphicsSettings): GraphicsPreset | null {
  return PRESET_NAMES.find((name) => {
    const p = presetSettings(name);
    return GRAPHICS_KEYS.every((k) => p[k] === settings[k]);
  }) ?? null;
}

const STORAGE_KEY = 'sportsim.grafica';

/** Ultime impostazioni usate in questo browser. Memoria assente o illeggibile: valori predefiniti. */
export function loadGraphics(): GraphicsSettings {
  try {
    return normalizeGraphics(JSON.parse(localStorage.getItem(STORAGE_KEY) ?? 'null'));
  } catch {
    return DEFAULT_GRAPHICS;
  }
}

export function saveGraphics(settings: GraphicsSettings): void {
  try {
    localStorage.setItem(STORAGE_KEY, JSON.stringify(settings));
  } catch {
    // Memoria del browser non disponibile: le impostazioni valgono solo per questa sessione.
  }
}
