import { afterEach, describe, expect, it, vi } from 'vitest';
import { AppRuntime } from '../src/app/runtime';
import { it as t } from '../src/i18n/it';
import {
  DEFAULT_GRAPHICS,
  GRAPHICS_GROUPS,
  GRAPHICS_KEYS,
  GRAPHICS_SCHEMA,
  PRESET_NAMES,
  graphicsField,
  isRelevant,
  loadGraphics,
  matchingPreset,
  normalizeGraphics,
  presetSettings,
  saveGraphics,
} from '../src/view/graphicsSettings';

describe('schema delle impostazioni grafiche', () => {
  it('ogni valore predefinito e ogni preset è valido per il proprio campo', () => {
    for (const s of [DEFAULT_GRAPHICS, ...PRESET_NAMES.map(presetSettings)]) expect(normalizeGraphics(s)).toEqual(s);
    // I valori raggiungibili dal cursore comprendono quello predefinito.
    for (const k of GRAPHICS_KEYS) {
      const f = graphicsField(k);
      if (f.kind !== 'range') continue;
      const steps = (f.default - f.min) / f.step;
      expect(Math.abs(steps - Math.round(steps)), k).toBeLessThan(1e-6);
    }
  });

  it('ogni campo ha gruppo, testo e nomi delle opzioni; le dipendenze esistono', () => {
    expect(Object.keys(t.graphics.fields).sort()).toEqual([...GRAPHICS_KEYS].sort());
    for (const k of GRAPHICS_KEYS) {
      const f = graphicsField(k);
      expect(GRAPHICS_GROUPS).toContain(f.group);
      expect(t.graphics.fields[k].label).not.toBe('');
      if (f.kind === 'select') for (const o of f.options) expect(t.graphics.fields[k].options?.[o], `${k}: ${o}`).toBeTruthy();
      if (f.needs) expect(GRAPHICS_SCHEMA).toHaveProperty(f.needs.key);
    }
  });

  it('valori ignoti o non validi sono ignorati, i numeri fuori scala riportati ai limiti', () => {
    const s = normalizeGraphics({ renderScale: 99, shadowMapSize: 1000, fog: 'sì', background: 'red', sunColor: '#FFAA00', estraneo: 1, exposure: NaN });
    expect(s).toEqual({ ...DEFAULT_GRAPHICS, renderScale: 2, sunColor: '#ffaa00' });
    expect(normalizeGraphics(null)).toEqual(DEFAULT_GRAPHICS);
    expect(normalizeGraphics('x')).toEqual(DEFAULT_GRAPHICS);
  });

  it('un controllo dipendente è attivo solo se serve, anche a catena', () => {
    expect(isRelevant('shadowMapSize', DEFAULT_GRAPHICS)).toBe(true);
    expect(isRelevant('shadowMapSize', { ...DEFAULT_GRAPHICS, shadowMode: 'blob' })).toBe(false);
    expect(isRelevant('shadowSoftness', DEFAULT_GRAPHICS)).toBe(false);
    expect(isRelevant('shadowSoftness', { ...DEFAULT_GRAPHICS, shadowFilter: 'pcss' })).toBe(true);
    expect(isRelevant('shadowSoftness', { ...DEFAULT_GRAPHICS, shadowFilter: 'pcss', shadowMode: 'none' })).toBe(false);
  });

  it('riconosce i preset e le configurazioni personalizzate', () => {
    for (const name of PRESET_NAMES) expect(matchingPreset(presetSettings(name))).toBe(name);
    expect(matchingPreset({ ...DEFAULT_GRAPHICS, exposure: 1.2 })).toBeNull();
  });
});

describe('memoria del browser', () => {
  afterEach(() => vi.unstubAllGlobals());

  it('ricorda le impostazioni e tollera contenuti illeggibili o memoria assente', () => {
    const data = new Map<string, string>();
    vi.stubGlobal('localStorage', { getItem: (k: string) => data.get(k) ?? null, setItem: (k: string, v: string) => data.set(k, v) });
    expect(loadGraphics()).toEqual(DEFAULT_GRAPHICS);
    const mine = { ...DEFAULT_GRAPHICS, fog: true, shadowMapSize: 512 as const };
    saveGraphics(mine);
    expect(loadGraphics()).toEqual(mine);
    for (const k of data.keys()) data.set(k, '{rotto');
    expect(loadGraphics()).toEqual(DEFAULT_GRAPHICS);
    vi.stubGlobal('localStorage', undefined);
    expect(loadGraphics()).toEqual(DEFAULT_GRAPHICS);
    expect(() => saveGraphics(mine)).not.toThrow();
  });
});

describe('impostazioni grafiche nel runtime', () => {
  it('le modifiche parziali si sommano e compaiono nello stato; quelle nulle non creano un nuovo oggetto', () => {
    let last: unknown;
    const rt = new AppRuntime((s) => (last = s.graphics), undefined, { request: () => 1, cancel: () => {} });
    try {
      rt.setGraphics({ fog: true });
      const s = rt.setGraphics({ shadowMode: 'blob' });
      expect(s).toEqual({ ...DEFAULT_GRAPHICS, fog: true, shadowMode: 'blob' });
      expect(last).toBe(s);
      expect(rt.setGraphics({ fog: true })).toBe(s);
      rt.adaptiveQuality = false;
      expect(rt.graphics.adaptiveQuality).toBe(false);
    } finally {
      rt.dispose();
    }
  });
});
