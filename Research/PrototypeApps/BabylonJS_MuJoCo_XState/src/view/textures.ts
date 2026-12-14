// Texture procedurali (nessun asset esterno): ogni texture è una funzione pixel per pixel che
// restituisce colore e rilievo; dal rilievo si ricava la normal map. Stile "videogioco anni '90":
// colori pieni, cuciture e trame leggibili, nessuna pretesa fotorealistica.
//
// Le funzioni lavorano in coordinate di superficie indipendenti dalla mesh:
//   lon ∈ (-π, π]  angolo attorno all'asse locale z del geom (lon = 0 verso +x, il "davanti");
//   s   ∈ [0, 1]   posizione lungo l'asse locale z (0 = estremo -z, 1 = estremo +z).
// `detectSurfaceMap` ricava dai vertici della mesh Babylon come u/v corrispondono a lon/s,
// così le texture non dipendono dalle convenzioni UV interne dei builder.

/** Colore RGB 0..1 e rilievo in millimetri. */
export interface TexelOut {
  r: number;
  g: number;
  b: number;
  h: number;
}

/** Corrispondenza tra UV della mesh e coordinate di superficie (lon, s). */
export interface SurfaceMap {
  u0: number;
  uSign: 1 | -1;
  vFlip: boolean;
  vMin: number;
  vMax: number;
}

export interface BakedTexture {
  width: number;
  height: number;
  /** RGBA 8 bit, riga 0 = v 0. */
  albedo: Uint8Array;
  /** Normal map in spazio tangente (RGBA 8 bit). */
  normal: Uint8Array;
}

// ---------------------------------------------------------------------------------------------
// Rumore deterministico (value noise 3D con hash intero): stesse texture a ogni avvio.

function hash3(x: number, y: number, z: number, seed: number): number {
  let h = (x * 374761393 + y * 668265263 + z * 2147483647 + seed * 144665) | 0;
  h = Math.imul(h ^ (h >>> 13), 1274126177);
  h ^= h >>> 16;
  return (h >>> 0) / 4294967295;
}

const fade = (t: number) => t * t * (3 - 2 * t);

export function noise3(x: number, y: number, z: number, seed = 0): number {
  const xi = Math.floor(x);
  const yi = Math.floor(y);
  const zi = Math.floor(z);
  const xf = fade(x - xi);
  const yf = fade(y - yi);
  const zf = fade(z - zi);
  const lerp = (a: number, b: number, t: number) => a + (b - a) * t;
  const c = (dx: number, dy: number, dz: number) => hash3(xi + dx, yi + dy, zi + dz, seed);
  return lerp(
    lerp(lerp(c(0, 0, 0), c(1, 0, 0), xf), lerp(c(0, 1, 0), c(1, 1, 0), xf), yf),
    lerp(lerp(c(0, 0, 1), c(1, 0, 1), xf), lerp(c(0, 1, 1), c(1, 1, 1), xf), yf),
    zf,
  );
}

/** Rumore frattale (3 ottave) in [0, 1]. */
export function fbm3(x: number, y: number, z: number, seed = 0): number {
  return (noise3(x, y, z, seed) * 4 + noise3(2 * x, 2 * y, 2 * z, seed + 1) * 2 + noise3(4 * x, 4 * y, 4 * z, seed + 2)) / 7;
}

const clamp01 = (x: number) => (x < 0 ? 0 : x > 1 ? 1 : x);
const smooth = (e0: number, e1: number, x: number) => fade(clamp01((x - e0) / (e1 - e0)));
const mix = (a: number, b: number, t: number) => a + (b - a) * t;

function hex(c: number): [number, number, number] {
  return [((c >> 16) & 255) / 255, ((c >> 8) & 255) / 255, (c & 255) / 255];
}

function set(out: TexelOut, rgb: readonly number[], h: number, shade = 1): void {
  out.r = rgb[0] * shade;
  out.g = rgb[1] * shade;
  out.b = rgb[2] * shade;
  out.h = h;
}

function blend(out: TexelOut, rgb: readonly number[], t: number): void {
  out.r = mix(out.r, rgb[0], t);
  out.g = mix(out.g, rgb[1], t);
  out.b = mix(out.b, rgb[2], t);
}

// ---------------------------------------------------------------------------------------------
// Cottura: dalla funzione di superficie ai buffer RGBA (albedo + normal map).

/**
 * Ricava dai vertici (spazio locale, asse z) e dalle UV della mesh la mappa u,v → lon,s.
 * Usa i vertici della fascia centrale: u è lineare nella longitudine (segno e fase da stimare),
 * v è monotono lungo l'asse (verso da stimare).
 */
export function detectSurfaceMap(positions: ArrayLike<number>, uvs: ArrayLike<number>): SurfaceMap {
  const n = Math.min(positions.length / 3, uvs.length / 2);
  let zMin = Infinity;
  let zMax = -Infinity;
  let vMin = Infinity;
  let vMax = -Infinity;
  for (let i = 0; i < n; i++) {
    zMin = Math.min(zMin, positions[i * 3 + 2]);
    zMax = Math.max(zMax, positions[i * 3 + 2]);
    vMin = Math.min(vMin, uvs[i * 2 + 1]);
    vMax = Math.max(vMax, uvs[i * 2 + 1]);
  }
  const zMid = (zMin + zMax) / 2;
  const band = (zMax - zMin) * 0.3;
  let best: { sign: 1 | -1; u0: number; err: number } | null = null;
  for (const sign of [1, -1] as const) {
    // Fase come media circolare di (u - sign*lon/2π).
    let cx = 0;
    let cy = 0;
    for (let i = 0; i < n; i++) {
      const x = positions[i * 3];
      const y = positions[i * 3 + 1];
      if (Math.abs(positions[i * 3 + 2] - zMid) > band || Math.hypot(x, y) < 1e-6) continue;
      const a = 2 * Math.PI * uvs[i * 2] - sign * Math.atan2(y, x);
      cx += Math.cos(a);
      cy += Math.sin(a);
    }
    const phase = Math.atan2(cy, cx);
    let err = 0;
    for (let i = 0; i < n; i++) {
      const x = positions[i * 3];
      const y = positions[i * 3 + 1];
      if (Math.abs(positions[i * 3 + 2] - zMid) > band || Math.hypot(x, y) < 1e-6) continue;
      const a = 2 * Math.PI * uvs[i * 2] - sign * Math.atan2(y, x) - phase;
      err += 1 - Math.cos(a);
    }
    const u0 = (((phase / (2 * Math.PI)) % 1) + 1) % 1;
    if (!best || err < best.err) best = { sign, u0, err };
  }
  // Verso di v: correlazione tra v e z.
  let cov = 0;
  for (let i = 0; i < n; i++) cov += (uvs[i * 2 + 1] - (vMin + vMax) / 2) * (positions[i * 3 + 2] - zMid);
  return { u0: best!.u0, uSign: best!.sign, vFlip: cov < 0, vMin, vMax };
}

/**
 * Porta una funzione di superficie dal frame del geom al frame del corpo che lo contiene.
 *
 * MuJoCo orienta l'asse z di un geom definito con `fromto` da `to` verso `from` (verificato su
 * `geom_quat`: il tronco, `fromto` verso l'alto, è ruotato di 180° attorno a x; braccia e gambe,
 * `fromto` verso il basso, hanno rotazione identica). Le funzioni del corpo umano sono scritte in
 * termini più naturali:
 *   lon  longitudine nel frame del corpo (0 = davanti, +x), se l'asse del geom è circa verticale;
 *   s    0 all'estremo vicino all'origine del corpo (il giunto), 1 all'estremo opposto
 *        (solo se `alongFromJoint`; altrimenti s resta quello locale, 1 = +z del geom).
 */
export function inBodyFrame(
  shader: SurfaceShader,
  geomQuat: ArrayLike<number>,
  geomPos: ArrayLike<number>,
  alongFromJoint: boolean,
): SurfaceShader {
  const [w, x, y, z] = [geomQuat[0], geomQuat[1], geomQuat[2], geomQuat[3]];
  // Colonne della matrice di rotazione corpo ← geom.
  const ex = [1 - 2 * (y * y + z * z), 2 * (x * y + w * z), 2 * (x * z - w * y)];
  const ey = [2 * (x * y - w * z), 1 - 2 * (x * x + z * z), 2 * (y * z + w * x)];
  const ez = [2 * (x * z + w * y), 2 * (y * z - w * x), 1 - 2 * (x * x + y * y)];
  const vertical = Math.abs(ez[2]) > 0.7;
  // L'estremo +z del geom guarda verso l'origine del corpo? Allora s va invertito.
  const flipS = alongFromJoint && ez[0] * -geomPos[0] + ez[1] * -geomPos[1] + ez[2] * -geomPos[2] > 0;
  return (lon, s, out) => {
    let l = lon;
    if (vertical) {
      const c = Math.cos(lon);
      const sn = Math.sin(lon);
      l = Math.atan2(c * ex[1] + sn * ey[1], c * ex[0] + sn * ey[0]);
    }
    shader(l, flipS ? 1 - s : s, out);
  };
}

/** Mappa identica: u → lon (fase -π…π), v → s. Usata per le texture piane (pavimento, scarpe). */
export const PLANAR_MAP: SurfaceMap = { u0: 0.5, uSign: 1, vFlip: false, vMin: 0, vMax: 1 };

export type SurfaceShader = (lon: number, s: number, out: TexelOut) => void;

/**
 * Valuta `shade` su ogni texel e produce albedo + normal map.
 * `texelSize` = lato del texel sulla superficie [mm] lungo u e v (per scalare il gradiente del rilievo).
 */
export function bake(
  width: number,
  height: number,
  map: SurfaceMap,
  shade: SurfaceShader,
  texelSize: { u: number; v: number },
  bumpStrength = 1,
): BakedTexture {
  const albedo = new Uint8Array(width * height * 4);
  const normal = new Uint8Array(width * height * 4);
  const hmap = new Float32Array(width * height);
  const out: TexelOut = { r: 0, g: 0, b: 0, h: 0 };
  for (let row = 0; row < height; row++) {
    const v = (row + 0.5) / height;
    const sRaw = (v - map.vMin) / Math.max(map.vMax - map.vMin, 1e-9);
    const s = clamp01(map.vFlip ? 1 - sRaw : sRaw);
    for (let col = 0; col < width; col++) {
      const u = (col + 0.5) / width;
      let lon = map.uSign * 2 * Math.PI * (u - map.u0);
      lon = Math.atan2(Math.sin(lon), Math.cos(lon));
      shade(lon, s, out);
      const k = (row * width + col) * 4;
      albedo[k] = Math.round(clamp01(out.r) * 255);
      albedo[k + 1] = Math.round(clamp01(out.g) * 255);
      albedo[k + 2] = Math.round(clamp01(out.b) * 255);
      albedo[k + 3] = 255;
      hmap[row * width + col] = out.h;
    }
  }
  for (let row = 0; row < height; row++) {
    const up = Math.min(row + 1, height - 1);
    const dn = Math.max(row - 1, 0);
    for (let col = 0; col < width; col++) {
      const l = (col - 1 + width) % width;
      const r = (col + 1) % width;
      const dhdu = ((hmap[row * width + r] - hmap[row * width + l]) / (2 * texelSize.u)) * bumpStrength;
      const dhdv = ((hmap[up * width + col] - hmap[dn * width + col]) / ((up - dn || 1) * texelSize.v)) * bumpStrength;
      const inv = 1 / Math.hypot(dhdu, dhdv, 1);
      const k = (row * width + col) * 4;
      normal[k] = Math.round((-dhdu * inv * 0.5 + 0.5) * 255);
      normal[k + 1] = Math.round((-dhdv * inv * 0.5 + 0.5) * 255);
      normal[k + 2] = Math.round((inv * 0.5 + 0.5) * 255);
      normal[k + 3] = 255;
    }
  }
  return { width, height, albedo, normal };
}

// ---------------------------------------------------------------------------------------------
// Pallone da pallavolo tradizionale: 18 pannelli di pelle (6 gruppi da 3 strisce), cuciture
// incassate con punti trasversali, pannelli leggermente bombati e grana della pelle.

/** Direzione sulla sfera dalle coordinate di superficie di una sfera (asse z = polo). */
function sphereDir(lon: number, s: number): [number, number, number] {
  const lat = (s - 0.5) * Math.PI;
  const c = Math.cos(lat);
  return [c * Math.cos(lon), c * Math.sin(lon), Math.sin(lat)];
}

const PANEL_TINTS = [hex(0xf4efe1), hex(0xf8f4ea), hex(0xefe7d4)];
const SEAM = hex(0x8c7f6a);
const STITCH = hex(0x5b4a35);
const STAMP = hex(0x1f3f7a);

/**
 * Disposizione classica a "cubo": su ogni faccia del cubo inscritto tre strisce parallele;
 * le strisce della faccia ±X sono divise lungo Y, quelle di ±Y lungo Z, quelle di ±Z lungo X.
 * Le cuciture sono i piani di separazione (distanza angolare esatta dal piano).
 */
export const volleyballShader: SurfaceShader = (lon, s, out) => {
  const d = sphereDir(lon, s);
  const a = [Math.abs(d[0]), Math.abs(d[1]), Math.abs(d[2])];
  const face = a[0] >= a[1] && a[0] >= a[2] ? 0 : a[1] >= a[2] ? 1 : 2;
  const split = (face + 1) % 3; // asse lungo cui la faccia è divisa in strisce
  const other = (face + 2) % 3;
  // Distanza dai bordi della faccia: piani |d_face| = |d_k|.
  const edgeSplit = (a[face] - a[split]) / Math.SQRT2;
  const edgeOther = (a[face] - a[other]) / Math.SQRT2;
  // Distanza dai bordi tra le strisce: piani d_split = ±d_face/3.
  const t = d[split] / a[face];
  const stripEdge = Math.abs(Math.abs(d[split]) - a[face] / 3) / Math.hypot(1, 1 / 3);
  const edge = Math.min(edgeSplit, edgeOther, stripEdge);
  // Coordinata lungo la cucitura più vicina (per distribuire i punti).
  const along = edge === edgeOther ? d[split] : d[other];
  const strip = t < -1 / 3 ? 0 : t < 1 / 3 ? 1 : 2;
  const panel = face * 6 + (d[face] > 0 ? 0 : 3) + strip;

  // Pelle: tinta del pannello, grana fine e leggera usura.
  const tint = PANEL_TINTS[panel % 3];
  const grain = fbm3(d[0] * 90, d[1] * 90, d[2] * 90, 7);
  const wear = fbm3(d[0] * 6, d[1] * 6, d[2] * 6, 3);
  set(out, tint, 0, 0.93 + 0.07 * grain - 0.06 * smooth(0.55, 0.85, wear));
  // Bombatura del pannello (rilievo in mm) + grana.
  out.h = 1.4 * smooth(0, 0.12, edge) + 0.12 * grain;

  // Cucitura: solco scuro largo ~3 mm (raggio 105 mm → 0,014 rad di semiampiezza).
  const seamHalf = 0.014;
  if (edge < seamHalf * 2.2) {
    blend(out, SEAM, 1 - smooth(seamHalf * 0.6, seamHalf * 2.2, edge));
    out.h -= 0.9 * (1 - smooth(0, seamHalf * 1.6, edge));
    // Punti trasversali alla cucitura: periodici lungo il bordo.
    const stitch = Math.sin(along * 110);
    if (stitch > 0.35 && edge < seamHalf * 1.4) {
      blend(out, STITCH, 0.85);
      out.h += 0.35;
    }
  }

  // Marchio stampato (vintage) al centro di un pannello: piccolo ovale con banda.
  if (panel === 1) {
    const u = d[split] / a[face];
    const w = d[other] / a[face];
    const ell = (u / 0.2) ** 2 + (w / 0.5) ** 2;
    if (ell < 1 && ell > 0.72) blend(out, STAMP, 0.85);
    if (Math.abs(u) < 0.05 && Math.abs(w) < 0.34) blend(out, STAMP, 0.75);
  }
};

// ---------------------------------------------------------------------------------------------
// Atleta: pelle, testa con capelli e lineamenti, maglia con numero, pantaloncini, calzettoni,
// polsini e scarpe. Palette da divisa "azzurra" anni '80.

const SKIN = hex(0xd09a74);
const SKIN_DARK = hex(0xa8724f);
const HAIR = hex(0x3a2617);
const JERSEY = hex(0x1f5fbf);
const JERSEY_DARK = hex(0x16468f);
const WHITE = hex(0xf2f2ee);
const NAVY = hex(0x14213d);
const LIP = hex(0xa45a4a);
const GOLD = hex(0xf0b429);

/** Pelle con leggera variazione e pori. */
function skin(x: number, y: number, z: number, out: TexelOut): void {
  const n = fbm3(x * 40, y * 40, z * 40, 11);
  const pores = noise3(x * 400, y * 400, z * 400, 12);
  set(out, SKIN, 0.05 * pores, 0.95 + 0.08 * n);
}

/** Tessuto a maglia: coste verticali fini + rumore. `lon` attorno all'asse, `z` lungo l'asse [m]. */
function knit(rgb: readonly number[], lon: number, z: number, out: TexelOut, rib = 160): void {
  const ribs = 0.5 + 0.5 * Math.sin(lon * rib);
  const n = noise3(Math.cos(lon) * 30, Math.sin(lon) * 30, z * 300, 21);
  set(out, rgb, 0.12 * ribs + 0.05 * n, 0.9 + 0.08 * ribs + 0.05 * n);
}

/** Cifra a 7 segmenti (stile numero di maglia), coordinate normalizzate x,y ∈ [-1,1]. */
function sevenSegment(digit: number, x: number, y: number): boolean {
  const seg = [0x3f, 0x06, 0x5b, 0x4f, 0x66, 0x6d, 0x7d, 0x07, 0x7f, 0x6f][digit];
  const w = 0.24;
  const on = (i: number) => (seg >> i) & 1;
  const hBar = (cy: number) => Math.abs(y - cy) < w / 2 && Math.abs(x) < 0.6;
  const vBar = (cx: number, y0: number, y1: number) => Math.abs(x - cx) < w / 2 && y > y0 && y < y1;
  return (
    (on(0) && hBar(0.9)) ||
    (on(1) && vBar(0.55, 0, 0.95)) ||
    (on(2) && vBar(0.55, -0.95, 0)) ||
    (on(3) && hBar(-0.9)) ||
    (on(4) && vBar(-0.55, -0.95, 0)) ||
    (on(5) && vBar(-0.55, 0, 0.95)) ||
    (on(6) && hBar(0))
  ) as boolean;
}

/** Testa (sfera, asse z verso l'alto, +x = davanti): capelli, sopracciglia, naso, bocca, orecchie. */
export const headShader: SurfaceShader = (lon, s, out) => {
  const d = sphereDir(lon, s);
  const lat = (s - 0.5) * Math.PI;
  skin(d[0], d[1], d[2], out);
  const aLon = Math.abs(lon);
  // Orecchie.
  const ear = ((aLon - Math.PI / 2) / 0.17) ** 2 + ((lat + 0.08) / 0.24) ** 2;
  if (ear < 1) {
    blend(out, SKIN_DARK, 0.35 + 0.3 * (ear > 0.5 ? 1 : 0));
    out.h += 0.6 * (1 - ear);
  }
  // Capelli: calotta, nuca e basette; attaccatura frontale ondulata.
  const hairline = 0.42 + 0.05 * Math.sin(lon * 9) - 0.12 * smooth(0.6, 1.4, aLon) - 0.55 * smooth(1.7, 2.4, aLon);
  const sideburn = aLon > 1.3 && aLon < 1.38 && lat > -0.05;
  if (lat > hairline || sideburn) {
    const strands = noise3(Math.cos(lon) * 8, Math.sin(lon) * 8, lat * 120, 31);
    set(out, HAIR, 0.4 + 0.5 * strands, 0.8 + 0.4 * strands);
  }
  // Sopracciglia (sopra la visiera).
  const brow = ((aLon - 0.32) / 0.17) ** 2 + ((lat - 0.3 + 0.04 * (aLon - 0.32) / 0.17) / 0.035) ** 2;
  if (brow < 1) set(out, HAIR, 0.3);
  // Naso: ombreggiatura e rilievo sotto la visiera.
  if (aLon < 0.1 && lat < -0.02 && lat > -0.28) {
    blend(out, SKIN_DARK, 0.25 * smooth(0.05, 0.1, aLon) + 0.35 * smooth(-0.2, -0.28, lat));
    out.h += 1.5 * (1 - aLon / 0.1);
  }
  // Bocca.
  const mouth = (lon / 0.2) ** 2 + ((lat + 0.43 - 0.15 * lon * lon) / 0.03) ** 2;
  if (mouth < 1) {
    blend(out, LIP, 0.85);
    out.h -= 0.3;
  }
  // Mento e guance.
  if (aLon < 0.5 && lat < -0.3) blend(out, SKIN_DARK, 0.12 * smooth(-0.3, -0.6, lat));
};

/** Visiera/occhiali sportivi: lente scura con riflesso dorato. */
export const visorShader: SurfaceShader = (lon, s, out) => {
  const gloss = smooth(0.25, 0.5, s) * (1 - smooth(0.55, 0.75, s));
  set(out, NAVY, 0);
  blend(out, GOLD, 0.35 * gloss * (0.5 + 0.5 * Math.sin(lon * 3)));
};

/** Maglia (tronco, asse z verso l'alto): numero 7 davanti e dietro, fasce bianche laterali, colletto. */
export const torsoShader: SurfaceShader = (lon, s, out) => {
  const z = s * 0.56;
  knit(JERSEY, lon, z, out);
  const aLon = Math.abs(lon);
  // Fasce laterali bianche.
  if (Math.abs(aLon - Math.PI / 2) < 0.12) knit(WHITE, lon, z, out);
  // Colletto a V davanti.
  if (s > 0.88) knit(aLon < 0.35 + (s - 0.88) * 3 ? SKIN : WHITE, lon, z, out);
  // Numero al centro: davanti alto ~12 cm, dietro ~20 cm (raggio 0,13 m, lunghezza 0,56 m).
  const front = aLon < Math.PI / 2;
  const x = (front ? lon : Math.atan2(Math.sin(lon - Math.PI), Math.cos(lon - Math.PI))) / (front ? 0.5 : 0.8);
  const y = (s - (front ? 0.6 : 0.52)) / (front ? 0.11 : 0.18);
  const inside = (dx: number, dy: number) => Math.abs(x + dx) < 1 && Math.abs(y + dy) < 1 && sevenSegment(7, x + dx, y + dy);
  if (inside(0, 0)) {
    set(out, WHITE, 0.25, 0.97);
  } else if (inside(0.12, 0.12) || inside(-0.12, -0.12) || inside(0.12, -0.12) || inside(-0.12, 0.12)) {
    set(out, NAVY, 0.2);
  }
  // Ombra sotto il petto.
  if (s < 0.2) blend(out, JERSEY_DARK, 0.4 * (1 - s / 0.2));
};

/** Cingolo scapolare (asse trasversale): maglia con cuciture delle spalle. */
export const shoulderShader: SurfaceShader = (lon, s, out) => {
  knit(JERSEY, lon, s * 0.42, out, 120);
  if (Math.abs(Math.abs(lon) - Math.PI / 2) < 0.05) set(out, JERSEY_DARK, -0.2);
};

/** Braccio (asse z verso il gomito): manica corta con bordo bianco, poi pelle. */
export const upperArmShader: SurfaceShader = (lon, s, out) => {
  const z = s * 0.39;
  if (s < 0.42) {
    knit(JERSEY, lon, z, out, 60);
    if (s > 0.36) knit(WHITE, lon, z, out, 60);
  } else {
    skin(Math.cos(lon) * 0.05, Math.sin(lon) * 0.05, z, out);
  }
};

/** Avambraccio (asse z verso il polso): pelle con polsino in spugna vicino alla mano. */
export const forearmShader: SurfaceShader = (lon, s, out) => {
  const z = s * 0.34;
  skin(Math.cos(lon) * 0.04, Math.sin(lon) * 0.04, z, out);
  if (s > 0.68 && s < 0.9) {
    const terry = noise3(Math.cos(lon) * 60, Math.sin(lon) * 60, z * 600, 41);
    set(out, Math.abs(s - 0.79) < 0.025 ? JERSEY : WHITE, 0.5 + 0.4 * terry, 0.88 + 0.12 * terry);
  }
};

/** Mani e dita: pelle con nocche appena più scure. */
export const handShader: SurfaceShader = (lon, s, out) => {
  const d = sphereDir(lon, s);
  skin(d[0], d[1], d[2], out);
  blend(out, SKIN_DARK, 0.15 * smooth(0.6, 0.95, s));
};

/** Bacino: pantaloncini blu notte con banda elastica. */
export const pelvisShader: SurfaceShader = (lon, s, out) => {
  knit(NAVY, lon, s * 0.38, out, 90);
};

/** Coscia (asse z verso il ginocchio): pantaloncino con riga bianca laterale, poi pelle. */
export const thighShader: SurfaceShader = (lon, s, out) => {
  const z = s * 0.53;
  if (s < 0.5) {
    knit(NAVY, lon, z, out, 90);
    if (Math.abs(Math.abs(lon) - Math.PI / 2) < 0.09) knit(WHITE, lon, z, out, 90);
    if (s > 0.46) knit(WHITE, lon, z, out, 90);
  } else {
    skin(Math.cos(lon) * 0.065, Math.sin(lon) * 0.065, z, out);
    if (s > 0.86 && Math.abs(lon) < 0.6) blend(out, SKIN_DARK, 0.2); // rotula
  }
};

/** Tibia (asse z verso la caviglia): calzettone bianco a coste con due righe azzurre. */
export const shinShader: SurfaceShader = (lon, s, out) => {
  const z = s * 0.52;
  if (s < 0.3) {
    skin(Math.cos(lon) * 0.05, Math.sin(lon) * 0.05, z, out);
  } else {
    knit(WHITE, lon, z, out, 70);
    if ((s > 0.36 && s < 0.41) || (s > 0.45 && s < 0.5)) knit(JERSEY, lon, z, out, 70);
  }
};

/** Scarpa (box, ogni faccia 0..1): pelle bianca, banda blu, impunture e suola in para. */
export const shoeShader: SurfaceShader = (lon, s, out) => {
  const u = (lon + Math.PI) / (2 * Math.PI);
  const grain = noise3(u * 80, s * 80, 0, 51);
  set(out, WHITE, 0.1 * grain, 0.92 + 0.06 * grain);
  const band = Math.abs(s - 0.5 - (u - 0.5) * 0.6);
  if (band < 0.09) set(out, JERSEY, 0.2);
  if (Math.abs(band - 0.13) < 0.012 && Math.sin(u * 120) > 0) set(out, NAVY, 0.15);
  if (s < 0.14) set(out, hex(0xb5793c), 0.3 + 0.3 * Math.sin(u * 90), 0.9); // suola in para
  // Bordo impunturato.
  const edge = Math.min(u, 1 - u, s, 1 - s);
  if (edge > 0.03 && edge < 0.045 && Math.sin((u + s) * 160) > 0) blend(out, NAVY, 0.6);
};

/**
 * Parquet da palestra: doghe di acero lunghe 0,5–1,5 m e larghe 10 cm, venatura allungata,
 * fughe scure e lieve variazione di tono. Texture ripetuta (tile di 2 m × 2 m).
 */
export const floorShader: SurfaceShader = (lon, s, out) => {
  const x = ((lon + Math.PI) / (2 * Math.PI)) * 2; // [m] nel tile
  const y = s * 2;
  const row = Math.floor(y / 0.1);
  const offset = hash3(row, 0, 0, 61) * 1.5;
  const len = 0.5 + Math.floor(hash3(row, 1, 0, 62) * 3) * 0.5;
  const xr = (((x + offset) % 2) + 2) % 2;
  const plank = Math.floor(xr / len);
  const id = row * 17 + plank;
  const tone = 0.85 + 0.2 * hash3(id, 2, 0, 63);
  const grain = fbm3(x * 4, y * 60, id * 3.7, 64);
  const rings = 0.5 + 0.5 * Math.sin(grain * 24 + y * 40);
  const base = hex(0xd8a868);
  set(out, base, 0, tone * (0.86 + 0.1 * rings + 0.06 * grain));
  const gapY = Math.min(y - row * 0.1, (row + 1) * 0.1 - y);
  const gapX = Math.min(xr % len, len - (xr % len));
  if (gapY < 0.0012 || gapX < 0.0012) {
    set(out, hex(0x6b4a2b), -0.4);
  }
};
