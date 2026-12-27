// Texture procedurali (nessun asset esterno): ogni texture è una funzione pixel per pixel che
// restituisce un colore. Stile "videogioco anni '90": colori pieni e cuciture leggibili. Il rilievo
// (normal map) è separato e si cuoce solo se richiesto: costa una lettura di texture per pixel.
//
// Le funzioni lavorano in coordinate di superficie indipendenti dalla mesh:
//   lon ∈ (-π, π]  angolo attorno all'asse locale z del geom (lon = 0 verso +x, il "davanti");
//   s   ∈ [0, 1]   posizione lungo l'asse locale z (0 = estremo -z, 1 = estremo +z).
// `detectSurfaceMap` ricava dai vertici della mesh Babylon come u/v corrispondono a lon/s,
// così le texture non dipendono dalle convenzioni UV interne dei builder.

/** Colore RGB 0..1. */
export interface TexelOut {
  r: number;
  g: number;
  b: number;
}

/** Corrispondenza tra UV della mesh e coordinate di superficie (lon, s). */
export interface SurfaceMap {
  u0: number;
  uSign: 1 | -1;
  vFlip: boolean;
  vMin: number;
  vMax: number;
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

function set(out: TexelOut, rgb: readonly number[], shade = 1): void {
  out.r = rgb[0] * shade;
  out.g = rgb[1] * shade;
  out.b = rgb[2] * shade;
}

function blend(out: TexelOut, rgb: readonly number[], t: number): void {
  out.r = mix(out.r, rgb[0], t);
  out.g = mix(out.g, rgb[1], t);
  out.b = mix(out.b, rgb[2], t);
}

// ---------------------------------------------------------------------------------------------
// Cottura: dalla funzione di superficie al buffer RGBA.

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

/** Riquadro di un'immagine RGBA in cui cuocere una superficie. */
export interface Tile {
  x: number;
  y: number;
  width: number;
  height: number;
  /** Texel di bordo attorno alla superficie: evitano che le mipmap mescolino riquadri vicini. */
  pad: number;
}

/** Valuta `shade` su ogni texel del riquadro (riga 0 = v 0) di un'immagine larga `imageWidth`. */
export function bakeInto(image: Uint8Array, imageWidth: number, tile: Tile, map: SurfaceMap, shade: SurfaceShader): void {
  const out: TexelOut = { r: 0, g: 0, b: 0 };
  const { pad } = tile;
  for (let row = 0; row < tile.height; row++) {
    const v = (row - pad + 0.5) / (tile.height - 2 * pad);
    const sRaw = (v - map.vMin) / Math.max(map.vMax - map.vMin, 1e-9);
    const s = clamp01(map.vFlip ? 1 - sRaw : sRaw);
    for (let col = 0; col < tile.width; col++) {
      const u = (col - pad + 0.5) / (tile.width - 2 * pad);
      const lon = map.uSign * 2 * Math.PI * (u - map.u0);
      shade(Math.atan2(Math.sin(lon), Math.cos(lon)), s, out);
      const k = ((tile.y + row) * imageWidth + tile.x + col) * 4;
      image[k] = Math.round(clamp01(out.r) * 255);
      image[k + 1] = Math.round(clamp01(out.g) * 255);
      image[k + 2] = Math.round(clamp01(out.b) * 255);
      image[k + 3] = 255;
    }
  }
}

/** Immagine intera (senza bordo) di una superficie. */
export function bake(width: number, height: number, map: SurfaceMap, shade: SurfaceShader): Uint8Array {
  const image = new Uint8Array(width * height * 4);
  bakeInto(image, width, { x: 0, y: 0, width, height, pad: 0 }, map, shade);
  return image;
}

/** Rilievo di una superficie [mm] nelle stesse coordinate del colore. */
export type ReliefShader = (lon: number, s: number) => number;

/** Adatta un rilievo alle trasformazioni pensate per i colori (es. `inBodyFrame`). */
export function reliefInBodyFrame(relief: ReliefShader, geomQuat: ArrayLike<number>, geomPos: ArrayLike<number>, alongFromJoint: boolean): ReliefShader {
  const out: TexelOut = { r: 0, g: 0, b: 0 };
  const framed = inBodyFrame((lon, s, o) => (o.r = relief(lon, s)), geomQuat, geomPos, alongFromJoint);
  return (lon, s) => {
    framed(lon, s, out);
    return out.r;
  };
}

/** Normal map piatta: nessun rilievo. */
export function flatNormals(width: number, height: number): Uint8Array {
  const image = new Uint8Array(width * height * 4);
  for (let k = 0; k < image.length; k += 4) image.set([128, 128, 255, 255], k);
  return image;
}

/** Cuoce nel riquadro la normal map (spazio tangente) di un rilievo; `extent` = lati della superficie [mm]. */
export function bakeNormalsInto(image: Uint8Array, imageWidth: number, tile: Tile, map: SurfaceMap, relief: ReliefShader, extent: readonly [number, number]): void {
  const { width: w, height: h, pad } = tile;
  const heights = new Float32Array(w * h);
  for (let row = 0; row < h; row++) {
    const sRaw = ((row - pad + 0.5) / (h - 2 * pad) - map.vMin) / Math.max(map.vMax - map.vMin, 1e-9);
    const s = clamp01(map.vFlip ? 1 - sRaw : sRaw);
    for (let col = 0; col < w; col++) {
      const lon = map.uSign * 2 * Math.PI * ((col - pad + 0.5) / (w - 2 * pad) - map.u0);
      heights[row * w + col] = relief(Math.atan2(Math.sin(lon), Math.cos(lon)), s);
    }
  }
  const du = extent[0] / (w - 2 * pad);
  const dv = extent[1] / (h - 2 * pad);
  for (let row = 0; row < h; row++) {
    const up = Math.min(row + 1, h - 1);
    const dn = Math.max(row - 1, 0);
    for (let col = 0; col < w; col++) {
      // Senza bordo la superficie si chiude su sé stessa; con il bordo il vicino è già nel riquadro.
      const l = pad ? Math.max(col - 1, 0) : (col - 1 + w) % w;
      const r = pad ? Math.min(col + 1, w - 1) : (col + 1) % w;
      const nx = (heights[row * w + l] - heights[row * w + r]) / (2 * du);
      const ny = (heights[dn * w + col] - heights[up * w + col]) / ((up - dn) * dv);
      const inv = 1 / Math.hypot(nx, ny, 1);
      const k = ((tile.y + row) * imageWidth + tile.x + col) * 4;
      image[k] = Math.round((nx * inv * 0.5 + 0.5) * 255);
      image[k + 1] = Math.round((ny * inv * 0.5 + 0.5) * 255);
      image[k + 2] = Math.round((inv * 0.5 + 0.5) * 255);
      image[k + 3] = 255;
    }
  }
}

/** Normal map intera (senza bordo) di una superficie. */
export function bakeNormals(width: number, height: number, map: SurfaceMap, relief: ReliefShader, extent: readonly [number, number]): Uint8Array {
  const image = new Uint8Array(width * height * 4);
  bakeNormalsInto(image, width, { x: 0, y: 0, width, height, pad: 0 }, map, relief, extent);
  return image;
}

// ---------------------------------------------------------------------------------------------
// Pallone da pallavolo tradizionale: 18 pannelli di pelle (6 gruppi da 3 strisce), cuciture con punti
// trasversali e grana della pelle.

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
function ballPanel(lon: number, s: number) {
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
  return { d, a, face, split, other, edge, along, panel };
}

export const volleyballShader: SurfaceShader = (lon, s, out) => {
  const { d, a, face, split, other, edge, along, panel } = ballPanel(lon, s);

  // Pelle: tinta del pannello, grana fine e leggera usura.
  const tint = PANEL_TINTS[panel % 3];
  const grain = fbm3(d[0] * 90, d[1] * 90, d[2] * 90, 7);
  const wear = fbm3(d[0] * 6, d[1] * 6, d[2] * 6, 3);
  // Il bordo appena più scuro del pannello suggerisce la bombatura.
  set(out, tint, 0.89 + 0.07 * grain - 0.06 * smooth(0.55, 0.85, wear) + 0.04 * smooth(0, 0.12, edge));

  // Cucitura: solco scuro largo ~3 mm (raggio 105 mm → 0,014 rad di semiampiezza).
  const seamHalf = 0.014;
  if (edge < seamHalf * 2.2) {
    blend(out, SEAM, 1 - smooth(seamHalf * 0.6, seamHalf * 2.2, edge));
    // Punti trasversali alla cucitura: periodici lungo il bordo.
    const stitch = Math.sin(along * 110);
    if (stitch > 0.35 && edge < seamHalf * 1.4) {
      blend(out, STITCH, 0.85);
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
// Atleta: pelle, testa con capelli e lineamenti, maglia del colore dell'uomo con il suo numero,
// pantaloncini, calzettoni, polsini e scarpe. Colori pieni: a questa distanza trame e pori non si vedono.

const SKIN = hex(0xd09a74);
const SKIN_DARK = hex(0xa8724f);
const HAIR = hex(0x3a2617);
const WHITE = hex(0xf2f2ee);
const NUMBER = hex(0xffffff);
const OUTLINE = hex(0x000000);
const NAVY = hex(0x14213d);
const LIP = hex(0xa45a4a);
const GOLD = hex(0xf0b429);

/** Divisa di un uomo: colore di riferimento (`#rrggbb`) e numero di maglia. */
export interface Kit {
  color: string;
  number: number;
}

const jerseyOf = (kit: Kit): [number, number, number] => hex(parseInt(kit.color.slice(1), 16));
/** Tono scuro della maglia per cuciture, fasce e bordi: si legge su qualunque colore, bianco compreso. */
const trimOf = (kit: Kit): number[] => jerseyOf(kit).map((c) => c * 0.62);

type Stroke = readonly (readonly [number, number])[];

/** Cifre come spezzate, x ∈ [-0,6, 0,6] e y ∈ [-1, 1] (y verso l'alto). */
const DIGITS: readonly (readonly Stroke[])[] = [
  [[[0, 1], [0.38, 0.8], [0.5, 0.35], [0.5, -0.35], [0.38, -0.8], [0, -1], [-0.38, -0.8], [-0.5, -0.35], [-0.5, 0.35], [-0.38, 0.8], [0, 1]]],
  [[[-0.32, 0.62], [0.08, 1], [0.08, -1]], [[-0.32, -1], [0.45, -1]]],
  [[[-0.5, 0.55], [-0.35, 0.87], [0, 1], [0.35, 0.87], [0.5, 0.52], [0.36, 0.12], [-0.5, -1], [0.52, -1]]],
  [[[-0.48, 0.72], [-0.2, 0.98], [0.16, 0.98], [0.46, 0.72], [0.46, 0.34], [0.16, 0.06], [-0.1, 0.06]], [[0.16, 0.06], [0.5, -0.24], [0.5, -0.66], [0.2, -0.98], [-0.2, -0.98], [-0.5, -0.7]]],
  [[[0.24, -1], [0.24, 1], [-0.55, -0.42], [0.58, -0.42]]],
  [[[0.46, 1], [-0.4, 1], [-0.46, 0.14], [-0.1, 0.28], [0.26, 0.2], [0.5, -0.1], [0.5, -0.52], [0.26, -0.88], [-0.1, -1], [-0.5, -0.76]]],
  [[[0.4, 0.86], [0.06, 1], [-0.3, 0.76], [-0.5, 0.2], [-0.5, -0.5], [-0.26, -0.9], [0.06, -1], [0.38, -0.86], [0.5, -0.46], [0.36, -0.08], [0.04, 0.08], [-0.3, -0.04], [-0.5, -0.34]]],
  [[[-0.5, 1], [0.5, 1], [-0.12, -1]]],
  [[[0, 1], [0.4, 0.78], [0.4, 0.32], [0, 0.06], [-0.4, 0.32], [-0.4, 0.78], [0, 1]], [[0, 0.06], [0.5, -0.28], [0.5, -0.74], [0, -1], [-0.5, -0.74], [-0.5, -0.28], [0, 0.06]]],
  [[[-0.4, -0.86], [-0.06, -1], [0.3, -0.76], [0.5, -0.2], [0.5, 0.5], [0.26, 0.9], [-0.06, 1], [-0.38, 0.86], [-0.5, 0.46], [-0.36, 0.08], [-0.04, -0.08], [0.3, 0.04], [0.5, 0.34]]],
];
/** Semispessore del tratto bianco e larghezza del contorno nero, nelle unità della cifra. */
const STROKE = 0.17;
const STROKE_OUTLINE = 0.13;

/** Distanza di (x, y) dal tratto della cifra. */
function digitDistance(digit: number, x: number, y: number): number {
  let best = Infinity;
  for (const stroke of DIGITS[digit]) {
    for (let i = 1; i < stroke.length; i++) {
      const [ax, ay] = stroke[i - 1];
      const [bx, by] = stroke[i];
      const dx = bx - ax;
      const dy = by - ay;
      const t = clamp01(((x - ax) * dx + (y - ay) * dy) / (dx * dx + dy * dy));
      best = Math.min(best, (x - ax - t * dx) ** 2 + (y - ay - t * dy) ** 2);
    }
  }
  return Math.sqrt(best);
}

/** Latitudine dell'attaccatura dei capelli: ondulata davanti, bassa sulla nuca. */
function hairlineAt(lon: number): number {
  const aLon = Math.abs(lon);
  return 0.42 + 0.05 * Math.sin(lon * 9) - 0.12 * smooth(0.6, 1.4, aLon) - 0.55 * smooth(1.7, 2.4, aLon);
}

/** Testa (sfera, asse z verso l'alto, +x = davanti): capelli, sopracciglia, naso, bocca, orecchie. */
export const headShader: SurfaceShader = (lon, s, out) => {
  const lat = (s - 0.5) * Math.PI;
  set(out, SKIN);
  const aLon = Math.abs(lon);
  // Orecchie.
  const ear = ((aLon - Math.PI / 2) / 0.17) ** 2 + ((lat + 0.08) / 0.24) ** 2;
  if (ear < 1) blend(out, SKIN_DARK, ear > 0.5 ? 0.65 : 0.35);
  // Capelli: calotta, nuca e basette; attaccatura frontale ondulata.
  const sideburn = aLon > 1.3 && aLon < 1.38 && lat > -0.05;
  if (lat > hairlineAt(lon) || sideburn) set(out, HAIR);
  // Sopracciglia (sopra la visiera).
  const brow = ((aLon - 0.32) / 0.17) ** 2 + ((lat - 0.3 + 0.04 * (aLon - 0.32) / 0.17) / 0.035) ** 2;
  if (brow < 1) set(out, HAIR);
  // Naso: ombreggiatura sotto la visiera.
  if (aLon < 0.1 && lat < -0.02 && lat > -0.28) blend(out, SKIN_DARK, 0.25 * smooth(0.05, 0.1, aLon) + 0.35 * smooth(-0.2, -0.28, lat));
  // Bocca.
  const mouth = (lon / 0.2) ** 2 + ((lat + 0.43 - 0.15 * lon * lon) / 0.03) ** 2;
  if (mouth < 1) blend(out, LIP, 0.85);
  // Mento e guance.
  if (aLon < 0.5 && lat < -0.3) blend(out, SKIN_DARK, 0.12 * smooth(-0.3, -0.6, lat));
};

/** Visiera/occhiali sportivi: lente scura con riflesso dorato. */
export const visorShader: SurfaceShader = (lon, s, out) => {
  const gloss = smooth(0.25, 0.5, s) * (1 - smooth(0.55, 0.75, s));
  set(out, NAVY);
  blend(out, GOLD, 0.35 * gloss * (0.5 + 0.5 * Math.sin(lon * 3)));
};

/**
 * Maglia (tronco, asse z verso l'alto): colore di riferimento dell'uomo, fasce laterali più scure,
 * colletto a V e numero dell'uomo davanti e dietro, sempre bianco con contorno nero.
 */
export function torsoShader(kit: Kit): SurfaceShader {
  const jersey = jerseyOf(kit);
  const trim = trimOf(kit);
  const digit = kit.number % 10;
  const reach = STROKE + STROKE_OUTLINE;
  return (lon, s, out) => {
    set(out, jersey);
    const aLon = Math.abs(lon);
    if (Math.abs(aLon - Math.PI / 2) < 0.12) set(out, trim);
    // Colletto a V davanti.
    if (s > 0.88) set(out, aLon < 0.35 + (s - 0.88) * 3 ? SKIN : trim);
    // Ombra sotto il petto.
    if (s < 0.2) blend(out, trim, 0.4 * (1 - s / 0.2));
    // Numero al centro: davanti alto ~12 cm, dietro ~20 cm (raggio 0,13 m, lunghezza 0,56 m).
    const front = aLon < Math.PI / 2;
    const x = (front ? lon : Math.atan2(Math.sin(lon - Math.PI), Math.cos(lon - Math.PI))) / (front ? 0.5 : 0.8);
    const y = (s - (front ? 0.6 : 0.52)) / (front ? 0.11 : 0.18);
    if (Math.abs(x) > 0.6 + reach || Math.abs(y) > 1 + reach) return;
    const d = digitDistance(digit, x, y);
    if (d < STROKE) set(out, NUMBER);
    else if (d < reach) set(out, OUTLINE);
  };
}

/** Cingolo scapolare (asse trasversale): maglia con cuciture delle spalle. */
export function shoulderShader(kit: Kit): SurfaceShader {
  const jersey = jerseyOf(kit);
  const trim = trimOf(kit);
  return (lon, _s, out) => set(out, Math.abs(Math.abs(lon) - Math.PI / 2) < 0.05 ? trim : jersey);
}

/** Braccio (asse z verso il gomito): manica corta con bordo scuro, poi pelle. */
export function upperArmShader(kit: Kit): SurfaceShader {
  const jersey = jerseyOf(kit);
  const trim = trimOf(kit);
  return (_lon, s, out) => set(out, s < 0.36 ? jersey : s < 0.42 ? trim : SKIN);
}

/** Avambraccio (asse z verso il polso): pelle con polsino bianco vicino alla mano. */
export const forearmShader: SurfaceShader = (_lon, s, out) => {
  set(out, s > 0.68 && s < 0.9 ? (Math.abs(s - 0.79) < 0.025 ? NAVY : WHITE) : SKIN);
};

/** Mani e dita: pelle con nocche appena più scure. */
export const handShader: SurfaceShader = (_lon, s, out) => {
  set(out, SKIN);
  blend(out, SKIN_DARK, 0.15 * smooth(0.6, 0.95, s));
};

/** Bacino: pantaloncini blu notte. */
export const pelvisShader: SurfaceShader = (_lon, _s, out) => set(out, NAVY);

/** Coscia (asse z verso il ginocchio): pantaloncino con riga bianca laterale, poi pelle. */
export const thighShader: SurfaceShader = (lon, s, out) => {
  if (s < 0.5) set(out, s > 0.46 || Math.abs(Math.abs(lon) - Math.PI / 2) < 0.09 ? WHITE : NAVY);
  else {
    set(out, SKIN);
    if (s > 0.86 && Math.abs(lon) < 0.6) blend(out, SKIN_DARK, 0.2); // rotula
  }
};

/** Tibia (asse z verso la caviglia): calzettone bianco con due righe blu. */
export const shinShader: SurfaceShader = (_lon, s, out) => {
  set(out, s < 0.3 ? SKIN : (s > 0.36 && s < 0.41) || (s > 0.45 && s < 0.5) ? NAVY : WHITE);
};

/** Scarpa (box, ogni faccia 0..1): pelle bianca, banda blu e suola in para. */
export const shoeShader: SurfaceShader = (lon, s, out) => {
  const u = (lon + Math.PI) / (2 * Math.PI);
  set(out, s < 0.14 ? hex(0xb5793c) : Math.abs(s - 0.5 - (u - 0.5) * 0.6) < 0.09 ? NAVY : WHITE);
};

/** Doga nel punto (x, y) [m] del tile di 2 m e distanza dalla fuga più vicina. */
function plankAt(x: number, y: number) {
  const row = Math.floor(y / 0.1);
  const offset = hash3(row, 0, 0, 61) * 1.5;
  const len = 0.5 + Math.floor(hash3(row, 1, 0, 62) * 3) * 0.5;
  const xr = (((x + offset) % 2) + 2) % 2;
  const plank = Math.floor(xr / len);
  const gapY = Math.min(y - row * 0.1, (row + 1) * 0.1 - y);
  const gapX = Math.min(xr % len, len - (xr % len));
  return { row, plank, gap: Math.min(gapX, gapY) };
}

/**
 * Parquet da palestra: doghe di acero lunghe 0,5–1,5 m e larghe 10 cm, venatura allungata,
 * fughe scure e lieve variazione di tono. Texture ripetuta (tile di 2 m × 2 m).
 */
export const floorShader: SurfaceShader = (lon, s, out) => {
  const x = ((lon + Math.PI) / (2 * Math.PI)) * 2; // [m] nel tile
  const y = s * 2;
  const { row, plank, gap } = plankAt(x, y);
  const id = row * 17 + plank;
  const tone = 0.85 + 0.2 * hash3(id, 2, 0, 63);
  const grain = fbm3(x * 4, y * 60, id * 3.7, 64);
  const rings = 0.5 + 0.5 * Math.sin(grain * 24 + y * 40);
  const base = hex(0xd8a868);
  set(out, base, tone * (0.86 + 0.1 * rings + 0.06 * grain));
  if (gap < 0.0012) {
    set(out, hex(0x6b4a2b));
  }
};

// ---------------------------------------------------------------------------------------------
// Rilievi [mm], usati solo con le normal map attive.

/** Pallone: pannelli bombati, grana della pelle e cuciture incassate. */
export const volleyballRelief: ReliefShader = (lon, s) => {
  const { d, edge } = ballPanel(lon, s);
  return 1.7 * smooth(0, 0.12, edge) + 0.14 * fbm3(d[0] * 90, d[1] * 90, d[2] * 90, 7) - 1.1 * (1 - smooth(0, 0.022, edge));
};

/** Parquet: bordi delle doghe smussati, più larghi del vero per restare visibili a distanza. */
export const floorRelief: ReliefShader = (lon, s) => {
  const x = ((lon + Math.PI) / (2 * Math.PI)) * 2;
  const { gap } = plankAt(x, s * 2);
  return -2.5 * (1 - smooth(0, 0.014, gap));
};

/** Tessuto a coste tra `from` e `to` lungo l'asse; fuori, pelle liscia. */
const knit = (ribs: number, from: number, to: number): ReliefShader => (lon, s) => (s >= from && s <= to ? 0.9 + 0.45 * Math.sin(lon * ribs) : 0);

/** Testa: ciocche dei capelli, orecchie e naso. */
const headRelief: ReliefShader = (lon, s) => {
  const lat = (s - 0.5) * Math.PI;
  const aLon = Math.abs(lon);
  if (lat > hairlineAt(lon)) return 1 + 1.4 * noise3(Math.cos(lon) * 8, Math.sin(lon) * 8, lat * 14, 31);
  const ear = ((aLon - Math.PI / 2) / 0.17) ** 2 + ((lat + 0.08) / 0.24) ** 2;
  if (ear < 1) return 2 * (1 - ear);
  return aLon < 0.1 && lat < -0.02 && lat > -0.28 ? 3 * (1 - aLon / 0.1) : 0;
};

/** Rilievo di una parte del corpo dal nome del geom (senza prefisso dell'uomo), `null` se liscia. */
export function bodyRelief(name: string): ReliefShader | null {
  if (name === 'g_testa') return headRelief;
  if (name === 'g_tronco') return knit(72, 0, 0.88);
  if (name === 'g_cingolo') return knit(48, 0, 1);
  if (name === 'g_bacino') return knit(16, 0, 1);
  if (name.startsWith('g_omero')) return knit(24, 0, 0.42);
  if (name.startsWith('g_avambraccio')) return knit(20, 0.68, 0.9);
  if (name.startsWith('g_coscia')) return knit(24, 0, 0.5);
  if (name.startsWith('g_tibia')) return knit(24, 0.3, 1);
  return null;
}
