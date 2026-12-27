import { beforeAll, describe, expect, it } from 'vitest';
import { CreateCapsuleVertexData } from '@babylonjs/core/Meshes/Builders/capsuleBuilder';
import { CreateSphereVertexData } from '@babylonjs/core/Meshes/Builders/sphereBuilder';
import type { MainModule } from '@mujoco/mujoco';
import { PhysicsEngine } from '../src/physics/engine';
import { packTiles } from '../src/view/athleteMesh';
import { playerColor } from '../src/view/playerColors';
import {
  PLANAR_MAP,
  bake,
  bakeNormals,
  bodyRelief,
  detectSurfaceMap,
  inBodyFrame,
  torsoShader,
  upperArmShader,
  floorRelief,
  volleyballRelief,
  volleyballShader,
  type SurfaceShader,
  type TexelOut,
} from '../src/view/textures';
import { MODEL_XML, loadSolver } from './helpers';

/** Vertici Babylon (asse Y) ruotati come fa la vista: asse della primitiva su Z. */
function yToZ(positions: ArrayLike<number>): number[] {
  const out: number[] = [];
  for (let i = 0; i < positions.length; i += 3) out.push(positions[i], -positions[i + 2], positions[i + 1]);
  return out;
}

const texel = (): TexelOut => ({ r: 0, g: 0, b: 0 });

describe('mappa UV → coordinate di superficie', () => {
  it('ricava fase, verso e intervallo di v dalle primitive Babylon', () => {
    const caps = CreateCapsuleVertexData({ radius: 0.13, height: 0.5, tessellation: 24, subdivisions: 2, capSubdivisions: 8 });
    const sph = CreateSphereVertexData({ diameter: 0.22, segments: 32 });
    for (const vd of [caps, sph]) {
      const pos = yToZ(vd.positions!);
      const uvs = Array.from(vd.uvs!);
      const map = detectSurfaceMap(pos, uvs);
      // Fuori dai poli la longitudine ricostruita coincide con la geometria; s cresce con z.
      const zs: number[] = [];
      const ss: number[] = [];
      for (let i = 0; i < pos.length / 3; i++) {
        const [x, y, z] = [pos[i * 3], pos[i * 3 + 1], pos[i * 3 + 2]];
        const sRaw = (uvs[i * 2 + 1] - map.vMin) / (map.vMax - map.vMin);
        zs.push(z);
        ss.push(map.vFlip ? 1 - sRaw : sRaw);
        if (Math.hypot(x, y) < 0.02) continue;
        const lon = map.uSign * 2 * Math.PI * (uvs[i * 2] - map.u0);
        expect(Math.cos(lon - Math.atan2(y, x))).toBeGreaterThan(0.999);
      }
      const mean = (a: number[]) => a.reduce((t, v) => t + v, 0) / a.length;
      const [mz, ms] = [mean(zs), mean(ss)];
      let cov = 0;
      let vz = 0;
      let vs = 0;
      zs.forEach((z, i) => {
        cov += (z - mz) * (ss[i] - ms);
        vz += (z - mz) ** 2;
        vs += (ss[i] - ms) ** 2;
      });
      expect(cov / Math.sqrt(vz * vs)).toBeGreaterThan(0.95);
    }
    // La capsula Babylon ha v fuori da [0, 1]: la vista lo normalizza sulla mesh.
    const capsMap = detectSurfaceMap(yToZ(caps.positions!), Array.from(caps.uvs!));
    expect(capsMap.vMin).toBeLessThan(0);
  });
});

describe('frame del geom → frame del corpo (geom_quat reale di MuJoCo)', () => {
  let mj: MainModule;
  let e: PhysicsEngine;
  beforeAll(async () => {
    mj = await loadSolver();
    e = new PhysicsEngine(mj, MODEL_XML);
  });

  const frame = (name: string) => {
    const g = mj.mj_name2id(e.model, mj.mjtObj.mjOBJ_GEOM.value, name);
    return {
      quat: Array.from((e.model.geom_quat as Float64Array).subarray(g * 4, g * 4 + 4)),
      pos: Array.from((e.model.geom_pos as Float64Array).subarray(g * 3, g * 3 + 3)),
    };
  };

  /** Registra con quali (lon, s) del corpo viene chiamata la funzione. */
  const probe = (name: string, lon: number, s: number) => {
    const calls: [number, number][] = [];
    const spy: SurfaceShader = (l, p) => calls.push([l, p]);
    const { quat, pos } = frame(name);
    inBodyFrame(spy, quat, pos, true)(lon, s, texel());
    return calls[0];
  };

  it('tronco (fromto verso l\'alto, z del geom verso il basso): s=0 al bacino, longitudine specchiata', () => {
    expect(frame('g_tronco').quat.map((q) => Math.round(Math.abs(q)))).toEqual([0, 1, 0, 0]);
    const [lon, p] = probe('g_tronco', 0.3, 1); // estremo +z locale = basso
    expect(p).toBe(0);
    expect(lon).toBeCloseTo(-0.3, 12);
  });

  it('braccio e coscia (fromto verso il basso, z del geom verso il giunto): s=0 al giunto', () => {
    for (const name of ['g_omero_sx', 'g_omero_dx', 'g_coscia_sx', 'g_tibia_dx', 'g_avambraccio_sx']) {
      const [lon, p] = probe(name, 0.3, 1); // estremo +z locale = in alto, vicino al giunto
      expect(p).toBe(0);
      expect(lon).toBeCloseTo(0.3, 12);
    }
  });

  it('la manica sta vicino alla spalla, poi la pelle', () => {
    const out = texel();
    const sleeve = upperArmShader({ color: '#7fb2ff', number: 3 });
    sleeve(0, 0.2, out);
    expect([out.r, out.g, out.b].map((c) => Math.round(c * 255))).toEqual([0x7f, 0xb2, 0xff]);
    sleeve(0, 0.8, out);
    expect(out.r).toBeGreaterThan(out.b); // pelle verso il gomito
  });
});

describe('maglia: colore di riferimento e numero dell\'uomo', () => {
  const W = 81;
  const H = 101;
  /** Riquadro del numero (davanti o dietro) classificato: # bianco, o nero, . maglia. */
  const grid = (id: number, back: boolean): string[] => {
    const shade = torsoShader({ color: playerColor(id), number: id });
    const jersey = [1, 3, 5].map((i) => parseInt(playerColor(id).slice(i, i + 2), 16) / 255);
    const out = texel();
    const rows: string[] = [];
    for (let j = 0; j < H; j++) {
      const y = 1.4 - (2.8 * j) / (H - 1);
      let row = '';
      for (let i = 0; i < W; i++) {
        const x = -1 + (2 * i) / (W - 1);
        if (back) shade(Math.atan2(Math.sin(Math.PI + x * 0.8), Math.cos(Math.PI + x * 0.8)), 0.52 + y * 0.18, out);
        else shade(x * 0.5, 0.6 + y * 0.11, out);
        const is = (c: number[]) => Math.abs(out.r - c[0]) + Math.abs(out.g - c[1]) + Math.abs(out.b - c[2]) < 1e-9;
        // La maglia dell'uomo 1 è bianca come il numero: il numero si riconosce perché è dentro il contorno.
        row += is([0, 0, 0]) ? 'o' : is([1, 1, 1]) ? '#' : is(jersey) ? '.' : '?';
      }
      rows.push(row);
    }
    return rows;
  };

  it.each([2, 3, 4, 5, 6])('uomo %i: maglia del suo colore, numero bianco tutto circondato di nero', (id) => {
    for (const back of [false, true]) {
      const g = grid(id, back);
      const all = g.join('');
      expect(all).not.toContain('?');
      expect(g[0]).toMatch(/^\.+$/);
      expect(all.split('#').length).toBeGreaterThan(300);
      // Il bianco non tocca mai direttamente la maglia.
      for (let j = 1; j < H - 1; j++)
        for (let i = 1; i < W - 1; i++) {
          if (g[j][i] !== '#') continue;
          for (const near of [g[j][i - 1], g[j][i + 1], g[j - 1][i], g[j + 1][i]]) expect(near).not.toBe('.');
        }
    }
  });

  it('l\'uomo 1, con la maglia bianca, ha comunque il numero contornato di nero', () => {
    expect(grid(1, false).join('').split('o').length).toBeGreaterThan(300);
  });

  it('ogni uomo ha un numero diverso, uguale davanti e dietro', () => {
    const shape = (id: number, back: boolean) => grid(id, back).join('').replace(/#/g, '.');
    const shapes = [1, 2, 3, 4, 5, 6].map((id) => shape(id, false));
    expect(new Set(shapes).size).toBe(6);
    [1, 2, 3, 4, 5, 6].forEach((id, k) => {
      const back = shape(id, true);
      const diff = [...back].filter((c, i) => c !== shapes[k][i]).length;
      expect(diff / back.length).toBeLessThan(0.01);
    });
  });
});

describe('atlante delle superfici', () => {
  it('i riquadri non si sovrappongono e stanno nell\'immagine', () => {
    const tiles = [...packTiles(new Map([['a', [64, 64]], ['b', [512, 256]], ['c', [256, 256]], ['d', [128, 128]], ['e', [512, 128]]]), 1024, 512).values()];
    const cover = new Uint8Array(1024 * 512);
    for (const t of tiles) for (let y = t.y; y < t.y + t.height; y++) for (let x = t.x; x < t.x + t.width; x++) expect(cover[y * 1024 + x]++).toBe(0);
    expect(() => packTiles(new Map([['x', [1024, 512]], ['y', [64, 64]]]), 1024, 512)).toThrow(/pieno/);
  });
});

describe('pallone da pallavolo', () => {
  /** Classifica un texel come cucitura (scura e bruna) o pelle/marchio (il marchio è blu: r < b). */
  const isSeam = (o: TexelOut) => o.r < 0.75 && o.r > o.b;

  it('ha 18 pannelli di pelle separati da cuciture', () => {
    // Si campiona la sfera e si contano le componenti connesse di pelle (flood fill sulla griglia lon/lat).
    const W = 512;
    const H = 256;
    const skin = new Uint8Array(W * H);
    const o = texel();
    for (let j = 0; j < H; j++) {
      for (let i = 0; i < W; i++) {
        volleyballShader(((i + 0.5) / W) * 2 * Math.PI - Math.PI, (j + 0.5) / H, o);
        skin[j * W + i] = isSeam(o) ? 0 : 1;
      }
    }
    const label = new Int32Array(W * H).fill(-1);
    let panels = 0;
    for (let k = 0; k < W * H; k++) {
      if (!skin[k] || label[k] >= 0) continue;
      let size = 0;
      const stack = [k];
      label[k] = panels;
      while (stack.length) {
        const c = stack.pop()!;
        size++;
        const ci = c % W;
        const cj = (c - ci) / W;
        const nbrs = [
          cj * W + ((ci + 1) % W),
          cj * W + ((ci - 1 + W) % W),
          cj > 0 ? c - W : -1,
          cj < H - 1 ? c + W : -1,
        ];
        // Ai poli tutta la riga è lo stesso punto.
        if (cj === 0 || cj === H - 1) for (let ii = 0; ii < W; ii++) nbrs.push(cj * W + ii);
        for (const n of nbrs) {
          if (n >= 0 && skin[n] && label[n] < 0) {
            label[n] = panels;
            stack.push(n);
          }
        }
      }
      if (size > 200) panels++; // ignora i frammenti tra i punti delle cuciture
    }
    expect(panels).toBe(18);
  });

  it('le cuciture sono più scure dei pannelli', () => {
    const o = texel();
    volleyballShader(0.25, 0.5, o); // faccia +x, striscia centrale, di lato al marchio
    const panel = o.r;
    // Bordo tra due strisce della faccia +x: piano y = x/3.
    volleyballShader(Math.atan(1 / 3), 0.5, o);
    expect(o.r).toBeLessThan(panel - 0.2);
    expect(bake(64, 32, PLANAR_MAP, volleyballShader).length).toBe(64 * 32 * 4);
  });
});

describe('rilievo (normal map)', () => {
  /** Inclinazione massima della normale rispetto alla superficie, da 0 a 1. */
  const tilt = (image: Uint8Array) => {
    let most = 0;
    for (let k = 0; k < image.length; k += 4) most = Math.max(most, Math.hypot(image[k] - 128, image[k + 1] - 128) / 127);
    return most;
  };

  it('superficie liscia: normali verticali; pendenza: normale inclinata dal lato opposto alla salita', () => {
    expect(tilt(bakeNormals(16, 8, PLANAR_MAP, () => 3, [100, 100]))).toBeLessThan(0.01);
    const image = bakeNormals(8, 8, PLANAR_MAP, (_lon, s) => s * 100, [100, 100]); // 45° lungo v
    const k = (4 * 8 + 4) * 4;
    expect(image[k] / 255).toBeCloseTo(0.5, 1);
    expect(image[k + 1] / 255).toBeCloseTo(0.5 - Math.SQRT1_2 / 2, 1);
  });

  it('pallone, parquet e tessuti hanno rilievo; le mani no', () => {
    expect(tilt(bakeNormals(256, 128, PLANAR_MAP, volleyballRelief, [660, 330]))).toBeGreaterThan(0.1);
    expect(tilt(bakeNormals(512, 512, PLANAR_MAP, floorRelief, [2000, 2000]))).toBeGreaterThan(0.05);
    expect(tilt(bakeNormals(512, 64, PLANAR_MAP, bodyRelief('g_tronco')!, [817, 560]))).toBeGreaterThan(0.05);
    expect(bodyRelief('g_mano_sx')).toBeNull();
  });
});
