import { beforeAll, describe, expect, it } from 'vitest';
import { CreateCapsuleVertexData } from '@babylonjs/core/Meshes/Builders/capsuleBuilder';
import { CreateSphereVertexData } from '@babylonjs/core/Meshes/Builders/sphereBuilder';
import type { MainModule } from '@mujoco/mujoco';
import { PhysicsEngine } from '../src/physics/engine';
import {
  bake,
  detectSurfaceMap,
  inBodyFrame,
  torsoShader,
  upperArmShader,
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

const texel = (): TexelOut => ({ r: 0, g: 0, b: 0, h: 0 });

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

  it('il numero di maglia cade davanti al petto, la manica vicino alla spalla', () => {
    const out = texel();
    // Asta verticale del 7 sul petto: lon = 0,55 × 0,5 rad, s = 0,6 + 0,5 × 0,11.
    torsoShader(0.275, 0.655, out);
    expect(out.r).toBeGreaterThan(0.8);
    // Fianco: maglia blu.
    torsoShader(1.1, 0.655, out);
    expect(out.r).toBeLessThan(0.3);
    // Asta verticale del 7 grande sulla schiena (verso di lettura verificato negli screenshot).
    torsoShader(Math.PI + 0.55 * 0.8, 0.52 + 0.5 * 0.18, out);
    expect(out.r).toBeGreaterThan(0.8);
    upperArmShader(0, 0.2, out);
    expect(out.b).toBeGreaterThan(out.r); // maglia blu vicino alla spalla
    upperArmShader(0, 0.8, out);
    expect(out.r).toBeGreaterThan(out.b); // pelle verso il gomito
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

  it('le cuciture sono incassate rispetto ai pannelli bombati', () => {
    const map = { u0: 0.5, uSign: 1 as const, vFlip: false, vMin: 0, vMax: 1 };
    const baked = bake(256, 128, map, volleyballShader, { u: 2.6, v: 2.6 });
    expect(baked.albedo.length).toBe(256 * 128 * 4);
    const o = texel();
    volleyballShader(0, 0.5, o); // centro di una faccia (+x), striscia centrale
    const panelH = o.h;
    // Bordo tra due strisce della faccia +x: piano y = x/3.
    volleyballShader(Math.atan(1 / 3), 0.5, o);
    expect(o.h).toBeLessThan(panelH - 1);
  });
});
