import type { Scene } from '@babylonjs/core/scene';
import { Bone } from '@babylonjs/core/Bones/bone';
import { Skeleton } from '@babylonjs/core/Bones/skeleton';
import { VertexBuffer } from '@babylonjs/core/Buffers/buffer';
import { RawTexture } from '@babylonjs/core/Materials/Textures/rawTexture';
import { Texture } from '@babylonjs/core/Materials/Textures/texture';
import { StandardMaterial } from '@babylonjs/core/Materials/standardMaterial';
import { Color3 } from '@babylonjs/core/Maths/math.color';
import { Matrix, Vector3 } from '@babylonjs/core/Maths/math.vector';
import type { TransformNode } from '@babylonjs/core/Meshes/transformNode';
import { Mesh } from '@babylonjs/core/Meshes/mesh';
import { VertexData } from '@babylonjs/core/Meshes/mesh.vertexData';
import { CreateBoxVertexData } from '@babylonjs/core/Meshes/Builders/boxBuilder';
import { CreateCapsuleVertexData } from '@babylonjs/core/Meshes/Builders/capsuleBuilder';
import { CreateSphereVertexData } from '@babylonjs/core/Meshes/Builders/sphereBuilder';
import type { PhysicsEngine } from '../physics/engine';
import type { GraphicsSettings } from './graphicsSettings';
import {
  PLANAR_MAP,
  bakeInto,
  bakeNormalsInto,
  bodyRelief,
  detectSurfaceMap,
  flatNormals,
  forearmShader,
  handShader,
  headShader,
  inBodyFrame,
  pelvisShader,
  reliefInBodyFrame,
  shinShader,
  shoeShader,
  shoulderShader,
  thighShader,
  torsoShader,
  upperArmShader,
  visorShader,
  type Kit,
  type ReliefShader,
  type SurfaceMap,
  type SurfaceShader,
  type Tile,
} from './textures';

const GEOM_SPHERE = 2;
const GEOM_CAPSULE = 3;
const GEOM_BOX = 6;

/** Una parte del corpo: forma già orientata come il geom MuJoCo, funzione di superficie e riquadro. */
interface Part {
  geom: number;
  vertices: VertexData;
  map: SurfaceMap;
  shader: SurfaceShader;
  /** Rilievo e lati della superficie [mm], per la normal map. */
  relief: ReliefShader | null;
  extent: [number, number];
  /** Parti con la stessa chiave (es. le due cosce) condividono il riquadro dell'atlante. */
  key: string;
  size: [number, number];
}

/** Atlante delle superfici di un uomo [texel], a scala 1: una sola texture per tutto il corpo. */
const BASE_WIDTH = 1024;
const BASE_HEIGHT = 512;
const TILE_PAD = 4;

/** Superficie e risoluzione di una parte, dal nome del geom senza prefisso dell'uomo. */
function surfaceOf(name: string, kit: Kit): { shader: SurfaceShader; size: [number, number] } {
  const mid: [number, number] = [128, 128];
  const small: [number, number] = [64, 64];
  if (name === 'g_testa') return { shader: headShader, size: [256, 256] };
  if (name === 'g_visiera') return { shader: visorShader, size: small };
  if (name === 'g_tronco') return { shader: torsoShader(kit), size: [512, 256] };
  if (name === 'g_cingolo') return { shader: shoulderShader(kit), size: mid };
  if (name === 'g_bacino') return { shader: pelvisShader, size: small };
  if (name.startsWith('g_omero')) return { shader: upperArmShader(kit), size: mid };
  if (name.startsWith('g_avambraccio')) return { shader: forearmShader, size: mid };
  if (name.startsWith('g_coscia')) return { shader: thighShader, size: mid };
  if (name.startsWith('g_tibia')) return { shader: shinShader, size: mid };
  if (name.startsWith('g_piede')) return { shader: shoeShader, size: mid };
  return { shader: handShader, size: small }; // collo, mani, dita
}

/** Asse Y delle primitive Babylon → asse Z dei geom MuJoCo. */
const Y_TO_Z = Matrix.RotationX(Math.PI / 2);

/** Forma di un geom; `detail` moltiplica le suddivisioni (1 = predefinito). */
function shapeOf(type: number, s: readonly number[], detail: number): VertexData | null {
  const n = (segments: number, min: number) => Math.max(min, Math.round(segments * detail));
  switch (type) {
    case GEOM_SPHERE:
      return CreateSphereVertexData({ diameter: 2 * s[0], segments: n(s[0] > 0.08 ? 12 : 6, 3) }).transform(Y_TO_Z);
    case GEOM_CAPSULE:
      // Capsula MuJoCo: raggio s0, semi-lunghezza del cilindro s1, asse z locale.
      return CreateCapsuleVertexData({
        radius: s[0],
        height: 2 * s[1] + 2 * s[0],
        tessellation: n(s[0] > 0.04 ? 16 : 10, 6),
        subdivisions: 1,
        capSubdivisions: n(s[0] > 0.04 ? 5 : 3, 2),
      }).transform(Y_TO_Z);
    case GEOM_BOX:
      return CreateBoxVertexData({ width: 2 * s[0], height: 2 * s[1], depth: 2 * s[2], wrap: true });
    default:
      return null;
  }
}

/** Posto di ogni riquadro nell'atlante: file di altezza decrescente. */
export function packTiles(sizes: ReadonlyMap<string, readonly [number, number]>, width: number, height: number): Map<string, Tile> {
  const tiles = new Map<string, Tile>();
  let x = 0;
  let y = 0;
  let row = 0;
  for (const [key, [w, h]] of [...sizes].sort((a, b) => b[1][1] - a[1][1] || b[1][0] - a[1][0])) {
    if (x + w > width) {
      x = 0;
      y += row;
      row = 0;
    }
    if (w > width || y + h > height) throw new Error(`Atlante delle superfici pieno (${key})`);
    tiles.set(key, { x, y, width: w, height: h, pad: TILE_PAD });
    x += w;
    row = Math.max(row, h);
  }
  return tiles;
}

/**
 * Corpo di un uomo come UNA mesh: ogni geom è un osso rigido (un solo osso per vertice, senza pesi), quindi
 * l'intero uomo costa una draw call (due con le ombre) invece di una per segmento. Le pose sono copiate dal solver.
 */
export class AthleteMesh {
  readonly mesh: Mesh;
  readonly material: StandardMaterial;
  private readonly skeleton: Skeleton;
  private readonly bones: { geom: number; bone: Bone; matrix: Matrix }[] = [];
  private readonly rootBody: number;
  private readonly boundsMin = new Vector3();
  private readonly boundsMax = new Vector3();
  private readonly texture: RawTexture;
  private readonly atlas: { width: number; height: number; tiles: Map<string, Tile>; parts: Part[] };
  /** Normal map: cotta solo la prima volta che si attiva il rilievo. */
  private normals: RawTexture | null = null;

  constructor(
    private readonly scene: Scene,
    root: TransformNode,
    private readonly engine: PhysicsEngine,
    /** Indice dell'atleta nel modello compilato. */
    index: number,
    private readonly kit: Kit,
    { playerDetail, playerTextureScale: scale }: Pick<GraphicsSettings, 'playerDetail' | 'playerTextureScale'>,
  ) {
    const ATLAS_WIDTH = BASE_WIDTH * scale;
    const ATLAS_HEIGHT = BASE_HEIGHT * scale;
    const { prefix, rootBodyId } = engine.athletes[index];
    this.rootBody = rootBodyId;
    const parts = this.collectParts(index, prefix, kit, playerDetail);
    const tiles = packTiles(new Map(parts.map((p) => [p.key, [p.size[0] * scale, p.size[1] * scale] as const])), ATLAS_WIDTH, ATLAS_HEIGHT);
    this.atlas = { width: ATLAS_WIDTH, height: ATLAS_HEIGHT, tiles, parts };

    const image = new Uint8Array(ATLAS_WIDTH * ATLAS_HEIGHT * 4);
    const baked = new Set<string>();
    const merged = { positions: [] as number[], normals: [] as number[], uvs: [] as number[], indices: [] as number[] };
    const boneIndices: number[] = [];
    this.skeleton = new Skeleton(`${prefix}scheletro`, `${prefix}scheletro`, scene);
    parts.forEach((part, k) => {
      const tile = tiles.get(part.key)!;
      if (!baked.has(part.key)) {
        baked.add(part.key);
        bakeInto(image, ATLAS_WIDTH, tile, part.map, part.shader);
      }
      const { positions, normals, uvs, indices } = part.vertices;
      const first = merged.positions.length / 3;
      for (const i of indices!) merged.indices.push(first + i);
      for (const v of positions!) merged.positions.push(v);
      for (const v of normals!) merged.normals.push(v);
      for (let i = 0; i < uvs!.length; i += 2) {
        merged.uvs.push(
          (tile.x + tile.pad + uvs![i] * (tile.width - 2 * tile.pad)) / ATLAS_WIDTH,
          (tile.y + tile.pad + uvs![i + 1] * (tile.height - 2 * tile.pad)) / ATLAS_HEIGHT,
        );
        boneIndices.push(k, 0, 0, 0);
      }
      const matrix = Matrix.Identity();
      this.bones.push({ geom: part.geom, bone: new Bone(`${prefix}osso_${k}`, this.skeleton, null, matrix), matrix });
    });

    const mesh = new Mesh(`${prefix}atleta`, scene);
    const data = new VertexData();
    Object.assign(data, merged);
    data.applyToMesh(mesh);
    mesh.setVerticesData(VertexBuffer.MatricesIndicesKind, boneIndices, false, 4);
    mesh.setVerticesData(VertexBuffer.MatricesWeightsKind, boneIndices.map((_, i) => (i % 4 === 0 ? 1 : 0)), false, 4);
    mesh.numBoneInfluencers = 1;
    mesh.skeleton = this.skeleton;
    mesh.parent = root;
    mesh.isPickable = false;

    this.texture = this.atlasTexture(`${prefix}divisa`, image);
    this.material = new StandardMaterial(`${prefix}divisa`, scene);
    mesh.material = this.material;
    this.mesh = mesh;
  }

  private atlasTexture(name: string, image: Uint8Array): RawTexture {
    const { width, height } = this.atlas;
    const texture = RawTexture.CreateRGBATexture(image, width, height, this.scene, true, false, Texture.TRILINEAR_SAMPLINGMODE);
    texture.name = name;
    texture.wrapU = texture.wrapV = Texture.CLAMP_ADDRESSMODE;
    return texture;
  }

  /** Texture in uso (colore e, se cotta, normal map): il filtro si imposta su tutte. */
  get textures(): RawTexture[] {
    return this.normals ? [this.texture, this.normals] : [this.texture];
  }

  /** Aspetto della superficie: texture o colore pieno della maglia, luce di riempimento, rilievo e riflessi. */
  applyGraphics(g: GraphicsSettings): void {
    const m = this.material;
    if (g.reliefPlayers && !this.normals) this.normals = this.atlasTexture(`${this.texture.name}_rilievo`, this.bakeRelief());
    const base = g.playerTexture ? Color3.White() : Color3.FromHexString(this.kit.color);
    m.diffuseTexture = g.playerTexture ? this.texture : null;
    m.diffuseColor = base;
    // Luce di riempimento uniforme: in ombra colori e numeri bianchi restano leggibili.
    m.emissiveColor = base.scale(g.fillLight);
    m.bumpTexture = g.reliefPlayers ? this.normals : null;
    if (this.normals) this.normals.level = g.reliefStrength;
    m.specularColor = new Color3(g.specularPlayers, g.specularPlayers, g.specularPlayers);
    m.specularPower = g.specularPower;
    this.mesh.receiveShadows = g.selfShadows;
  }

  private bakeRelief(): Uint8Array {
    const { width, height, tiles, parts } = this.atlas;
    const image = flatNormals(width, height);
    for (const [key, part] of new Map(parts.map((p) => [p.key, p]))) {
      if (part.relief) bakeNormalsInto(image, width, tiles.get(key)!, part.map, part.relief, part.extent);
    }
    return image;
  }

  private collectParts(index: number, prefix: string, kit: Kit, detail: number): Part[] {
    const m = this.engine.model;
    const mj = this.engine.mj;
    const type = m.geom_type as Int32Array;
    const size = m.geom_size as Float64Array;
    const body = m.geom_bodyid as Int32Array;
    const parts: Part[] = [];
    for (let g = 0; g < m.ngeom; g++) {
      if (this.engine.bodyAthlete[body[g]] !== index) continue;
      const name = (mj.mj_id2name(m, mj.mjtObj.mjOBJ_GEOM.value, g) ?? '').slice(prefix.length);
      // Superficie di contatto del bagher: coincide con gli avambracci già disegnati.
      if (name.startsWith('g_piano')) continue;
      const vertices = shapeOf(type[g], [size[g * 3], size[g * 3 + 1], size[g * 3 + 2]], detail);
      if (!vertices) continue;
      const surface = surfaceOf(name, kit);
      const quat = Array.from((m.geom_quat as Float64Array).subarray(g * 4, g * 4 + 4));
      let map = PLANAR_MAP;
      let shader = surface.shader;
      let relief = bodyRelief(name);
      if (type[g] !== GEOM_BOX) {
        const uvs = Array.from(vertices.uvs!);
        map = detectSurfaceMap(vertices.positions!, uvs);
        // Nella capsula Babylon v è una lunghezza d'arco e può uscire da [0, 1]: si riporta in [0, 1].
        for (let i = 1; i < uvs.length; i += 2) uvs[i] = (uvs[i] - map.vMin) / (map.vMax - map.vMin);
        vertices.uvs = uvs;
        map = { ...map, vMin: 0, vMax: 1 };
        const pos = Array.from((m.geom_pos as Float64Array).subarray(g * 3, g * 3 + 3));
        shader = inBodyFrame(shader, quat, pos, type[g] === GEOM_CAPSULE);
        relief = relief && reliefInBodyFrame(relief, quat, pos, type[g] === GEOM_CAPSULE);
      }
      // Sinistra e destra con stessa forma e stesso orientamento condividono il riquadro.
      const key = `${name.replace(/_(sx|dx)$/, '')}|${quat.map((q) => q.toFixed(3)).join(',')}`;
      const r = size[g * 3] * 1000;
      const extent: [number, number] = [2 * Math.PI * r, type[g] === GEOM_CAPSULE ? 2 * size[g * 3 + 1] * 1000 + 2 * r : Math.PI * r];
      parts.push({ geom: g, vertices, map, shader, relief, extent, key, size: surface.size });
    }
    return parts;
  }

  /** Copia le pose dei geom dal solver sulle ossa e aggiorna l'ingombro (inquadratura e ombre). */
  update(xpos: Float64Array, xmat: Float64Array): void {
    for (const { geom, bone, matrix } of this.bones) {
      const r = geom * 9;
      const p = geom * 3;
      // Babylon moltiplica i vettori riga: la rotazione MuJoCo (per righe, v' = R·v) va trasposta.
      Matrix.FromValuesToRef(
        xmat[r], xmat[r + 3], xmat[r + 6], 0,
        xmat[r + 1], xmat[r + 4], xmat[r + 7], 0,
        xmat[r + 2], xmat[r + 5], xmat[r + 8], 0,
        xpos[p], xpos[p + 1], xpos[p + 2], 1,
        matrix,
      );
      bone.updateMatrix(matrix, false, true);
    }
    const c = this.engine.bodyPosition(this.rootBody);
    this.boundsMin.set(c.x - REACH, c.y - REACH, c.z - REACH);
    this.boundsMax.set(c.x + REACH, c.y + REACH, c.z + REACH);
    this.mesh.getBoundingInfo().reConstruct(this.boundsMin, this.boundsMax, this.mesh.getWorldMatrix());
  }

  /** Corpo semitrasparente (scheletro in vista): una passata di profondità evita di vedere le parti interne. */
  setTranslucent(on: boolean): void {
    this.material.alpha = on ? 0.35 : 1;
    this.material.needDepthPrePass = on;
  }

  dispose(): void {
    this.mesh.dispose(false, true); // anche materiale e texture assegnate
    for (const t of this.textures) t.dispose(); // quelle non assegnate al momento (spente dalle impostazioni)
    this.skeleton.dispose();
  }
}

/** Distanza massima di un segmento dal bacino, a braccia tese [m]. */
const REACH = 1.5;
