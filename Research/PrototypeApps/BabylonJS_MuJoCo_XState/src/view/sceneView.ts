import { Engine } from '@babylonjs/core/Engines/engine';
import { Scene } from '@babylonjs/core/scene';
import { ArcRotateCamera } from '@babylonjs/core/Cameras/arcRotateCamera';
import { HemisphericLight } from '@babylonjs/core/Lights/hemisphericLight';
import { DirectionalLight } from '@babylonjs/core/Lights/directionalLight';
import { ShadowGenerator } from '@babylonjs/core/Lights/Shadows/shadowGenerator';
import '@babylonjs/core/Lights/Shadows/shadowGeneratorSceneComponent';
import { StandardMaterial } from '@babylonjs/core/Materials/standardMaterial';
import { RawTexture } from '@babylonjs/core/Materials/Textures/rawTexture';
import { Texture } from '@babylonjs/core/Materials/Textures/texture';
import { Color3, Color4 } from '@babylonjs/core/Maths/math.color';
import { Quaternion, Vector3 } from '@babylonjs/core/Maths/math.vector';
import { TransformNode } from '@babylonjs/core/Meshes/transformNode';
import { Mesh } from '@babylonjs/core/Meshes/mesh';
import { VertexBuffer } from '@babylonjs/core/Buffers/buffer';
import type { LinesMesh } from '@babylonjs/core/Meshes/linesMesh';
import { CreateBox } from '@babylonjs/core/Meshes/Builders/boxBuilder';
import { CreateCapsule } from '@babylonjs/core/Meshes/Builders/capsuleBuilder';
import { CreateCylinder } from '@babylonjs/core/Meshes/Builders/cylinderBuilder';
import { CreateGround } from '@babylonjs/core/Meshes/Builders/groundBuilder';
import { CreateDashedLines, CreateLineSystem } from '@babylonjs/core/Meshes/Builders/linesBuilder';
import { CreateSphere } from '@babylonjs/core/Meshes/Builders/sphereBuilder';
import { CreateTorus } from '@babylonjs/core/Meshes/Builders/torusBuilder';
import type { PhysicsEngine } from '../physics/engine';
import { playerColor } from './playerColors';
import { pixelRatio } from './renderPolicy';
import {
  PLANAR_MAP,
  bake,
  detectSurfaceMap,
  inBodyFrame,
  floorShader,
  forearmShader,
  handShader,
  headShader,
  pelvisShader,
  shinShader,
  shoeShader,
  shoulderShader,
  thighShader,
  torsoShader,
  upperArmShader,
  visorShader,
  volleyballShader,
  type SurfaceMap,
  type SurfaceShader,
} from './textures';

// Convenzione assi: la scena Babylon è destrorsa (useRightHandedSystem) e Y-up; tutte le mesh
// dei geom stanno sotto un nodo radice ruotato di -90° attorno a X, che porta lo Z-up di MuJoCo
// nello Y-up di Babylon: (x, y, z)_MuJoCo → (x, z, -y)_Babylon. È una rotazione propria, quindi
// la destrorsità resta la stessa. Dentro la radice posizioni e rotazioni sono copiate dal solver
// senza conversioni.

const GEOM_PLANE = 0;
const GEOM_SPHERE = 2;
const GEOM_CAPSULE = 3;
const GEOM_ELLIPSOID = 4;
const GEOM_CYLINDER = 5;
const GEOM_BOX = 6;

export interface SceneReferences {
  /** Quota target nominale e scostamento massimo della quota estratta per ogni rilancio [m]. */
  nominalTargetZ: number;
  targetMaxDeviation: number;
  headReferenceZ: number;
  /** Asse di palleggio iniziale (verticale del punto ideale di ricezione); poi segue il corpo. */
  axis: { x: number; y: number };
}

/** Stato del moto mostrato nella scena a ogni frame (coordinate MuJoCo). */
export interface MotionOverlay {
  /** Punto ideale di ricezione corrente: asse di palleggio, anelli di quota. */
  idealPoint: { x: number; y: number };
  /** Posa del bacino nel piano (freccia dell'orientamento). */
  body: { x: number; y: number; yaw: number };
  /** Punto previsto di arrivo del pallone alla quota di presa e bersaglio del bacino (null se assenti). */
  catchPoint: { x: number; y: number } | null;
  bodyTarget: { x: number; y: number } | null;
  /** Inseguimento non realizzabile in tempo: marcatori in colore d'avviso. */
  unreachable: boolean;
}

/** Un uomo della squadra nella scena: posa, posto in formazione e ruolo corrente. */
export interface PlayerOverlay {
  id: number;
  body: { x: number; y: number; yaw: number };
  slot: { x: number; y: number; yaw: number };
  selected: boolean;
  /** Ricevitore della palla in volo (il più vicino al punto di ricaduta). */
  interceptor: boolean;
  /** Destinatario estratto dell'ultimo rilancio. */
  destination: boolean;
  /** Ha la palla in mano. */
  holder: boolean;
}

/** Punto in coordinate MuJoCo (Z-up). */
export interface MjPoint {
  x: number;
  y: number;
  z: number;
}

/** Errore lanciato quando WebGL non è disponibile: l'interfaccia lo mostra come stato leggibile. */
/** Lato del pavimento disegnato [m] (parquet: una ripetizione della texture ogni 2 m). */
const FLOOR_SIZE = 80;

export class WebGLUnavailableError extends Error {}

/** Texture per parte del corpo: funzione di superficie, risoluzione e lato del texel [mm]. */
interface SkinSpec {
  shader: SurfaceShader;
  size: [number, number];
  /** Circonferenza e lunghezza della superficie [mm] (per scalare il rilievo). */
  extent: [number, number];
  specular?: number;
  bump?: number;
}

/** Associa ogni geom (per nome, senza prefisso dell'uomo) alla sua texture. I nomi vengono dal modello MJCF. */
function skinFor(name: string, size: number[]): SkinSpec | null {
  const r = size[0] * 1000;
  const len = (2 * size[1] + 2 * size[0]) * 1000;
  const circ = 2 * Math.PI * r;
  const tube = (shader: SurfaceShader, w = 256, h = 256): SkinSpec => ({ shader, size: [w, h], extent: [circ, len] });
  const ball = (shader: SurfaceShader, w: number, h: number): SkinSpec => ({ shader, size: [w, h], extent: [circ, Math.PI * r] });
  if (name === 'g_pallone' || name.startsWith('g_pallone_a_terra_')) return { ...ball(volleyballShader, 1024, 512), specular: 0.25, bump: 1.2 };
  if (name === 'g_testa') return ball(headShader, 512, 256);
  if (name === 'g_visiera') return { shader: visorShader, size: [64, 64], extent: [100, 100], specular: 0.9 };
  if (name === 'g_tronco') return tube(torsoShader, 512, 512);
  if (name === 'g_cingolo') return tube(shoulderShader);
  if (name === 'g_collo') return tube(handShader, 128, 128);
  if (name === 'g_bacino') return tube(pelvisShader);
  if (name.startsWith('g_omero')) return tube(upperArmShader);
  if (name.startsWith('g_avambraccio')) return tube(forearmShader);
  if (name.startsWith('g_dita')) return tube(handShader, 128, 128);
  if (name.startsWith('g_mano')) return ball(handShader, 128, 64);
  if (name.startsWith('g_coscia')) return tube(thighShader);
  if (name.startsWith('g_tibia')) return tube(shinShader);
  if (name.startsWith('g_piede')) return { shader: shoeShader, size: [256, 256], extent: [240, 240], specular: 0.3 };
  return null;
}

/** Rotazione MuJoCo (matrice 3×3 row-major, convenzione v' = R v) → quaternione. */
function quatFromMat(R: ArrayLike<number>, q: Quaternion): void {
  const [m00, m01, m02, m10, m11, m12, m20, m21, m22] = [R[0], R[1], R[2], R[3], R[4], R[5], R[6], R[7], R[8]];
  const tr = m00 + m11 + m22;
  if (tr > 0) {
    const s = Math.sqrt(tr + 1) * 2;
    q.set((m21 - m12) / s, (m02 - m20) / s, (m10 - m01) / s, 0.25 * s);
  } else if (m00 > m11 && m00 > m22) {
    const s = Math.sqrt(1 + m00 - m11 - m22) * 2;
    q.set(0.25 * s, (m01 + m10) / s, (m02 + m20) / s, (m21 - m12) / s);
  } else if (m11 > m22) {
    const s = Math.sqrt(1 + m11 - m00 - m22) * 2;
    q.set((m01 + m10) / s, 0.25 * s, (m12 + m21) / s, (m02 - m20) / s);
  } else {
    const s = Math.sqrt(1 + m22 - m00 - m11) * 2;
    q.set((m02 + m20) / s, (m12 + m21) / s, 0.25 * s, (m10 - m01) / s);
  }
}

/** Ruota i vertici di una primitiva Babylon (asse Y) in modo che l'asse diventi Z (convenzione MuJoCo). */
function axisYtoZ(mesh: Mesh): Mesh {
  mesh.rotation.x = Math.PI / 2;
  mesh.bakeCurrentTransformIntoVertices();
  return mesh;
}

/**
 * Vista Babylon.js NON autorevole: legge a ogni frame le pose dei geom calcolate dal solver.
 * Nessuna fisica o animazione propria. `dispose()` libera scena, texture e contesto WebGL.
 */
export class SceneView {
  readonly gl: Engine;
  readonly scene: Scene;
  readonly camera: ArcRotateCamera;
  readonly canvas: HTMLCanvasElement;
  /** Nodo radice in coordinate MuJoCo (Z-up). */
  private readonly root: TransformNode;
  /** Solver disegnato: cambia quando cambia il numero di uomini (le mesh dei corpi si ricostruiscono). */
  private engine: PhysicsEngine;
  private readonly shadows: ShadowGenerator;
  private floorMesh: Mesh | null = null;
  private readonly geomMeshes: { id: number; mesh: Mesh }[] = [];
  /** Mesh dei palloni a terra (deposito), mostrate solo se il corpo è attivo. */
  private readonly groundBallMeshes: { body: number; mesh: Mesh }[] = [];
  private readonly bodyMaterials: StandardMaterial[] = [];
  private readonly jointMarkers: { joint: number; mesh: Mesh }[] = [];
  private boneLines!: LinesMesh;
  private readonly ballMarker: Mesh;
  private readonly resizeObserver: ResizeObserver;
  private skeletonVisible = false;
  /**
   * Anelli del target corrente e della sua tolleranza ±0,25 m, uniti in una sola mesh (una draw
   * call): si spostano insieme a ogni rilancio.
   */
  private targetRings!: Mesh;
  /** Guide che seguono il punto ideale di ricezione (asse tratteggiato e anelli fissi). */
  private guides!: TransformNode;
  /** Marcatori a terra: punto previsto di ricezione, bersaglio del bacino, orientamento del corpo. */
  private catchMarker!: Mesh;
  private targetMarker!: Mesh;
  private headingArrow!: Mesh;
  private markerMats!: { ok: StandardMaterial; warn: StandardMaterial };
  /** La camera segue l'atleta nel piano (spostando il punto osservato, senza cambiare l'inquadratura). */
  followAthlete = true;
  private cameraAnchor: { x: number; y: number } = { x: 0, y: 0 };
  /** Texture già cotte, condivise tra parti identiche (es. braccio sinistro e destro). */
  private readonly textureCache = new Map<string, { albedo: RawTexture; normal: RawTexture }>();

  constructor(
    host: HTMLElement,
    engine: PhysicsEngine,
    refs: SceneReferences,
  ) {
    this.engine = engine;
    this.canvas = document.createElement('canvas');
    this.canvas.setAttribute('aria-label', 'Scena 3D: uomini in cerchio che corrono, palleggiano e si passano il pallone');
    this.canvas.setAttribute('role', 'img');
    this.canvas.style.width = '100%';
    this.canvas.style.height = '100%';
    this.canvas.style.display = 'block';
    this.canvas.style.touchAction = 'none';
    host.appendChild(this.canvas);
    try {
      this.gl = new Engine(this.canvas, true, { powerPreference: 'high-performance', stencil: true }, true);
    } catch (e) {
      this.canvas.remove();
      throw new WebGLUnavailableError(e instanceof Error ? e.message : String(e));
    }
    // Dopo la perdita del contesto WebGL la scena va ridisegnata anche se è ferma.
    this.gl.onContextRestoredObservable.add(() => this.invalidate());
    // Babylon di default dà al canvas tabindex=1, che lo porterebbe prima dei controlli nell'ordine
    // di tabulazione (il primo Tab deve raggiungere «Avvia»). La camera resta comandabile col puntatore.
    this.gl.canvasTabIndex = -1;

    this.scene = new Scene(this.gl);
    this.scene.useRightHandedSystem = true;
    this.scene.clearColor = new Color4(0.86, 0.89, 0.92, 1);
    this.scene.ambientColor = new Color3(0.25, 0.25, 0.27);
    this.root = new TransformNode('mujoco', this.scene);
    this.root.rotation.x = -Math.PI / 2;

    // Camera orbitale: inquadratura iniziale con corpo e apici (5,4 ± 1 m) visibili insieme.
    this.camera = new ArcRotateCamera('camera', 0, 0, 10, Vector3.Zero(), this.scene);
    this.camera.fov = (40 * Math.PI) / 180;
    this.camera.minZ = 0.05;
    this.camera.maxZ = 100;
    this.camera.wheelDeltaPercentage = 0.02;
    this.camera.lowerRadiusLimit = 1;
    this.camera.upperRadiusLimit = 40;
    this.camera.inertia = 0.85;
    this.setCameraView({ x: 9.0, y: -7.2, z: 3.9 }, { x: 0, y: 0, z: 3.15 });
    this.camera.attachControl(this.canvas, true);

    const hemi = new HemisphericLight('cielo', new Vector3(0, 1, 0), this.scene);
    hemi.intensity = 0.75;
    hemi.groundColor = new Color3(0.45, 0.4, 0.36);
    const sun = new DirectionalLight('sole', this.toWorld({ x: -4, y: 3, z: -9 }), this.scene);
    sun.position = this.toWorld({ x: 4, y: -3, z: 9 });
    sun.intensity = 1.1;
    const shadows = new ShadowGenerator(1024, sun);
    shadows.usePercentageCloserFiltering = true;
    // Il pavimento riempie quasi tutta la vista e legge la mappa d'ombra in ogni pixel: filtro 3×3, non 5×5.
    shadows.filteringQuality = ShadowGenerator.QUALITY_MEDIUM;
    shadows.bias = 0.0008;
    this.shadows = shadows;
    this.jointMat = this.flatMaterial('giunto', new Color3(0.85, 0.28, 0.06));

    this.buildGeoms(shadows);
    this.addReferences(refs);
    this.buildSkeleton();

    this.ballMarker = axisYtoZ(CreateTorus('ombra_pallone', { diameter: 0.29, thickness: 0.03, tessellation: 32 }, this.scene));
    this.ballMarker.scaling.z = 0.05;
    this.ballMarker.material = this.flatMaterial('ombra_pallone', new Color3(0.04, 0.45, 0.52));
    this.ballMarker.parent = this.root;

    this.resizeObserver = new ResizeObserver(() => this.resize());
    this.resizeObserver.observe(host);
    this.resize();
  }

  private readonly jointMat: StandardMaterial;

  /**
   * Scheletro: marcatori dei giunti e segmenti tra origini dei corpi (genitore -> figlio),
   * disegnati sopra le mesh (renderingGroupId 1).
   */
  private buildSkeleton(): void {
    const m = this.engine.model;
    for (let j = 0; j < m.njnt; j++) {
      if ((m.jnt_type as Int32Array)[j] === 0) continue; // giunto libero del pallone
      const marker = CreateSphere(`giunto_${j}`, { diameter: 0.056, segments: 8 }, this.scene);
      marker.material = this.jointMat;
      marker.parent = this.root;
      marker.renderingGroupId = 1;
      marker.isPickable = false;
      marker.setEnabled(this.skeletonVisible);
      this.jointMarkers.push({ joint: j, mesh: marker });
    }
    this.boneLines = this.makeBoneLines(null);
    this.boneLines.setEnabled(this.skeletonVisible);
  }

  /**
   * Nuovo solver (cambio del numero di uomini): le mesh dei corpi, dei palloni e dello scheletro sono
   * ricostruite dal nuovo modello compilato; pavimento, guide, texture già cotte e camera restano.
   */
  setEngine(engine: PhysicsEngine): void {
    if (engine === this.engine) return;
    this.invalidate();
    for (const { mesh } of this.geomMeshes) {
      if (mesh === this.floorMesh) continue;
      this.shadows.removeShadowCaster(mesh);
      mesh.material?.dispose(false, false); // le texture sono nella cache condivisa
      mesh.dispose();
    }
    for (const { mesh } of this.jointMarkers) mesh.dispose();
    this.boneLines.dispose();
    this.geomMeshes.length = 0;
    this.groundBallMeshes.length = 0;
    this.bodyMaterials.length = 0;
    this.jointMarkers.length = 0;
    this.engine = engine;
    this.buildGeoms(this.shadows);
    this.buildSkeleton();
    this.setSkeletonVisible(this.skeletonVisible);
  }

  /** Solver attualmente disegnato. */
  get drawnEngine(): PhysicsEngine {
    return this.engine;
  }

  /** Converte un vettore da coordinate MuJoCo a coordinate mondo Babylon. */
  private toWorld(p: MjPoint): Vector3 {
    return new Vector3(p.x, p.z, -p.y);
  }

  private flatMaterial(name: string, color: Color3, alpha = 1): StandardMaterial {
    const mat = new StandardMaterial(name, this.scene);
    mat.diffuseColor = Color3.Black();
    mat.specularColor = Color3.Black();
    mat.emissiveColor = color;
    mat.disableLighting = true;
    mat.alpha = alpha;
    return mat;
  }

  /** Cuoce (o riusa) albedo e normal map di una parte, con la mappa UV ricavata dalla mesh. */
  private texturesFor(key: string, spec: SkinSpec, map: SurfaceMap, wrap: boolean) {
    const cacheKey = `${key}|${map.u0.toFixed(3)}|${map.uSign}|${map.vFlip}`;
    let tex = this.textureCache.get(cacheKey);
    if (!tex) {
      const [w, h] = spec.size;
      const baked = bake(w, h, map, spec.shader, { u: spec.extent[0] / w, v: spec.extent[1] / h }, spec.bump ?? 1);
      const make = (data: Uint8Array, name: string) => {
        const t = RawTexture.CreateRGBATexture(data, w, h, this.scene, true, false, Texture.TRILINEAR_SAMPLINGMODE);
        t.name = name;
        t.anisotropicFilteringLevel = 4;
        if (wrap) t.wrapU = t.wrapV = Texture.WRAP_ADDRESSMODE;
        else t.wrapV = Texture.CLAMP_ADDRESSMODE;
        return t;
      };
      tex = { albedo: make(baked.albedo, `${key}_albedo`), normal: make(baked.normal, `${key}_normal`) };
      this.textureCache.set(cacheKey, tex);
    }
    return tex;
  }

  private buildGeoms(shadows: ShadowGenerator): void {
    const m = this.engine.model;
    const mj = this.engine.mj;
    const type = m.geom_type as Int32Array;
    const size = m.geom_size as Float64Array;
    const geomBody = m.geom_bodyid as Int32Array;
    for (let g = 0; g < m.ngeom; g++) {
      const s = [size[g * 3], size[g * 3 + 1], size[g * 3 + 2]];
      const fullName = mj.mj_id2name(m, mj.mjtObj.mjOBJ_GEOM.value, g) ?? `geom${g}`;
      // Nel modello di squadra i geom degli uomini 2…N hanno il prefisso `u{k}_`: stessa pelle dell'uomo 1.
      const name = fullName.replace(/^u\d+_/, '');
      // Superficie di contatto del bagher: coincide con gli avambracci già disegnati.
      if (name.startsWith('g_piano')) continue;
      const athlete = this.engine.bodyAthlete?.[geomBody[g]] ?? -1;
      let mesh: Mesh;
      if (type[g] === GEOM_PLANE && this.floorMesh) {
        // Il pavimento resta quello già costruito (stessa posa, stessa texture).
        this.geomMeshes.push({ id: g, mesh: this.floorMesh });
        continue;
      }
      switch (type[g]) {
        case GEOM_PLANE:
          // Il piano MuJoCo è infinito: si disegna un quadrato di 80 m (i palloni persi rotolano lontano).
          mesh = axisYtoZ(CreateGround(name, { width: FLOOR_SIZE, height: FLOOR_SIZE, subdivisions: 1 }, this.scene));
          break;
        case GEOM_SPHERE:
          mesh = axisYtoZ(CreateSphere(name, { diameter: 2 * s[0], segments: 32 }, this.scene));
          break;
        case GEOM_ELLIPSOID:
          mesh = CreateSphere(name, { diameterX: 2 * s[0], diameterY: 2 * s[2], diameterZ: 2 * s[1], segments: 24 }, this.scene);
          axisYtoZ(mesh);
          break;
        case GEOM_CAPSULE:
          // Capsula MuJoCo: raggio s0, semi-lunghezza del cilindro s1, asse z locale.
          mesh = axisYtoZ(
            CreateCapsule(name, { radius: s[0], height: 2 * s[1] + 2 * s[0], tessellation: 24, subdivisions: 2, capSubdivisions: 8 }, this.scene),
          );
          break;
        case GEOM_CYLINDER:
          mesh = axisYtoZ(CreateCylinder(name, { diameter: 2 * s[0], height: 2 * s[1], tessellation: 24 }, this.scene));
          break;
        case GEOM_BOX:
          mesh = CreateBox(name, { width: 2 * s[0], height: 2 * s[1], depth: 2 * s[2], wrap: true }, this.scene);
          break;
        default:
          continue;
      }
      mesh.parent = this.root;
      mesh.rotationQuaternion = new Quaternion();
      mesh.isPickable = false;
      const isFloor = type[g] === GEOM_PLANE;
      const groundBall = this.engine.isGroundBallBody((m.geom_bodyid as Int32Array)[g]);
      const isBall = this.engine.ballGeomId === g || groundBall;
      mesh.name = fullName;
      const mat = new StandardMaterial(`mat_${fullName}`, this.scene);
      mat.specularColor = new Color3(0.08, 0.08, 0.08);
      mat.specularPower = 24;
      if (isFloor) {
        const tex = this.texturesFor('parquet', { shader: floorShader, size: [1024, 1024], extent: [2000, 2000] }, PLANAR_MAP, true);
        tex.albedo.uScale = tex.albedo.vScale = tex.normal.uScale = tex.normal.vScale = FLOOR_SIZE / 2;
        mat.diffuseTexture = tex.albedo;
        mat.bumpTexture = tex.normal;
        mat.specularColor = new Color3(0.35, 0.3, 0.25); // vernice lucida del parquet
        mat.specularPower = 48;
        mesh.receiveShadows = true;
        this.floorMesh = mesh;
        this.addCourtLines();
      } else {
        const spec = skinFor(name, s);
        if (spec) {
          const positions = mesh.getVerticesData(VertexBuffer.PositionKind) ?? [];
          const uvs = mesh.getVerticesData(VertexBuffer.UVKind) ?? [];
          const isBox = type[g] === GEOM_BOX;
          let map = isBox ? PLANAR_MAP : detectSurfaceMap(positions, uvs);
          if (map.vMin < 0 || map.vMax > 1) {
            // Nella capsula Babylon v è una lunghezza d'arco e può uscire da [0, 1] (es. -0,52…0,94):
            // si riporta v in [0, 1] sulla mesh, così la texture copre tutta la superficie.
            const span = map.vMax - map.vMin;
            for (let i = 1; i < uvs.length; i += 2) uvs[i] = (uvs[i] - map.vMin) / span;
            mesh.setVerticesData(VertexBuffer.UVKind, uvs);
            map = { ...map, vMin: 0, vMax: 1 };
          }
          const quat = (m.geom_quat as Float64Array).subarray(g * 4, g * 4 + 4);
          if (!isBox) {
            const pos = (m.geom_pos as Float64Array).subarray(g * 3, g * 3 + 3);
            spec.shader = inBodyFrame(spec.shader, quat, pos, type[g] === GEOM_CAPSULE);
          }
          // Sinistra e destra hanno stessa forma e stesso frame: texture condivisa.
          // I palloni a terra condividono la texture del pallone attivo.
          const key = `${name.replace(/_(sx|dx)$/, '').replace(/_a_terra_\d+$/, '')}|${Array.from(quat, (q) => q.toFixed(3)).join(',')}`;
          const tex = this.texturesFor(key, spec, map, false);
          mat.diffuseTexture = tex.albedo;
          mat.bumpTexture = tex.normal;
          if (spec.specular !== undefined) mat.specularColor = new Color3(spec.specular, spec.specular, spec.specular);
          // Maglia (tronco e spalle) tinta con il colore dell'uomo: gli uomini si distinguono a colpo d'occhio.
          if (athlete > 0 && (name === 'g_tronco' || name === 'g_cingolo')) {
            const id = Number(/^u(\d+)_/.exec(fullName)?.[1] ?? 1);
            const c = Color3.FromHexString(playerColor(id));
            mat.diffuseColor = c;
            // La texture della maglia è scura: una componente emissiva rende il colore leggibile anche in ombra.
            mat.emissiveColor = c.scale(0.45);
          }
        } else {
          mat.diffuseColor = new Color3(0.6, 0.6, 0.65);
        }
        shadows.addShadowCaster(mesh);
        if (!isBall) this.bodyMaterials.push(mat);
      }
      mesh.material = mat;
      this.geomMeshes.push({ id: g, mesh });
      if (groundBall) {
        // Visibile solo quando il corpo del deposito è attivo (palla persa ancora nel mondo).
        this.groundBallMeshes.push({ body: (m.geom_bodyid as Int32Array)[g], mesh });
        mesh.setEnabled(false);
      }
    }
  }

  /** Righe del campo da pallavolo dipinte sul parquet (solo decorative): fondo, laterali, attacco. */
  private addCourtLines(): void {
    const mat = this.flatMaterial('righe', new Color3(0.97, 0.97, 0.95));
    mat.disableLighting = false;
    mat.emissiveColor = new Color3(0.55, 0.55, 0.53);
    mat.diffuseColor = new Color3(0.5, 0.5, 0.5);
    const line = (name: string, x0: number, y0: number, x1: number, y1: number) => {
      const len = Math.hypot(x1 - x0, y1 - y0);
      const box = CreateBox(name, { width: len, height: 0.05, depth: 0.002 }, this.scene);
      box.position.set((x0 + x1) / 2, (y0 + y1) / 2, 0.001);
      box.rotation.z = Math.atan2(y1 - y0, x1 - x0);
      box.bakeCurrentTransformIntoVertices();
      return box;
    };
    // Le quattro righe, statiche e con lo stesso materiale, sono una sola mesh: 1 draw call invece di 4.
    const lines = Mesh.MergeMeshes(
      [
        line('linea_fondo', -1.2, -4.5, -1.2, 4.5),
        line('linea_laterale_sx', -1.2, 4.5, 6, 4.5),
        line('linea_laterale_dx', -1.2, -4.5, 6, -4.5),
        line('linea_attacco', 4.8, -4.5, 4.8, 4.5),
      ],
      true,
      true,
    )!;
    lines.name = 'linee_campo';
    lines.parent = this.root;
    lines.material = mat;
    lines.isPickable = false;
    lines.receiveShadows = true;
    lines.freezeWorldMatrix();
  }

  private addReferences(refs: SceneReferences): void {
    // Le guide sono costruite attorno all'origine del nodo `guides`, che a ogni frame si porta sul punto
    // ideale di ricezione corrente (segue posizione e yaw del corpo): nessuna posizione assunta fissa.
    this.guides = new TransformNode('guide_ricezione', this.scene);
    this.guides.parent = this.root;
    this.guides.position.set(refs.axis.x, refs.axis.y, 0);
    const x = 0;
    const y = 0;
    const top = refs.nominalTargetZ + refs.targetMaxDeviation + 0.6;
    const axis = CreateDashedLines(
      'asse_palleggio',
      { points: [new Vector3(x, y, 0), new Vector3(x, y, top)], dashSize: 3, gapSize: 2, dashNb: Math.round(top / 0.14) },
      this.scene,
    );
    axis.color = new Color3(0.29, 0.31, 0.34);
    axis.parent = this.guides;
    // Gli anelli sono uniti in due mesh (fissi e mobili) con colore e trasparenza per vertice:
    // stesso aspetto di un anello per mesh, 2 draw call invece di 7.
    const ring = (z: number, r: number, color: number, alpha = 0.9) => {
      const mesh = axisYtoZ(CreateTorus(`anello_${z.toFixed(2)}_${r}`, { diameter: 2 * r + 0.025, thickness: 0.025, tessellation: 48 }, this.scene));
      mesh.scaling.z = 0.08;
      mesh.position.set(x, y, z);
      mesh.bakeCurrentTransformIntoVertices();
      const c = Color3.FromHexString(`#${color.toString(16).padStart(6, '0')}`);
      const n = mesh.getTotalVertices();
      const rgba = new Float32Array(n * 4);
      for (let i = 0; i < rgba.length; i += 4) rgba.set([c.r, c.g, c.b, alpha], i);
      mesh.setVerticesData(VertexBuffer.ColorKind, rgba);
      return mesh;
    };
    // Materiale piatto bianco: il colore finale è quello del vertice (emissivo × colore vertice).
    const ringMat = this.flatMaterial('anelli', Color3.White());
    const ringMesh = (name: string, parts: Mesh[]) => {
      const mesh = Mesh.MergeMeshes(parts, true, true)!;
      mesh.name = name;
      mesh.material = ringMat;
      mesh.hasVertexAlpha = true;
      mesh.parent = this.guides;
      mesh.isPickable = false;
      return mesh;
    };
    ringMesh('anelli_fissi', [
      ring(refs.nominalTargetZ, 0.36, 0x868e96, 0.7), // target nominale (zTesta + 2H)
      ring(refs.nominalTargetZ - refs.targetMaxDeviation, 0.2, 0xadb5bd, 0.6), // estremi della gaussiana (±3σ)
      ring(refs.nominalTargetZ + refs.targetMaxDeviation, 0.2, 0xadb5bd, 0.6),
      ring(refs.headReferenceZ, 0.18, 0x5f3dc4), // riferimento testa
    ]);
    // Target del rilancio corrente e tolleranza ±0,25 m, in coordinate relative alla quota target.
    this.targetRings = ringMesh('anelli_target', [ring(0, 0.3, 0xc92a2a), ring(-0.25, 0.22, 0xffa8a8), ring(0.25, 0.22, 0xffa8a8)]);
    this.targetRings.position.z = refs.nominalTargetZ;

    // Marcatori del moto (piatti, sul pavimento): verde = raggiungibile, arancio = irraggiungibile.
    this.markerMats = {
      ok: this.flatMaterial('marcatore_ok', new Color3(0.18, 0.55, 0.25)),
      warn: this.flatMaterial('marcatore_avviso', new Color3(0.85, 0.42, 0.05)),
    };
    // Punto previsto di arrivo del pallone alla quota di presa (proiettato a terra): anello.
    this.catchMarker = axisYtoZ(CreateTorus('punto_previsto', { diameter: 0.32, thickness: 0.035, tessellation: 32 }, this.scene));
    this.catchMarker.scaling.z = 0.05;
    this.catchMarker.parent = this.root;
    this.catchMarker.isPickable = false;
    // Bersaglio del bacino: croce piatta.
    const bar = (rot: number) => {
      const b = CreateBox('croce', { width: 0.26, height: 0.035, depth: 0.004 }, this.scene);
      b.rotation.z = rot;
      b.bakeCurrentTransformIntoVertices();
      return b;
    };
    this.targetMarker = Mesh.MergeMeshes([bar(Math.PI / 4), bar(-Math.PI / 4)], true, true)!;
    this.targetMarker.name = 'bersaglio_bacino';
    this.targetMarker.parent = this.root;
    this.targetMarker.isPickable = false;
    // Orientamento del corpo (yaw): freccia piatta davanti al bacino, lungo l'asse +x del corpo.
    const shaft = CreateBox('freccia_asta', { width: 0.34, height: 0.04, depth: 0.004 }, this.scene);
    shaft.position.x = 0.17;
    shaft.bakeCurrentTransformIntoVertices();
    const head = CreateCylinder('freccia_punta', { diameterTop: 0, diameterBottom: 0.13, height: 0.12, tessellation: 3 }, this.scene);
    head.rotation.z = -Math.PI / 2;
    head.position.x = 0.4;
    head.scaling.z = 0.05;
    head.bakeCurrentTransformIntoVertices();
    this.headingArrow = Mesh.MergeMeshes([shaft, head], true, true)!;
    this.headingArrow.name = 'orientamento_corpo';
    this.headingArrow.material = this.flatMaterial('freccia', new Color3(0.11, 0.24, 0.35));
    this.headingArrow.parent = this.root;
    this.headingArrow.isPickable = false;
  }

  /**
   * Aggiorna guide e marcatori del moto: asse e anelli sul punto ideale corrente, punto previsto di
   * ricezione e bersaglio del bacino (se l'atleta sta inseguendo il pallone), freccia dell'orientamento.
   */
  setMotion(m: MotionOverlay): void {
    // Anche gli anelli del target corrente sono figli di `guides`: seguono il punto ideale.
    this.guides.position.set(m.idealPoint.x, m.idealPoint.y, 0);
    this.headingArrow.position.set(m.body.x, m.body.y, 0.006);
    this.headingArrow.rotationQuaternion = null;
    this.headingArrow.rotation.set(0, 0, m.body.yaw);
    const mat = m.unreachable ? this.markerMats.warn : this.markerMats.ok;
    this.catchMarker.setEnabled(!!m.catchPoint);
    this.targetMarker.setEnabled(!!m.bodyTarget);
    if (m.catchPoint) {
      this.catchMarker.position.set(m.catchPoint.x, m.catchPoint.y, 0.004);
      this.catchMarker.material = mat;
    }
    if (m.bodyTarget) {
      this.targetMarker.position.set(m.bodyTarget.x, m.bodyTarget.y, 0.005);
      this.targetMarker.material = mat;
    }
    if (this.followAthlete) {
      // Il punto osservato segue il bacino con un filtro del primo ordine; la camera trasla con esso.
      const k = 0.08;
      const nx = this.cameraAnchor.x + (m.body.x - this.cameraAnchor.x) * k;
      const ny = this.cameraAnchor.y + (m.body.y - this.cameraAnchor.y) * k;
      const delta = this.toWorld({ x: nx - this.cameraAnchor.x, y: ny - this.cameraAnchor.y, z: 0 });
      this.cameraAnchor = { x: nx, y: ny };
      // `target` è il vettore interno della camera orbitale: spostarlo sul posto trasla la vista
      // mantenendo angoli e distanza (la posizione è ricalcolata da alpha, beta e raggio).
      if (delta.lengthSquared() > 1e-12) this.camera.target.addInPlace(delta);
    }
  }

  /** Marcatori per uomo (creati alla prima richiesta, riusati; nascosti se l'uomo non c'è più). */
  private readonly playerMarks: { ring: Mesh; select: Mesh; arrow: Mesh; slot: Mesh }[] = [];
  private roleMats: Record<'holder' | 'interceptor' | 'destination' | 'idle' | 'select' | 'slot', StandardMaterial> | null = null;

  private playerMark(i: number) {
    if (!this.roleMats) {
      this.roleMats = {
        holder: this.flatMaterial('ruolo_palla', new Color3(0.55, 0.2, 0.75)),
        interceptor: this.flatMaterial('ruolo_ricevitore', new Color3(0.18, 0.55, 0.25)),
        destination: this.flatMaterial('ruolo_destinatario', new Color3(0.9, 0.55, 0.05)),
        idle: this.flatMaterial('ruolo_altro', new Color3(0.45, 0.48, 0.52)),
        select: this.flatMaterial('selezionato', new Color3(0.08, 0.2, 0.55)),
        slot: this.flatMaterial('posto_formazione', new Color3(0.36, 0.38, 0.42), 0.8),
      };
    }
    while (this.playerMarks.length <= i) {
      const k = this.playerMarks.length;
      const torus = (name: string, d: number, th: number, mat: StandardMaterial) => {
        const t = axisYtoZ(CreateTorus(name, { diameter: d, thickness: th, tessellation: 40 }, this.scene));
        t.scaling.z = 0.05;
        t.parent = this.root;
        t.isPickable = false;
        t.material = mat;
        return t;
      };
      const arrow = this.headingArrow.clone(`orientamento_${k + 1}`, this.root)!;
      const slot = this.targetMarker.clone(`posto_${k + 1}`, this.root)!;
      slot.material = this.roleMats.slot;
      slot.scaling.set(0.8, 0.8, 1);
      this.playerMarks.push({
        ring: torus(`ruolo_${k + 1}`, 0.78, 0.05, this.roleMats.idle),
        select: torus(`selezione_${k + 1}`, 0.98, 0.035, this.roleMats.select),
        arrow,
        slot,
      });
    }
    return this.playerMarks[i];
  }

  /**
   * Squadra: per ogni uomo anello a terra colorato per ruolo (viola = palla in mano, verde = ricevitore,
   * arancio = destinatario del rilancio, grigio = in formazione), anello blu esterno sull'uomo
   * selezionato, freccia dell'orientamento e croce sul posto in formazione. Con un solo uomo non si
   * disegna nulla in più (scena della modalità singola).
   */
  setTeam(players: readonly PlayerOverlay[]): void {
    const team = players.length > 1;
    this.headingArrow.setEnabled(!team);
    const n = team ? players.length : 0;
    for (let i = 0; i < Math.max(n, this.playerMarks.length); i++) {
      if (i >= n) {
        const mk = this.playerMarks[i];
        for (const mesh of [mk.ring, mk.select, mk.arrow, mk.slot]) mesh.setEnabled(false);
        continue;
      }
      const p = players[i];
      const mk = this.playerMark(i);
      const mats = this.roleMats!;
      mk.ring.material = p.holder ? mats.holder : p.interceptor ? mats.interceptor : p.destination ? mats.destination : mats.idle;
      mk.ring.position.set(p.body.x, p.body.y, 0.004);
      mk.ring.setEnabled(true);
      mk.select.position.set(p.body.x, p.body.y, 0.005);
      mk.select.setEnabled(p.selected);
      mk.arrow.position.set(p.body.x, p.body.y, 0.006);
      mk.arrow.rotationQuaternion = null;
      mk.arrow.rotation.set(0, 0, p.body.yaw);
      mk.arrow.setEnabled(true);
      mk.slot.position.set(p.slot.x, p.slot.y, 0.003);
      mk.slot.setEnabled(true);
    }
  }

  /** Inquadra la formazione di raggio `radius` (centro del cerchio, apici visibili). */
  frameFormation(radius: number): void {
    const k = Math.max(1, (radius + 4) / 4);
    this.setCameraView({ x: 9.0 * k, y: -7.2 * k, z: 3.9 + 1.5 * (k - 1) }, { x: 0, y: 0, z: 3.15 - 0.5 * (k - 1) });
    // La camera che segue l'uomo selezionato riparte dal centro del cerchio verso di lui.
    this.cameraAnchor = { x: 0, y: 0 };
  }

  /** Riporta la camera sull'atleta nell'origine (dopo un reset). */
  resetFollow(): void {
    this.cameraAnchor = { x: 0, y: 0 };
  }

  /** Coppie (genitore, figlio) di corpi per i segmenti dello scheletro (escluso il pallone). */
  private bonePairs(): [number, number][] {
    const m = this.engine.model;
    const parent = m.body_parentid as Int32Array;
    const pairs: [number, number][] = [];
    for (let b = 1; b < m.nbody; b++) {
      if (parent[b] === 0 || b === this.engine.ballBodyId) continue;
      pairs.push([parent[b], b]);
    }
    return pairs;
  }

  /** Crea o aggiorna (instance) il LineSystem dello scheletro con le posizioni correnti dei corpi. */
  private makeBoneLines(instance: LinesMesh | null): LinesMesh {
    const pos = this.engine.dv.f64('xpos');
    const p = (b: number) => new Vector3(pos[b * 3], pos[b * 3 + 1], pos[b * 3 + 2]);
    const lines = this.bonePairs().map(([a, b]) => [p(a), p(b)]);
    const mesh = CreateLineSystem('scheletro', { lines, updatable: true, instance: instance ?? undefined }, this.scene);
    if (!instance) {
      mesh.color = new Color3(0.11, 0.24, 0.35);
      mesh.parent = this.root;
      mesh.renderingGroupId = 1;
    }
    return mesh;
  }

  /** Sposta gli anelli del target sulla quota estratta per il rilancio corrente. */
  setTarget(z: number): void {
    this.targetRings.position.z = z;
  }

  setSkeletonVisible(on: boolean): void {
    this.invalidate();
    this.skeletonVisible = on;
    this.boneLines.setEnabled(on);
    for (const j of this.jointMarkers) j.mesh.setEnabled(on);
    for (const mat of this.bodyMaterials) mat.alpha = on ? 0.35 : 1;
  }

  get isSkeletonVisible(): boolean {
    return this.skeletonVisible;
  }

  /** Posiziona la camera (posizione e punto osservato in coordinate MuJoCo). */
  setCameraView(position: MjPoint, target: MjPoint): void {
    this.camera.setTarget(this.toWorld(target));
    this.camera.setPosition(this.toWorld(position));
  }

  /** Posizione e punto osservato correnti della camera, in coordinate MuJoCo. */
  cameraView(): { position: MjPoint; target: MjPoint } {
    const w = (v: Vector3): MjPoint => ({ x: v.x, y: -v.z, z: v.y });
    return { position: w(this.camera.position), target: w(this.camera.target) };
  }

  /** La scena è cambiata: il prossimo `renderIfNeeded` disegna. */
  invalidate(): void {
    this.dirty = true;
  }

  private dirty = true;
  /** Camera dell'ultimo fotogramma disegnato: angoli, distanza e punto osservato. */
  private readonly drawnCamera = [NaN, NaN, NaN, NaN, NaN, NaN];

  /** La camera si è spostata in modo visibile (oltre 0,1 mm o 0,1 mrad) dall'ultimo fotogramma. */
  private cameraMoved(): boolean {
    const c = this.camera;
    const now = [c.alpha, c.beta, c.radius, c.target.x, c.target.y, c.target.z];
    return now.some((v, i) => !(Math.abs(v - this.drawnCamera[i]) < 1e-4));
  }

  /**
   * Disegna solo se serve: con la simulazione ferma e la camera immobile l'immagine sul canvas resta valida
   * e la GPU non lavora. Restituisce true se ha disegnato.
   */
  renderIfNeeded(): boolean {
    if (!this.dirty) {
      // La camera legge puntatore, rotella e tastiera (e la loro inerzia) solo quando viene aggiornata.
      this.camera.update();
      if (!this.cameraMoved()) return false;
    }
    this.dirty = false;
    this.render();
    // Si continua finché la camera si muove o shader e texture non sono pronti (compilazione asincrona).
    if (this.cameraMoved() || !this.scene.isReady()) this.dirty = true;
    const c = this.camera;
    [c.alpha, c.beta, c.radius, c.target.x, c.target.y, c.target.z].forEach((v, i) => (this.drawnCamera[i] = v));
    return true;
  }

  /** Copia le pose dal solver (unica fonte autorevole) e disegna un frame. */
  render(): void {
    // Viste in cache sulla memoria del solver (nessuna nuova vista embind a ogni frame).
    const dv = this.engine.dv;
    const xpos = dv.f64('geom_xpos');
    const xmat = dv.f64('geom_xmat');
    for (const { id, mesh } of this.geomMeshes) {
      mesh.position.set(xpos[id * 3], xpos[id * 3 + 1], xpos[id * 3 + 2]);
      quatFromMat(xmat.subarray(id * 9, id * 9 + 9), mesh.rotationQuaternion!);
    }
    for (const { body, mesh } of this.groundBallMeshes) {
      const on = this.engine.isGroundBallActive(body);
      if (mesh.isEnabled() !== on) mesh.setEnabled(on);
    }
    const ball = this.engine.ballPosition();
    this.ballMarker.position.set(ball.x, ball.y, 0.003);
    if (this.skeletonVisible) {
      const anchor = dv.f64('xanchor');
      for (const { joint: j, mesh } of this.jointMarkers) mesh.position.set(anchor[j * 3], anchor[j * 3 + 1], anchor[j * 3 + 2]);
      this.boneLines = this.makeBoneLines(this.boneLines);
    }
    this.scene.render();
  }

  private resize(): void {
    const ratio = pixelRatio(window.devicePixelRatio, this.canvas.clientWidth, this.canvas.clientHeight);
    this.gl.setHardwareScalingLevel(1 / ratio); // ridimensiona anche il canvas, che si svuota
    this.invalidate();
  }

  dispose(): void {
    this.resizeObserver.disconnect();
    this.camera.detachControl();
    this.scene.dispose(); // mesh, materiali, texture, luci e generatore di ombre
    this.gl.dispose();
    this.canvas.remove();
  }
}
