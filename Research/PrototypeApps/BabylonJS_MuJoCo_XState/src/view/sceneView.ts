import { Engine } from '@babylonjs/core/Engines/engine';
import { Scene } from '@babylonjs/core/scene';
import { ArcRotateCamera } from '@babylonjs/core/Cameras/arcRotateCamera';
import { HemisphericLight } from '@babylonjs/core/Lights/hemisphericLight';
import { DirectionalLight } from '@babylonjs/core/Lights/directionalLight';
import { ShadowGenerator } from '@babylonjs/core/Lights/Shadows/shadowGenerator';
import '@babylonjs/core/Lights/Shadows/shadowGeneratorSceneComponent';
import { StandardMaterial } from '@babylonjs/core/Materials/standardMaterial';
import { Material } from '@babylonjs/core/Materials/material';
import { ImageProcessingConfiguration } from '@babylonjs/core/Materials/imageProcessingConfiguration';
import { RawTexture } from '@babylonjs/core/Materials/Textures/rawTexture';
import { Texture } from '@babylonjs/core/Materials/Textures/texture';
import { Color3, Color4 } from '@babylonjs/core/Maths/math.color';
import { Quaternion, Vector3 } from '@babylonjs/core/Maths/math.vector';
import { TransformNode } from '@babylonjs/core/Meshes/transformNode';
import { Mesh } from '@babylonjs/core/Meshes/mesh';
import type { InstancedMesh } from '@babylonjs/core/Meshes/instancedMesh';
import '@babylonjs/core/Meshes/instancedMesh';
import { VertexBuffer } from '@babylonjs/core/Buffers/buffer';
import type { LinesMesh } from '@babylonjs/core/Meshes/linesMesh';
import { CreateBox } from '@babylonjs/core/Meshes/Builders/boxBuilder';
import { CreateCylinder } from '@babylonjs/core/Meshes/Builders/cylinderBuilder';
import { CreateGround } from '@babylonjs/core/Meshes/Builders/groundBuilder';
import { CreateDisc } from '@babylonjs/core/Meshes/Builders/discBuilder';
import { CreateDashedLines, CreateLineSystem } from '@babylonjs/core/Meshes/Builders/linesBuilder';
import { CreateSphere } from '@babylonjs/core/Meshes/Builders/sphereBuilder';
import { CreateTorus } from '@babylonjs/core/Meshes/Builders/torusBuilder';
import { SceneInstrumentation } from '@babylonjs/core/Instrumentation/sceneInstrumentation';
import { EngineInstrumentation } from '@babylonjs/core/Instrumentation/engineInstrumentation';
import '@babylonjs/core/Engines/AbstractEngine/abstractEngine.timeQuery';
import '@babylonjs/core/Engines/Extensions/engine.query';
import type { PhysicsEngine } from '../physics/engine';
import { AthleteMesh } from './athleteMesh';
import { CourtView } from './courtView';
import type { ElasticNet } from '../sim/net';
import { playerColor } from './playerColors';
import { DEFAULT_GRAPHICS, type GraphicsKey, type GraphicsSettings } from './graphicsSettings';
import { PostEffects } from './postEffects';
import { QUALITY_LEVELS, needsAntialias, pixelRatio } from './renderPolicy';
import {
  PLANAR_MAP,
  bake,
  bakeNormals,
  detectSurfaceMap,
  floorRelief,
  floorShader,
  volleyballRelief,
  volleyballShader,
  type SurfaceMap,
} from './textures';

// Convenzione assi: la scena Babylon è destrorsa (useRightHandedSystem) e Y-up; tutte le mesh
// dei geom stanno sotto un nodo radice ruotato di -90° attorno a X, che porta lo Z-up di MuJoCo
// nello Y-up di Babylon: (x, y, z)_MuJoCo → (x, z, -y)_Babylon. È una rotazione propria, quindi
// la destrorsità resta la stessa. Dentro la radice posizioni e rotazioni sono copiate dal solver
// senza conversioni.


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

/** Colori dei marcatori a terra della squadra. */
const ROLE_COLORS = {
  holder: new Color4(0.55, 0.2, 0.75, 1),
  interceptor: new Color4(0.18, 0.55, 0.25, 1),
  destination: new Color4(0.9, 0.55, 0.05, 1),
  idle: new Color4(0.45, 0.48, 0.52, 1),
  select: new Color4(0.08, 0.2, 0.55, 1),
  slot: new Color4(0.36, 0.38, 0.42, 1),
  arrow: new Color4(0.11, 0.24, 0.35, 1),
};

/** Lato del pavimento disegnato [m] (parquet: una ripetizione della texture ogni 2 m). */
const FLOOR_SIZE = 80;

/** Distanza del sole dal centro della scena [m]. */
const SUN_DISTANCE = 10.3;

const SAMPLING = {
  nearest: Texture.NEAREST_SAMPLINGMODE,
  bilinear: Texture.BILINEAR_SAMPLINGMODE,
  trilinear: Texture.TRILINEAR_SAMPLINGMODE,
} satisfies Record<GraphicsSettings['textureFilter'], number>;

const TONE_MAPPING = {
  standard: ImageProcessingConfiguration.TONEMAPPING_STANDARD,
  aces: ImageProcessingConfiguration.TONEMAPPING_ACES,
  neutral: ImageProcessingConfiguration.TONEMAPPING_KHR_PBR_NEUTRAL,
};

/** Carico dell'ultimo fotogramma, per valutare l'effetto delle impostazioni. */
export interface RenderStats {
  width: number;
  height: number;
  drawCalls: number;
  triangles: number;
  /** JavaScript per preparare un fotogramma, media dell'ultimo secondo circa [ms]. */
  cpuMs: number;
  /** Lavoro della GPU per fotogramma [ms]; null se la misura è spenta o non disponibile. */
  gpuMs: number | null;
  gpuTimerSupported: boolean;
}

/** Errore lanciato quando WebGL non è disponibile: l'interfaccia lo mostra come stato leggibile. */
export class WebGLUnavailableError extends Error {}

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
  private readonly sun: DirectionalLight;
  private readonly sky: HemisphericLight;
  private readonly effects: PostEffects;
  private readonly drawStats: SceneInstrumentation;
  private gpuStats: EngineInstrumentation | null = null;
  private cpuMs = 0;
  /** Antialiasing 4× del canvas: si decide alla creazione del contesto WebGL. */
  readonly multisampled: boolean;
  /** Oggetti che proiettano ombra in questo momento. */
  private readonly casters = new Set<Mesh>();
  private floor!: Mesh;
  private floorMaterial!: StandardMaterial;
  private courtLines!: Mesh;
  /** Campo di gara con rete: presente solo nella partita. */
  private court: CourtView | null = null;
  private kit: (id: number) => { color: string; number: number } = (id) => ({ color: playerColor(id), number: id });
  private readonly athletes: AthleteMesh[] = [];
  /** Palloni (attivo e a terra): posa copiata dal geom corrispondente. */
  private readonly ballMeshes: { id: number; mesh: Mesh }[] = [];
  private readonly ballMaterial: StandardMaterial;
  /** Texture di pavimento e pallone per tipo; le normal map si cuociono solo se si attiva il rilievo. */
  private readonly surfaces: Partial<Record<'floor' | 'floorRelief' | 'ball' | 'ballRelief', RawTexture>> = {};
  private ballMap: SurfaceMap | null = null;
  /** Macchie scure sotto gli uomini: sostituiscono le ombre quando la qualità è ridotta. */
  private readonly blobs: Mesh[] = [];
  private qualityLevel = 0;
  /** Mesh dei palloni a terra (deposito), mostrate solo se il corpo è attivo. */
  private readonly groundBallMeshes: { body: number; mesh: Mesh }[] = [];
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
  private fixedGuides: (Mesh | LinesMesh)[] = [];
  /** Marcatori a terra: punto previsto di ricezione, bersaglio del bacino, orientamento del corpo. */
  private catchMarker!: Mesh;
  private targetMarker!: Mesh;
  private headingArrow!: Mesh;
  private markerMats!: { ok: StandardMaterial; warn: StandardMaterial };
  /** La camera segue l'atleta nel piano (spostando il punto osservato, senza cambiare l'inquadratura). */
  followAthlete = true;
  /** Posizione dell'uomo inseguita finora dalla camera. */
  followAnchor: { x: number; y: number } = { x: 0, y: 0 };

  constructor(
    host: HTMLElement,
    engine: PhysicsEngine,
    refs: SceneReferences,
    private graphics: GraphicsSettings = DEFAULT_GRAPHICS,
  ) {
    this.engine = engine;
    this.multisampled = SceneView.wantsMultisampling(graphics);
    this.canvas = document.createElement('canvas');
    this.canvas.setAttribute('aria-label', 'Scena 3D: uomini in cerchio che corrono, palleggiano e si passano il pallone');
    this.canvas.setAttribute('role', 'img');
    this.canvas.style.width = '100%';
    this.canvas.style.height = '100%';
    this.canvas.style.display = 'block';
    this.canvas.style.touchAction = 'none';
    host.appendChild(this.canvas);
    try {
      this.gl = new Engine(this.canvas, this.multisampled, { powerPreference: 'high-performance', loseContextOnDispose: true }, true);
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
    this.scene.ambientColor = new Color3(0.25, 0.25, 0.27);
    // Nella scena non si seleziona nulla: niente ricerca della mesh sotto il puntatore.
    this.scene.skipPointerMovePicking = this.scene.skipPointerDownPicking = this.scene.skipPointerUpPicking = true;
    this.root = new TransformNode('mujoco', this.scene);
    this.root.rotation.x = -Math.PI / 2;

    // Camera orbitale: inquadratura iniziale con corpo e apici (5,4 ± 1 m) visibili insieme.
    this.camera = new ArcRotateCamera('camera', 0, 0, 10, Vector3.Zero(), this.scene);
    this.camera.minZ = 0.05;
    this.camera.wheelDeltaPercentage = 0.02;
    this.camera.lowerRadiusLimit = 1;
    this.camera.upperRadiusLimit = 40;
    this.camera.inertia = 0.85;
    this.setCameraView({ x: 9.0, y: -7.2, z: 3.9 }, { x: 0, y: 0, z: 3.15 });
    this.camera.attachControl(this.canvas, true);

    this.sky = new HemisphericLight('cielo', new Vector3(0, 1, 0), this.scene);
    this.sun = new DirectionalLight('sole', new Vector3(0, -1, 0), this.scene);
    this.shadows = new ShadowGenerator(graphics.shadowMapSize, this.sun);
    this.effects = new PostEffects(this.scene, this.camera, this.multisampled ? 4 : 1);
    this.drawStats = new SceneInstrumentation(this.scene);
    this.ballMaterial = new StandardMaterial('pallone', this.scene);
    this.jointMat = this.flatMaterial('giunto', new Color3(0.85, 0.28, 0.06));

    this.buildFloor();
    this.buildBodies();
    this.addReferences(refs);
    this.buildSkeleton();

    this.ballMarker = axisYtoZ(CreateTorus('ombra_pallone', { diameter: 0.29, thickness: 0.03, tessellation: 32 }, this.scene));
    this.ballMarker.scaling.z = 0.05;
    this.ballMarker.material = this.flatMaterial('ombra_pallone', new Color3(0.04, 0.45, 0.52));
    this.ballMarker.parent = this.root;

    this.resizeObserver = new ResizeObserver(() => this.resize());
    this.resizeObserver.observe(host);
    this.applyAll(null);
    this.resize();
  }

  /** L'antialiasing 4× va chiesto al contesto WebGL: se cambia, la vista va ricreata. */
  static wantsMultisampling({ antialias }: GraphicsSettings): boolean {
    return antialias === 'msaa' || (antialias === 'auto' && needsAntialias(window.devicePixelRatio));
  }

  /** Applica nuove impostazioni alla scena in funzione; si ricostruisce solo ciò che è cambiato. */
  applyGraphics(next: GraphicsSettings): void {
    const previous = this.graphics;
    this.graphics = next;
    this.applyAll(previous);
    this.resize();
  }

  /** `previous` = impostazioni già applicate, null alla creazione. */
  private applyAll(previous: GraphicsSettings | null): void {
    const g = this.graphics;
    const changed = (...keys: GraphicsKey[]) => !previous || keys.some((k) => previous[k] !== g[k]);
    // Forme e texture: ricostruite solo su richiesta.
    if (previous && changed('playerDetail', 'ballDetail', 'playerTextureScale')) this.rebuildBodies();
    if (previous && changed('floorTextureScale')) this.dropSurfaces('floor', 'floorRelief');
    if (previous && changed('ballTextureScale')) this.dropSurfaces('ball', 'ballRelief');
    this.applyMaterials();
    if (changed('sun', 'sunIntensity', 'sunColor', 'sunAzimuth', 'sunElevation', 'sky', 'skyIntensity', 'skyColor', 'groundColor', 'specular')) this.applyLights();
    this.applyShadows();
    this.scene.forceWireframe = g.wireframe;

    this.scene.clearColor = Color4.FromHexString(`${g.background}ff`);
    this.scene.fogMode = g.fog ? Scene.FOGMODE_EXP2 : Scene.FOGMODE_NONE;
    this.scene.fogDensity = g.fogDensity;
    this.scene.fogColor = Color3.FromHexString(g.fogColor);
    const image = this.scene.imageProcessingConfiguration;
    image.exposure = g.exposure;
    image.contrast = g.contrast;
    image.toneMappingEnabled = g.toneMapping !== 'none';
    if (g.toneMapping !== 'none') image.toneMappingType = TONE_MAPPING[g.toneMapping];
    this.effects.apply(g);

    this.camera.fov = (g.cameraFov * Math.PI) / 180;
    this.camera.maxZ = g.viewDistance;
    this.floor.setEnabled(g.showFloor);
    this.applyCourtVisibility();
    this.ballMarker.setEnabled(g.showBallMarker);
    for (const a of this.athletes) a.mesh.setEnabled(g.showPlayers);

    if (g.gpuTimer && !this.gpuStats) {
      this.gpuStats = new EngineInstrumentation(this.gl);
      this.gpuStats.captureGPUFrameTime = true;
    } else if (!g.gpuTimer && this.gpuStats) {
      this.gpuStats.dispose();
      this.gpuStats = null;
    }
    this.invalidate();
  }

  private applyLights(): void {
    const g = this.graphics;
    this.sky.setEnabled(g.sky);
    this.sky.intensity = g.skyIntensity;
    this.sky.diffuse = Color3.FromHexString(g.skyColor);
    this.sky.groundColor = Color3.FromHexString(g.groundColor);
    const az = (g.sunAzimuth * Math.PI) / 180;
    const el = (g.sunElevation * Math.PI) / 180;
    const position = this.toWorld({ x: Math.cos(el) * Math.cos(az), y: Math.cos(el) * Math.sin(az), z: Math.sin(el) });
    this.sun.setEnabled(g.sun);
    this.sun.intensity = g.sunIntensity;
    this.sun.diffuse = Color3.FromHexString(g.sunColor);
    this.sun.direction = position.negate();
    this.sun.position = position.scale(SUN_DISTANCE);
    // Con luce speculare nera gli shader saltano il calcolo dei riflessi in ogni pixel.
    this.sky.specular = this.sun.specular = g.specular ? Color3.White() : Color3.Black();
    this.scene.markAllMaterialsAsDirty(Material.LightDirtyFlag);
  }

  private applyShadows(): void {
    const g = this.graphics;
    const s = this.shadows;
    this.scene.shadowsEnabled = this.realShadows;
    if (s.mapSize !== g.shadowMapSize) s.mapSize = g.shadowMapSize;
    const { FILTER_NONE, FILTER_POISSONSAMPLING, FILTER_PCF, FILTER_PCSS, QUALITY_LOW, QUALITY_MEDIUM, QUALITY_HIGH } = ShadowGenerator;
    // Il pavimento riempie quasi tutta la vista e legge la mappa in ogni pixel: 1 lettura (pcfLow), 9 o 25.
    const [filter, quality] = {
      hard: [FILTER_NONE, QUALITY_LOW],
      pcfLow: [FILTER_PCF, QUALITY_LOW],
      pcfMedium: [FILTER_PCF, QUALITY_MEDIUM],
      pcfHigh: [FILTER_PCF, QUALITY_HIGH],
      poisson: [FILTER_POISSONSAMPLING, QUALITY_LOW],
      pcss: [FILTER_PCSS, QUALITY_MEDIUM],
    }[g.shadowFilter];
    s.filter = filter;
    s.filteringQuality = quality;
    s.contactHardeningLightSizeUVRatio = g.shadowSoftness;
    s.setDarkness(1 - g.shadowStrength);
    s.bias = g.shadowBias;
    s.normalBias = g.shadowNormalBias;
    s.getShadowMap()!.refreshRate = g.shadowRefresh;
    for (const a of this.athletes) this.castShadow(a.mesh, g.shadowPlayers && g.showPlayers);
    // I palloni si aggiornano a ogni fotogramma, in `render`.
  }

  /** Ombre calcolate: scelte dall'utente e non sospese dalla riduzione automatica. */
  private get realShadows(): boolean {
    return this.graphics.shadowMode === 'real' && QUALITY_LEVELS[this.qualityLevel].shadows;
  }

  private castShadow(mesh: Mesh, on: boolean): void {
    if (this.casters.has(mesh) === on) return;
    if (on) {
      this.casters.add(mesh);
      this.shadows.addShadowCaster(mesh);
    } else {
      this.casters.delete(mesh);
      this.shadows.removeShadowCaster(mesh);
    }
  }

  private applyMaterials(): void {
    const g = this.graphics;
    const gray = (v: number) => new Color3(v, v, v);
    const floor = this.floorMaterial;
    floor.diffuseTexture = g.floorTexture ? this.floorSurface('floor') : null;
    floor.diffuseColor = g.floorTexture ? Color3.White() : Color3.FromHexString(g.floorColor);
    floor.bumpTexture = g.reliefFloor ? this.floorSurface('floorRelief') : null;
    floor.specularColor = gray(g.specularFloor);
    const ball = this.ballMaterial;
    ball.diffuseTexture = g.ballTexture ? this.ballSurface('ball') : null;
    ball.diffuseColor = g.ballTexture ? Color3.White() : new Color3(0.93, 0.91, 0.84);
    ball.bumpTexture = g.reliefBall ? this.ballSurface('ballRelief') : null;
    ball.specularColor = gray(g.specularBall);
    floor.specularPower = ball.specularPower = g.specularPower;
    for (const a of this.athletes) a.applyGraphics(g);

    const filter = (textures: (Texture | undefined)[], anisotropy: number) => {
      for (const t of textures) {
        if (!t) continue;
        t.updateSamplingMode(SAMPLING[g.textureFilter], true);
        t.anisotropicFilteringLevel = anisotropy;
      }
    };
    const s = this.surfaces;
    for (const t of [s.floorRelief, s.ballRelief]) if (t) t.level = g.reliefStrength;
    filter([s.floor, s.floorRelief], g.anisotropyFloor);
    filter([s.ball, s.ballRelief, ...this.athletes.flatMap((a) => a.textures)], g.anisotropyBodies);
  }

  /** Texture del parquet (una ripetizione ogni 2 m), cotta al primo uso. */
  private floorSurface(kind: 'floor' | 'floorRelief'): RawTexture {
    return (this.surfaces[kind] ??= (() => {
      const n = 1024 * this.graphics.floorTextureScale;
      const image = kind === 'floor' ? bake(n, n, PLANAR_MAP, floorShader) : bakeNormals(n, n, PLANAR_MAP, floorRelief, [2000, 2000]);
      const t = this.surfaceTexture(kind === 'floor' ? 'parquet' : 'parquet_rilievo', image, n, n);
      t.wrapU = t.wrapV = Texture.WRAP_ADDRESSMODE;
      t.uScale = t.vScale = FLOOR_SIZE / 2;
      return t;
    })());
  }

  private ballSurface(kind: 'ball' | 'ballRelief'): RawTexture {
    return (this.surfaces[kind] ??= (() => {
      const [w, h] = [512 * this.graphics.ballTextureScale, 256 * this.graphics.ballTextureScale];
      const map = this.ballMap!;
      const image = kind === 'ball' ? bake(w, h, map, volleyballShader) : bakeNormals(w, h, map, volleyballRelief, [660, 330]);
      return this.surfaceTexture(kind === 'ball' ? 'pallone' : 'pallone_rilievo', image, w, h);
    })());
  }

  private dropSurfaces(...kinds: (keyof SceneView['surfaces'])[]): void {
    for (const k of kinds) {
      this.surfaces[k]?.dispose();
      delete this.surfaces[k];
    }
  }

  /** Carico dell'ultimo fotogramma disegnato. */
  stats(): RenderStats {
    const gpu = this.gpuStats?.gpuFrameTimeCounter;
    return {
      width: this.canvas.width,
      height: this.canvas.height,
      drawCalls: this.drawStats.drawCallsCounter.current,
      triangles: Math.round(this.scene.getActiveIndices() / 3),
      cpuMs: this.cpuMs,
      gpuMs: gpu && gpu.count > 0 ? gpu.lastSecAverage * 1e-6 : null,
      gpuTimerSupported: !!this.gl.getCaps().timerQuery,
    };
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
   * ricostruite dal nuovo modello compilato; pavimento, guide, texture del pallone e camera restano.
   */
  setEngine(engine: PhysicsEngine): void {
    if (engine === this.engine) return;
    this.engine = engine;
    this.rebuildBodies();
    this.applyMaterials();
    this.applyShadows();
    for (const a of this.athletes) a.mesh.setEnabled(this.graphics.showPlayers);
  }

  private rebuildBodies(): void {
    this.invalidate();
    for (const { mesh } of [...this.athletes, ...this.ballMeshes]) this.castShadow(mesh, false);
    for (const a of this.athletes) a.dispose();
    for (const { mesh } of this.ballMeshes) mesh.dispose(); // materiale e texture del pallone restano
    for (const { mesh } of this.jointMarkers) mesh.dispose();
    this.boneLines.dispose();
    this.athletes.length = 0;
    this.ballMeshes.length = 0;
    this.groundBallMeshes.length = 0;
    this.jointMarkers.length = 0;
    this.buildBodies();
    this.buildSkeleton();
    this.setSkeletonVisible(this.skeletonVisible);
  }

  /**
   * Passa alla vista di partita (campo, rete, maglie per squadra, inquadratura laterale) o torna a quella
   * di allenamento. `kit` definisce colore e numero di maglia di ogni uomo.
   */
  setCourt(net: ElasticNet | null, kit?: (id: number) => { color: string; number: number }): void {
    this.court?.dispose();
    this.court = net ? new CourtView(this.scene, this.root, net) : null;
    this.kit = kit ?? ((id) => ({ color: playerColor(id), number: id }));
    this.rebuildBodies();
    this.applyMaterials();
    this.applyShadows();
    for (const a of this.athletes) a.mesh.setEnabled(this.graphics.showPlayers);
    this.applyCourtVisibility();
    if (net) this.frameCourt();
    this.invalidate();
  }

  /** In partita le guide dell'allenamento (asse, anelli, righe parziali) non servono. */
  private applyCourtVisibility(): void {
    const g = this.graphics;
    this.courtLines.setEnabled(g.showCourtLines && !this.court);
    for (const mesh of this.fixedGuides) mesh.setEnabled(g.showGuides && !this.court);
    this.targetRings.setEnabled(g.showTargetRings && !this.court);
  }

  /** Vista di lato dell'intero campo. */
  frameCourt(): void {
    this.followAthlete = false;
    this.setCameraView({ x: 5, y: -19, z: 9.5 }, { x: 0, y: 0, z: 1.4 });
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

  /** Texture opaca cotta da una funzione di superficie. */
  private surfaceTexture(name: string, image: Uint8Array, w: number, h: number): RawTexture {
    const t = RawTexture.CreateRGBATexture(image, w, h, this.scene, true, false, Texture.TRILINEAR_SAMPLINGMODE);
    t.name = name;
    return t;
  }

  /** Parquet: il piano MuJoCo è infinito, si disegna un quadrato di 80 m (i palloni persi rotolano lontano). */
  private buildFloor(): void {
    const floor = axisYtoZ(CreateGround('pavimento', { width: FLOOR_SIZE, height: FLOOR_SIZE, subdivisions: 1 }, this.scene));
    this.floor = floor;
    this.floorMaterial = new StandardMaterial('parquet', this.scene);
    floor.material = this.floorMaterial;
    floor.parent = this.root;
    floor.isPickable = false;
    floor.receiveShadows = true;
    floor.freezeWorldMatrix();
    this.addCourtLines();
  }

  /** Uomini (una mesh ciascuno) e palloni del modello compilato corrente. */
  private buildBodies(): void {
    this.engine.athletes.forEach((a, i) => {
      const id = Number(/^u(\d+)_/.exec(a.prefix)?.[1] ?? 1);
      const athlete = new AthleteMesh(this.scene, this.root, this.engine, i, this.kit(id), this.graphics);
      this.athletes.push(athlete);
    });
    const m = this.engine.model;
    const mj = this.engine.mj;
    const body = m.geom_bodyid as Int32Array;
    for (let g = 0; g < m.ngeom; g++) {
      const ground = this.engine.isGroundBallBody(body[g]);
      if (g !== this.engine.ballGeomId && !ground) continue;
      const name = mj.mj_id2name(m, mj.mjtObj.mjOBJ_GEOM.value, g) ?? `geom${g}`;
      const mesh = axisYtoZ(CreateSphere(name, { diameter: 2 * (m.geom_size as Float64Array)[g * 3], segments: Math.round(12 * this.graphics.ballDetail) }, this.scene));
      mesh.parent = this.root;
      mesh.rotationQuaternion = new Quaternion();
      mesh.isPickable = false;
      this.ballMap ??= detectSurfaceMap(mesh.getVerticesData(VertexBuffer.PositionKind)!, mesh.getVerticesData(VertexBuffer.UVKind)!);
      mesh.material = this.ballMaterial;
      this.ballMeshes.push({ id: g, mesh });
      if (ground) {
        // Visibile solo quando il corpo del deposito è attivo (palla persa ancora nel mondo).
        this.groundBallMeshes.push({ body: body[g], mesh });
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
    this.courtLines = lines;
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
    const fixedRings = ringMesh('anelli_fissi', [
      ring(refs.nominalTargetZ, 0.36, 0x868e96, 0.7), // target nominale (zTesta + 2H)
      ring(refs.nominalTargetZ - refs.targetMaxDeviation, 0.2, 0xadb5bd, 0.6), // estremi della gaussiana (±3σ)
      ring(refs.nominalTargetZ + refs.targetMaxDeviation, 0.2, 0xadb5bd, 0.6),
      ring(refs.headReferenceZ, 0.18, 0x5f3dc4), // riferimento testa
    ]);
    this.fixedGuides = [axis, fixedRings];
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
    const show = this.graphics.showMotionMarkers;
    this.catchMarker.setEnabled(show && !!m.catchPoint);
    this.targetMarker.setEnabled(show && !!m.bodyTarget);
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
      const nx = this.followAnchor.x + (m.body.x - this.followAnchor.x) * k;
      const ny = this.followAnchor.y + (m.body.y - this.followAnchor.y) * k;
      const delta = this.toWorld({ x: nx - this.followAnchor.x, y: ny - this.followAnchor.y, z: 0 });
      this.followAnchor = { x: nx, y: ny };
      // `target` è il vettore interno della camera orbitale: spostarlo sul posto trasla la vista
      // mantenendo angoli e distanza (la posizione è ricalcolata da alpha, beta e raggio).
      if (delta.lengthSquared() > 1e-12) this.camera.target.addInPlace(delta);
    }
  }

  /**
   * Marcatori a terra per uomo. Ogni tipo è UNA mesh con un'istanza per uomo (colore per istanza): quattro
   * draw call in tutto, qualunque sia il numero di uomini.
   */
  private markSources: Record<'ring' | 'select' | 'arrow' | 'slot', Mesh> | null = null;
  private readonly playerMarks: Record<'ring' | 'select' | 'arrow' | 'slot', InstancedMesh>[] = [];

  private playerMark(i: number) {
    if (!this.markSources) {
      const white = this.flatMaterial('marcatori_uomini', Color3.White());
      const source = (mesh: Mesh) => {
        mesh.parent = this.root;
        mesh.isPickable = false;
        mesh.isVisible = false; // si disegnano solo le istanze
        mesh.setEnabled(true);
        mesh.material = white;
        mesh.registerInstancedBuffer('color', 4);
        mesh.instancedBuffers.color = new Color4(1, 1, 1, 1);
        return mesh;
      };
      const torus = (name: string, d: number, th: number) =>
        axisYtoZ(CreateTorus(name, { diameter: d, thickness: th, tessellation: 40 }, this.scene));
      const copy = (mesh: Mesh, name: string) => {
        const c = mesh.clone(name, this.root)!;
        c.makeGeometryUnique();
        return c;
      };
      this.markSources = {
        ring: source(torus('ruolo', 0.78, 0.05)),
        select: source(torus('selezione', 0.98, 0.035)),
        arrow: source(copy(this.headingArrow, 'orientamento')),
        slot: source(copy(this.targetMarker, 'posto')),
      };
    }
    const src = this.markSources;
    while (this.playerMarks.length <= i) {
      const k = this.playerMarks.length + 1;
      const instance = (mesh: Mesh, color: Color4) => {
        const it = mesh.createInstance(`${mesh.name}_${k}`);
        it.parent = this.root;
        it.isPickable = false;
        it.instancedBuffers.color = color;
        return it;
      };
      const mark = {
        ring: instance(src.ring, ROLE_COLORS.idle),
        select: instance(src.select, ROLE_COLORS.select),
        arrow: instance(src.arrow, ROLE_COLORS.arrow),
        slot: instance(src.slot, ROLE_COLORS.slot),
      };
      mark.ring.scaling.z = mark.select.scaling.z = 0.05;
      mark.slot.scaling.set(0.8, 0.8, 1);
      this.playerMarks.push(mark);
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
    this.headingArrow.setEnabled(!team && this.graphics.showMotionMarkers);
    const n = team && this.graphics.showTeamMarkers ? players.length : 0;
    for (let i = 0; i < Math.max(n, this.playerMarks.length); i++) {
      const mk = this.playerMark(i);
      const p = i < n ? players[i] : null;
      mk.ring.setEnabled(!!p);
      mk.arrow.setEnabled(!!p);
      mk.slot.setEnabled(!!p);
      mk.select.setEnabled(!!p?.selected);
      if (!p) continue;
      const role = p.holder ? 'holder' : p.interceptor ? 'interceptor' : p.destination ? 'destination' : 'idle';
      mk.ring.instancedBuffers.color = ROLE_COLORS[role];
      mk.ring.position.set(p.body.x, p.body.y, 0.004);
      mk.select.position.set(p.body.x, p.body.y, 0.005);
      mk.arrow.position.set(p.body.x, p.body.y, 0.006);
      mk.arrow.rotation.set(0, 0, p.body.yaw);
      mk.slot.position.set(p.slot.x, p.slot.y, 0.003);
    }
  }

  /** Inquadra la formazione di raggio `radius` (centro del cerchio, apici visibili). */
  frameFormation(radius: number): void {
    const k = Math.max(1, (radius + 4) / 4);
    this.setCameraView({ x: 9.0 * k, y: -7.2 * k, z: 3.9 + 1.5 * (k - 1) }, { x: 0, y: 0, z: 3.15 - 0.5 * (k - 1) });
    // La camera che segue l'uomo selezionato riparte dal centro del cerchio verso di lui.
    this.followAnchor = { x: 0, y: 0 };
  }

  /** Riporta la camera sull'atleta nell'origine (dopo un reset). */
  resetFollow(): void {
    this.followAnchor = { x: 0, y: 0 };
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
    for (const a of this.athletes) a.setTranslucent(on);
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
  /** Scena ferma e completamente caricata nell'ultimo fotogramma: non serve ridisegnarla. */
  private settled = false;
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
      if (this.settled && !this.cameraMoved()) return false;
      // La scena si è appena fermata: si ridisegna finché shader e texture (compilazione asincrona) sono
      // pronti. Il controllo ispeziona ogni mesh, quindi non si fa a ogni fotogramma della corsa.
      this.settled = this.scene.isReady() && this.effects.isReady();
      // Con le ombre ricalcolate ogni N fotogrammi, l'immagine ferma deve avere quelle della posa finale.
      if (this.graphics.shadowRefresh > 1) this.shadows.getShadowMap()!.resetRefreshCounter();
    } else this.settled = false;
    this.dirty = false;
    this.render();
    const c = this.camera;
    [c.alpha, c.beta, c.radius, c.target.x, c.target.y, c.target.z].forEach((v, i) => (this.drawnCamera[i] = v));
    return true;
  }

  /** Copia le pose dal solver (unica fonte autorevole) e disegna un frame. */
  render(): void {
    const t0 = performance.now();
    const g = this.graphics;
    // Viste in cache sulla memoria del solver (nessuna nuova vista embind a ogni frame).
    const dv = this.engine.dv;
    const xpos = dv.f64('geom_xpos');
    const xmat = dv.f64('geom_xmat');
    for (const a of this.athletes) a.update(xpos, xmat);
    this.court?.update();
    this.updateBlobs();
    for (const { id, mesh } of this.ballMeshes) {
      mesh.position.set(xpos[id * 3], xpos[id * 3 + 1], xpos[id * 3 + 2]);
      quatFromMat(xmat.subarray(id * 9, id * 9 + 9), mesh.rotationQuaternion!);
    }
    for (const { id, mesh } of this.ballMeshes) {
      if (id !== this.engine.ballGeomId) continue;
      mesh.setEnabled(g.showBall);
      this.castShadow(mesh, g.showBall && g.shadowBalls);
    }
    for (const { body, mesh } of this.groundBallMeshes) {
      const on = g.showGroundBalls && this.engine.isGroundBallActive(body);
      mesh.setEnabled(on);
      // I palloni nel deposito stanno a 50 m di quota: tra gli oggetti che fanno ombra allargherebbero la
      // mappa a tutta quella distanza, lasciando agli uomini pochi texel.
      this.castShadow(mesh, on && g.shadowBalls);
    }
    const ball = this.engine.ballPosition();
    this.ballMarker.position.set(ball.x, ball.y, 0.003);
    if (this.skeletonVisible) {
      const anchor = dv.f64('xanchor');
      for (const { joint: j, mesh } of this.jointMarkers) mesh.position.set(anchor[j * 3], anchor[j * 3 + 1], anchor[j * 3 + 2]);
      this.boneLines = this.makeBoneLines(this.boneLines);
    }
    this.scene.render();
    const ms = performance.now() - t0;
    this.cpuMs = this.cpuMs ? this.cpuMs + (ms - this.cpuMs) * 0.05 : ms;
  }

  /** Riduzione automatica in corso (indice in `QUALITY_LEVELS`), sopra le impostazioni scelte. */
  get quality(): number {
    return this.qualityLevel;
  }

  setQuality(level: number): void {
    if (level === this.qualityLevel) return;
    this.qualityLevel = level;
    this.scene.shadowsEnabled = this.realShadows;
    this.resize();
  }

  /** Senza ombre calcolate una macchia sotto il bacino mantiene l'appoggio visivo a terra. */
  private updateBlobs(): void {
    const on = this.graphics.shadowMode !== 'none' && !this.realShadows && this.graphics.showPlayers;
    const n = on ? this.athletes.length : 0;
    while (this.blobs.length < n) {
      const blob = CreateDisc('ombra_uomo', { radius: 0.3, tessellation: 24, sideOrientation: Mesh.DOUBLESIDE }, this.scene);
      blob.material = this.blobs[0]?.material ?? this.flatMaterial('ombra_uomo', new Color3(0.2, 0.15, 0.1), 0.35);
      blob.parent = this.root;
      blob.isPickable = false;
      this.blobs.push(blob);
    }
    this.blobs.forEach((blob, i) => {
      blob.setEnabled(i < n);
      if (i >= n) return;
      const c = this.engine.bodyPosition(this.engine.athletes[i].rootBodyId);
      blob.position.set(c.x, c.y, 0.002);
    });
  }

  private resize(): void {
    const { maxPixelRatio, scale } = QUALITY_LEVELS[this.qualityLevel];
    const g = this.graphics;
    const base = pixelRatio(window.devicePixelRatio, this.canvas.clientWidth, this.canvas.clientHeight, Math.min(maxPixelRatio, g.maxPixelRatio), g.maxMegapixels * 1e6);
    const ratio = base * g.renderScale * scale;
    this.gl.setHardwareScalingLevel(1 / ratio); // ridimensiona anche il canvas, che si svuota
    this.invalidate();
  }

  dispose(): void {
    this.resizeObserver.disconnect();
    this.camera.detachControl();
    this.effects.dispose();
    this.gpuStats?.dispose();
    this.drawStats.dispose();
    this.scene.dispose(); // mesh, materiali, texture, luci e generatore di ombre
    this.gl.dispose();
    this.canvas.remove();
  }
}
