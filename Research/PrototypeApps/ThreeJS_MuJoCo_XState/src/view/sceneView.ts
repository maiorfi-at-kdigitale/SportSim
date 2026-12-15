import * as THREE from 'three';
import { OrbitControls } from 'three/examples/jsm/controls/OrbitControls.js';
import { mergeGeometries } from 'three/examples/jsm/utils/BufferGeometryUtils.js';
import type { PhysicsEngine } from '../physics/engine';

// Convenzione: anche Three.js è configurato Z-up, come MuJoCo. Le pose (geom_xpos/geom_xmat)
// sono copiate dal solver senza conversione di assi.
THREE.Object3D.DEFAULT_UP.set(0, 0, 1);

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
  /** Asse di palleggio (verticale davanti alla fronte). */
  axis: { x: number; y: number };
}

/** Errore lanciato quando WebGL non è disponibile: l'interfaccia lo mostra come stato leggibile. */
export class WebGLUnavailableError extends Error {}

/**
 * Vista Three.js NON autorevole: legge a ogni frame le pose dei geom calcolate dal solver.
 * Nessuna fisica o animazione propria. `dispose()` libera geometrie, materiali e renderer.
 */
export class SceneView {
  readonly renderer: THREE.WebGLRenderer;
  readonly scene = new THREE.Scene();
  readonly camera: THREE.PerspectiveCamera;
  readonly controls: OrbitControls;
  private readonly geomMeshes: { id: number; mesh: THREE.Mesh }[] = [];
  private readonly skeleton = new THREE.Group();
  private readonly jointMarkers: THREE.Mesh[] = [];
  private readonly boneLines: THREE.LineSegments;
  private readonly ballMarker: THREE.Mesh;
  private readonly bodyMaterials: THREE.MeshStandardMaterial[] = [];
  private readonly resizeObserver: ResizeObserver;
  private skeletonVisible = false;
  /**
   * Anelli del target corrente e della sua tolleranza ±0,25 m, uniti in una sola mesh (una draw
   * call): si spostano insieme a ogni rilancio.
   */
  private targetRings!: THREE.Mesh;

  constructor(
    private readonly host: HTMLElement,
    private readonly engine: PhysicsEngine,
    refs: SceneReferences,
  ) {
    try {
      this.renderer = new THREE.WebGLRenderer({ antialias: true, powerPreference: 'high-performance' });
    } catch (e) {
      throw new WebGLUnavailableError(e instanceof Error ? e.message : String(e));
    }
    this.renderer.setPixelRatio(Math.min(window.devicePixelRatio, 2));
    this.renderer.shadowMap.enabled = true;
    this.renderer.domElement.setAttribute('aria-label', 'Scena 3D: atleta che corre sul posto e palleggia');
    this.renderer.domElement.setAttribute('role', 'img');
    host.appendChild(this.renderer.domElement);

    this.scene.background = new THREE.Color(0xe8eef3);
    this.camera = new THREE.PerspectiveCamera(40, 1, 0.05, 100);
    this.camera.up.set(0, 0, 1);
    // Inquadratura iniziale: corpo e apici (5,4 ± 1 m) visibili insieme.
    this.camera.position.set(9.0, -7.2, 3.9);
    this.controls = new OrbitControls(this.camera, this.renderer.domElement);
    this.controls.target.set(0, 0, 3.15);
    this.controls.enableDamping = true;
    this.controls.update();

    this.scene.add(new THREE.HemisphereLight(0xffffff, 0x8a8f99, 1.6));
    const sun = new THREE.DirectionalLight(0xffffff, 2.2);
    sun.position.set(4, -3, 9);
    sun.castShadow = true;
    sun.shadow.mapSize.set(1024, 1024);
    Object.assign(sun.shadow.camera, { left: -3, right: 3, top: 3, bottom: -3, near: 1, far: 20 });
    this.scene.add(sun);

    this.buildGeoms();
    this.addReferences(refs);

    // Scheletro: marcatori dei giunti e segmenti tra origini dei corpi (genitore -> figlio).
    const jointGeo = new THREE.SphereGeometry(0.028, 12, 8);
    const jointMat = new THREE.MeshBasicMaterial({ color: 0xd9480f, depthTest: false });
    const m = engine.model;
    for (let j = 0; j < m.njnt; j++) {
      if ((m.jnt_type as Int32Array)[j] === 0) continue; // giunto libero del pallone
      const marker = new THREE.Mesh(jointGeo, jointMat);
      marker.userData.jointId = j;
      marker.renderOrder = 2;
      this.jointMarkers.push(marker);
      this.skeleton.add(marker);
    }
    const lineGeo = new THREE.BufferGeometry();
    lineGeo.setAttribute('position', new THREE.BufferAttribute(new Float32Array(m.nbody * 6), 3));
    this.boneLines = new THREE.LineSegments(lineGeo, new THREE.LineBasicMaterial({ color: 0x1c3d5a, depthTest: false }));
    this.boneLines.renderOrder = 1;
    this.skeleton.add(this.boneLines);
    this.skeleton.visible = false;
    this.scene.add(this.skeleton);

    this.ballMarker = new THREE.Mesh(
      new THREE.RingGeometry(0.13, 0.16, 32),
      new THREE.MeshBasicMaterial({ color: 0x0b7285, side: THREE.DoubleSide }),
    );
    this.scene.add(this.ballMarker);

    this.resizeObserver = new ResizeObserver(() => this.resize());
    this.resizeObserver.observe(host);
    this.resize();
  }

  private buildGeoms(): void {
    const m = this.engine.model;
    const type = m.geom_type as Int32Array;
    const size = m.geom_size as Float64Array;
    const rgba = m.geom_rgba as Float32Array;
    const bodyOf = m.geom_bodyid as Int32Array;
    for (let g = 0; g < m.ngeom; g++) {
      const s = [size[g * 3], size[g * 3 + 1], size[g * 3 + 2]];
      let geo: THREE.BufferGeometry;
      switch (type[g]) {
        case GEOM_PLANE:
          geo = new THREE.PlaneGeometry(12, 12);
          break;
        case GEOM_SPHERE:
          geo = new THREE.SphereGeometry(s[0], 32, 16);
          break;
        case GEOM_ELLIPSOID:
          geo = new THREE.SphereGeometry(1, 24, 12).scale(s[0], s[1], s[2]);
          break;
        case GEOM_CAPSULE:
          // Capsula MuJoCo lungo z locale; CapsuleGeometry di Three è lungo y: ruotata di 90° su x.
          geo = new THREE.CapsuleGeometry(s[0], 2 * s[1], 8, 16).rotateX(Math.PI / 2);
          break;
        case GEOM_CYLINDER:
          geo = new THREE.CylinderGeometry(s[0], s[0], 2 * s[1], 24).rotateX(Math.PI / 2);
          break;
        case GEOM_BOX:
          geo = new THREE.BoxGeometry(2 * s[0], 2 * s[1], 2 * s[2]);
          break;
        default:
          continue;
      }
      const isFloor = type[g] === GEOM_PLANE;
      const isBall = this.engine.ballGeomId === g;
      const isHand = this.engine.handGeomIds.has(g);
      const color = isFloor
        ? new THREE.Color(0xc9d1d9)
        : isBall
          ? new THREE.Color(0xf2c230)
          : isHand
            ? new THREE.Color(0x2b8a3e)
            : bodyOf[g] === this.engine.bodyId('testa')
              ? new THREE.Color(0xe8a87c)
              : new THREE.Color(rgba[g * 4], rgba[g * 4 + 1], rgba[g * 4 + 2]).lerp(new THREE.Color(0x4c6ef5), 0.6);
      const mat = new THREE.MeshStandardMaterial({ color, roughness: isFloor ? 0.95 : 0.6, transparent: !isFloor && !isBall });
      if (!isFloor && !isBall) this.bodyMaterials.push(mat);
      const mesh = new THREE.Mesh(geo, mat);
      mesh.matrixAutoUpdate = false;
      mesh.castShadow = !isFloor;
      mesh.receiveShadow = isFloor;
      this.geomMeshes.push({ id: g, mesh });
      this.scene.add(mesh);
    }
    if (this.engine.model.ngeom > 0) {
      const grid = new THREE.GridHelper(12, 24, 0x868e96, 0xadb5bd);
      grid.rotateX(Math.PI / 2);
      grid.position.z = 0.001;
      this.scene.add(grid);
    }
  }

  private addReferences(refs: SceneReferences): void {
    const { x, y } = refs.axis;
    const top = refs.nominalTargetZ + refs.targetMaxDeviation + 0.6;
    const axisMat = new THREE.LineDashedMaterial({ color: 0x495057, dashSize: 0.08, gapSize: 0.06 });
    const axis = new THREE.Line(
      new THREE.BufferGeometry().setFromPoints([new THREE.Vector3(x, y, 0), new THREE.Vector3(x, y, top)]),
      axisMat,
    );
    axis.computeLineDistances();
    this.scene.add(axis);
    // Gli anelli sono uniti in due mesh (fissi e mobili) con colore e opacità per vertice:
    // stesso aspetto di un anello per mesh, 2 draw call invece di 7.
    const ring = (z: number, r: number, color: number, opacity = 0.9) => {
      const geo = new THREE.RingGeometry(r, r + 0.025, 48).translate(x, y, z);
      const c = new THREE.Color(color);
      const rgba = new Float32Array(geo.getAttribute('position').count * 4);
      for (let i = 0; i < rgba.length; i += 4) rgba.set([c.r, c.g, c.b, opacity], i);
      geo.setAttribute('color', new THREE.BufferAttribute(rgba, 4));
      return geo;
    };
    const ringMesh = (parts: THREE.BufferGeometry[]) => {
      const geo = mergeGeometries(parts);
      parts.forEach((p) => p.dispose());
      const mesh = new THREE.Mesh(geo, new THREE.MeshBasicMaterial({ vertexColors: true, side: THREE.DoubleSide, transparent: true }));
      this.scene.add(mesh);
      return mesh;
    };
    const fixed = ringMesh([
      ring(refs.nominalTargetZ, 0.36, 0x868e96, 0.7), // target nominale (zTesta + 2H)
      ring(refs.nominalTargetZ - refs.targetMaxDeviation, 0.2, 0xadb5bd, 0.6), // estremi della gaussiana (±3σ)
      ring(refs.nominalTargetZ + refs.targetMaxDeviation, 0.2, 0xadb5bd, 0.6),
      ring(refs.headReferenceZ, 0.18, 0x5f3dc4), // riferimento testa
    ]);
    fixed.matrixAutoUpdate = false;
    // Target del rilancio corrente e tolleranza ±0,25 m, in coordinate relative alla quota target.
    this.targetRings = ringMesh([ring(0, 0.3, 0xc92a2a), ring(-0.25, 0.22, 0xffa8a8), ring(0.25, 0.22, 0xffa8a8)]);
    this.targetRings.position.z = refs.nominalTargetZ;
  }

  /** Sposta gli anelli del target sulla quota estratta per il rilancio corrente. */
  setTarget(z: number): void {
    this.targetRings.position.z = z;
  }

  setSkeletonVisible(on: boolean): void {
    this.skeletonVisible = on;
    this.skeleton.visible = on;
    for (const mat of this.bodyMaterials) mat.opacity = on ? 0.35 : 1;
  }

  get isSkeletonVisible(): boolean {
    return this.skeletonVisible;
  }

  /** Copia le pose dal solver (unica fonte autorevole) e disegna un frame. */
  render(): void {
    const m = this.engine.model;
    // Viste in cache sulla memoria del solver (nessuna nuova vista embind a ogni frame).
    const dv = this.engine.dv;
    const xpos = dv.f64('geom_xpos');
    const xmat = dv.f64('geom_xmat');
    const mat4 = new THREE.Matrix4();
    for (const { id, mesh } of this.geomMeshes) {
      const R = xmat.subarray(id * 9, id * 9 + 9);
      mat4.set(R[0], R[1], R[2], xpos[id * 3], R[3], R[4], R[5], xpos[id * 3 + 1], R[6], R[7], R[8], xpos[id * 3 + 2], 0, 0, 0, 1);
      mesh.matrix.copy(mat4);
    }
    const ball = this.engine.ballPosition();
    this.ballMarker.position.set(ball.x, ball.y, 0.003);
    if (this.skeletonVisible) {
      const anchor = dv.f64('xanchor');
      for (const marker of this.jointMarkers) {
        const j = marker.userData.jointId as number;
        marker.position.set(anchor[j * 3], anchor[j * 3 + 1], anchor[j * 3 + 2]);
      }
      const bodyPos = dv.f64('xpos');
      const parent = this.engine.mv.i32('body_parentid');
      const arr = (this.boneLines.geometry.getAttribute('position') as THREE.BufferAttribute).array as Float32Array;
      let k = 0;
      for (let b = 1; b < m.nbody; b++) {
        const p = parent[b];
        if (p === 0 || b === this.engine.ballBodyId) continue;
        arr.set([bodyPos[p * 3], bodyPos[p * 3 + 1], bodyPos[p * 3 + 2], bodyPos[b * 3], bodyPos[b * 3 + 1], bodyPos[b * 3 + 2]], k);
        k += 6;
      }
      this.boneLines.geometry.setDrawRange(0, k / 3);
      this.boneLines.geometry.getAttribute('position').needsUpdate = true;
    }
    this.controls.update();
    this.renderer.render(this.scene, this.camera);
  }

  private resize(): void {
    const w = Math.max(this.host.clientWidth, 1);
    const h = Math.max(this.host.clientHeight, 1);
    this.renderer.setSize(w, h, false);
    this.renderer.domElement.style.width = '100%';
    this.renderer.domElement.style.height = '100%';
    this.camera.aspect = w / h;
    this.camera.updateProjectionMatrix();
  }

  dispose(): void {
    this.resizeObserver.disconnect();
    this.controls.dispose();
    this.scene.traverse((o) => {
      const mesh = o as THREE.Mesh;
      if (mesh.geometry) mesh.geometry.dispose();
      const mat = mesh.material as THREE.Material | THREE.Material[] | undefined;
      if (Array.isArray(mat)) mat.forEach((x) => x.dispose());
      else mat?.dispose();
    });
    this.renderer.dispose();
    this.renderer.forceContextLoss();
    this.renderer.domElement.remove();
  }
}
