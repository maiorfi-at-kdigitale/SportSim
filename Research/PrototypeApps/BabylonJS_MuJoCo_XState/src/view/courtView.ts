import type { Scene } from '@babylonjs/core/scene';
import { StandardMaterial } from '@babylonjs/core/Materials/standardMaterial';
import { Color3 } from '@babylonjs/core/Maths/math.color';
import { Vector3 } from '@babylonjs/core/Maths/math.vector';
import { Mesh } from '@babylonjs/core/Meshes/mesh';
import { TransformNode } from '@babylonjs/core/Meshes/transformNode';
import type { LinesMesh } from '@babylonjs/core/Meshes/linesMesh';
import { CreateBox } from '@babylonjs/core/Meshes/Builders/boxBuilder';
import { CreateCylinder } from '@babylonjs/core/Meshes/Builders/cylinderBuilder';
import { CreateLineSystem } from '@babylonjs/core/Meshes/Builders/linesBuilder';
import { CreateRibbon } from '@babylonjs/core/Meshes/Builders/ribbonBuilder';
import { COURT, NET } from '../sim/court';
import { NET_COLUMNS, NET_ROWS, type ElasticNet } from '../sim/net';

const TOP_BAND = 0.07;
const BOTTOM_BAND = 0.05;

/**
 * Campo di gara e rete, in coordinate MuJoCo (figli di `parent`): superficie, righe, rete a maglie di
 * 10 cm che segue la deformazione calcolata, bande, antenne a strisce di 10 cm e pali.
 */
export class CourtView {
  private readonly root: TransformNode;
  private readonly materials: Record<'line' | 'court' | 'zone' | 'white' | 'red' | 'post', StandardMaterial>;
  private netRoot: TransformNode | null = null;
  private mesh!: LinesMesh;
  private top!: Mesh;
  private bottom!: Mesh;
  private height = 0;
  private deformed = false;

  constructor(
    private readonly scene: Scene,
    parent: TransformNode,
    private readonly net: ElasticNet,
  ) {
    this.root = new TransformNode('campo', scene);
    this.root.parent = parent;
    const material = (name: string, r: number, g: number, b: number) => {
      const m = new StandardMaterial(`campo_${name}`, scene);
      m.diffuseColor = new Color3(r * 0.6, g * 0.6, b * 0.6);
      m.emissiveColor = new Color3(r * 0.4, g * 0.4, b * 0.4);
      m.specularColor = Color3.Black();
      m.backFaceCulling = false;
      return m;
    };
    this.materials = {
      line: material('riga', 1, 1, 1),
      court: material('superficie', 0.93, 0.55, 0.25),
      zone: material('zona_attacco', 0.82, 0.42, 0.2),
      white: material('bianco', 1, 1, 1),
      red: material('rosso', 0.85, 0.08, 0.08),
      post: material('palo', 0.2, 0.25, 0.35),
    };
    this.buildSurface();
    this.update();
  }

  private box(name: string, sx: number, sy: number, sz: number, x: number, y: number, z: number, material: StandardMaterial, parent: TransformNode): Mesh {
    const m = CreateBox(name, { width: sx, height: sy, depth: sz }, this.scene);
    m.position.set(x, y, z);
    m.material = material;
    m.parent = parent;
    m.isPickable = false;
    return m;
  }

  private buildSurface(): void {
    const { halfLength: l, halfWidth: w, attackLine: a, lineWidth: t } = COURT;
    const { court, zone, line } = this.materials;
    this.box('superficie', 2 * l, 2 * w, 0.001, 0, 0, 0.0005, court, this.root);
    this.box('zona_attacco', 2 * a, 2 * w, 0.001, 0, 0, 0.001, zone, this.root);
    // Le righe fanno parte del campo (misure al bordo esterno).
    for (const y of [-(w - t / 2), w - t / 2]) this.box('linea_laterale', 2 * l, t, 0.001, 0, y, 0.002, line, this.root);
    for (const x of [-(l - t / 2), -a, 0, a, l - t / 2]) this.box('linea', t, 2 * w, 0.001, x, 0, 0.002, line, this.root);
  }

  private paths(): { lines: Vector3[][]; top: Vector3[][]; bottom: Vector3[][] } {
    const h = this.net.height;
    const u = this.net.u;
    const point = (i: number, j: number, dz = 0, dx = 0) =>
      new Vector3(u[j * NET_COLUMNS + i] + dx, -NET.width / 2 + i * NET.mesh, h - NET.depth + j * NET.mesh + dz);
    const lines: Vector3[][] = [];
    for (let j = 0; j < NET_ROWS; j++) lines.push(Array.from({ length: NET_COLUMNS }, (_, i) => point(i, j)));
    for (let i = 0; i < NET_COLUMNS; i++) lines.push(Array.from({ length: NET_ROWS }, (_, j) => point(i, j)));
    const band = (j: number, width: number) => [lines[j], Array.from({ length: NET_COLUMNS }, (_, i) => point(i, j, width, 0.001))];
    return { lines, top: band(NET_ROWS - 1, -TOP_BAND), bottom: band(0, BOTTOM_BAND) };
  }

  private buildNet(): void {
    this.netRoot?.dispose();
    this.netRoot = new TransformNode('rete', this.scene);
    this.netRoot.parent = this.root;
    const { white, red, post } = this.materials;
    const { lines, top, bottom } = this.paths();
    this.mesh = CreateLineSystem('maglia', { lines, updatable: true }, this.scene);
    this.mesh.color = new Color3(0.08, 0.09, 0.12);
    this.mesh.parent = this.netRoot;
    this.mesh.isPickable = false;
    this.mesh.alwaysSelectAsActiveMesh = true;
    const ribbon = (name: string, pathArray: Vector3[][]) => {
      const m = CreateRibbon(name, { pathArray, updatable: true, sideOrientation: Mesh.DOUBLESIDE }, this.scene);
      m.material = white;
      m.parent = this.netRoot;
      m.isPickable = false;
      m.alwaysSelectAsActiveMesh = true;
      return m;
    };
    this.top = ribbon('nastro', top);
    this.bottom = ribbon('bordo_rete', bottom);
    const h = this.net.height;
    const segments = Math.round(NET.antennaLength / NET.stripe);
    for (const y of [-COURT.halfWidth, COURT.halfWidth]) {
      this.box('banda_laterale', 0.012, 0.05, NET.depth, 0, y, h - NET.depth / 2, white, this.netRoot);
      for (let k = 0; k < segments; k++) {
        const c = CreateCylinder('antenna', { height: NET.stripe, diameter: 0.025, tessellation: 8 }, this.scene);
        c.rotation.x = Math.PI / 2;
        c.position.set(0, y, h - NET.depth + (k + 0.5) * NET.stripe);
        c.material = k % 2 ? white : red;
        c.parent = this.netRoot;
        c.isPickable = false;
      }
    }
    for (const s of [-1, 1]) {
      const p = CreateCylinder('palo', { height: h + 0.05, diameter: 0.1, tessellation: 16 }, this.scene);
      p.rotation.x = Math.PI / 2;
      p.position.set(0, s * NET.postY, (h + 0.05) / 2);
      p.material = post;
      p.parent = this.netRoot;
      p.isPickable = false;
      const reach = NET.postY - NET.width / 2;
      for (const z of [h - 0.02, h - NET.depth + 0.02]) this.box('tirante', 0.01, reach, 0.01, 0, s * (NET.width / 2 + reach / 2), z, post, this.netRoot);
    }
    this.height = h;
    this.deformed = false;
  }

  /** Allinea la rete all'altezza configurata e alla deformazione corrente. */
  update(): void {
    if (this.net.height !== this.height) this.buildNet();
    if (!this.net.moving && !this.deformed) return;
    this.deformed = this.net.moving;
    const { lines, top, bottom } = this.paths();
    CreateLineSystem('maglia', { lines, instance: this.mesh });
    CreateRibbon('nastro', { pathArray: top, instance: this.top });
    CreateRibbon('bordo_rete', { pathArray: bottom, instance: this.bottom });
  }

  dispose(): void {
    this.root.dispose();
    for (const m of Object.values(this.materials)) m.dispose();
  }
}
