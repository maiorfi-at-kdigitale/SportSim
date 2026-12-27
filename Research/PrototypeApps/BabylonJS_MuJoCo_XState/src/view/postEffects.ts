import type { ArcRotateCamera } from '@babylonjs/core/Cameras/arcRotateCamera';
import { DefaultRenderingPipeline } from '@babylonjs/core/PostProcesses/RenderPipeline/Pipelines/defaultRenderingPipeline';
import type { Scene } from '@babylonjs/core/scene';
import type { GraphicsSettings } from './graphicsSettings';

/**
 * Effetti sull'immagine finita. La catena esiste solo se almeno un effetto è attivo: altrimenti si disegna
 * direttamente sul canvas, senza passate in più.
 */
export class PostEffects {
  private pipeline: DefaultRenderingPipeline | null = null;

  constructor(
    private readonly scene: Scene,
    private readonly camera: ArcRotateCamera,
    /** Campioni per pixel: con la catena attiva si disegna su una texture, che non eredita l'antialiasing del canvas. */
    private readonly samples: number,
  ) {}

  apply(g: GraphicsSettings): void {
    const fxaa = g.antialias === 'fxaa';
    if (!(fxaa || g.bloom || g.sharpen || g.chromaticAberration || g.grain)) {
      this.dispose();
      return;
    }
    if (!this.pipeline) {
      const created = new DefaultRenderingPipeline('effetti', false, this.scene, [this.camera]);
      // Esposizione, contrasto e toni restano nei materiali: stessi colori con e senza effetti.
      created.imageProcessingEnabled = false;
      created.samples = this.samples;
      this.pipeline = created;
    }
    const p = this.pipeline;
    p.fxaaEnabled = fxaa;
    p.bloomEnabled = g.bloom;
    p.bloomWeight = g.bloomWeight;
    p.bloomThreshold = g.bloomThreshold;
    p.bloomKernel = g.bloomKernel;
    p.sharpenEnabled = g.sharpen;
    p.sharpen.edgeAmount = g.sharpenAmount;
    p.chromaticAberrationEnabled = g.chromaticAberration;
    p.chromaticAberration.aberrationAmount = g.chromaticAmount;
    p.grainEnabled = g.grain;
    p.grain.intensity = g.grainIntensity;
  }

  /** Gli shader degli effetti si compilano in modo asincrono: finché non sono pronti la scena va ridisegnata. */
  isReady(): boolean {
    return !this.pipeline || this.camera._postProcesses.every((p) => !p || p.isReady());
  }

  dispose(): void {
    this.pipeline?.dispose();
    this.pipeline = null;
  }
}
