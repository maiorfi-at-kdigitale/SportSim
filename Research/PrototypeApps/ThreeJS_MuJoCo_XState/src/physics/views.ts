import type { DoubleBuffer } from '@mujoco/mujoco';

type View = Float64Array | Int32Array | Uint8Array;

/** Una vista sull'heap WASM è «staccata» quando la memoria cresce: il suo buffer ha lunghezza 0. */
function detached(v: View): boolean {
  return v.buffer.byteLength === 0;
}

/**
 * Cache delle viste tipizzate sui campi di `MjModel`/`MjData` (es. `qpos`, `xpos`, `ctrl`).
 *
 * Ogni lettura di `data.qpos` passa da embind e crea una nuova vista sull'heap WASM: nel ciclo di
 * fisica (migliaia di letture per tick tra controllore e IK) è un costo misurabile. Qui la vista si
 * crea una volta sola e si riusa; viene ricreata solo se la memoria WASM è cresciuta (vista staccata).
 *
 * Valida solo per i campi a dimensione fissa, allocati con `MjModel`/`MjData` (indirizzo stabile).
 * NON usarla per i campi a dimensione variabile (`efc_*`, `contact`).
 * Le viste condividono la memoria del solver: scritture e letture sono identiche a quelle dirette.
 */
export class FieldViews {
  private readonly views = new Map<string, View>();

  constructor(private readonly src: object) {}

  private get<T extends View>(field: string): T {
    const v = this.views.get(field);
    if (v !== undefined && !detached(v)) return v as T;
    const fresh = (this.src as Record<string, unknown>)[field] as T;
    this.views.set(field, fresh);
    return fresh;
  }

  f64(field: string): Float64Array {
    return this.get<Float64Array>(field);
  }

  i32(field: string): Int32Array {
    return this.get<Int32Array>(field);
  }

  u8(field: string): Uint8Array {
    return this.get<Uint8Array>(field);
  }
}

/** Vista in cache di un `DoubleBuffer` (ricreata solo se la memoria WASM è cresciuta). */
export class BufferView {
  private v: Float64Array | null = null;

  constructor(readonly buffer: DoubleBuffer) {}

  get view(): Float64Array {
    if (this.v === null || detached(this.v)) this.v = this.buffer.GetView() as Float64Array;
    return this.v;
  }
}
