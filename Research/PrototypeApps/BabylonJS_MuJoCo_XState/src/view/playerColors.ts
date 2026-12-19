/**
 * Colori delle maglie per identità (uomo 1 = colori originali). Usati dalla scena (tinta della maglia)
 * e dall'interfaccia (legenda accanto al numero dell'uomo, sempre insieme al testo).
 */
export const PLAYER_COLORS: readonly string[] = ['#ffffff', '#ff8a8a', '#7fb2ff', '#79d98a', '#ffd166', '#c9a2ff'];

export function playerColor(id: number): string {
  return PLAYER_COLORS[(id - 1) % PLAYER_COLORS.length];
}
