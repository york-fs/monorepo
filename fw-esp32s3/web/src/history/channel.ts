import { PACK } from '@/domain/names'
import type { Sample } from './rolling'
import type { Point } from './log'
export interface Selection { segment: number; channel: number; temperature: boolean }
export interface Reading { ms: number; value: number | null; balance: number; replay: boolean; session: number }

export function channelId(s: Selection) {
    return s.segment * PACK.cells + s.channel + (s.temperature ? PACK.fittedSegments * PACK.cells - PACK.balancerTherms : 0)
}
export function localReading(r: Sample, s: Selection): Reading {
    const index = channelId(s) % (PACK.cells * PACK.fittedSegments)
    const mask = r.balance[s.segment] ?? -1
    return { ms: r.ms, value: (s.temperature ? r.detail?.temp : r.detail?.mv)?.[index] ?? null,
        balance: mask < 0 ? 2 : (mask >> s.channel) & 1, session: r.session ?? 0, replay: r.replay }
}
export function decodeChannel(v: DataView, generation: number, s: Selection) {
    const u32 = (i: number) => v.getUint32(i, true)
    if (v.byteLength < 16 || u32(0) !== 0x31444d43 || u32(4) !== generation || u32(8) !== channelId(s) ||
        u32(12) > 7200 || 16 + 12 * u32(12) !== v.byteLength) throw Error('Invalid channel history')
    const rows: Reading[] = []
    for (let i = 16; i < v.byteLength; i += 12) {
        const raw = v.getInt32(i + 4, true)
        rows.push({ ms: u32(i), value: raw === (s.temperature ? -128 : 65535) ? null : raw,
            balance: v.getUint8(i + 8), replay: !!v.getUint8(i + 9), session: v.getUint16(i + 10, true) })
    }
    return rows
}
export function channelStats(rows: Reading[], temperature: boolean) {
    const points: Point[] = []
    let balanced = 0, observed = 0
    let prev: Reading | undefined
    for (const r of rows) {
        const x = r.ms / 1000
        if (prev) {
            const dt = r.ms - prev.ms
            if (dt <= 0 || dt > 1500 || Math.floor(x) !== Math.floor(prev.ms / 1000) + 1 ||
                prev.replay !== r.replay || prev.session !== r.session) points.push({ x: x - 0.001, y: null })
            else if (prev.balance < 2 && prev.balance === r.balance) {
                observed += dt
                if (r.balance === 1) balanced += dt
            }
        }
        points.push({ x, y: r.value === null ? null : r.value / (temperature ? 1 : 1000) })
        prev = r
    }
    return { points, balanced, observed }
}
