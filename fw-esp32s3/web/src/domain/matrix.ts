import type { Snapshot } from '@/telemetry/model'
import { PACK, SEGMENT_LETTERS } from './names'

export function matrix(s: Snapshot, temperature: boolean) {
    const columns = Array.from({ length: temperature ? PACK.cellTherms : PACK.cells },
        (_, i) => i + (temperature ? PACK.balancerTherms : 0))
    const rows = SEGMENT_LETTERS.slice(0, PACK.fittedSegments).map((letter, index) => {
        const g = s.segments[index]
        const flags = !temperature && g?.summary.q === 'fresh'
        const readings = columns.map(channel => {
            const group = temperature ? g?.temp[channel >> 3] : g?.volt[channel >> 2]
            const raw = temperature ? g?.thermC[channel] : g?.cellMv[channel]
            const value = group?.q === 'fresh' ? raw ?? null : null
            return {
                channel, value, id: letter + (temperature ? ' T' : ' C') + channel,
                stale: group?.q === 'stale',
                balancing: flags && !!(g.balance & (1 << channel)),
                degraded: flags && !!(g.degraded & (1 << channel)),
            }
        })
        return { letter, readings }
    })
    const fresh = rows.flatMap(r => r.readings).filter(r => r.value !== null)
    const low = Math.min(...fresh.map(r => r.value!))
    const high = Math.max(...fresh.map(r => r.value!))
    return {
        mean: fresh.length ? fresh.reduce((sum, r) => sum + r.value!, 0) / fresh.length : null,
        columns, rows, count: fresh.length, low, high,
        min: fresh.find(r => r.value === low), max: fresh.find(r => r.value === high),
    }
}
