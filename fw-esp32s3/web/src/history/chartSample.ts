import type { Quality, Snapshot } from '@/telemetry/model'
import { CELL_THERM_END, FITTED_CELL_MASK, PACK } from '@/domain/names'
import type { Sample } from './rolling'

const quality = (q: Quality) => q === 'fresh' ? 2 : q === 'stale' ? 1 : 0

/** Project an instantaneous (possibly aged) snapshot for the Live header or mock feed. */
export function chartSample(s: Snapshot): Sample {
    const v = s.bms.summary, c = s.bms.current
    const low = v.minMv ?? 0, high = v.maxMv ?? 0
    const segments = s.segments.slice(0, PACK.fittedSegments)
    const sample: Sample = {
        phase: s.bms.charge.q === 'fresh' && s.bms.charge.state !== null ? s.bms.charge.state + 1 : 0,
        session: s.recording.state === 'recording' ? s.recording.session : null,
        faults: [s.bms.status.q === 'fresh' ? s.bms.status.flags : 0,
            segments.reduce((bits, g) => bits | (g.summary.q === 'fresh' ? g.flags : 0), 0),
            s.precharge.q === 'fresh' ? s.precharge.flags : 0, s.charger.q === 'fresh' ? s.charger.flags : 0],
        balance: segments.map(g => g.summary.q === 'fresh' ? g.balance & FITTED_CELL_MASK : -1),
        detail: {
            mv: segments.flatMap(g => g.cellMv.slice(0, PACK.cells).map((v, i) => g.volt[i >> 2]?.q === 'fresh' ? v : null)),
            temp: segments.flatMap(g => g.thermC.slice(0, CELL_THERM_END).map((v, i) => g.temp[i >> 3]?.q === 'fresh' ? v : null).slice(PACK.balancerTherms)),
        },
        ms: s.tMs, generation: 1, sequence: Math.floor(s.tMs / 1000) + 1,
        mock: s.source === 'mock', replay: s.source === 'replay', cells: 0, balancers: 0,
        q: [v.minMv !== null && v.maxMv !== null ? quality(v.q) : 0,
            c.hvPosMa !== null && c.hvNegMa !== null ? quality(c.q) : 0, 0, 0,
            s.charger.outV !== null && s.charger.outA !== null ? quality(s.charger.q) : 0,
            s.precharge.tractiveV !== null ? quality(s.precharge.q) : 0, quality(s.bms.status.q)],
        values: { chargerV: s.charger.outV ?? 0, chargerA: s.charger.outA ?? 0, tractive: s.precharge.tractiveV ?? 0, high: high / 1000, low: low / 1000, spread: high - low,
            positive: (c.hvPosMa ?? 0) / 1000, negative: (c.hvNegMa ?? 0) / 1000,
            hot: 0, cool: 0, balancer: 0 },
    }
    for (const segment of s.segments.slice(0, PACK.fittedSegments)) {
        segment.thermC.slice(0, CELL_THERM_END).forEach((v, ch) => {
            if (v === null) return
            const q = quality(segment.temp[ch >> 3]?.q ?? 'missing')
            const i = ch < PACK.balancerTherms ? 3 : 2
            sample.q[i] = Math.max(sample.q[i] ?? 0, q)
            if (q !== 2) return
            if (i === 3) {
                if (!sample.balancers || v > sample.values.balancer) sample.values.balancer = v
                sample.balancers++
            } else {
                if (!sample.cells || v > sample.values.hot) sample.values.hot = v
                if (!sample.cells || v < sample.values.cool) sample.values.cool = v
                sample.cells++
            }
        })
    }
    return sample
}
