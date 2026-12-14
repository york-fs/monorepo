import type { Quality, Snapshot } from '@/telemetry/model'
import { CELL_THERM_END, PACK } from '@/domain/names'
import type { Sample } from './rolling'

const quality = (q: Quality) => q === 'fresh' ? 2 : q === 'stale' ? 1 : 0

/** Project an instantaneous (possibly aged) snapshot for the Live header or mock feed. */
export function chartSample(s: Snapshot): Sample {
    const v = s.bms.summary, c = s.bms.current
    const low = v.minMv ?? 0, high = v.maxMv ?? 0
    const sample: Sample = {
        ms: s.tMs, generation: 1, sequence: Math.floor(s.tMs / 1000) + 1,
        replay: s.source === 'replay', cells: 0, balancers: 0,
        q: [v.minMv !== null && v.maxMv !== null ? quality(v.q) : 0,
            c.hvPosMa !== null && c.hvNegMa !== null ? quality(c.q) : 0, 0, 0],
        values: { high: high / 1000, low: low / 1000, spread: high - low,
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
