import { CHARGE_STATES, MASTER_FLAGS, SEGMENT_FLAGS, PRECHARGE_FLAGS, ELCON_FLAGS,
    PRECHARGE_FAULT_MASK, ELCON_FAULT_MASK, flagNames, SEGMENT_LETTERS, PACK } from '@/domain/names'
import { metrics, group, type Sample } from './rolling'

export interface Phase { start: number; end: number; phase: number }
export interface Event { x: number; kind: 'charge' | 'fault' | 'balance' | 'gap'; text: string }
const sources = ['BMS', 'Segment', 'Precharge', 'Charger']
const names = [MASTER_FLAGS, SEGMENT_FLAGS, PRECHARGE_FLAGS, ELCON_FLAGS]
const masks = [0xffff, 0xffff, PRECHARGE_FAULT_MASK, ELCON_FAULT_MASK]
export const second = (row: Sample) => Math.floor(row.ms / 1000)
export function observations(rows: Sample[]) {
    const phases: Phase[] = [], events: Event[] = []
    let prev: Sample | undefined
    const faults = new Set<string>()
    let peak: Sample | undefined
    let first: Sample | undefined, last: Sample | undefined
    for (const row of rows) {
        const x = second(row)
        if (prev && (second(prev) + 1 !== x || row.replay !== prev.replay || row.session !== prev.session)) {
            events.push({ x, kind: 'gap', text: 'New recording, source or gap in data' })
            prev = undefined
        }
        if (row.q[0] === 2) { first ??= row; last = row }
        if (row.q[2] === 2 && (!peak || row.values.hot > peak.values.hot)) peak = row
        if (row.phase && CHARGE_STATES[row.phase - 1]) {
            if (prev?.phase === row.phase && phases.length) phases[phases.length - 1]!.end = x + 1
            else {
                phases.push({ start: x, end: x + 1, phase: row.phase })
                events.push({ x, kind: 'charge', text: 'Charge · ' + CHARGE_STATES[row.phase - 1] })
            }
        }
        for (let i = 0; i < 4; i++) {
            const flags = (row.faults[i] ?? 0) & masks[i]!
            const changed = flags & ~(prev?.faults[i] ?? 0)
            if (!changed) continue
            const text = sources[i] + ' · ' + flagNames(changed, names[i]!).join(', ')
            faults.add(text)
            events.push({ x, kind: 'fault', text })
        }
        if (prev) for (let i = 0; i < row.balance.length; i++) {
            const a = prev.balance[i] ?? -1, b = row.balance[i]!
            if (a < 0 || b < 0 || a === b) continue
            const cells = Array.from({ length: PACK.cells }, (_, c) => c).filter(c => (a ^ b) & (1 << c))
            events.push({ x, kind: 'balance', text: `Balance · ${SEGMENT_LETTERS[i]} ` +
                cells.map(c => 'C' + c + (b & (1 << c) ? ' on' : ' off')).join(', ') })
        }
        prev = row
    }
    return { phases, events, faults: [...faults], first, last, peak }
}

export function rangeCsv(rows: Sample[]) {
    const lines = ['uptime_ms,source,recording,phase,high_V,low_V,spread_mV,HV_pos_A,HV_neg_A,hot_C,cool_C,balancer_C,charger_V,charger_A,tractive_V']
    for (const s of rows) lines.push([s.ms, s.mock ? 'mock' : s.replay ? 'replay' : 'can', s.session, CHARGE_STATES[s.phase - 1] ?? '',
        ...metrics.map(m => s.q[group[m]] === 2 ? s.values[m] : '')].join(','))
    return lines.join('\r\n') + '\r\n'
}
