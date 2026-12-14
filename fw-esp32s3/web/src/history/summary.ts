/**
 * Whole-session summary for the history viewer: start and end values,
 * extremes with the time they happened, and time in each BMS charge state.
 *
 * Built from the same fresh-only series as the charts, so a stale or missing
 * reading never counts. Only BMS-reported values: no pack voltage, state of
 * charge or charge delivered (see CLAUDE.md).
 */
import { overview } from '@/domain/derived'
import { CHARGE_STATES, SEGMENT_LETTERS } from '@/domain/names'
import { fmtElapsed, snapshotAt, type LogSeries, type Point, type SessionLog } from './log'

export interface Stat {
    label: string
    value: string
    /** Seconds since session start; shown as a jump link. */
    at?: number
    /** Where, e.g. "Seg A ch8". */
    where?: string
}
export interface StatGroup {
    title: string
    stats: Stat[]
    note?: string
}

const firstFresh = (p: Point[]) => p.find((q) => q.y !== null) ?? null
function lastFresh(p: Point[]) {
    for (let i = p.length - 1; i >= 0; i--) if (p[i]!.y !== null) return p[i]!
    return null
}
/** First occurrence of the highest (or lowest) fresh value. */
function extreme(p: Point[], want: 'max' | 'min') {
    let best: Point | null = null
    for (const q of p) {
        if (q.y === null) continue
        if (!best || (want === 'max' ? q.y > best.y! : q.y < best.y!)) best = q
    }
    return best
}
/** Same, by magnitude, keeping the sign (current sign is unconfirmed). */
function largestMagnitude(p: Point[]) {
    let best: Point | null = null
    for (const q of p) if (q.y !== null && (!best || Math.abs(q.y) > Math.abs(best.y!))) best = q
    return best
}

const fmt = (p: Point | null, digits: number, unit: string) => (p ? `${p.y!.toFixed(digits)} ${unit}` : '--')
const startEnd = (p: Point[], digits: number, unit: string) => {
    const a = firstFresh(p)
    const b = lastFresh(p)
    return a && b ? `${a.y!.toFixed(digits)} → ${b.y!.toFixed(digits)} ${unit}` : '--'
}
const at = (p: Point | null, label: string, digits: number, unit: string, where?: string): Stat => ({
    label,
    value: fmt(p, digits, unit),
    at: p?.x,
    where,
})

/**
 * Time each row stands for: up to the next row, capped where recording
 * paused. The last row runs to the end of the session (at most 1 s), so the
 * spans never add up to more than `total`: an incomplete session ends at its
 * last row, and a one-row session still counts its one second.
 */
function rowSpans(log: SessionLog, total: number) {
    const n = log.t.length
    const out = new Float64Array(n)
    for (let k = 0; k < n; k++)
        out[k] = k + 1 < n ? Math.min(log.t[k + 1]! - log.t[k]!, 2500) : Math.max(0, Math.min(1000, total - log.t[k]!))
    return out
}

/** First time (s) of each, from the viewer's event markers. */
export interface EventTimes {
    faults: number[]
    marks: number[]
}

export function summarise(log: SessionLog, s: LogSeries, ev: EventTimes): StatGroup[] {
    const hot = extreme(s.hotCell, 'max')
    let hotWhere: string | undefined
    if (hot) {
        const snap = snapshotAt(log, Math.round(hot.x * 1000))
        const h = snap ? overview(snap).hottest : null
        if (h && h.c === hot.y) hotWhere = `Seg ${SEGMENT_LETTERS[h.segment]} ch${h.channel}`
    }

    // Charge state and data coverage, from the quality columns, against the
    // whole session, so a recording gap counts as no status / no fresh data.
    const total = Math.max(1000, log.durationMs)
    const span = rowSpans(log, total)
    const chgQ = log.cols.get('chg_q')
    const chg = log.cols.get('chg_state')
    const sumQ = log.cols.get('sum_q')
    const inState = [0, 0, 0]
    let fresh = 0
    let lastState: number | null = null
    for (let k = 0; k < log.t.length; k++) {
        const d = span[k]!
        if (sumQ?.[k] === 2) fresh += d
        const st = chg?.[k]
        if (chgQ?.[k] === 2 && st !== undefined && st >= 0 && st <= 2) {
            inState[st]! += d
            lastState = st
        }
    }
    const noState = Math.max(0, total - inState.reduce((a, b) => a + b, 0))
    const chargeStats: Stat[] = [{ label: 'Last reported', value: lastState === null ? '--' : CHARGE_STATES[lastState]! }]
    CHARGE_STATES.forEach((name, i) => chargeStats.push({ label: `Time in ${name}`, value: fmtElapsed(inState[i]!) }))
    chargeStats.push({ label: 'No charge status', value: fmtElapsed(noState) })
    const pct = log.t.length ? Math.min(100, Math.max(0, Math.round((fresh / total) * 100))) : 0

    return [
        {
            title: 'Cell voltage',
            stats: [
                { label: 'Highest cell, start → end', value: startEnd(s.maxV, 3, 'V') },
                { label: 'Lowest cell, start → end', value: startEnd(s.minV, 3, 'V') },
                at(extreme(s.maxV, 'max'), 'Highest cell reached', 3, 'V'),
                at(extreme(s.minV, 'min'), 'Lowest cell reached', 3, 'V'),
            ],
        },
        {
            title: 'Cell spread',
            stats: [
                { label: 'Start → end', value: startEnd(s.spreadMv, 0, 'mV') },
                at(extreme(s.spreadMv, 'max'), 'Largest', 0, 'mV'),
                at(extreme(s.spreadMv, 'min'), 'Smallest', 0, 'mV'),
            ],
        },
        {
            title: 'Temperatures',
            stats: [
                at(hot, 'Hottest cell sensor', 0, '°C', hotWhere),
                at(extreme(s.coolCell, 'min'), 'Coolest cell sensor', 0, '°C'),
                at(extreme(s.hotBalancer, 'max'), 'Hottest balancer', 0, '°C'),
            ],
            note: 'From fresh sensor groups only',
        },
        {
            title: 'Current',
            stats: [
                at(largestMagnitude(s.hvPos), 'HV+ sensor, largest', 1, 'A'),
                at(largestMagnitude(s.hvNeg), 'HV- sensor, largest', 1, 'A'),
            ],
            note: 'Sign not yet confirmed',
        },
        { title: 'Charge state', stats: chargeStats, note: 'As reported by the BMS' },
        {
            title: 'Data and events',
            stats: [
                { label: 'Fresh BMS data', value: `${pct}% of the session` },
                { label: 'BMS faults', value: String(ev.faults.length), at: ev.faults[0] },
                { label: 'Marks', value: String(ev.marks.length), at: ev.marks[0] },
            ],
            note: ev.faults.length || ev.marks.length ? 'Times are the first fault and Mark' : undefined,
        },
    ]
}
