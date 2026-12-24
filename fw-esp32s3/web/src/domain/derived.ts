/**
 * Overview values derived from a snapshot. Same rules as shared/charger-monitor/cm_derived.c:
 * only fresh groups count, and every value says how much of the pack it covers.
 */
import type { Rx, Snapshot } from '@/telemetry/model'
import {
    ELCON_FAULT_MASK,
    ELCON_FLAGS,
    CART_PRE_FLAGS,
    PRECHARGE_FLAGS,
    fmtAge,
    MASTER_FLAG_SEGMENT_ERROR,
    MASTER_FLAGS,
    PACK,
    SEGMENT_FLAG_DISCONNECTED,
    SEGMENT_FLAGS,
    SEGMENT_LETTERS,
    bitCount,
    CELL_THERM_END,
    flagNames,
    isCharging,
    prechargeFaults,
} from './names'

export interface Overview {
    segmentsReporting: number
    hottest: { c: number; segment: number; channel: number } | null
    tempSegments: number
    degradedCells: number
    balancingCells: number
}

const FITTED_CELL_MASK = (1 << PACK.cells) - 1

export function overview(s: Snapshot): Overview {
    const o: Overview = { segmentsReporting: 0, hottest: null, tempSegments: 0, degradedCells: 0, balancingCells: 0 }
    s.segments.slice(0, PACK.fittedSegments).forEach((g, seg) => {
        if (g.summary.q === 'fresh') {
            if (!(g.flags & (1 << SEGMENT_FLAG_DISCONNECTED))) o.segmentsReporting++
            o.degradedCells += bitCount(g.degraded & FITTED_CELL_MASK)
            o.balancingCells += bitCount(g.balance & FITTED_CELL_MASK)
        }
        let allFresh = true
        g.temp.forEach((rx, grp) => {
            if (rx.q !== 'fresh') {
                allFresh = false
                return
            }
            for (let i = 0; i < 8; i++) {
                const ch = grp * 8 + i
                const t = g.thermC[ch] ?? null
                if (ch < PACK.balancerTherms || ch >= CELL_THERM_END || t === null) continue
                if (!o.hottest || t > o.hottest.c) o.hottest = { c: t, segment: seg, channel: ch }
            }
        })
        if (allFresh) o.tempSegments++
    })
    return o
}

/** BMS fault items from master flags and fresh fitted segment flags. Empty
 *  while BMS status isn't fresh: the fault state is then unknown, not "none". */
export function faultItems(s: Snapshot): string[] {
    if (s.bms.status.q !== 'fresh') return []
    const items = flagNames(s.bms.status.flags & ~(1 << MASTER_FLAG_SEGMENT_ERROR), MASTER_FLAGS)
    s.segments.slice(0, PACK.fittedSegments).forEach((g, seg) => {
        if (g.summary.q !== 'fresh') return
        for (const name of flagNames(g.flags, SEGMENT_FLAGS)) items.push(`Seg ${SEGMENT_LETTERS[seg]}: ${name}`)
    })
    if (items.length === 0 && s.bms.status.flags & (1 << MASTER_FLAG_SEGMENT_ERROR))
        items.push('Segment error (segment detail not fresh)')
    return items
}

/**
 * One device on the cart bus, for the Devices card. Online means its status
 * frame is fresh (the frame is its heartbeat). Faults are what the device
 * itself reports, and only while it is online: an offline device's faults
 * are unknown, never "none".
 */
export interface DeviceStatus {
    name: string
    link: 'online' | 'offline' | 'missing'
    /** "Online", "Offline, 12 s ago" or "Not seen". */
    word: string
    faults: string[]
    /** Reported states that are not faults (waiting, battery not detected...). */
    notes: string[]
    /** Readings shown beside the name, e.g. the charger's output. */
    detail?: string
}

function link(rx: Rx): Pick<DeviceStatus, 'link' | 'word'> {
    if (rx.q === 'fresh') return { link: 'online', word: 'Online' }
    if (rx.q === 'stale') return { link: 'offline', word: `Offline, ${fmtAge(rx.ageMs)} ago` }
    return { link: 'missing', word: 'Not seen' }
}

export function devices(s: Snapshot): DeviceStatus[] {
    const bms = { name: 'BMS', ...link(s.bms.status), faults: [] as string[], notes: [] as string[] }
    if (bms.link === 'online') bms.faults = faultItems(s)

    const p = s.precharge
    const pre: DeviceStatus = { name: 'Precharge', ...link(p), faults: [], notes: [] }
    if (pre.link === 'online') {
        const charge = s.bms.charge
        const faults = p.faults ?? prechargeFaults(p.flags, charge.q === 'fresh' && isCharging(charge.state) ? 0 : Infinity)
        pre.faults = flagNames(faults, PRECHARGE_FLAGS)
        pre.notes = flagNames(p.flags & CART_PRE_FLAGS & ~faults, PRECHARGE_FLAGS)
    }

    const c = s.charger
    const chg: DeviceStatus = { name: 'Charger', ...link(c), faults: [], notes: [] }
    if (chg.link === 'online') {
        chg.faults = flagNames(c.flags & ELCON_FAULT_MASK, ELCON_FLAGS)
        chg.notes = flagNames(c.flags & ~ELCON_FAULT_MASK, ELCON_FLAGS)
    }
    if (c.outV !== null && c.outA !== null) chg.detail = `${c.outV.toFixed(1)} V  ${c.outA.toFixed(1)} A`

    return [bms, pre, chg]
}
