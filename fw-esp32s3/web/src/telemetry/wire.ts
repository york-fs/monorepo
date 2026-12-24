/**
 * Decodes the STM32's compact snapshot (format v1, shared/charger-monitor/cm_wire.h) into the
 * Snapshot model the views use.
 */
import type { Quality, RecordingState, Rx, SegmentSnapshot, Snapshot } from './model'

const Q: Quality[] = ['missing', 'stale', 'fresh']
const REC: RecordingState[] = ['no-card', 'card-error', 'waiting', 'recording', 'formatting', 'card-full']

/** No snapshot for this long while the page is connected = the STM32 -> ESP32
 *  link (or the STM32) is silent. Snapshots normally arrive every 0.5 s. */
export const LINK_SILENT_MS = 2500
const rx = (q: number, age: number): Rx => ({ q: Q[q] ?? 'missing', ageMs: age < 0 ? null : age })

type Num = number | null
interface WireV1 {
    hist?: string
    v: 1
    t: number
    src: 'can' | 'replay'
    can: [number, number, number, number]
    rec: [number, number, number]
    st: [number, number, number, number]
    cur: [number, number, Num, Num]
    sum: [number, number, Num, Num, Num, Num]
    chg: [number, number, Num]
    pre: [number, number, Num, Num, number, number, Num]
    /** Added with STM32 0.5.0; older firmware leaves it out. */
    elc?: [number, number, Num, Num, number]
    seg: [number, number, number, number, number, number[], number[], Num[], Num[]][]
    /** Precharge faults and firmware version, from STM32 firmware that sends them. */
    pf?: number
    fw?: string
}

function pairs(a: number[]): Rx[] {
    const out: Rx[] = []
    for (let i = 0; i + 1 < a.length; i += 2) out.push(rx(a[i] ?? 0, a[i + 1] ?? -1))
    return out
}

export function decodeSnapshot(text: string, onHistory?: (sample: string) => void): Snapshot | null {
    let w: WireV1
    try {
        w = JSON.parse(text)
    } catch {
        return null
    }
    if (!w || w.v !== 1 || !Number.isFinite(w.t) || !['can', 'replay'].includes(w.src) ||
        ![w.can, w.rec, w.st, w.cur, w.sum, w.chg, w.pre].every(Array.isArray) ||
        !Array.isArray(w.seg) || w.seg.length < 5 || w.seg.some(g => !Array.isArray(g) ||
            ![g[5], g[6], g[7], g[8]].every(Array.isArray))) return null
    if (typeof w.hist === 'string' && /^[A-Za-z0-9+/]{86}==$/.test(w.hist)) onHistory?.(w.hist)
    const segments: SegmentSnapshot[] = w.seg.map(([q, age, flags, degraded, balance, volt, temp, cellMv, thermC]) => ({
        summary: rx(q, age),
        flags,
        degraded,
        balance,
        volt: pairs(volt),
        temp: pairs(temp),
        cellMv,
        thermC,
    }))
    return {
        tMs: w.t,
        firmware: w.fw ?? null,
        source: w.src,
        can: { bitrate: w.can[0], receiving: !!w.can[1], errorPassive: !!w.can[2], busOff: !!w.can[3] },
        recording: { state: REC[w.rec[0]] ?? 'unknown', session: w.rec[1], rtcValid: !!w.rec[2] },
        bms: {
            status: { ...rx(w.st[0], w.st[1]), flags: w.st[2], i2cErrors: w.st[3] },
            current: { ...rx(w.cur[0], w.cur[1]), hvPosMa: w.cur[2], hvNegMa: w.cur[3] },
            summary: { ...rx(w.sum[0], w.sum[1]), minMv: w.sum[2], maxMv: w.sum[3], minC: w.sum[4], maxC: w.sum[5] },
            charge: { ...rx(w.chg[0], w.chg[1]), state: w.chg[2] },
        },
        segments,
        precharge: {
            ...rx(w.pre[0], w.pre[1]),
            prechargeV: w.pre[2],
            tractiveV: w.pre[3],
            flags: w.pre[4],
            faults: w.pf ?? null,
            relays: w.pre[5],
            state: w.pre[6],
        },
        charger: w.elc
            ? {
                  ...rx(w.elc[0], w.elc[1]),
                  outV: w.elc[2] === null ? null : w.elc[2] / 10,
                  outA: w.elc[3] === null ? null : w.elc[3] / 10,
                  flags: w.elc[4],
              }
            : { ...rx(0, -1), outV: null, outA: null, flags: 0 },
    }
}

/**
 * The snapshot as it stands `extraMs` after it was received: every age grows
 * and anything past its timeout turns stale. Used when the feed stops, so the
 * page never shows an old value as fresh. Timeouts match shared/charger-monitor/cm_model.h.
 * Once the feed is lost, the recording and CAN states are unknown rather than their last values.
 */
export function ageSnapshot(s: Snapshot, extraMs: number, linkLost = extraMs > LINK_SILENT_MS): Snapshot {
    if (extraMs <= 0 && !linkLost) return s
    extraMs = Math.max(0, extraMs)
    const age = (r: Rx, timeout: number): Rx => {
        if (r.ageMs === null) return r
        const ageMs = r.ageMs + extraMs
        return { q: r.q !== 'missing' && (linkLost || ageMs > timeout) ? 'stale' : r.q, ageMs }
    }
    const FAST = 250, SEGMENT = 1500, CHARGE = 3000, ELCON = 3000
    return {
        ...s,
        can: { ...s.can, receiving: linkLost ? null : false },
        recording: linkLost ? { ...s.recording, state: 'unknown' } : s.recording,
        bms: {
            status: { ...s.bms.status, ...age(s.bms.status, FAST) },
            current: { ...s.bms.current, ...age(s.bms.current, FAST) },
            summary: { ...s.bms.summary, ...age(s.bms.summary, FAST) },
            charge: { ...s.bms.charge, ...age(s.bms.charge, CHARGE) },
        },
        segments: s.segments.map((g) => ({
            ...g,
            summary: age(g.summary, SEGMENT),
            volt: g.volt.map((r) => age(r, SEGMENT)),
            temp: g.temp.map((r) => age(r, SEGMENT)),
        })),
        precharge: { ...s.precharge, ...age(s.precharge, FAST) },
        charger: { ...s.charger, ...age(s.charger, ELCON) },
    }
}
