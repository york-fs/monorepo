/**
 * Session log reader (cm-log v1, docs/log-format.md).
 *
 * Parses the CSV once into columns, builds chart series where anything not
 * fresh is a gap, and rebuilds the live-view Snapshot at any time so the pack
 * drawing can follow the cursor. The original samples are kept untouched;
 * drawing load is bounded separately by decimate().
 */
import { CELL_THERM_END, ELCON_FAULT_MASK, MASTER_FLAG_SEGMENT_ERROR, PACK, isCharging, prechargeFaults } from '@/domain/names'
import type { Quality, Rx, SegmentSnapshot, Snapshot } from '@/telemetry/model'

export interface LogEvent {
    t: number // ms since session start
    type: string
    fields: string[]
}

export interface SessionLog {
    name: string
    header: Map<string, string>
    /** S-row times, ms since session start. */
    t: Float64Array
    /** Column name -> values per S row (NaN = blank). */
    cols: Map<string, Float64Array>
    /** Quality-digit columns (X_vq, X_tq) kept as text. */
    digits: Map<string, string[]>
    events: LogEvent[]
    closed: { t: number; reason: string; fields: string[] } | null
    rtcValid: boolean
    /** Any part of it came from the PC simulator, not the CAN bus. */
    replay: boolean
    /** Wall-clock ms at t = 0, from the header or a later RTC_SET event. */
    startUtcMs: number | null
    durationMs: number
}

export interface Point {
    x: number // seconds since session start
    y: number | null
}

/** A row more than this after the previous one means the recording paused. */
export const GAP_MS = 2500

const Q: Quality[] = ['missing', 'stale', 'fresh']

export function parseLog(name: string, text: string): SessionLog {
    const header = new Map<string, string>()
    const events: LogEvent[] = []
    let closed: SessionLog['closed'] = null
    let columns: string[] = []
    const rows: string[] = []

    // Every record ends with a newline: a last line without one was cut short.
    for (const line of text.slice(0, text.lastIndexOf('\n') + 1).split('\n')) {
        const l = line.replace(/\r$/, '')
        if (!l) continue
        if (l.startsWith('S,')) { rows.push(l); continue }
        const f = l.split(',')
        switch (f[0]) {
            case 'H':
                if (f[1] === 'columns') columns = f.slice(2)
                else header.set(f[1] ?? '', f.slice(2).join(','))
                break
            case 'E':
                events.push({ t: Number(f[1]), type: f[2] ?? '', fields: f.slice(3) })
                break
            case 'C':
                closed = { t: Number(f[1]), reason: f[3] ?? '', fields: f.slice(4) }
                break
        }
    }
    if (!header.get('schema')?.startsWith('cm-log,1')) throw new Error('Not a cm-log v1 session file')
    if (!columns.length) throw new Error('Session file has no column header')

    const n = rows.length
    const t = new Float64Array(n)
    const cols = new Map<string, Float64Array>()
    const digits = new Map<string, string[]>()
    // columns[0] is "S" (the record type), columns[1] is "t_ms".
    // Keep one tokenised row in memory, even for multi-hour files.
    const destinations = columns.map((c, i) => {
        if (i < 2) return null
        if (c.endsWith('_vq') || c.endsWith('_tq')) {
            const values = new Array<string>(n)
            digits.set(c, values)
            return values
        }
        const values = new Float64Array(n)
        cols.set(c, values)
        return values
    })
    for (let k = 0; k < n; k++) {
        const fields = rows[k]!.split(',')
        t[k] = Number(fields[1])
        if (!Number.isFinite(t[k]) || t[k]! < 0 || (k && t[k]! < t[k - 1]!)) throw Error('Invalid sample time')
        for (let i = 2; i < destinations.length; i++) {
            const dest = destinations[i]!
            const value = fields[i] ?? ''
            if (Array.isArray(dest)) dest[k] = value
            else dest[k] = value === '' ? NaN : Number(value)
        }
    }

    const rtcValid = header.get('rtc_valid') === '1'
    const parseUtc = (s: string | undefined) => {
        const ms = s ? Date.parse(s) : NaN
        return Number.isFinite(ms) ? ms : null
    }
    let startUtcMs = rtcValid ? parseUtc(header.get('start_utc')) : null
    // An RTC_SET during the session means the clock was set or corrected (by
    // more than 2 s) after the header was written: the latest one wins, even
    // over a start_utc from a clock that was already valid.
    for (const e of events) {
        if (e.type !== 'RTC_SET') continue
        const ms = parseUtc(e.fields[0])
        if (ms !== null && Number.isFinite(e.t)) startUtcMs = ms - e.t
    }

    const last = Math.max(n ? (t[n - 1] ?? 0) : 0, events.at(-1)?.t ?? 0, closed?.t ?? 0)
    const replay = header.get('source') === 'replay' || events.some((e) => e.type === 'SOURCE' && e.fields[0] === 'replay')
    return { name, header, t, cols, digits, events, closed, rtcValid, replay, startUtcMs, durationMs: last }
}

const col = (log: SessionLog, name: string) => log.cols.get(name) ?? new Float64Array(log.t.length).fill(NaN)

/** A series of one column, only where `q` (a quality column) is fresh; gaps where the recording paused. */
export function series(log: SessionLog, value: (k: number) => number | null): Point[] {
    const out: Point[] = []
    let prev = -Infinity
    for (let k = 0; k < log.t.length; k++) {
        const tk = log.t[k] ?? 0
        if (tk - prev > GAP_MS && out.length) out.push({ x: (prev + 1) / 1000, y: null })
        const v = value(k)
        out.push({ x: tk / 1000, y: v === null || Number.isNaN(v) ? null : v })
        prev = tk
    }
    return out
}

export interface LogSeries {
    maxV: Point[]
    minV: Point[]
    spreadMv: Point[]
    chargerA: Point[]
    chargerV: Point[]
    tractive: Point[]
    hvPos: Point[]
    hvNeg: Point[]
    hotCell: Point[]
    coolCell: Point[]
    hotBalancer: Point[]
}

export function buildSeries(log: SessionLog): LogSeries {
    const measured = (quality: string, key: string, divisor: number) => {
        const q = col(log, quality), values = col(log, key)
        return series(log, k => q[k] === 2 ? values[k]! / divisor : null)
    }
    const sumQ = col(log, 'sum_q')
    const minMv = col(log, 'min_cell_mv')
    const maxMv = col(log, 'max_cell_mv')
    const curQ = col(log, 'cur_q')
    const pos = col(log, 'hv_pos_ma')
    const neg = col(log, 'hv_neg_ma')
    const fresh = (q: Float64Array, k: number) => q[k] === 2

    // Cell / balancer temperatures from fitted segments, fresh groups only.
    const letters = 'ABCDE'.slice(0, PACK.fittedSegments).split('')
    const segTemps = letters.map((L) => ({
        tq: log.digits.get(`${L}_tq`) ?? [],
        ch: Array.from({ length: CELL_THERM_END }, (_, c) => col(log, `${L}_ch${c}_c`)),
    }))
    const tempStat = (k: number, from: number, to: number, pick: (a: number, b: number) => number) => {
        let v: number | null = null
        for (const s of segTemps) {
            const tq = s.tq[k] ?? ''
            for (let c = from; c < to; c++) {
                if (tq[c >> 3] !== '2') continue // that thermistor group isn't fresh
                const x = s.ch[c]?.[k]
                if (x === undefined || Number.isNaN(x)) continue
                v = v === null ? x : pick(v, x)
            }
        }
        return v
    }
    const cellTo = CELL_THERM_END

    return {
        maxV: series(log, (k) => (fresh(sumQ, k) ? (maxMv[k] ?? NaN) / 1000 : null)),
        minV: series(log, (k) => (fresh(sumQ, k) ? (minMv[k] ?? NaN) / 1000 : null)),
        spreadMv: series(log, (k) => (fresh(sumQ, k) ? (maxMv[k] ?? NaN) - (minMv[k] ?? NaN) : null)),
        chargerA: measured('elc_q', 'elc_out_ma', 1000),
        chargerV: measured('elc_q', 'elc_out_mv', 1000),
        tractive: measured('pre_q', 'ts_v', 1),
        hvPos: series(log, (k) => (fresh(curQ, k) ? (pos[k] ?? NaN) / 1000 : null)),
        hvNeg: series(log, (k) => (fresh(curQ, k) ? (neg[k] ?? NaN) / 1000 : null)),
        hotCell: series(log, (k) => tempStat(k, PACK.balancerTherms, cellTo, Math.max)),
        coolCell: series(log, (k) => tempStat(k, PACK.balancerTherms, cellTo, Math.min)),
        hotBalancer: series(log, (k) => tempStat(k, 0, PACK.balancerTherms, Math.max)),
    }
}

/**
 * Bounded draw load: at most ~2 points per bucket (the min and max in time
 * order) inside [xMin, xMax], keeping gaps. One point either side of the
 * window keeps lines running to the edges.
 */
export function decimate(points: Point[], xMin: number, xMax: number, buckets: number): Point[] {
    const inRange: Point[] = []
    let i0 = points.findIndex((p) => p.x >= xMin)
    if (i0 < 0) return []
    if (i0 > 0) i0--
    for (let i = i0; i < points.length; i++) {
        const p = points[i]!
        inRange.push(p)
        if (p.x > xMax) break
    }
    if (inRange.length <= buckets * 2) return inRange
    const out: Point[] = []
    const width = (xMax - xMin) / buckets
    let b = -1
    let lo: Point | null = null
    let hi: Point | null = null
    // Keep the real gap preceding each extremum. Even alternating fresh/stale
    // data needs at most two extrema and two line breaks per pixel bucket.
    let gap: Point | null = null
    let lowGap: Point | null = null
    let highGap: Point | null = null
    let drawnGap: Point | null = null
    const emit = (point: Point, before: Point | null) => {
        if (before && before !== drawnGap) out.push(before)
        drawnGap = before
        out.push(point)
    }
    const flush = () => {
        if (lo && hi) {
            if (lo.x <= hi.x) {
                emit(lo, lowGap)
                if (hi !== lo) emit(hi, highGap)
            } else {
                emit(hi, highGap)
                emit(lo, lowGap)
            }
        }
        lo = hi = null
    }
    for (const p of inRange) {
        const nb = Math.floor((p.x - xMin) / width)
        if (nb !== b) {
            flush()
            b = nb
        }
        if (p.y === null) gap = p
        else {
            if (!lo || p.y < (lo.y ?? Infinity)) { lo = p; lowGap = gap }
            if (!hi || p.y > (hi.y ?? -Infinity)) { hi = p; highGap = gap }
        }
    }
    flush()
    if (gap && gap !== drawnGap) out.push(gap)
    return out
}

/** Index of the last S row at or before t (ms), or -1. */
export function rowAt(log: SessionLog, tMs: number): number {
    let lo = 0
    let hi = log.t.length - 1
    let ans = -1
    while (lo <= hi) {
        const mid = (lo + hi) >> 1
        if ((log.t[mid] ?? 0) <= tMs) {
            ans = mid
            lo = mid + 1
        } else hi = mid - 1
    }
    return ans
}

/**
 * For one message group: the index of the last row at or before each row
 * where the group was fresh (-1 if none yet). Built once per group and kept,
 * so moving the cursor stays cheap on a long session.
 */
const freshIndexCache = new WeakMap<SessionLog, Map<string, Int32Array>>()
function lastFreshIndex(log: SessionLog, key: string, isFresh: (k: number) => boolean): Int32Array {
    let byKey = freshIndexCache.get(log)
    if (!byKey) freshIndexCache.set(log, (byKey = new Map()))
    let a = byKey.get(key)
    if (!a) {
        a = new Int32Array(log.t.length)
        let last = -1
        for (let k = 0; k < a.length; k++) a[k] = last = isFresh(k) ? k : last
        byKey.set(key, a)
    }
    return a
}

/**
 * The state at time t (ms) as a live-view Snapshot: the latest row at or
 * before t, with each group's logged quality. If that row is older than the
 * recording's 1 s cadence allows (a pause, or t before the first row), every
 * group is stale or missing, so nothing old is shown as fresh. A stale
 * group's age runs from the last row where it was fresh, not from this row.
 */
export function snapshotAt(log: SessionLog, tMs: number): Snapshot | null {
    const k = rowAt(log, tMs)
    if (k < 0) return null
    const age = tMs - (log.t[k] ?? 0)
    const expired = age > GAP_MS
    const v = (name: string): number | null => {
        const x = log.cols.get(name)?.[k]
        return x === undefined || Number.isNaN(x) ? null : x
    }
    const rxOf = (q: Quality, key: string, isFresh: (k: number) => boolean): Rx => {
        if (q === 'missing') return { q, ageMs: null }
        if (q === 'fresh') return { q: expired ? 'stale' : q, ageMs: age }
        const j = lastFreshIndex(log, key, isFresh)[k] ?? -1
        return { q, ageMs: j < 0 ? null : tMs - (log.t[j] ?? 0) }
    }
    const rx = (qName: string): Rx => {
        const qCol = log.cols.get(qName)
        return rxOf(Q[v(qName) ?? 0] ?? 'missing', qName, (j) => qCol?.[j] === 2)
    }
    const digitRx = (name: string, s: string, i: number): Rx => {
        const all = log.digits.get(name)
        return rxOf(Q[Number(s[i] ?? '0')] ?? 'missing', `${name}#${i}`, (j) => all?.[j]?.[i] === '2')
    }
    const segments: SegmentSnapshot[] = Array.from({ length: PACK.drawnSegments }, (_, s) => {
        const L = 'ABCDEF'[s] ?? ''
        if (s >= PACK.fittedSegments) {
            const none: Rx = { q: 'missing', ageMs: null }
            return {
                summary: none,
                flags: 0,
                degraded: 0,
                balance: 0,
                volt: [none, none, none, none],
                temp: [none, none, none],
                cellMv: Array(16).fill(null),
                thermC: Array(24).fill(null),
            }
        }
        const vq = log.digits.get(`${L}_vq`)?.[k] ?? ''
        const tq = log.digits.get(`${L}_tq`)?.[k] ?? ''
        return {
            summary: rx(`${L}_q`),
            flags: v(`${L}_flags`) ?? 0,
            degraded: v(`${L}_degraded`) ?? 0,
            balance: v(`${L}_balance`) ?? 0,
            volt: [0, 1, 2, 3].map((i) => digitRx(`${L}_vq`, vq, i)),
            temp: [0, 1, 2].map((i) => digitRx(`${L}_tq`, tq, i)),
            cellMv: Array.from({ length: 16 }, (_, c) => (c < PACK.cells ? v(`${L}_c${c}_mv`) : null)),
            thermC: Array.from({ length: 24 }, (_, c) => (c < CELL_THERM_END ? v(`${L}_ch${c}_c`) : null)),
        }
    })
    return {
        tMs,
        firmware: log.header.get('firmware') ?? null,
        source: log.replay ? 'replay' : 'can',
        can: { bitrate: 0, receiving: true, errorPassive: false, busOff: false },
        recording: { state: 'recording', session: Number(log.header.get('session') ?? 0), rtcValid: log.rtcValid },
        bms: {
            status: { ...rx('bms_q'), flags: v('bms_flags') ?? 0, i2cErrors: v('i2c_errors') ?? 0 },
            current: { ...rx('cur_q'), hvPosMa: v('hv_pos_ma'), hvNegMa: v('hv_neg_ma') },
            summary: {
                ...rx('sum_q'),
                minMv: v('min_cell_mv'),
                maxMv: v('max_cell_mv'),
                minC: v('min_temp_c'),
                maxC: v('max_temp_c'),
            },
            charge: { ...rx('chg_q'), state: v('chg_state') },
        },
        segments,
        precharge: {
            ...rx('pre_q'),
            prechargeV: v('pc_v'),
            tractiveV: v('ts_v'),
            flags: v('pre_flags') ?? 0,
            faults: null,
            relays: v('pre_relays') ?? 0,
            state: v('pre_state'),
        },
        // Elcon charger columns exist from STM32 0.5.0; older logs read as missing.
        charger: {
            ...rx('elc_q'),
            outV: v('elc_out_mv') === null ? null : (v('elc_out_mv') ?? 0) / 1000,
            outA: v('elc_out_ma') === null ? null : (v('elc_out_ma') ?? 0) / 1000,
            flags: v('elc_flags') ?? 0,
        },
    }
}

/**
 * Precharge faults as PRE_FAULTS events, one per change. The logged PRECHARGE
 * events are not enough: whether a closed AIR is a fault depends on the BMS
 * charging, so an AIR that stays closed after a charge changes no flag.
 */
export function prechargeFaultEvents(log: SessionLog): LogEvent[] {
    const out: LogEvent[] = []
    const logged = log.events.filter((e) => e.type === 'PRECHARGE')
    const q = col(log, 'pre_q'), flags = col(log, 'pre_flags'), chgQ = col(log, 'chg_q'), chg = col(log, 'chg_state')
    const eventFlags = (e: LogEvent) => Number(e.fields[2]?.replace('flags=', ''))
    let charging = -Infinity, last = 0, next = 0
    const report = (t: number, raw: number) => {
        const bits = prechargeFaults(raw, (t - charging) / 1000)
        if (bits !== last) out.push({ t, type: 'PRE_FAULTS', fields: [String(bits)] })
        last = bits
    }
    for (let k = 0; k < log.t.length; k++) {
        const t = log.t[k]!
        if (chgQ[k] === 2 && isCharging(chg[k])) charging = t
        for (; next < logged.length && logged[next]!.t <= t; next++)
            report(logged[next]!.t, eventFlags(logged[next]!))
        if (q[k] === 2) report(t, flags[k]!)
    }
    for (; next < logged.length; next++) report(logged[next]!.t, eventFlags(logged[next]!))
    return out
}

/**
 * The fault bits an event reports, or null for other events. BMS SegmentError
 * (bit 8) is left out: it only summarises the segment flags, which have their
 * own events.
 */
export function faultBits(e: LogEvent): number | null {
    const bits = (field: string | undefined, mask = 0xffff) => {
        const flags = Number(field?.replace('flags=', ''))
        return Number.isFinite(flags) ? flags & mask : null
    }
    switch (e.type) {
        case 'BMS_FLAGS': return bits(e.fields[0], ~(1 << MASTER_FLAG_SEGMENT_ERROR))
        case 'SEG_FLAGS': return bits(e.fields[1])
        case 'CHARGER': return bits(e.fields[0], ELCON_FAULT_MASK)
        case 'PRE_FAULTS': return bits(e.fields[0])
        default: return null
    }
}

/** Events worth a marker and a jump button. Whether a fault event is new or
 *  a clear is decided against the previous bits (see HistoryView). */
export function markerKind(e: LogEvent): 'mark' | 'fault' | 'clear' | 'charge' | 'balance' | null {
    if (e.type === 'BALANCE') return 'balance'
    if (e.type === 'MARK') return 'mark'
    if (e.type === 'CHARGE_STATE') return 'charge'
    const bits = faultBits(e)
    if (bits !== null) return bits ? 'fault' : 'clear'
    return null
}

export function fmtElapsed(ms: number): string {
    const s = Math.max(0, Math.floor(ms / 1000))
    const h = Math.floor(s / 3600)
    const m = Math.floor((s % 3600) / 60)
    const ss = String(s % 60).padStart(2, '0')
    return h ? `${h}:${String(m).padStart(2, '0')}:${ss}` : `${m}:${ss}`
}
