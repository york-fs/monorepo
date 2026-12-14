import { ref } from 'vue'
import { decimate, type Point } from './log'

const CAPACITY = 86400
const BLOCK = 256
export const metrics = ['high', 'low', 'spread', 'positive', 'negative', 'hot', 'cool', 'balancer', 'chargerV', 'chargerA', 'tractive'] as const
export type Metric = typeof metrics[number]
export interface Sample {
    ms: number
    generation: number
    sequence: number
    replay: boolean
    mock?: boolean
    phase: number // 0 unknown, 1 CC, 2 CV, 3 complete
    session: number | null
    faults: number[] // BMS, segments combined, precharge, charger
    balance: number[] // -1 unknown
    detail?: { mv: (number | null)[]; temp: (number | null)[] } // local preview only
    // Quality codes follow J1, with separate coverage for the two sensor types.
    q: number[]
    cells: number
    balancers: number
    values: Record<Metric, number>
}

export function decode(view: DataView, i: number): Sample {
    const low = view.getUint16(i + 16, true), high = view.getUint16(i + 18, true)
    const u16 = (offset: number) => view.getUint16(i + offset, true)
    return {
        phase: view.getUint8(i + 58),
        session: view.getUint8(i + 63) === 3 ? u16(46) : null,
        faults: [u16(42), u16(30), u16(44), view.getUint8(i + 61)],
        balance: Array.from({ length: 5 }, (_, k) => view.getInt16(i + 48 + k * 2, true)),
        generation: view.getUint32(i, true), ms: view.getUint32(i + 4, true),
        sequence: view.getUint32(i + 32, true), replay: !!view.getUint8(i + 29),
        cells: view.getUint8(i + 27), balancers: view.getUint8(i + 28),
        q: [23, 24, 25, 26, 59, 60, 62].map(k => view.getUint8(i + k)),
        values: {
            chargerV: u16(36) / 10, chargerA: u16(38) / 10, tractive: u16(40),
            low: low / 1000, high: high / 1000, spread: high - low,
            positive: view.getInt32(i + 8, true) / 1000, negative: view.getInt32(i + 12, true) / 1000,
            cool: view.getInt8(i + 20), hot: view.getInt8(i + 21), balancer: view.getInt8(i + 22),
        },
    }
}
export const group: Record<Metric, number> = { high: 0, low: 0, spread: 0, positive: 1, negative: 1, hot: 2, cool: 2, balancer: 3, chargerV: 4, chargerA: 4, tractive: 5 }
interface Block {
    rows: (Sample | undefined)[]
    // Cache extrema for broad views. Only the block receiving data is rebuilt.
    cache: Map<number, Record<Metric, Point[]>>
}
export function useRollingHistory(remote: boolean) {
    const blocks = new Map<number, Block>()
    const revision = ref(0), epoch = ref(0), newest = ref(-1), status = ref('')
    let generation = 0, latestSequence = 0, lastSocketSecond = -1
    let verifiedThrough = -1
    let windowSeconds = 600, loadedWindow = -1
    let request: AbortController | undefined
    let retry: ReturnType<typeof setTimeout> | undefined
    let online = false
    let missedAfter: number | undefined

    function reset(gen: number) {
        request?.abort()
        clearTimeout(retry)
        blocks.clear()
        generation = gen
        epoch.value++
        newest.value = -1
        loadedWindow = -1
        latestSequence = 0
        verifiedThrough = -1
        missedAfter = undefined
        lastSocketSecond = -1
        revision.value++
    }
    function put(s: Sample) {
        const second = Math.floor(s.ms / 1000)
        if (second <= newest.value - CAPACITY) return
        const key = Math.floor(second / BLOCK)
        let block = blocks.get(key)
        if (!block) {
            block = { rows: [], cache: new Map() }
            blocks.set(key, block)
        }
        if (block.rows[second % BLOCK]) return
        block.rows[second % BLOCK] = s
        block.cache.clear()
        blocks.get(key + 1)?.cache.clear()
        if (second > newest.value) {
            newest.value = second
            for (const id of blocks.keys()) if ((id + 1) * BLOCK <= second - CAPACITY + 1) blocks.delete(id)
        }
    }
    function at(second: number) {
        const t = Math.floor(second)
        if (t < 0 || t <= newest.value - CAPACITY) return undefined
        return blocks.get(Math.floor(t / BLOCK))?.rows[t % BLOCK]
    }
    function oldest() {
        let t = Infinity
        for (const [key, block] of blocks) {
            const i = block.rows.findIndex((row, i) => !!row && key * BLOCK + i > newest.value - CAPACITY)
            if (i >= 0) t = Math.min(t, key * BLOCK + i)
        }
        return Number.isFinite(t) ? t : 0
    }

    async function sync(since?: number) {
        if (!remote || !online) return
        request?.abort()
        clearTimeout(retry)
        const controller = new AbortController()
        request = controller
        let through: number | undefined
        let expected = generation
        let after = since
        let count = 0 // samples received in this sync
        const requestedWindow = windowSeconds
        status.value = 'Loading history…'
        try {
            for (;;) {
                const query = new URLSearchParams({ window: String(since === undefined ? requestedWindow : 0) })
                if (expected) query.set('g', String(expected))
                if (after !== undefined && after >= 0) query.set('since', String(after))
                if (through !== undefined) query.set('through', String(through))
                const r = await fetch('/api/history?' + query, { signal: controller.signal, cache: 'no-store' })
                if (controller.signal.aborted) return
                if (r.status === 409) {
                    reset(0)
                    void sync()
                    return
                }
                if (r.status === 503) { status.value = 'Rolling history unavailable · showing live samples'; return }
                if (!r.ok) throw Error('History request failed')
                const page = new DataView(await r.arrayBuffer())
                if (controller.signal.aborted) return
                const u32 = (i: number) => page.getUint32(i, true)
                if (page.byteLength < 32 || u32(0) !== 0x31484d43 || u32(24) !== 64 ||
                    u32(16) > 4096 || page.byteLength !== 32 + u32(16) * 64 ||
                    (expected && u32(4) !== expected)) throw Error('Invalid history page')
                if (generation && generation !== u32(4)) {
                    void sync()
                    return
                }
                generation = expected = u32(4)
                through = u32(8)
                count += u32(16)
                for (let i = 32; i < page.byteLength; i += 64) put(decode(page, i))
                revision.value++
                if (!u32(20)) break
                if (after !== undefined && u32(12) <= after) throw Error('Invalid continuation')
                after = u32(12)
            }
            if (since === undefined) loadedWindow = Math.max(loadedWindow, requestedWindow || CAPACITY)
            // Only samples actually received prove anything: an empty first page
            // must not mark uptime second 0 as covered.
            if (count > 0) verifiedThrough = Math.max(verifiedThrough, through ?? -1)
            status.value = ''
            if (missedAfter !== undefined) {
                const sinceGap = missedAfter
                missedAfter = undefined
                void sync(sinceGap)
            }
        } catch {
            if (controller.signal.aborted) return
            status.value = 'History interrupted · retrying'
            retry = setTimeout(() => void sync(since), 2000)
        } finally {
            if (request === controller) request = undefined
        }
    }

    function select(seconds: number) {
        windowSeconds = seconds
        if ((seconds || CAPACITY) > loadedWindow) void sync()
    }
    function connection(open: boolean) {
        online = open
        if (open) void sync(loadedWindow >= (windowSeconds || CAPACITY) ? verifiedThrough : undefined)
        else { request?.abort(); clearTimeout(retry); status.value = 'Reconnecting…' }
    }
    function append(s: Sample) {
        const restarted = generation !== 0 && generation !== s.generation
        if (restarted) reset(s.generation)
        generation = s.generation
        if (latestSequence === s.sequence) return
        const second = Math.floor(s.ms / 1000)
        // Between WebSocket samples, a skipped sequence number is a gap. For the
        // first one, compare with what the history sync covered: snapshots can
        // be coalesced on the ESP32 before the socket is even read.
        const gap = latestSequence > 0 ? s.sequence > latestSequence + 1 : verifiedThrough >= 0 && second > verifiedThrough + 1
        const previous = latestSequence > 0 ? lastSocketSecond : verifiedThrough
        latestSequence = s.sequence
        lastSocketSecond = second
        put(s)
        revision.value++
        if (restarted) void sync()
        else if (gap) {
            if (request) missedAfter = Math.min(missedAfter ?? previous, previous)
            else void sync(loadedWindow < 0 ? undefined : Math.min(previous, verifiedThrough))
        } else if (!request && !status.value && loadedWindow >= 0) verifiedThrough = lastSocketSecond
    }
    function wire(encoded: string) {
        if (encoded.length !== 88) return
        const bytes = Uint8Array.from(atob(encoded), ch => ch.charCodeAt(0))
        if (bytes.length === 64) append(decode(new DataView(bytes.buffer), 0))
    }
    function traces(min: number, max: number) {
        const result = Object.fromEntries(metrics.map(m => [m, []])) as unknown as Record<Metric, Point[]>
        const stride = max - min > 16000 ? 32 : max - min > 3000 ? 8 : 1
        const first = Math.max(0, Math.floor(min / BLOCK))
        let previousEnd = -1
        for (let key = first; key <= Math.floor(max / BLOCK); key++) {
            const block = blocks.get(key)
            if (!block) continue
            let series = block.cache.get(stride)
            if (!series) {
                series = {} as Record<Metric, Point[]>
                for (const m of metrics) {
                    const points: Point[] = []
                    let prev: Sample | undefined = at(key * BLOCK - 1)
                    block.rows.forEach((s, i) => {
                        if (!s) return
                        const x = key * BLOCK + i
                        if (!prev || Math.floor(prev.ms / 1000) + 1 !== x || prev.replay !== s.replay || prev.session !== s.session)
                            points.push({ x: x - 0.01, y: null })
                        points.push({ x, y: s.q[group[m]] === 2 ? s.values[m] : null })
                        prev = s
                    })
                    series[m] = stride === 1 ? points : decimate(points, key * BLOCK, (key + 1) * BLOCK, BLOCK / stride)
                }
                block.cache.set(stride, series)
            }
            for (const m of metrics) {
                if (previousEnd >= 0 && key > previousEnd + 1) result[m].push({ x: key * BLOCK - 1, y: null })
                result[m].push(...series[m])
            }
            previousEnd = key
        }
        return result
    }
    function samples(min: number, max: number) {
        revision.value
        const rows: Sample[] = []
        for (let t = Math.max(0, Math.ceil(min), newest.value - CAPACITY + 1); t <= Math.min(max, newest.value); t++) {
            const row = at(t)
            if (row) rows.push(row)
        }
        return rows
    }
    return { remote, samples, revision, epoch, newest, status, oldest, at, traces, select, append, wire, connection }
}
export type RollingHistory = ReturnType<typeof useRollingHistory>
