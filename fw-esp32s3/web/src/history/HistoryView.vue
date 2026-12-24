<script setup lang="ts">
import { traceColor } from '@/theme'
import type { Phase } from './observations'
import { computed, shallowRef, onBeforeUnmount, onMounted, reactive, ref, type CSSProperties } from 'vue'
import FaultBanner from '@/components/FaultBanner.vue'
import QualityTag from '@/components/QualityTag.vue'
import PackTop from '@/components/PackTop.vue'
import SegmentSides from '@/components/SegmentSides.vue'
import { overview } from '@/domain/derived'
import {
    CHARGE_STATES,
    ELCON_FLAGS,
    MASTER_FLAGS,
    PACK,
    PRECHARGE_FLAGS,
    PRECHARGE_STATES,
    SEGMENT_FLAGS,
    SEGMENT_LETTERS,
    flagNames,
    fmtAmps,
    fmtVolts,
} from '@/domain/names'
import HistoryChart, { type Marker, type Trace } from './HistoryChart.vue'
import { GAP_MS, buildSeries, parseLog, type LogSeries, faultBits, fmtElapsed, markerKind, prechargeFaultEvents, snapshotAt, type LogEvent, type SessionLog } from './log'
import { summarise, type StatGroup } from './summary'

// Session viewer: charts on one time axis (seconds since session start), a
// shared cursor, and the pack as it stood at the cursor.
const props = defineProps<{ log: SessionLog }>()
const emit = defineEmits<{ close: []; live: [] }>()

const end = Math.max(1, props.log.durationMs / 1000)
const range = reactive({ min: 0, max: end })
// ?at=<seconds> opens the session with the cursor at that moment (links, bookmarks).
const cursor = ref(Math.min(end, Math.max(0, Number(new URLSearchParams(location.search).get('at') ?? 0) || 0)))
const segment = ref(0)
const s = buildSeries(props.log)

/* ---- events and markers ---- */
type Kind = NonNullable<ReturnType<typeof markerKind>>
interface Mk {
    t: number
    kind: Kind
    label: string
    e: LogEvent
}
const FAULT_SOURCES: Record<string, [string, readonly string[]]> = {
    BMS_FLAGS: ['BMS', MASTER_FLAGS],
    SEG_FLAGS: ['Seg', SEGMENT_FLAGS],
    CHARGER: ['Charger', ELCON_FLAGS],
    PRE_FAULTS: ['Precharge', PRECHARGE_FLAGS],
}
const events = [...props.log.events, ...prechargeFaultEvents(props.log)].sort((a, b) => a.t - b.t)
const showBalance = ref(false)
const markers = computed<Mk[]>(() => {
    const out: Mk[] = []
    // Fault bits last reported per source, so a new fault on a source that is
    // already faulted still gets its own marker, and only an all-clear ends it.
    const prev = new Map<string, number>()
    for (const e of events) {
        const k = markerKind(e)
        if (!k) continue
        if (k === 'balance') {
            if (!showBalance.value) continue
            const mask = Number(e.fields[1])
            if (!Number.isInteger(mask)) continue
            const cells = Array.from({ length: PACK.cells }, (_, c) => c).filter(c => mask & (1 << c))
            out.push({ t: e.t, kind: k, label: 'Balance · ' + e.fields[0] + ' · ' +
                (cells.map(c => 'C' + c).join(', ') || 'off'), e })
        } else if (k === 'fault' || k === 'clear') {
            const bits = faultBits(e) ?? 0
            const [source, names] = FAULT_SOURCES[e.type]!
            const who = e.type === 'SEG_FLAGS' ? `${source} ${e.fields[0]}` : source
            const was = prev.get(who) ?? 0
            prev.set(who, bits)
            const added = bits & ~was
            if (added) out.push({ t: e.t, kind: 'fault', label: `${who}: ${flagNames(added, names).join('; ')}`, e })
            else if (!bits && was) out.push({ t: e.t, kind: 'clear', label: `${who}: fault cleared`, e })
        } else if (k === 'mark') out.push({ t: e.t, kind: k, label: `Mark ${e.fields[0] ?? ''}`, e })
        else out.push({ t: e.t, kind: k, label: `Charge state ${e.fields[0] ?? ''}`, e })
    }
    return out
})
const chartMarkers = computed<Marker[]>(() =>
    markers.value.map((m) => ({ x: m.t / 1000, kind: m.kind, label: m.kind === 'mark' ? `M${m.e.fields[0] ?? ''}` : undefined })),
)
const eventLimit = ref(250)
const filter = ref<'all' | Kind>('all')
const visible = computed(() =>
    markers.value.filter((m) => filter.value === 'all' || m.kind === filter.value || (filter.value === 'fault' && m.kind === 'clear')),
)

/* ---- whole-session summary (clicking a time moves the cursor there) ---- */
const summary = computed<StatGroup[]>(() => {
    const times = (k: Kind) => markers.value.filter((m) => m.kind === k).map((m) => m.t / 1000)
    return summarise(props.log, s, { faults: times('fault'), marks: times('mark') })
})

function setCursor(x: number) {
    cursor.value = Math.min(end, Math.max(0, x))
    if (cursor.value < range.min || cursor.value > range.max) {
        const w = range.max - range.min
        range.min = Math.max(0, cursor.value - w / 2)
        range.max = Math.min(end, range.min + w)
    }
}
function jump(dir: 1 | -1) {
    const list = visible.value
    const t = Math.round(cursor.value * 1000)
    const next = dir > 0 ? list.find((m) => m.t > t + 1) : [...list].reverse().find((m) => m.t < t - 1)
    if (next) setCursor(next.t / 1000)
}
function setRange(min: number, max: number) {
    const width = Math.min(end, Math.max(1, max - min))
    range.min = Math.min(end - width, Math.max(0, min))
    range.max = range.min + width
}
function resetZoom() {
    range.min = 0
    range.max = end
}
function pan(dir: 1 | -1) {
    const w = range.max - range.min
    const d = (w / 2) * dir
    const min = Math.min(Math.max(0, range.min + d), end - w)
    range.min = min
    range.max = min + w
}
function key(ev: KeyboardEvent) {
    if (['INPUT', 'SELECT'].includes((ev.target as HTMLElement)?.tagName)) return
    if (ev.altKey || ev.ctrlKey || ev.metaKey) return // browser back/forward, word jumps...
    if (ev.key === 'ArrowRight' || ev.key === 'ArrowLeft') {
        setCursor(cursor.value + (ev.key === 'ArrowRight' ? 1 : -1) * (ev.shiftKey ? 10 : 1))
        ev.preventDefault()
    }
}
onMounted(() => window.addEventListener('keydown', key))
onBeforeUnmount(() => window.removeEventListener('keydown', key))

/* ---- charts ---- */
const comparison = shallowRef<{ name: string; data: LogSeries } | null>(null)
const compareError = ref('')
async function compare(event: Event) {
    const input = event.target as HTMLInputElement
    const file = input.files?.[0]
    if (!file) return
    input.value = ''
    compareError.value = ''
    try {
        const other = parseLog(file.name, await file.text())
        if (other.header.get('pack_map') !== props.log.header.get('pack_map')) throw Error('Different pack maps')
        if (!other.t.length) throw Error('No samples')
        comparison.value = { name: file.name, data: buildSeries(other) }
    } catch (error) { compareError.value = (error as Error).message }
}
const phases = computed(() => {
    const out: Phase[] = []
    const q = props.log.cols.get('chg_q'), values = props.log.cols.get('chg_state')
    props.log.t.forEach((ms, i) => {
        const value = values?.[i]
        if (q?.[i] !== 2 || value === undefined || !CHARGE_STATES[value]) return
        const start = ms / 1000
        const next = props.log.t[i + 1]
        const stop = Math.min(end, next !== undefined && next - ms <= GAP_MS ? next / 1000 : start + 1)
        const prev = out.at(-1)
        if (prev && prev.phase === value + 1 && prev.end === start) prev.end = stop
        else out.push({ start, end: stop, phase: value + 1 })
    })
    return out
})
type Line = [keyof LogSeries, string, string, Trace['fill']?, number[]?]
function traces(lines: Line[]) {
    return computed(() => {
        const result: Trace[] = lines.map(([key, label, color, fill, dash]) => ({
            label, points: s[key], color, fill, dash, fillColor: 'rgba(31,95,191,0.13)',
        }))
        const other = comparison.value
        if (other) lines.forEach(([key, name], i) => result.push({
            label: 'Compare · ' + name, points: other.data[key], width: 1.5, dash: [3, 4],
            color: ['#ab5414', '#7541ac', '#5f6670'][i]!,
        }))
        return result
    })
}
const voltTraces = traces([['maxV', 'Highest cell', '#1f5fbf'], ['minV', 'Lowest cell', '#087c83', 'previous']])
const spreadTraces = traces([['spreadMv', 'Spread', '#1f5fbf']])
const outputTraces = traces([['tractive', 'Tractive', '#1f5fbf'], ['chargerV', 'Charger output', '#5f6670']])
const currentTraces = traces([['hvPos', 'HV+ sensor', '#1f5fbf'], ['hvNeg', 'HV- sensor', '#087c83', undefined, [6,4]],
    ['chargerA', 'Charger output', '#7541ac']])
const tempTraces = traces([['hotCell', 'Hottest cell sensor', '#1f5fbf'], ['coolCell', 'Coolest cell sensor', '#087c83', 'previous'],
    ['hotBalancer', 'Hottest balancer', '#7541ac', undefined, [4,3]]])

const big = reactive<Record<string, boolean>>({})
const full = ref<string | null>(null)
const cards = reactive<Record<string, HTMLElement | null>>({})
// Not offered where the page can't go fullscreen (iPhone Safari).
const canFullscreen = !!document.fullscreenEnabled
function toggleFull(id: string) {
    if (document.fullscreenElement) document.exitFullscreen()
    else cards[id]?.requestFullscreen?.()
}
function onFsChange() {
    full.value = document.fullscreenElement ? (Object.keys(cards).find((k) => cards[k] === document.fullscreenElement) ?? null) : null
}
const viewportH = ref(window.innerHeight)
const onResize = () => (viewportH.value = window.innerHeight)
onMounted(() => {
    document.addEventListener('fullscreenchange', onFsChange)
    window.addEventListener('resize', onResize)
})
onBeforeUnmount(() => {
    document.removeEventListener('fullscreenchange', onFsChange)
    window.removeEventListener('resize', onResize)
})
/**
 * Chart height. Fullscreen fills the screen below the card's head and legend;
 * `share` splits it when a card stacks two charts (cell voltage over spread).
 */
const h = (id: string, normal: number, share = 1) =>
    full.value === id ? Math.max(120, Math.floor((viewportH.value - 170) * share)) : big[id] ? normal * 2 : normal

/* ---- state at the cursor ---- */
// Whole milliseconds: 1.001 s * 1000 is 1000.9999999999999, which would read the row before.
const snap = computed(() => snapshotAt(props.log, Math.round(cursor.value * 1000)))
const o = computed(() => (snap.value ? overview(snap.value) : null))
const fresh = (q: string | undefined) => q === 'fresh'

/* ---- header ---- */
const startText = computed(() => {
    const u = props.log.startUtcMs
    return u === null ? 'Clock not set when recorded' : new Date(u).toLocaleString()
})
const cursorWall = computed(() => {
    const u = props.log.startUtcMs
    return u === null ? '' : new Date(u + cursor.value * 1000).toLocaleTimeString()
})
const closeInfo = computed(() => {
    const c = props.log.closed
    if (!c) return null
    const f = Object.fromEntries(c.fields.map((x) => x.split('=') as [string, string]))
    return { reason: c.reason, dropped: Number(f.dropped ?? 0) }
})
const legend = (t: Trace): CSSProperties => ({ borderTopColor: traceColor(t.color), borderTopStyle: t.dash ? 'dashed' : 'solid' })
</script>

<template>
    <main class="page">
        <section class="card head">
            <div>
                <div class="title">
                    Session {{ log.name.replace(/\.CSV$/i, '') }}
                    <span v-if="closeInfo" class="chip ok">Complete</span>
                    <span v-else class="chip warn">Incomplete: no close record (power loss or card removed)</span>
                    <span v-if="log.replay" class="chip amber">Replay data</span>
                </div>
                <div class="facts">
                    <span>Started {{ startText }}</span>
                    <span>Length {{ fmtElapsed(log.durationMs) }}</span>
                    <span>{{ log.t.length }} samples, {{ log.events.length }} events</span>
                    <span v-if="closeInfo">Closed: {{ closeInfo.reason }}, {{ closeInfo.dropped }} dropped</span>
                    <span>Pack map {{ log.header.get('pack_map') }}</span>
                </div>
            </div>
            <div class="head-actions">
                <input ref="compareInput" type="file" accept=".csv" hidden @change="compare" />
                <button @click="($refs.compareInput as HTMLInputElement).click()">Compare with CSV</button>
                <button v-if="comparison" @click="comparison = null">Remove overlay</button>
                <button @click="emit('close')">All sessions</button>
                <button class="primary" @click="emit('live')">Return to live</button>
            </div>
        </section>

        <section class="card">
            <div class="card-head"><span class="ttl">Summary</span><span class="hint">click a time to move the cursor there</span></div>
            <div class="summary">
                <div v-for="g in summary" :key="g.title" class="sgroup">
                    <h3>{{ g.title }}</h3>
                    <dl>
                        <template v-for="st in g.stats" :key="st.label">
                            <dt>{{ st.label }}</dt>
                            <dd>
                                <span class="num">{{ st.value }}</span>
                                <span v-if="st.where" class="where">{{ st.where }}</span>
                                <button v-if="st.at !== undefined" class="at num" @click="setCursor(st.at)">at {{ fmtElapsed(st.at * 1000) }}</button>
                            </dd>
                        </template>
                    </dl>
                    <p v-if="g.note" class="hint">{{ g.note }}</p>
                </div>
            </div>
        </section>

        <div v-if="compareError" role="alert">{{ compareError }}</div>
        <div v-if="comparison" class="card">Overlay · {{ comparison.name }} · dashed traces aligned by elapsed time.
            The summary, events, phase shading and pack reflect {{ log.name }}.</div>
        <section class="toolbar card">
            <div class="group">
                <button title="Show the whole session" @click="resetZoom">Reset zoom</button>
                <button title="Pan left" @click="pan(-1)">◀</button>
                <button title="Pan right" @click="pan(1)">▶</button>
                <span class="hint">Shading · blue CC, purple CV, green Complete</span>
                <span class="hint">Ctrl+wheel or pinch to zoom, Shift+drag to pan, click or drag to move the cursor</span>
            </div>
            <div class="group">
                <label><input v-model="showBalance" type="checkbox" /> Balance ticks above plots</label>
                <select v-model="filter" aria-label="Events to jump between">
                    <option value="all">All events</option>
                    <option value="mark">Marks</option>
                    <option value="fault">Faults</option>
                    <option value="charge">Charge state</option>
                </select>
                <button @click="jump(-1)">◀ Previous</button>
                <button @click="jump(1)">Next ▶</button>
                <span class="cursor num">Cursor {{ fmtElapsed(cursor * 1000) }}<template v-if="cursorWall"> · {{ cursorWall }}</template></span>
            </div>
        </section>

        <div class="layout">
            <div class="charts">
                <section class="card chart-card">
                    <div class="card-head">Tractive and charger voltage</div>
                    <ul class="legend">
                        <li v-for="t in outputTraces" :key="t.label"><span class="sw" :style="legend(t)" />{{ t.label }}</li>
                    </ul>
                    <HistoryChart :traces="outputTraces" :range="range" :cursor="cursor" :markers="chartMarkers" :phases="phases"
                        y-label="Voltage (V)" :y-decimals="1" unit="V" :height="210" :min-span="2"
                        x-title="Time since session start" @cursor="setCursor" @range="setRange" />
                </section>
                <section :ref="(el) => (cards.volt = el as HTMLElement)" class="card chart-card">
                    <div class="card-head">
                        <span class="ttl">Cell voltage: highest and lowest, spread shaded</span>
                        <span class="btns">
                            <button @click="big.volt = !big.volt">{{ big.volt ? 'Smaller' : 'Expand' }}</button>
                            <button v-if="canFullscreen" @click="toggleFull('volt')">Fullscreen</button>
                        </span>
                    </div>
                    <ul class="legend">
                        <li v-for="t in voltTraces" :key="t.label"><span class="sw" :style="legend(t)" />{{ t.label }}</li>
                        <li><span class="sw fill" />Spread between them</li>
                    </ul>
                    <HistoryChart
                        :traces="voltTraces" :range="range" :cursor="cursor" :markers="chartMarkers" :phases="phases"
                        y-label="Cell voltage (V)" :y-decimals="3" unit="V" :height="h('volt', 260, 0.62)" :min-span="0.05" hide-x
                        @cursor="setCursor" @range="setRange"
                    />
                    <HistoryChart
                        :traces="spreadTraces" :range="range" :cursor="cursor" :markers="chartMarkers" :phases="phases"
                        y-label="Spread (mV)" :y-decimals="0" unit="mV" :height="h('volt', 150, 0.38)" :min-span="20"
                        x-title="Time since session start"
                        @cursor="setCursor" @range="setRange"
                    />
                </section>

                <section :ref="(el) => (cards.cur = el as HTMLElement)" class="card chart-card">
                    <div class="card-head">
                        <span class="ttl">Pack current <span class="hint">(sign not yet confirmed)</span></span>
                        <span class="btns">
                            <button @click="big.cur = !big.cur">{{ big.cur ? 'Smaller' : 'Expand' }}</button>
                            <button v-if="canFullscreen" @click="toggleFull('cur')">Fullscreen</button>
                        </span>
                    </div>
                    <ul class="legend">
                        <li v-for="t in currentTraces" :key="t.label"><span class="sw" :style="legend(t)" />{{ t.label }}</li>
                    </ul>
                    <HistoryChart
                        :traces="currentTraces" :range="range" :cursor="cursor" :markers="chartMarkers" :phases="phases"
                        y-label="Current (A)" :y-decimals="1" unit="A" :height="h('cur', 220)" :min-span="2"
                        x-title="Time since session start"
                        @cursor="setCursor" @range="setRange"
                    />
                </section>

                <section :ref="(el) => (cards.temp = el as HTMLElement)" class="card chart-card">
                    <div class="card-head">
                        <span class="ttl">Temperatures</span>
                        <span class="btns">
                            <button @click="big.temp = !big.temp">{{ big.temp ? 'Smaller' : 'Expand' }}</button>
                            <button v-if="canFullscreen" @click="toggleFull('temp')">Fullscreen</button>
                        </span>
                    </div>
                    <ul class="legend">
                        <li v-for="t in tempTraces" :key="t.label"><span class="sw" :style="legend(t)" />{{ t.label }}</li>
                    </ul>
                    <HistoryChart
                        :traces="tempTraces" :range="range" :cursor="cursor" :markers="chartMarkers" :phases="phases"
                        y-label="Temperature (°C)" :y-decimals="0" unit="°C" :height="h('temp', 220)" :min-span="10"
                        x-title="Time since session start"
                        @cursor="setCursor" @range="setRange"
                    />
                </section>

                <p class="hint key">
                    Gaps: no fresh data at that time. Markers: <b class="k-mark">▮ M1 Mark</b>,
                    <b class="k-fault">| fault</b>, <b class="k-fault">¦ fault cleared</b>, <b class="k-charge">¦ charge state</b>.
                </p>
            </div>

            <aside class="side">
                <section class="card">
                    <div class="card-head">
                        <span class="ttl">At the cursor</span>
                        <span class="num">{{ fmtElapsed(cursor * 1000) }}</span>
                    </div>
                    <template v-if="snap && o">
                        <FaultBanner :snap="snap" class="banner" />
                        <dl class="vals num">
                            <dt>Highest cell</dt>
                            <dd :class="{ stale: !fresh(snap.bms.summary.q) }">{{ fmtVolts(snap.bms.summary.maxMv) }} <QualityTag :rx="snap.bms.summary" /></dd>
                            <dt>Lowest cell</dt>
                            <dd :class="{ stale: !fresh(snap.bms.summary.q) }">{{ fmtVolts(snap.bms.summary.minMv) }} <QualityTag :rx="snap.bms.summary" /></dd>
                            <dt>Spread</dt>
                            <dd :class="{ stale: !fresh(snap.bms.summary.q) }">
                                {{ snap.bms.summary.maxMv !== null && snap.bms.summary.minMv !== null ? `${snap.bms.summary.maxMv - snap.bms.summary.minMv} mV` : '--' }}
                                <QualityTag :rx="snap.bms.summary" />
                            </dd>
                            <dt>HV+ / HV- sensor</dt>
                            <dd :class="{ stale: !fresh(snap.bms.current.q) }">
                                {{ fmtAmps(snap.bms.current.hvPosMa) }} / {{ fmtAmps(snap.bms.current.hvNegMa) }}
                                <QualityTag :rx="snap.bms.current" />
                            </dd>
                            <dt>Hottest cell sensor</dt>
                            <dd>
                                {{ o.hottest ? `${o.hottest.c} °C, Seg ${SEGMENT_LETTERS[o.hottest.segment]} ch${o.hottest.channel}` : '--' }}
                            </dd>
                            <dt>Charge state</dt>
                            <dd :class="{ stale: !fresh(snap.bms.charge.q) }">
                                {{ fresh(snap.bms.charge.q) && snap.bms.charge.state !== null ? (CHARGE_STATES[snap.bms.charge.state] ?? 'Unknown') : 'No charge status' }}
                            </dd>
                            <dt>Precharge</dt>
                            <dd :class="{ stale: !fresh(snap.precharge.q) }">
                                {{ snap.precharge.state !== null ? (PRECHARGE_STATES[snap.precharge.state] ?? 'Unknown') : '--' }}
                                <QualityTag :rx="snap.precharge" />
                            </dd>
                            <dt>Segments reporting</dt>
                            <dd>
                                {{ o.segmentsReporting }} / {{ PACK.fittedSegments }}, balancing
                                {{ o.segmentsReporting ? `${o.balancingCells} cells` : '--' }}
                            </dd>
                        </dl>
                        <PackTop v-model="segment" :snap="snap" />
                        <p class="hint">Click a segment; its faces are shown below the charts.</p>
                    </template>
                    <p v-else class="hint">Before the first sample.</p>
                </section>
            </aside>
        </div>

        <section v-if="snap" class="card">
            <div class="card-head">
                <span class="ttl">Segment {{ SEGMENT_LETTERS[segment] }} at the cursor, both faces</span>
                <span class="num cursor">{{ fmtElapsed(cursor * 1000) }}<template v-if="cursorWall"> · {{ cursorWall }}</template></span>
            </div>
            <SegmentSides :snap="snap" :segment="segment" />
        </section>

        <section class="card">
            <div class="card-head"><span class="ttl">Events</span><span class="hint">click to jump</span></div>
            <button v-if="visible.length > eventLimit" @click="eventLimit += 250">Show more ({{ eventLimit }} of {{ visible.length }})</button>
            <table class="events">
                <tbody>
                    <tr
                        v-for="m in visible.slice(0, eventLimit)"
                        :key="`${m.t}-${m.label}`"
                        :class="[m.kind, { at: Math.abs(m.t / 1000 - cursor) < 0.5 }]"
                        @click="setCursor(m.t / 1000)"
                    >
                        <td class="num">{{ fmtElapsed(m.t) }}</td>
                        <td>{{ m.label }}</td>
                    </tr>
                    <tr v-if="!visible.length"><td class="hint" colspan="2">No events of this kind.</td></tr>
                </tbody>
            </table>
        </section>
    </main>
</template>

<style scoped>
.page {
    display: grid;
    gap: 14px;
    padding: 14px 20px 32px;
    grid-template-columns: minmax(0, 1fr);
    max-width: 1600px;
    margin: 0 auto;
}
.head {
    display: flex;
    justify-content: space-between;
    gap: 16px;
    align-items: flex-start;
    flex-wrap: wrap;
}
.title {
    font-size: 22px;
    font-weight: 600;
    display: flex;
    gap: 10px;
    align-items: center;
    flex-wrap: wrap;
}
.facts {
    display: flex;
    flex-wrap: wrap;
    gap: 6px 22px;
    color: var(--ink-muted);
    margin-top: 6px;
}
.chip {
    font-size: 13px;
    font-weight: 600;
    padding: 2px 8px;
    border-radius: 4px;
    border: 1.5px solid;
}
.chip.ok {
    color: var(--ink-primary);
}
.chip.warn {
    color: var(--amber);
}
.chip.amber {
    color: var(--amber);
}
button,
select {
    font: inherit;
    font-size: 14px;
    border: 1px solid var(--border);
    background: var(--surface-tile);
    border-radius: 6px;
    padding: 6px 12px;
    cursor: pointer;
    color: var(--ink-primary);
}
button.primary {
    background: var(--blue);
    border-color: var(--blue);
    color: #fff;
    font-weight: 600;
}
.head-actions {
    display: flex;
    gap: 8px;
}
.summary {
    display: grid;
    grid-template-columns: repeat(auto-fit, minmax(190px, 1fr));
    gap: 14px 24px;
}
/* One row of six groups on a laptop. */
@media (min-width: 1250px) {
    .summary {
        grid-template-columns: repeat(6, minmax(0, 1fr));
    }
}
.sgroup h3 {
    margin: 0 0 6px;
    font-size: 15px;
    color: var(--ink-primary);
}
.sgroup dl {
    margin: 0;
    display: grid;
    gap: 2px;
}
.sgroup dt {
    color: var(--ink-muted);
    font-size: 13px;
    margin-top: 4px;
}
.sgroup dd {
    margin: 0;
    font-size: 16px;
    font-weight: 600;
    display: flex;
    flex-wrap: wrap;
    align-items: baseline;
    gap: 2px 8px;
}
.sgroup .where {
    font-size: 13px;
    font-weight: 500;
    color: var(--ink-secondary);
}
.sgroup button.at {
    font-size: 13px;
    font-weight: 500;
    padding: 0;
    border: 0;
    background: none;
    color: var(--blue);
    text-decoration: underline;
    text-underline-offset: 2px;
}
.sgroup p {
    margin: 6px 0 0;
}
.toolbar {
    display: flex;
    justify-content: space-between;
    flex-wrap: wrap;
    gap: 10px;
    padding: 10px 16px;
}
.group {
    display: flex;
    gap: 8px;
    align-items: center;
    flex-wrap: wrap;
}
.cursor {
    font-weight: 600;
    color: var(--blue);
    margin-left: 6px;
}
.hint {
    color: var(--ink-stale);
    font-size: 13px;
}
.layout {
    display: grid;
    grid-template-columns: minmax(0, 1fr) 500px;
    gap: 14px;
    align-items: start;
}
@media (max-width: 1150px) {
    .layout {
        grid-template-columns: 1fr;
    }
}
.charts {
    display: grid;
    gap: 14px;
}
.chart-card:fullscreen {
    background: var(--surface-tile);
    padding: 24px;
    overflow-y: auto;
}
.ttl {
    color: var(--ink-primary);
    font-weight: 600;
}
.btns {
    display: flex;
    gap: 6px;
}
.btns button {
    padding: 3px 10px;
    font-size: 13px;
}
.legend {
    display: flex;
    flex-wrap: wrap;
    gap: 4px 18px;
    list-style: none;
    padding: 0;
    margin: 0 0 4px;
    font-size: 14px;
    color: var(--ink-secondary);
}
.sw {
    display: inline-block;
    width: 22px;
    border-top: 2px solid;
    vertical-align: middle;
    margin-right: 6px;
}
.sw.fill {
    border: 0;
    height: 10px;
    background: rgba(31, 95, 191, 0.16);
}
.side {
    position: sticky;
    top: 10px;
}
.banner {
    border: 1px solid var(--border);
    border-radius: 6px;
    font-size: 16px;
    margin-bottom: 10px;
}
.vals {
    display: grid;
    grid-template-columns: auto 1fr;
    gap: 4px 14px;
    margin: 0 0 12px;
    font-size: 15px;
}
.vals dt {
    color: var(--ink-muted);
}
.vals dd {
    margin: 0;
    font-weight: 500;
}
.seg-title {
    margin: 10px 0 4px;
    color: var(--ink-muted);
}
.key b {
    font-weight: 600;
}
.k-mark {
    color: var(--ink-primary);
}
.k-fault {
    color: var(--red);
}
.k-charge {
    color: var(--ink-muted);
}
.events {
    width: 100%;
    border-collapse: collapse;
    font-size: 15px;
}
.events td {
    padding: 6px 8px;
    border-bottom: 1px solid #eceef1;
    cursor: pointer;
}
.events td:first-child {
    width: 90px;
}
.events tr.fault td:last-child {
    color: var(--red);
    font-weight: 600;
}
.events tr.mark td:last-child {
    color: var(--blue);
    font-weight: 600;
}
.events tr.at td {
    background: color-mix(in srgb, var(--blue) 12%, var(--surface-tile));
}
</style>
