<script setup lang="ts">
import { computed, ref, watch, onActivated, onDeactivated } from 'vue'
import { traceColor } from '@/theme'
import { observations, rangeCsv } from '@/history/observations'
import HistoryChart, { type Trace, type Marker } from '@/history/HistoryChart.vue'
import { fmtElapsed } from '@/history/log'
import { group, type Metric, type RollingHistory } from '@/history/rolling'
import { chartSample } from '@/history/chartSample'
import type { Snapshot } from '@/telemetry/model'
import { PACK } from '@/domain/names'
import FaultBanner from '@/components/FaultBanner.vue'
import StatusBar from '@/components/StatusBar.vue'

const props = defineProps<{ history: RollingHistory; snap: Snapshot | null; connected: boolean }>()
const windows = [[60, '1 min'], [600, '10 min'], [1800, '30 min'], [3600, '1 h'], [14400, '4 h'], [0, 'All']] as const
const seconds = ref(600)
const following = ref(true)
const paused = ref({ min: 0, max: 60 })
const pausedAll = ref(false)
const cursor = ref(0)
const active = ref(true)
const focus = ref('')
const hidden = ref(new Set<Metric>())
const hover = ref<number | null>(null)
const selected = computed(() => following.value ? hover.value : cursor.value)
const customRange = ref(false)
onDeactivated(() => { active.value = false; hover.value = null })
onActivated(() => { active.value = true })
const newest = computed(() => props.history.newest.value)
const range = computed(() => {
    if (!following.value && !pausedAll.value) return paused.value
    if (seconds.value === 0) props.history.revision.value // backfill can extend the left edge while the latest sample stays fixed
    if (!following.value) return { min: Math.min(paused.value.max - 1, props.history.oldest()), max: paused.value.max }
    const max = Math.max(1, newest.value)
    const min = seconds.value ? max - seconds.value : props.history.oldest()
    return { min: Math.max(0, Math.min(max - 1, min)), max }
})
watch(() => props.history.epoch.value, () => { following.value = true; hover.value = null; customRange.value = false })
function selectWindow(n: number) {
    customRange.value = false
    seconds.value = n
    props.history.select(n)
    if (!following.value) {
        pausedAll.value = n === 0
        const max = paused.value.max
        paused.value = { min: n ? Math.max(0, max - n) : Math.min(max - 1, props.history.oldest()), max }
        cursor.value = Math.max(cursor.value, Math.ceil(paused.value.min))
    }
}
props.history.select(seconds.value)
function inspect(t: number) {
    if (newest.value < 0) return
    if (following.value) {
        paused.value = { ...range.value }
        pausedAll.value = false
    }
    hover.value = null
    following.value = false
    cursor.value = Math.max(0, Math.min(newest.value, Math.round(t)))
}
function pan(min: number, max: number) {
    if (newest.value < 1) return
    const width = Math.max(1, Math.round(max - min))
    const end = Math.min(newest.value, Math.max(width, Math.round(max)))
    const start = Math.max(0, end - width)
    if (start < props.history.oldest() && !props.history.status.value) props.history.select(0)
    customRange.value = true
    // Keep a paused cursor where it is (uptime 0 included); when following, start at the right edge.
    inspect(Math.max(start, Math.min(following.value ? end : cursor.value, end)))
    pausedAll.value = false
    paused.value = { min: start, max: end }
}
function toggleFollow() {
    if (following.value) inspect(newest.value)
    else {
        following.value = true
        customRange.value = false
        props.history.select(seconds.value)
    }
}
function preview(t: number | null) {
    if (following.value) hover.value = t === null || newest.value < 0 ? null : Math.min(newest.value, Math.round(t))
}
function shiftWindow(direction: number) {
    const { min, max } = range.value
    const offset = direction * (max - min) / 2
    pan(min + offset, max + offset)
}
function toggleTrace(panel: Panel, metric: Metric) {
    if (hidden.value.has(metric)) hidden.value.delete(metric)
    else if (panel.lines.some(l => l.metric !== metric && !hidden.value.has(l.metric))) hidden.value.add(metric)
}
const header = computed(() => {
    props.history.revision.value
    if (selected.value !== null) return props.history.at(selected.value)
    if (props.snap) return chartSample(props.snap)
    return props.history.at(newest.value)
})
function quality(m: Metric) {
    const q = header.value?.q[group[m]] ?? 0
    return selected.value === null && (!props.snap || !props.connected) && q === 2 ? 1 : q
}
const blue = '#1f5fbf'
const slate = '#5f6670'
const teal = '#087c83'
const fill = 'rgba(31, 95, 191, 0.16)'
interface Line extends Omit<Trace, 'points'> { metric: Metric; short?: string }
interface Panel { title: string; unit: string; digits: number; minSpan: number; lines: Line[] }
const panels: Panel[] = [
    { title: 'Voltage', unit: 'V', digits: 1, minSpan: 2, lines: [
        { metric: 'tractive', label: 'Tractive', short: 'Tractive', color: blue },
        { metric: 'chargerV', label: 'Charger output', short: 'Charger', color: slate, width: 1.5 },
    ] },
    { title: 'Pack current', unit: 'A', digits: 1, minSpan: 2, lines: [
        { metric: 'chargerA', label: 'Charger output', short: 'Charger', color: blue },
        { metric: 'positive', label: 'HV+ sensor', short: 'HV+', color: slate, width: 1.5 },
        { metric: 'negative', label: 'HV− sensor', short: 'HV−', color: teal, dash: [6, 4] },
    ] },
    { title: 'Cell voltage', unit: 'V', digits: 3, minSpan: 0.05, lines: [
        { metric: 'high', label: 'Highest cell', short: 'Max', color: blue },
        { metric: 'low', label: 'Lowest cell', short: 'Min', color: teal, fill: 'previous', width: 1.5 },
    ] },
    { title: 'Cell spread', unit: 'mV', digits: 0, minSpan: 20, lines: [
        { metric: 'spread', label: 'Highest − lowest', color: blue },
    ] },
    { title: 'Temperature', unit: '°C', digits: 0, minSpan: 10, lines: [
        { metric: 'hot', label: 'Hottest cell sensor', short: 'Max', color: blue },
        { metric: 'cool', label: 'Coolest cell sensor', short: 'Min', color: teal, fill: 'previous', width: 1.5 },
        { metric: 'balancer', label: 'Hottest balancer', short: 'Balancer', color: slate, dash: [6, 4] },
    ] },
]
const phasesOn = ref(true)
const faultsOn = ref(true)
const balanceOn = ref(false)
const samples = computed(() => active.value ? props.history.samples(range.value.min, range.value.max) : [])
const report = computed(() => observations(samples.value))
// Keep frequent balance changes on the navigator. The event list retains every change.
function eventTicks(kind: 'fault' | 'balance') {
    const buckets = new Map<number, Marker>()
    const { min, max } = range.value
    for (const event of report.value.events) {
        if (event.kind !== kind) continue
        const bucket = Math.floor((event.x - min) * 160 / (max - min))
        if (!buckets.has(bucket)) buckets.set(bucket, { x: event.x, kind })
    }
    return [...buckets.values()]
}
const markers = computed(() => faultsOn.value ? eventTicks('fault') : [])
const balanceTicks = computed(() => balanceOn.value ? eventTicks('balance') : [])
const extent = computed(() => {
    props.history.revision.value
    const min = props.history.oldest()
    return { min, max: Math.max(min + 1, newest.value) }
})
const mini = computed(() => active.value ? [{
    label: 'Highest cell', color: blue, points: props.history.traces(extent.value.min, extent.value.max).high,
}] : [])
function jump(t: number) {
    const width = range.value.max - range.value.min
    pan(t - width / 2, t + width / 2)
    inspect(t)
}
function download() {
    const blob = new Blob([rangeCsv(samples.value)], { type: 'text/csv' })
    const a = document.createElement('a')
    a.href = URL.createObjectURL(blob)
    a.download = `monitor-${range.value.min}-${range.value.max}.csv`
    a.click()
    setTimeout(() => URL.revokeObjectURL(a.href), 10000)
}
const charts = computed(() => {
    if (!active.value) return []
    props.history.revision.value
    const series = props.history.traces(range.value.min, range.value.max)
    return panels.filter(p => !focus.value || focus.value === p.title).map(p => ({
        ...p,
        traces: p.lines.filter(l => !hidden.value.has(l.metric)).map(l => ({
            ...l, points: series[l.metric], fillColor: fill,
        })),
    }))
})
const coverage = computed(() => {
    const h = header.value
    if (!h || (quality('hot') !== 2 && quality('balancer') !== 2)) return ''
    const cells = PACK.fittedSegments * PACK.cellTherms, balancers = PACK.fittedSegments * PACK.balancerTherms
    return h.cells < cells || h.balancers < balancers ? `Partial coverage · ${h.cells}/${cells} cell sensors · ${h.balancers}/${balancers} balancers` : ''
})
function value(m: Metric, p: Panel) {
    const q = quality(m)
    if (q !== 2) return q === 1 ? 'STALE' : 'NO DATA'
    return header.value!.values[m].toFixed(p.digits) + ' ' + p.unit
}
</script>

<template>
    <!-- Same status bar and BMS fault banner as every other page, so a fault
         is visible while watching graphs. -->
    <StatusBar v-if="snap" :snap="snap" />
    <FaultBanner v-if="snap" :snap="snap" />
    <main class="graphs" aria-label="Live graphs">
        <div class="toolbar card">
            <div class="windows" role="group" aria-label="Time range">
                <button v-for="[n, label] in windows" :key="n" :aria-pressed="!customRange && seconds === n" @click="selectWindow(n)">{{ label }}</button>
            </div>
            <div class="follow">
                <span v-if="header?.replay" class="tag">REPLAY</span>
                <span class="num">{{ selected !== null ? (following ? 'Inspecting' : 'Paused') : !connected || !snap ? 'Last sample' : 'Latest' }}
                    · {{ newest < 0 ? '—' : fmtElapsed((selected ?? newest) * 1000) }}</span>
                <button :disabled="!samples.length" @click="download">CSV ↓</button>
                <button :disabled="range.min <= 0" aria-label="Earlier half window" @click="shiftWindow(-1)">←</button>
                <button :disabled="range.max >= newest" aria-label="Later half window" @click="shiftWindow(1)">→</button>
                <button :disabled="newest < 0" @click="toggleFollow">{{ following ? 'Pause' : 'Follow live' }}</button>
            </div>
        </div>
        <div v-if="newest >= 0" class="timeline card">
            <div class="strip">
                <HistoryChart :traces="mini" :range="extent" :cursor="selected ?? -1" :markers="balanceTicks" :height="48"
                    unit="V" y-label="Highest cell" :y-decimals="3" overview no-zoom @cursor="jump" />
                <div class="viewport" :style="{ left: Math.max(0, (range.min - extent.min) / (extent.max - extent.min) * 100) + '%',
                    right: Math.max(0, (extent.max - range.max) / (extent.max - extent.min) * 100) + '%' }" />
            </div>
            <div class="keys">
                <span>Highest cell · click to centre</span>
                <label><input v-model="phasesOn" type="checkbox" /> Phase shading</label>
                <span class="cc">CC</span><span class="cv">CV</span><span class="done">Complete</span>
                <label><input v-model="faultsOn" type="checkbox" /> <span class="fault">│</span> Faults</label>
                <label><input v-model="balanceOn" type="checkbox" /> <span class="balance">▏</span>Balance changes on timeline</label>
            </div>
        </div>
        <div v-if="!following" class="scrub">
            <input type="range" aria-label="Inspect monitor uptime in seconds" :min="Math.ceil(range.min)" :max="Math.floor(range.max)"
                :value="cursor" @input="inspect(($event.target as HTMLInputElement).valueAsNumber)" />
        </div>
        <p class="guide">Uptime ({{ range.max < 3600 ? 'm:ss' : 'h:mm:ss' }}) · Gaps indicate missing data or session changes · Hover to compare · Click to pin · Ctrl+wheel or pinch to zoom · Shift+drag to pan · Click legend to toggle</p>
        <p v-if="history.status.value || newest < 0" role="status">{{ history.status.value || 'Waiting for telemetry…' }}</p>
        <div class="grid">
            <section v-for="p in charts" :key="p.title" class="card panel" :class="{ wide: focus || p.title === 'Temperature' }">
                <header>
                    <h2>{{ p.title }}</h2>
                    <div class="readouts num">
                        <span v-for="l in p.traces" :key="l.metric" :title="l.label">
                            <small v-if="l.short">{{ l.short }}</small>
                            <strong :class="{ stale: quality(l.metric) !== 2 }">{{ value(l.metric, p) }}</strong>
                        </span>
                    </div>
                </header>
                <HistoryChart :traces="p.traces" :range="range" :cursor="selected ?? -1" :markers="markers" :phases="phasesOn ? report.phases : undefined" linked-hover
                    :y-label="p.unit" :unit="p.unit" :y-decimals="p.digits" :height="focus ? 430 : 196"
                    :min-span="p.minSpan" @cursor="inspect" @range="pan" @hover="preview" />
                <footer>
                    <button v-for="l in p.lines" :key="l.metric" :aria-pressed="!hidden.has(l.metric)"
                        :disabled="p.lines.length === 1" @click="toggleTrace(p, l.metric)">
                        <i :style="{ borderColor: traceColor(l.color), borderTopStyle: l.dash ? 'dashed' : 'solid' }" />{{ l.label }}
                    </button>
                    <span v-if="p.traces.some((l, i) => i > 0 && l.fill)" class="band">Cell range</span>
                    <button class="expand" :aria-label="focus ? 'All charts' : 'Expand ' + p.title" @click="focus = focus ? '' : p.title">{{ focus ? 'All charts' : 'Expand ↗' }}</button>
                </footer>
                <small v-if="p.title === 'Pack current'">Current sign unconfirmed</small>
                <small v-if="p.title === 'Temperature' && coverage">{{ coverage }}</small>
            </section>
        </div>
        <details class="card events">
            <summary>Events in view · {{ report.events.length }}</summary>
            <button v-for="(e, i) in report.events.slice(-200).reverse()" :key="i" @click="inspect(e.x)">
                {{ fmtElapsed(e.x * 1000) }} · {{ e.text }}
            </button>
            <small v-if="report.events.length > 200">Showing the latest 200 events. Narrow the window for earlier events.</small>
        </details>
    </main>
</template>

<style scoped>
.graphs { max-width: 1480px; margin: auto; padding: 0 clamp(10px, 1.5vw, 24px) 32px; }
.toolbar, .follow, .panel header, .readouts { display: flex; align-items: center; flex-wrap: wrap; gap: 10px 18px; }
.toolbar { margin: 10px 0 6px; justify-content: space-between; padding: 10px 14px; }
.windows { display: flex; flex-wrap: wrap; gap: 2px; }
button { cursor: pointer; font: inherit; font-size: 14px; font-weight: 600; padding: 8px 12px; color: var(--ink-secondary); background: transparent; border: 1px solid transparent; border-radius: 5px; }
button:focus-visible { outline: 2px solid var(--blue); }
.windows button[aria-pressed=true] { background: var(--blue); color: var(--surface-tile); }
.follow button { border-color: var(--border); color: var(--blue); }
.follow, p { font-size: 13px; color: var(--ink-muted); }
.grid { display: grid; grid-template-columns: repeat(2,minmax(0,1fr)); gap: 14px; }
.wide { grid-column: 1 / -1; }
.panel { padding: 12px 14px 7px; }
.panel header { justify-content: space-between; min-height: 22px; gap: 4px 12px; }
h2 { font-size: 12px; letter-spacing: .055em; text-transform: uppercase; color: var(--ink-muted); margin: 0; }
.readouts { margin-left: auto; gap: 4px 12px; justify-content: flex-end; }
.readouts span { white-space: nowrap; }
.readouts small { margin-right: 4px; }
.readouts strong { font-size: 15px; font-weight: 650; }
footer { display: flex; flex-wrap: wrap; align-items: center; gap: 2px 12px; }
footer button, .band { padding: 5px 0; font-size: 12px; color: var(--ink-muted); font-weight: 500; }
footer button[aria-pressed=false] { opacity: .65; text-decoration: line-through; }
.band::before { content: ''; display: inline-block; width: 16px; height: 9px; background: rgba(31,95,191,.16); margin-right: 5px; }
button:enabled:hover { background: #eaf2ff; color: var(--blue); }
button:disabled { cursor: default; }
.follow button:disabled { color: var(--ink-stale); }
small, .guide { font-size: 12px; color: var(--ink-muted); }
.guide { margin: 8px 0; }
i { display: inline-block; vertical-align: middle; border-top: 2px solid; width: 18px; margin-right: 5px; }
.expand { margin-left: auto; color: var(--blue); font-weight: 600; }
.scrub input { width: 100%; accent-color: var(--blue); }
@media (max-width: 720px) {
    .grid { grid-template-columns: minmax(0,1fr); }
    .toolbar { gap: 8px; }
    .windows button { padding: 8px; }
    .follow { justify-content: space-between; width: 100%; }
}
.timeline { padding: 3px 12px 8px; }
.strip { position: relative; cursor: pointer; }
.viewport { position: absolute; inset-block: 4px; border: 1px solid var(--blue); background: #428bff18; pointer-events: none; }
.keys { display: flex; flex-wrap: wrap; align-items: center; gap: 5px 10px; color: var(--ink-muted); font-size: 12px; }
.keys span:first-child { margin-right: auto; }
.cc,.cv,.done { padding: 3px 6px; border-radius: 4px; color: var(--ink-primary); }
.cc { background: #4388ef30; } .cv { background: #9165ed35; } .done { background: #1ea47630; }
.fault { color: var(--red); } .balance { color: var(--amber); }
.events { margin-top: 12px; } .events button { display: block; text-align: left; }
summary { cursor: pointer; font-weight: 600; }
</style>
