<script setup lang="ts">
import { computed, ref, watch } from 'vue'
import HistoryChart, { type Trace } from '@/history/HistoryChart.vue'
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
const newest = computed(() => props.history.newest.value)
const range = computed(() => {
    if (!following.value && !pausedAll.value) return paused.value
    if (seconds.value === 0) props.history.revision.value // backfill can extend the left edge while the latest sample stays fixed
    if (!following.value) return { min: Math.min(paused.value.max - 1, props.history.oldest()), max: paused.value.max }
    const max = Math.max(1, newest.value)
    const min = seconds.value ? max - seconds.value : props.history.oldest()
    return { min: Math.max(0, Math.min(max - 1, min)), max }
})
watch(() => props.history.epoch.value, () => { following.value = true })
function selectWindow(n: number) {
    seconds.value = n
    props.history.select(n)
    if (!following.value) {
        pausedAll.value = n === 0
        const max = paused.value.max
        paused.value = { min: n ? Math.max(0, max - n) : Math.min(max - 1, props.history.oldest()), max }
        cursor.value = Math.max(cursor.value, paused.value.min)
    }
}
props.history.select(seconds.value)
function inspect(t: number) {
    if (following.value) {
        paused.value = { ...range.value }
        pausedAll.value = false
    }
    following.value = false
    cursor.value = Math.max(0, Math.min(newest.value, Math.floor(t)))
}
function pan(min: number, max: number) {
    const end = Math.min(Math.max(1, newest.value), max)
    const start = Math.max(0, Math.min(min, end - 1))
    if (start < props.history.oldest()) props.history.select(0)
    // Keep a paused cursor where it is (uptime 0 included); when following, start at the right edge.
    inspect(Math.max(start, Math.min(following.value ? end : cursor.value, end)))
    pausedAll.value = false
    paused.value = { min: start, max: end }
}
function toggleFollow() {
    if (following.value) inspect(newest.value)
    else following.value = true
}
const header = computed(() => {
    props.history.revision.value
    if (!following.value) return props.history.at(cursor.value)
    if (props.snap) return chartSample(props.snap)
    return props.history.at(newest.value)
})
function quality(m: Metric) {
    const q = header.value?.q[group[m]] ?? 0
    return following.value && (!props.snap || !props.connected) && q === 2 ? 1 : q
}
const css = getComputedStyle(document.documentElement)
const ink = css.getPropertyValue('--ink-primary').trim()
const blue = css.getPropertyValue('--blue').trim()
const muted = css.getPropertyValue('--ink-muted').trim()
// Plain rgba: some browsers (older iPad Safari) don't draw CSS color-mix() on a canvas.
const fill = 'rgba(31, 95, 191, 0.16)' // --blue at 16%, same as the history viewer
interface Line { metric: Metric; label: string; color: string; dash?: number[]; fill?: Trace['fill'] }
// Names, axis titles, decimals and minimum spans match the history viewer.
interface Panel { title: string; axis: string; unit: string; digits: number; minSpan: number; yMin?: number; height: number; wide?: boolean; lines: Line[] }
const panels: Panel[] = [
    { title: 'Cell voltage', axis: 'Cell voltage (V)', unit: 'V', digits: 3, minSpan: 0.05, height: 260, wide: true, lines: [
        { metric: 'high', label: 'Highest cell', color: ink },
        { metric: 'low', label: 'Lowest cell', color: ink, dash: [6, 4], fill: 'previous' },
    ] },
    { title: 'Cell spread', axis: 'Spread (mV)', unit: 'mV', digits: 0, minSpan: 20, yMin: 0, height: 210, lines: [
        { metric: 'spread', label: 'Highest − lowest', color: blue, fill: 'zero' },
    ] },
    { title: 'Pack current', axis: 'Current (A)', unit: 'A', digits: 1, minSpan: 2, height: 210, lines: [
        { metric: 'positive', label: 'HV+ sensor', color: ink },
        { metric: 'negative', label: 'HV- sensor', color: blue, dash: [6, 4] },
    ] },
    { title: 'Temperature', axis: 'Temperature (°C)', unit: '°C', digits: 0, minSpan: 10, height: 220, wide: true, lines: [
        { metric: 'hot', label: 'Hottest cell sensor', color: ink },
        { metric: 'cool', label: 'Coolest cell sensor', color: blue, fill: 'previous' },
        { metric: 'balancer', label: 'Hottest balancer', color: muted, dash: [4, 3] },
    ] },
]
const charts = computed(() => {
    props.history.revision.value
    const series = props.history.traces(range.value.min, range.value.max)
    return panels.map(p => ({ ...p, traces: p.lines.map(l => ({ ...l, points: series[l.metric], fillColor: fill })) }))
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
    <main class="graphs">
        <header class="page-head"><h1>Live graphs</h1><span v-if="header?.replay" class="tag">REPLAY</span></header>
        <div class="toolbar card">
            <div class="windows" role="group" aria-label="Time range">
                <button v-for="[n, label] in windows" :key="n" :aria-pressed="seconds === n" @click="selectWindow(n)">{{ label }}</button>
            </div>
            <div class="follow">
                <span class="num"><b v-if="following" class="following">Following live</b>{{ following ? ' · ' : 'Paused at ' }}{{ fmtElapsed(Math.max(0, following ? newest : cursor) * 1000) }}</span>
                <button :aria-pressed="following" @click="toggleFollow">{{ following ? 'Pause' : 'Follow live' }}</button>
            </div>
        </div>
        <p v-if="history.status.value || newest < 0" role="status">{{ history.status.value || 'Waiting for telemetry…' }}</p>
        <div class="grid">
            <section v-for="p in charts" :key="p.title" class="card panel" :class="{ wide: p.wide }">
                <header><h2>{{ p.title }}</h2><div class="readouts">
                    <span v-for="l in p.lines" :key="l.metric"><small>{{ l.label }}</small>
                        <strong class="num" :class="{ stale: quality(l.metric) !== 2 }">{{ value(l.metric, p) }}</strong>
                    </span>
                </div></header>
                <!-- Legend above the plot, as in the history viewer. -->
                <div class="legend">
                    <span v-for="l in p.lines" :key="l.metric"><i :style="{ borderColor: l.color, borderTopStyle: l.dash ? 'dashed' : 'solid' }" />{{ l.label }}</span>
                    <span v-if="p.title === 'Cell voltage'"><i class="fill" />Spread between them</span>
                    <span v-if="p.title === 'Pack current'" class="note">Sign not yet confirmed</span>
                    <span v-if="p.title === 'Temperature' && coverage" class="note">{{ coverage }}</span>
                </div>
                <HistoryChart :traces="p.traces" :range="range" :cursor="following ? -1 : cursor" :markers="[]"
                    :y-label="p.axis" :unit="p.unit" :y-decimals="p.digits" :height="p.height"
                    :y-min="p.yMin" :min-span="p.minSpan" x-title="Monitor uptime" @cursor="inspect" @range="pan" />
            </section>
        </div>
    </main>
</template>

<style scoped>
.graphs { max-width: 1480px; margin: auto; padding: 20px clamp(12px, 3vw, 40px) 32px; }
.page-head, .toolbar, .follow, .panel header, .readouts, .legend { display: flex; align-items: center; flex-wrap: wrap; gap: 10px 18px; }
h1 { margin: 0; font-size: clamp(24px, 3vw, 34px); letter-spacing: -.035em; }
.toolbar { margin: 14px 0; justify-content: space-between; padding: 10px 14px; }
.windows { display: flex; flex-wrap: wrap; gap: 2px; }
button { cursor: pointer; font: inherit; font-size: 14px; font-weight: 600; padding: 8px 12px; color: var(--ink-secondary); background: transparent; border: 1px solid transparent; border-radius: 5px; }
button:focus-visible { outline: 2px solid var(--blue); }
.windows button[aria-pressed=true] { background: var(--blue); color: var(--surface-tile); }
.follow button { border-color: var(--border); color: var(--blue); }
.following { color: var(--blue); }
.follow, p { font-size: 13px; color: var(--ink-muted); }
.grid { display: grid; grid-template-columns: repeat(2,minmax(0,1fr)); gap: 14px; }
.wide { grid-column: 1 / -1; }
.panel { padding: clamp(10px, 2vw, 20px); }
.panel header { justify-content: space-between; align-items: flex-start; }
h2 { font-size: 19px; letter-spacing: -.025em; margin: 0; }
.readouts { gap: 8px 18px; }
.readouts span { display: grid; }
.readouts small { font-size: 11px; color: var(--ink-muted); }
.readouts strong { font-size: 18px; font-weight: 600; }
.legend { margin: 6px 0 4px; gap: 6px 18px; font-size: 14px; color: var(--ink-secondary); }
.legend span { display: inline-flex; align-items: center; gap: 6px; }
.legend .note { color: var(--ink-muted); font-size: 13px; }
i { border-top: 2px solid; width: 22px; }
i.fill { border: 0; height: 10px; background: rgba(31, 95, 191, 0.16); }
@media (max-width: 720px) {
    .grid { grid-template-columns: minmax(0,1fr); }
    .toolbar { gap: 8px; }
    .windows button { padding: 8px; }
    .follow { justify-content: space-between; width: 100%; }
}
</style>
