<script setup lang="ts">
import { computed, onBeforeUnmount, onMounted, ref, shallowRef, watch } from 'vue'
import { dark, traceColor } from '@/theme'
import type { Phase } from './observations'
import { Line } from 'vue-chartjs'
import {
    Chart as ChartJS,
    Filler,
    Interaction,
    LinearScale,
    LineElement,
    PointElement,
    Tooltip,
    type ChartData,
    type ChartOptions,
    type InteractionItem,
    type InteractionModeFunction,
    type Plugin,
} from 'chart.js'
import zoomPlugin from 'chartjs-plugin-zoom'
import { decimate, type Point } from './log'

declare module 'chart.js' {
    interface InteractionModeMap {
        cmTime: InteractionModeFunction
    }
}

/**
 * Hover reads, for each trace, the latest drawn point at or before the
 * pointer's time, the same rule as the cursor. Chart.js's 'index' mode would
 * pair points by array position, which differs between decimated traces.
 * A gap (null) shows nothing rather than an older value, and neither does
 * the time after a trace's last point (an incomplete session, a sensor that
 * stopped): past the last point plus one gap allowance there is no reading.
 */
const GAP_S = 2.5
Interaction.modes.cmTime = (chart, e) => {
    const a = chart.chartArea
    const x = chart.scales.x
    if (!x || e.x === null || e.x < a.left || e.x > a.right) return []
    const t = x.getValueForPixel(e.x) ?? 0
    // Drawn points are min/max per pixel bucket, so allow at least two buckets.
    const allowance = Math.max(GAP_S, (2 * (x.max - x.min)) / Math.max(1, a.right - a.left))
    const items: InteractionItem[] = []
    chart.data.datasets.forEach((ds, i) => {
        const pts = ds.data as unknown as Point[]
        let lo = 0
        let hi = pts.length - 1
        let k = -1
        while (lo <= hi) {
            const mid = (lo + hi) >> 1
            if (pts[mid]!.x <= t) {
                k = mid
                lo = mid + 1
            } else hi = mid - 1
        }
        if (k < 0) return
        const el = chart.getDatasetMeta(i).data[k]
        if (k === pts.length - 1 && t - pts[k]!.x > allowance) return
        if (pts[k]!.y !== null && el) items.push({ element: el, datasetIndex: i, index: k })
    })
    return items
}

ChartJS.register(LineElement, PointElement, LinearScale, Tooltip, Filler, zoomPlugin)

export interface Trace {
    label: string
    points: Point[]
    color: string
    dash?: number[]
    width?: number
    /** Shade the envelope between this trace and the previous one. */
    fill?: 'previous'
    fillColor?: string
}
export interface Marker {
    x: number // s
    kind: 'mark' | 'fault' | 'clear' | 'charge' | 'balance'
    /** Short tag drawn on a Mark, e.g. "M1". */
    label?: string
}

const props = defineProps<{
    traces: Trace[]
    range: { min: number; max: number }
    cursor: number
    markers: Marker[]
    phases?: Phase[]
    overview?: boolean
    yLabel: string
    yDecimals: number
    unit: string
    height: number
    /**
     * Smallest y range shown. Without it the axis autoscales to sensor noise
     * (a few mV or tens of mA) and a steady value looks like it's swinging.
     */
    minSpan?: number
    /** Name of the time axis; the tick format is appended, e.g. "(h:mm)". */
    xTitle?: string
    /** Hide the time labels (a chart stacked directly above another). */
    hideX?: boolean
    /** Fixed window (an overview chart): no zoom, pan or cursor, so the wheel scrolls the page. */
    noZoom?: boolean
    linkedHover?: boolean
}>()
const emit = defineEmits<{ cursor: [x: number]; hover: [x: number | null]; range: [min: number, max: number] }>()

const chartRef = shallowRef<{ chart: ChartJS<'line'> } | null>(null)
// The cursor is drawn by the overlay, independent of the dataset update cycle.
watch([() => props.cursor, () => props.phases, () => props.markers], () => chartRef.value?.chart?.draw(), { flush: 'post' })
const box = ref<HTMLDivElement | null>(null)
const width = ref(800)
let ro: ResizeObserver | null = null
onMounted(() => {
    ro = new ResizeObserver(() => (width.value = box.value?.clientWidth ?? 800))
    if (box.value) ro.observe(box.value)
})
onBeforeUnmount(() => ro?.disconnect())

const css = getComputedStyle(document.documentElement)
const tok = (name: string, fallback: string) => css.getPropertyValue(name).trim() || fallback
const INK = tok('--ink-primary', '#16191d')
const MARK_TEXT = tok('--surface-tile', '#fff')
const BLUE = tok('--blue', '#1f5fbf')
const RED = tok('--red', '#c62828')
const MUTED = computed(() => dark.value ? '#b8c6d9' : '#52647b')
const GRID = computed(() => dark.value ? '#2a3748' : '#e9edf3')
const FONT = tok('--font-sans', 'sans-serif')
// Axis and tooltip text in the app's font, not Chart.js's default Arial.
ChartJS.defaults.font.family = FONT
ChartJS.defaults.font.size = 12
const axisWidth = computed(() => props.linkedHover ? 54 : 72)

// Marks are dark with a tag so they can't be mistaken for the blue cursor.
const MARK_STYLE: Record<Marker['kind'], { color: string; dash: number[] }> = {
    mark: { color: INK, dash: [] },
    fault: { color: RED, dash: [] },
    clear: { color: RED, dash: [3, 3] },
    balance: { color: '#bc8024', dash: [] },
    charge: { color: MUTED.value, dash: [6, 4] },
}

/* ---- time axis: round steps (1, 2, 5, 10, 15, 30 s; 1, 2, 5, 10, 15, 30 min; 1, 2, 3, 6, 12 h) ---- */
const STEPS = [1, 2, 5, 10, 15, 30, 60, 120, 300, 600, 900, 1800, 3600, 7200, 10800, 21600, 43200, 86400]
const step = computed(() => {
    const span = Math.max(1, props.range.max - props.range.min)
    const maxTicks = Math.max(3, Math.min(10, Math.floor((width.value - axisWidth.value) / 90)))
    return STEPS.find((s) => span / s <= maxTicks) ?? 86400 * Math.ceil(span / maxTicks / 86400)
})
/** h:mm:ss style formats, fixed for the whole axis so labels never change shape mid-axis. */
const timeFormat = computed(() => (props.range.max < 3600 ? 'm:ss' : !props.linkedHover && step.value >= 60 ? 'h:mm' : 'h:mm:ss'))
const pad = (n: number) => String(n).padStart(2, '0')
function fmtTime(seconds: number) {
    const s = Math.max(0, Math.round(seconds))
    const h = Math.floor(s / 3600)
    const m = Math.floor((s % 3600) / 60)
    const sec = s % 60
    if (timeFormat.value === 'm:ss') return `${m}:${pad(sec)}`
    if (timeFormat.value === 'h:mm') return `${h}:${pad(m)}`
    return `${h}:${pad(m)}:${pad(sec)}`
}
/** Tooltip time, always to the second. */
function fmtExact(seconds: number) {
    const s = Math.max(0, Math.floor(seconds))
    const h = Math.floor(s / 3600)
    return h ? `${h}:${pad(Math.floor((s % 3600) / 60))}:${pad(s % 60)}` : `${Math.floor(s / 60)}:${pad(s % 60)}`
}

/** A reading with a gap on both sides has no line to show it, so it needs a dot. */
function dots(points: Point[]) {
    const radius = points.map((p, i) => p.y !== null && (points[i - 1]?.y ?? null) === null && (points[i + 1]?.y ?? null) === null ? 2 : 0)
    return radius.some(Boolean) ? radius : 0
}

/** Event markers and the shared cursor, drawn over the plot. */
const overlay: Plugin<'line'> = {
    id: 'cmOverlay',
    beforeDatasetsDraw(chart) {
        const { ctx, chartArea: a, scales: { x } } = chart
        if (!x || !props.phases) return
        ctx.save()
        for (const phase of props.phases) {
            const start = Math.max(a.left, x.getPixelForValue(phase.start))
            const end = Math.min(a.right, x.getPixelForValue(phase.end))
            if (end <= start) continue
            ctx.fillStyle = ['transparent', '#4388ef14', '#9165ed14', '#1ea47614'][phase.phase] ?? 'transparent'
            ctx.fillRect(start, a.top, end - start, a.bottom - a.top)
        }
        ctx.restore()
    },
    afterDatasetsDraw(chart) {
        const { ctx, chartArea: a, scales } = chart
        const x = scales.x
        if (!x) return
        ctx.save()
        let lastBalancePixel = -Infinity
        for (const m of props.markers) {
            const px = x.getPixelForValue(m.x)
            if (px < a.left || px > a.right) continue
            if (m.kind === 'balance') {
                if (px - lastBalancePixel < 4) continue
                lastBalancePixel = px
                ctx.fillStyle = MARK_STYLE.balance.color
                ctx.fillRect(Math.round(px), a.top - 7, 2, 5)
                continue
            }
            const s = MARK_STYLE[m.kind]
            ctx.strokeStyle = s.color
            ctx.setLineDash(s.dash)
            ctx.lineWidth = 1.5
            ctx.beginPath()
            ctx.moveTo(px, a.top)
            ctx.lineTo(px, a.bottom)
            ctx.stroke()
        }
        const cx = x.getPixelForValue(props.cursor)
        if (cx >= a.left && cx <= a.right) {
            ctx.setLineDash([])
            ctx.strokeStyle = traceColor(BLUE)
            ctx.lineWidth = 2
            ctx.beginPath()
            ctx.moveTo(cx, a.top)
            ctx.lineTo(cx, a.bottom)
            ctx.stroke()
            ctx.fillStyle = traceColor(BLUE)
            ctx.beginPath()
            ctx.moveTo(cx - 6, a.top - 1)
            ctx.lineTo(cx + 6, a.top - 1)
            ctx.lineTo(cx, a.top + 7)
            ctx.fill()
        }
        // Mark tags last, so the cursor never hides one.
        ctx.font = `600 11px ${FONT}`
        ctx.textAlign = 'center'
        ctx.textBaseline = 'middle'
        for (const m of props.markers) {
            const px = x.getPixelForValue(m.x)
            if (m.kind !== 'mark' || px < a.left || px > a.right) continue
            const text = m.label ?? 'Mark'
            const w = ctx.measureText(text).width + 8
            ctx.fillStyle = MARK_STYLE.mark.color
            ctx.fillRect(px - w / 2, a.top, w, 15)
            ctx.fillStyle = MARK_TEXT
            ctx.fillText(text, px, a.top + 8)
        }
        ctx.restore()
    },
}
const plugins = [overlay]

const data = computed<ChartData<'line'>>(() => {
    const buckets = Math.max(100, Math.round(width.value))
    return {
        datasets: props.traces.map((t, i) => {
            const points = decimate(t.points, props.range.min, props.range.max, buckets)
            return {
                label: t.label,
                data: points as never,
                borderColor: traceColor(t.color),
                borderWidth: t.width ?? 2,
                borderDash: t.dash,
                fill: t.fill === 'previous' && i > 0 ? '-1' : false,
                backgroundColor: t.fillColor ?? 'transparent',
                pointRadius: dots(points),
                pointBackgroundColor: traceColor(t.color),
                pointHoverRadius: props.linkedHover || props.overview ? 0 : 4,
                pointHoverBackgroundColor: traceColor(t.color),
                spanGaps: false,
            }
        }),
    }
})

const options = computed<ChartOptions<'line'>>(() => ({
    animation: false,
    maintainAspectRatio: false,
    parsing: false,
    normalized: false, // traces are decimated independently
    elements: { point: { radius: 0, hitRadius: 4 } },
    interaction: { mode: 'cmTime', intersect: false },
    layout: { padding: { top: 10, right: 8 } },
    scales: {
        x: {
            display: !props.overview,
            type: 'linear',
            min: props.range.min,
            max: props.range.max,
            // Ticks on round times only (not the window edges), so 10 min
            // reads 0:00, 2:00, 4:00 rather than 0:06, 1:40, 3:20.
            afterBuildTicks: (axis) => {
                const out: { value: number }[] = []
                for (let v = Math.ceil(axis.min / step.value) * step.value; v <= axis.max; v += step.value) out.push({ value: v })
                axis.ticks = out
            },
            ticks: { padding: 6, display: !props.hideX, callback: (v) => fmtTime(Number(v)), maxRotation: 0, color: MUTED.value },
            title: { display: !props.hideX && !!props.xTitle, text: `${props.xTitle} (${timeFormat.value})`, color: MUTED.value },
            grid: { color: GRID.value, drawTicks: false },
            border: { display: false },
        },
        y: {
            display: !props.overview,
            // Leave room for a flat reading that falls exactly on a round tick.
            grace: '4%',
            afterDataLimits: (axis) => {
                const span = props.minSpan
                if (!span || !Number.isFinite(axis.min) || !Number.isFinite(axis.max) || axis.max - axis.min >= span) return
                axis.min = (axis.min + axis.max - span) / 2
                axis.max = axis.min + span
            },
            // Same axis width on every chart, so the plots, markers and the
            // cursor line up vertically across the page.
            afterFit: (axis) => {
                axis.width = axisWidth.value
            },
            title: { display: true, text: props.yLabel, color: MUTED.value, padding: 0 },
            ticks: {
                color: MUTED.value,
                padding: 4,
                maxTicksLimit: Math.max(4, Math.min(9, Math.floor(props.height / 32))),
                precision: props.yDecimals,
                // Only as many decimals as the tick step needs (4.2 / 4.25 / 4.255), up to yDecimals.
                callback: (v, _i, ticks) => {
                    const st = ticks.length > 1 ? Math.abs(ticks[1]!.value - ticks[0]!.value) : 1
                    const d = Math.min(props.yDecimals, Math.max(0, Math.ceil(-Math.log10(st) - 1e-9)))
                    return Number(v).toFixed(d)
                },
            },
            grid: { color: GRID.value, drawTicks: false },
            border: { display: false },
        },
    },
    plugins: {
        legend: { display: false },
        tooltip: {
            enabled: !props.linkedHover && !props.overview,
            callbacks: {
                // Decimated traces keep different points, so each value can come
                // from a slightly different time: the title is the newest, and a
                // value from another second says when it is from.
                title: (items) => fmtExact(Math.max(...items.map((i) => i.parsed.x ?? 0))),
                label: (item) => {
                    const newest = Math.max(...(item.chart.tooltip?.dataPoints ?? [item]).map((i) => i.parsed.x ?? 0))
                    const when = Math.floor(newest) - Math.floor(item.parsed.x ?? 0) >= 1 ? ` (at ${fmtExact(item.parsed.x ?? 0)})` : ''
                    return `${item.dataset.label}: ${item.parsed.y === null ? '--' : item.parsed.y.toFixed(props.yDecimals)} ${props.unit}${when}`
                },
            },
        },
        zoom: {
            pan: { enabled: !props.noZoom, mode: 'x', modifierKey: 'shift', onPanComplete: ({ chart }) => emitRange(chart) },
            zoom: {
                wheel: { enabled: !props.noZoom, modifierKey: 'ctrl' },
                pinch: { enabled: !props.noZoom },
                mode: 'x',
                onZoomComplete: ({ chart }) => emitRange(chart),
            },
            limits: { x: { minRange: 5 } },
        },
    },
}))

function emitRange(chart: ChartJS) {
    const x = chart.scales.x
    if (x) emit('range', x.min, x.max)
}

// Click or drag (without Shift) moves the shared cursor. One finger only: a
// second touch is a pinch zoom, and a cancelled pointer (the browser took the
// gesture for scrolling) must not leave the drag stuck on.
let dragging = false
const touches = new Set<number>()
function cursorFrom(ev: PointerEvent, hover = false) {
    const chart = chartRef.value?.chart
    const x = chart?.scales.x
    if (!chart || !x) return
    const rect = chart.canvas.getBoundingClientRect()
    const px = ev.clientX - rect.left
    if (px < chart.chartArea.left || px > chart.chartArea.right) {
        if (hover) emit('hover', null)
        return
    }
    const t = Math.min(props.range.max, Math.max(props.range.min, x.getValueForPixel(px) ?? 0))
    if (hover) emit('hover', t)
    else emit('cursor', t)
}
function down(ev: PointerEvent) {
    touches.add(ev.pointerId)
    if (touches.size > 1) {
        dragging = false // pinch: leave the cursor where it was
        return
    }
    if ((props.noZoom && !props.overview) || ev.shiftKey || ev.button !== 0 || !ev.isPrimary) return
    dragging = true
    ;(ev.currentTarget as HTMLElement).setPointerCapture(ev.pointerId)
    cursorFrom(ev)
}
function move(ev: PointerEvent) {
    if (dragging && ev.isPrimary && touches.size <= 1) cursorFrom(ev)
    else if (props.linkedHover && !ev.buttons && ev.pointerType === 'mouse') cursorFrom(ev, true)
}
function up(ev: PointerEvent) {
    touches.delete(ev.pointerId)
    dragging = false
}
</script>

<template>
    <div ref="box" class="plot" :class="{ fixed: noZoom }" :style="{ height: `${height}px` }" @pointerdown="down" @pointermove="move" @pointerup="up" @pointercancel="up" @pointerleave="emit('hover', null)">
        <Line ref="chartRef" :data="data" :options="options" :plugins="plugins" />
    </div>
</template>

<style scoped>
.plot {
    position: relative;
    touch-action: pan-y;
    cursor: crosshair;
}
.plot.fixed {
    cursor: default;
}
</style>
