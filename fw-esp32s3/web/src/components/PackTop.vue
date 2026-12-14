<script setup lang="ts">
import { computed } from 'vue'
import packTopSvg from '@/assets/bms/pack-top.svg?raw'
import BoundSvg, { type SvgBinding } from './BoundSvg.vue'
import { CELL_THERM_END, PACK, bitCount, fmtAge, fmtCelsius, fmtVolts } from '@/domain/names'
import type { SegmentSnapshot, Snapshot } from '@/telemetry/model'

// The pack from above (drawing from the monorepo dashboard). Each segment shows
// its lowest cell and hottest cell thermistor from fresh groups only, and a
// state line that spells out what the colour implies (same words as the LCD's
// Pack page, stm32/App/ui_pack.c). Click a fitted segment to select it.
const props = defineProps<{ snap: Snapshot }>()
const selected = defineModel<number>({ required: true })

const FITTED_CELL_MASK = (1 << PACK.cells) - 1

function state(g: SegmentSnapshot, seg: number): string {
    if (seg >= PACK.fittedSegments) return 'unfitted'
    if (g.summary.q === 'missing') return 'missing'
    if (g.summary.q === 'stale') return 'stale'
    if (g.flags) return 'fault' /* any BMS segment flag, Disconnected included, on a fitted segment */
    if (g.degraded & FITTED_CELL_MASK) return 'degraded'
    return 'ok'
}

const bindings = computed<SvgBinding[]>(() =>
    props.snap.segments.slice(0, PACK.drawnSegments).flatMap((g, seg) => {
        const st = state(g, seg)
        const fitted = st !== 'unfitted'
        // Each value from its own group, and only while that group is fresh.
        const cells: number[] = []
        let allFresh = true
        for (let c = 0; c < PACK.cells; c++) {
            if (g.volt[c >> 2]?.q !== 'fresh') allFresh = false
            else if (g.cellMv[c] != null) cells.push(g.cellMv[c] as number)
        }
        const temps: number[] = []
        for (let ch = PACK.balancerTherms; ch < CELL_THERM_END; ch++) {
            if (g.temp[ch >> 3]?.q !== 'fresh') allFresh = false
            else if (g.thermC[ch] != null) temps.push(g.thermC[ch] as number)
        }
        const summaryFresh = g.summary.q === 'fresh'
        const stale = fitted && (!summaryFresh || !allFresh) ? '' : undefined

        let label = ''
        if (st === 'missing') label = 'NO DATA'
        else if (st === 'stale') label = `STALE ${fmtAge(g.summary.ageMs)}`
        else if (st === 'fault') label = bitCount(g.flags) === 1 ? 'FAULT' : `${bitCount(g.flags)} FAULTS`
        else if (st === 'degraded') label = `! ${bitCount(g.degraded & FITTED_CELL_MASK)} degraded`
        else if (fitted && !allFresh) label = 'Partial data'
        else if (fitted && g.balance & FITTED_CELL_MASK) label = `BAL ${bitCount(g.balance & FITTED_CELL_MASK)} cells`

        return [
            {
                selector: `#pack-seg${seg}`,
                attrs: { 'data-state': st, 'data-selected': seg === selected.value && fitted ? '' : undefined },
            },
            { selector: `#pack-seg${seg}-group`, attrs: { 'data-state': st } },
            {
                selector: `#pack-seg${seg}-maxtemp`,
                text: !fitted ? 'Not fitted' : temps.length ? fmtCelsius(Math.max(...temps)) : '--',
                attrs: { 'data-stale': stale },
            },
            {
                selector: `#pack-seg${seg}-mincell`,
                text: !fitted ? '' : cells.length ? fmtVolts(Math.min(...cells)) : '--',
                attrs: { 'data-stale': stale },
            },
            { selector: `#pack-seg${seg}-state`, text: label, attrs: { 'data-state': st } },
        ]
    }),
)

function pick(event: MouseEvent) {
    const id = (event.target as Element).closest('g')?.querySelector('[data-segment]')?.getAttribute('data-segment')
    if (id !== null && id !== undefined && Number(id) < PACK.fittedSegments) selected.value = Number(id)
}
</script>

<template>
    <!-- Below ~720 px the drawing's text gets too small to read: scroll sideways instead. -->
    <div class="scroll">
        <BoundSvg class="pack" :svg="packTopSvg" :bindings="bindings" @click="pick" />
    </div>
</template>

<style scoped>
.scroll {
    overflow-x: auto;
}
.pack {
    min-width: 720px;
}
.pack :deep(g:not([data-state='unfitted']) [data-segment]) {
    cursor: pointer;
}
.pack :deep(g[data-state='unfitted'] .seg-key) {
    display: none;
}
.pack :deep(.segment) {
    fill: var(--surface-tile);
    stroke: var(--border);
    stroke-width: 2;
}
.pack :deep(.segment[data-state='fault']) {
    fill: color-mix(in srgb, var(--red) 12%, var(--surface-tile));
    stroke: var(--red);
    stroke-width: 3;
}
.pack :deep(.segment[data-state='degraded']) {
    stroke: var(--amber);
    stroke-dasharray: 8 5;
    stroke-width: 3;
}
.pack :deep(.segment[data-state='stale']),
.pack :deep(.segment[data-state='missing']) {
    fill: var(--surface-unknown);
    stroke-dasharray: 8 5;
}
.pack :deep(.segment[data-state='unfitted']) {
    fill: var(--surface-page);
    stroke-dasharray: 2 6;
}
.pack :deep(.segment[data-selected]) {
    stroke: var(--blue);
    stroke-width: 5;
    stroke-dasharray: none;
}
.pack :deep(text) {
    fill: var(--ink-primary);
}
.pack :deep(.seg-label) {
    font-size: 20px;
    font-weight: 700;
}
.pack :deep(.seg-key) {
    font-size: 13px;
    fill: var(--ink-muted);
}
.pack :deep(.seg-value) {
    font-size: 22px;
    font-weight: 600;
    font-variant-numeric: tabular-nums;
}
.pack :deep(.seg-value[data-stale]) {
    fill: var(--ink-stale);
}
.pack :deep(.seg-state) {
    font-size: 15px;
    font-weight: 600;
    fill: var(--ink-muted);
}
.pack :deep(.seg-state[data-state='fault']) {
    fill: var(--red);
}
.pack :deep(.seg-state[data-state='degraded']) {
    fill: var(--amber);
}
</style>
