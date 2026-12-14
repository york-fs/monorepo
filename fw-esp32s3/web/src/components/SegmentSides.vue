<script setup lang="ts">
import { computed } from 'vue'
import segmentSidesSvg from '@/assets/bms/segment-sides.svg?raw'
import BoundSvg, { type SvgBinding } from './BoundSvg.vue'
import { PACK, fmtVolts } from '@/domain/names'
import type { Snapshot } from '@/telemetry/model'

// Both faces of the selected segment (drawing from the monorepo dashboard).
// Each cell value follows its own voltage group's freshness. Thermistors show
// BMS channel numbers: the physical thermistor map is not confirmed yet.
const props = defineProps<{ snap: Snapshot; segment: number }>()

// Drawing label per thermistor box, in BMS channel order 4-17 (provisional,
// same order as the dashboard's THERMISTOR_INDEX).
const THERM_LABELS = ['A-T1', 'A-T2', 'A-T3', 'A-T4', 'A-T5', 'A-T6', 'A-T7', 'B-T1', 'B-T2', 'B-T3', 'B-T4', 'B-T5', 'B-T6', 'B-T7']

// Each busbar tag label names the cell it shows ("A1 · C0 (+)"): find them so a
// balancing marker can be added to the right tag.
const cellTags = (() => {
    const map = new Map<number, { id: string; text: string }>()
    for (const m of segmentSidesSvg.matchAll(/<text id="(seg0-bb\w+)-label"[^>]*>([^<]*· C(\d+)[^<]*)<\/text>/g))
        map.set(Number(m[3]), { id: m[1] ?? '', text: m[2] ?? '' })
    return map
})()

const bindings = computed<SvgBinding[]>(() => {
    const g = props.snap.segments[props.segment]
    if (!g) return []
    // Balancing and degraded flags come with the summary (0x250): shown only
    // while it is fresh, never from a stale or missing summary.
    const summaryFresh = g.summary.q === 'fresh'
    const cells = Array.from({ length: PACK.cells }, (_, c): SvgBinding[] => {
        const rx = g.volt[c >> 2]
        const q = rx?.q ?? 'missing'
        const balancing = summaryFresh && (g.balance & (1 << c)) !== 0
        const degraded = summaryFresh && (g.degraded & (1 << c)) !== 0
        const tag = cellTags.get(c)
        return [
            {
                selector: `[data-cell="${c}"]`,
                attrs: { 'data-balancing': balancing ? '' : undefined, 'data-degraded': degraded ? '' : undefined },
            },
            {
                selector: `#seg0-cell${c}-value`,
                text: q === 'missing' ? 'NO DATA' : fmtVolts(g.cellMv[c] ?? null),
                attrs: { 'data-stale': q !== 'fresh' ? '' : undefined, 'data-degraded': degraded ? '' : undefined },
            },
            ...(tag
                ? [
                      { selector: `#${tag.id}-label`, text: balancing ? `${tag.text}  BAL` : tag.text },
                      { selector: `#${tag.id}-tag`, attrs: { 'data-balancing': balancing ? '' : undefined } },
                  ]
                : []),
        ]
    })
    const therms = THERM_LABELS.flatMap((label, i): SvgBinding[] => {
        const ch = PACK.balancerTherms + i
        const q = g.temp[ch >> 3]?.q ?? 'missing'
        const c = g.thermC[ch] ?? null
        const stale = q !== 'fresh' ? '' : undefined
        return [
            {
                selector: `#seg0-therm-${label}-value`,
                text: `ch${ch} ${q === 'missing' || c === null ? '--' : `${c}°C`}`,
                attrs: { 'data-stale': stale },
            },
            { selector: `#seg0-therm-${label}`, attrs: { 'data-stale': stale } },
        ]
    })
    return [...cells.flat(), ...therms]
})
</script>

<template>
    <!-- Both faces side by side need ~1100 px to stay legible: scroll sideways below that. -->
    <div class="scroll">
        <BoundSvg class="sides" :svg="segmentSidesSvg" :bindings="bindings" />
    </div>
</template>

<style scoped>
.scroll {
    overflow-x: auto;
}
.sides {
    min-width: 1100px;
}
.sides :deep(.frame) {
    fill: var(--surface-page);
}
.sides :deep(.busbar) {
    fill: color-mix(in srgb, var(--ink-muted) 22%, var(--surface-tile));
    stroke: var(--ink-muted);
    stroke-width: 1.5;
}
.sides :deep(.cell) {
    fill: color-mix(in srgb, var(--ink-muted) 18%, var(--surface-tile));
    stroke: var(--border);
}
.sides :deep(.cell[data-balancing]) {
    fill: color-mix(in srgb, var(--ink-primary) 45%, var(--surface-tile));
}
.sides :deep(.cell[data-degraded]) {
    stroke: var(--amber);
    stroke-dasharray: 4 3;
    stroke-width: 2;
}
.sides :deep(.thermistor) {
    fill: color-mix(in srgb, var(--ink-muted) 30%, var(--surface-page));
}
.sides :deep([id$='-tag']) {
    transform: scale(1.5);
    transform-box: fill-box;
    transform-origin: center;
}
.sides :deep(.tag-bg) {
    fill: var(--surface-tile);
    stroke: var(--border);
}
.sides :deep([data-balancing] .tag-bg) {
    stroke: var(--ink-primary);
    stroke-width: 2;
}
.sides :deep(text) {
    font-family: var(--font-sans);
    fill: var(--ink-primary);
}
.sides :deep(.tag-label) {
    font-size: 13px;
    font-weight: 600;
    fill: var(--ink-secondary);
}
.sides :deep(.therm-value) {
    font-size: 13px;
    font-weight: 600;
    font-variant-numeric: tabular-nums;
}
.sides :deep(.cell-value) {
    font-size: 15px;
    font-weight: 600;
    font-variant-numeric: tabular-nums;
}
.sides :deep(.cell-value[data-degraded]) {
    fill: var(--amber);
}
/* After the degraded rule (same specificity): a stale reading is grey even if
 * it was flagged degraded. */
.sides :deep(.cell-value[data-stale]) {
    fill: var(--ink-stale);
}
/* Stale thermistor: light dashed pill, darker text (4.6:1 instead of 1.9:1). */
.sides :deep(.thermistor[data-stale]) {
    fill: var(--surface-unknown);
    stroke: var(--ink-stale);
    stroke-width: 1;
    stroke-dasharray: 3 2;
}
.sides :deep(.therm-value[data-stale]) {
    fill: var(--ink-muted);
}
.sides :deep(.side-title) {
    font-size: 28px;
    font-weight: 700;
}
.sides :deep(.side-sub) {
    font-size: 15px;
    fill: var(--ink-muted);
}
</style>
