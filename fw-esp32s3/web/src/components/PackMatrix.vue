<script setup lang="ts">
import { computed, ref } from 'vue'
import type { Snapshot } from '@/telemetry/model'
import type { Selection } from '@/history/channel'
import { matrix } from '@/domain/matrix'

const props = defineProps<{ snap: Snapshot; temperature?: boolean }>()
defineEmits<{ segment: [index: number]; inspect: [s: Selection] }>()
const grid = computed(() => matrix(props.snap, !!props.temperature))
// Mark just the two channels named above the grid, including when values tie.
function extreme(r: (typeof grid.value.rows)[number]['readings'][number]) {
    if (grid.value.low === grid.value.high) return ''
    return r === grid.value.min ? 'minimum' : r === grid.value.max ? 'maximum' : ''
}
const heat = ref(false)
const deviation = ref(false)
function reading(v: number) {
    if (!deviation.value || grid.value.mean === null) return format(v)
    const delta = Math.round((v - grid.value.mean) * 10) / 10
    return (delta > 0 ? '+' : '') + delta.toFixed(1)
}
function tint(v: number | null) {
    const { low, high } = grid.value
    if (!heat.value || v === null || high === low) return
    const level = (v - low) / (high - low)
    const color = level < 0.5 ? '#388fed' : '#e99432'
    return { background: `color-mix(in srgb, ${color} ${Math.round(Math.abs(level - .5) * 76)}%, var(--surface-tile))` }
}
const format = (v: number) => props.temperature ? v + '°' : (v / 1000).toFixed(3)
</script>

<template>
    <section class="card matrix num">
        <header>
            <h2>{{ temperature ? 'Cell temperatures · °C' : deviation ? 'Δ from fresh mean · mV' : 'Cell voltages · V' }}</h2>
            <span class="count" :class="{ partial: grid.count < grid.rows.length * grid.columns.length }">
                {{ grid.count }}/{{ grid.rows.length * grid.columns.length }} fresh
            </span>
            <button class="option" :aria-pressed="heat" @click="heat = !heat">Heatmap</button>
            <button v-if="!temperature" class="option" :aria-pressed="deviation" @click="deviation = !deviation">Δ mV</button>
            <div class="extrema">
                <span v-if="grid.min">▼ Min <b>{{ format(grid.low) }}</b> · {{ grid.min.id }}</span>
                <span v-if="grid.max">▲ Max <b>{{ format(grid.high) }}</b> · {{ grid.max.id }}</span>
            </div>
        </header>
        <div class="scroll">
            <table :aria-label="temperature ? 'Cell temperatures by BMS channel in Celsius' : deviation ? 'Deviation from fresh cell mean in millivolts' : 'Cell voltages in volts'">
                <thead><tr>
                    <th scope="col">Seg</th>
                    <th v-for="n in grid.columns" :key="n" scope="col">{{ temperature ? 'T' : 'C' }}{{ n }}</th>
                </tr></thead>
                <tbody>
                    <tr v-for="(row, index) in grid.rows" :key="row.letter">
                        <th scope="row">
                            <button :aria-label="'Open segment ' + row.letter" @click="$emit('segment', index)">{{ row.letter }} ↗</button>
                        </th>
                        <td v-for="r in row.readings" :key="r.channel" :style="tint(r.value)"
                            :class="{ extreme: extreme(r),
                                      degraded: r.degraded, stale: r.stale }"
                            :title="[r.id, r.stale ? 'Stale' : r.value === null ? 'Missing' : format(r.value),
                                r.balancing && 'Balancing', r.degraded && 'Degraded'].filter(Boolean).join(' · ')">
                            <button class="reading" :aria-label="'Inspect ' + r.id + ' ' + (r.stale ? 'stale' : r.value === null ? 'missing' : reading(r.value))
                                    + (extreme(r) ? ' ' + extreme(r) : '')"
                                @click="$emit('inspect', {segment: index, channel: r.channel, temperature: !!temperature})">
                            <span v-if="extreme(r)" class="arrow" aria-hidden="true">{{ r === grid.min ? '▼' : '▲' }}</span>
                            <i v-if="r.balancing" aria-label="Balancing">●</i>
                            {{ r.stale ? 'STALE' : r.value === null ? '—' : reading(r.value) }}
                            <strong v-if="r.degraded" aria-label="Degraded">!</strong>
                            </button>
                        </td>
                    </tr>
                </tbody>
            </table>
        </div>
        <footer v-if="temperature"><span v-if="heat">Blue → amber · fresh min to max · </span>T = BMS channel · Physical sensor positions unconfirmed · — Missing</footer>
        <footer v-else><span>● Balancing</span> <b>! Degraded reading</b> · — Missing · {{ heat ? "Blue → amber · fresh min to max" : "Select a reading for history" }}</footer>
    </section>
</template>

<style scoped>
.matrix { padding: 9px 12px 7px; }
header, .extrema { display: flex; align-items: center; gap: 5px 14px; flex-wrap: wrap; }
header { padding: 0 3px; font-size: 12px; }
h2 { font-size: 15px; margin: 0; letter-spacing: -.02em; }
.count, th, footer { color: var(--ink-muted); }
.extrema { margin-left: auto; }
.scroll { overflow-x: auto; }
table { width: 100%; min-width: 910px; table-layout: fixed; border-spacing: 3px; text-align: center; }
th { font-size: 11px; font-weight: 550; }
th:first-child { width: 44px; position: sticky; left: 0; background: var(--surface-tile); z-index: 1; }
td, th { padding: 0; }
td, button { height: clamp(20px, 3.3vh, 34px); background: var(--matrix-bg, #f1f4f8); border-radius: 4px; font-size: clamp(12px, 1vw, 15px); font-weight: 600; }
td { position: relative; }
td.extreme { box-shadow: inset 0 0 0 1px var(--ink-stale); }
.arrow { position: absolute; top: 2px; left: 2px; font-size: 8px; line-height: 1; color: var(--ink-secondary); }
.extreme i { top: auto; bottom: 2px; transform: none; line-height: 1; }
td.stale { font-size: 10px; }
td.degraded { outline: 1px dashed var(--amber); outline-offset: -1px; }
button { width: 100%; border: 0; cursor: pointer; color: var(--blue); font-family: inherit; background: var(--matrix-bg,#e8f0fd); }
button:hover { background: var(--blue); color: white; }
i, strong { position: absolute; font-style: normal; top: 50%; transform: translateY(-50%); }
i { left: 3px; font-size: 8px; }
strong { right: 3px; }
i, footer span { color: var(--blue); }
strong, footer b, .partial { color: var(--amber); }
footer { padding: 1px 3px; font-size: 11px; }
footer span { margin-right: 12px; }
@media (max-height: 720px) and (min-width: 960px) {
    .matrix { padding-block: 5px; }
    table { border-spacing: 3px 2px; }
    td, button { height: 20px; }
}
button.option { width: auto; height: 22px; font-size: 11px; padding: 0 8px; background: var(--surface-page); color: var(--ink-secondary); }
button.option[aria-pressed=true] { color: var(--blue); box-shadow: inset 0 0 0 1px currentColor; }
button.reading { color: inherit; font: inherit; background: transparent; padding: 0; }
button.reading:hover, button.reading:focus-visible { box-shadow: inset 0 0 0 2px var(--blue); }
/* Turn rows into columns on narrow screens. Keep the same table semantics. */
@media (max-width: 760px) {
    table { display: grid; grid-template-columns: 30px repeat(5, minmax(54px, 1fr)); min-width: 310px; gap: 2px; margin-block: 5px; }
    thead, tbody { display: contents; }
    tr { display: grid; gap: 2px; grid-auto-rows: 28px; }
    th { align-content: center; }
    th:first-child { position: static; width: auto; }
    td, button { height: 28px; font-size: 12px; }
    button.option { height: 28px; }
    header { gap: 5px 8px; }
    .extrema { width: 100%; justify-content: space-between; }
    .matrix { padding-inline: 6px; }
    i { left: 1px; font-size: 6px; }
    strong { right: 1px; }
}

</style>
