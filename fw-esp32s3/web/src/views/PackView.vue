<script setup lang="ts">
import { computed } from 'vue'
import FaultBanner from '@/components/FaultBanner.vue'
import PackTop from '@/components/PackTop.vue'
import QualityTag from '@/components/QualityTag.vue'
import SegmentSides from '@/components/SegmentSides.vue'
import StatusBar from '@/components/StatusBar.vue'
import { overview } from '@/domain/derived'
import {
    CELL_BUSBAR,
    CELL_THERM_END,
    FITTED_CELL_MASK,
    PACK,
    SEGMENT_FLAGS,
    SEGMENT_LETTERS,
    bitCount,
    flagNames,
    fmtVolts,
    thermistorLabel,
} from '@/domain/names'
import type { Snapshot } from '@/telemetry/model'

// Pack page: choose a segment, then every reading it reports. Each value
// follows its own CAN group's freshness, as on the LCD.
const props = defineProps<{ snap: Snapshot }>()
const selected = defineModel<number>({ required: true })

const o = computed(() => overview(props.snap))
const seg = computed(() => props.snap.segments[selected.value])
/** Fault, balancing and degraded flags come with the summary: only shown while it is fresh. */
const summaryFresh = computed(() => seg.value?.summary.q === 'fresh')
const flags = computed(() => (seg.value && summaryFresh.value ? flagNames(seg.value.flags, SEGMENT_FLAGS) : []))

const cells = computed(() => {
    const g = seg.value
    if (!g) return []
    return Array.from({ length: PACK.cells }, (_, c) => {
        const q = g.volt[c >> 2]?.q ?? 'missing'
        return {
            cell: c,
            busbar: CELL_BUSBAR[c],
            mv: q === 'missing' ? null : (g.cellMv[c] ?? null),
            q,
            bal: summaryFresh.value && (g.balance & (1 << c)) !== 0,
            deg: summaryFresh.value && (g.degraded & (1 << c)) !== 0,
        }
    })
})

const therms = computed(() => {
    const g = seg.value
    if (!g) return []
    return Array.from({ length: CELL_THERM_END }, (_, ch) => {
        const q = g.temp[ch >> 3]?.q ?? 'missing'
        return { ch, label: thermistorLabel(ch), c: q === 'missing' ? null : (g.thermC[ch] ?? null), q }
    })
})

const cellRange = computed(() => {
    const v = cells.value.filter((c) => c.q === 'fresh' && c.mv !== null).map((c) => c.mv as number)
    return v.length ? { lo: Math.min(...v), hi: Math.max(...v), n: v.length } : null
})
</script>

<template>
    <StatusBar :snap="snap" />
    <FaultBanner :snap="snap" />

    <main class="page">
        <section class="card">
            <div class="card-head">
                <span>Pack · {{ o.segmentsReporting }} / {{ PACK.fittedSegments }} segments reporting</span>
                <span class="hint">Pack map {{ PACK.mapId }} · click a segment</span>
            </div>
            <PackTop v-model="selected" :snap="snap" />
        </section>

        <section v-if="seg" class="card">
            <div class="card-head">
                <span class="title">Segment {{ SEGMENT_LETTERS[selected] }}</span>
                <QualityTag :rx="seg.summary" />
            </div>
            <div class="facts">
                <span v-if="flags.length" class="fault">BMS FAULT: {{ flags.join('; ') }}</span>
                <span v-else-if="summaryFresh">No segment faults reported</span>
                <span v-else class="stale">Fault state unknown</span>
                <span v-if="cellRange" class="num">
                    Cells {{ fmtVolts(cellRange.lo) }} – {{ fmtVolts(cellRange.hi) }}, spread
                    {{ cellRange.hi - cellRange.lo }} mV
                    <template v-if="cellRange.n < PACK.cells">(from {{ cellRange.n }} of {{ PACK.cells }} cells)</template>
                </span>
                <span>Balancing: {{ summaryFresh ? `${bitCount(seg.balance & FITTED_CELL_MASK)} cells` : '--' }}</span>
                <span v-if="summaryFresh && seg.degraded & FITTED_CELL_MASK" class="amber">
                    ! {{ bitCount(seg.degraded & FITTED_CELL_MASK) }} degraded
                    reading{{ bitCount(seg.degraded & FITTED_CELL_MASK) === 1 ? '' : 's' }}
                </span>
            </div>

            <div class="tables">
                <table>
                    <thead>
                        <tr><th>Cell</th><th>Busbar</th><th class="r">Voltage</th><th></th></tr>
                    </thead>
                    <tbody>
                        <tr v-for="c in cells" :key="c.cell" :class="{ stale: c.q !== 'fresh' }">
                            <td>C{{ c.cell }}</td>
                            <td>{{ c.busbar }}</td>
                            <td class="r num" :class="{ amber: c.deg && c.q === 'fresh' }">
                                {{ c.mv === null ? '--' : fmtVolts(c.mv) }}
                            </td>
                            <td>
                                <span v-if="c.bal" class="chip">BAL</span>
                                <span v-if="c.deg" class="chip deg">DEG</span>
                                <span v-if="c.q === 'stale'" class="tag">STALE</span>
                            </td>
                        </tr>
                    </tbody>
                </table>
                <table>
                    <thead>
                        <tr><th>Channel</th><th>Sensor</th><th class="r">Temperature</th><th></th></tr>
                    </thead>
                    <tbody>
                        <tr
                            v-for="t in therms"
                            :key="t.ch"
                            :class="{ stale: t.q !== 'fresh', sep: t.ch === PACK.balancerTherms }"
                        >
                            <td>ch{{ t.ch }}</td>
                            <td>{{ t.label }}</td>
                            <td class="r num">{{ t.c === null ? '--' : `${t.c} °C` }}</td>
                            <td><span v-if="t.q === 'stale'" class="tag">STALE</span></td>
                        </tr>
                    </tbody>
                </table>
            </div>
            <p class="hint">
                Balancer thermistors (ch0–3) sit on the segment board and are not cell temperatures. Cell thermistor
                positions (A-T1 … B-T7) are provisional until checked on the pack.
            </p>
        </section>

        <section class="card">
            <div class="card-head">
                <span>Segment {{ SEGMENT_LETTERS[selected] }}, both faces</span>
                <span class="hint">BAL = balancing</span>
            </div>
            <SegmentSides :snap="snap" :segment="selected" />
        </section>
    </main>
</template>

<style scoped>
.page {
    display: grid;
    grid-template-columns: minmax(0, 1fr);
    gap: 16px;
    padding: 16px 20px 32px;
    max-width: 1400px;
    margin: 0 auto;
}
.title {
    font-size: 20px;
    font-weight: 600;
    color: var(--ink-primary);
}
.hint {
    color: var(--ink-stale);
    font-size: 14px;
}
.facts {
    display: flex;
    flex-wrap: wrap;
    gap: 8px 28px;
    margin: 4px 0 16px;
    font-size: 16px;
}
.fault {
    color: var(--red);
    font-weight: 600;
}
.amber {
    color: var(--amber);
}
.tables {
    display: grid;
    grid-template-columns: repeat(2, minmax(0, 1fr));
    gap: 24px;
}
@media (max-width: 800px) {
    .tables {
        grid-template-columns: 1fr;
    }
}
table {
    width: 100%;
    border-collapse: collapse;
    font-size: 15px;
}
th {
    text-align: left;
    font-weight: 500;
    color: var(--ink-muted);
    border-bottom: 1px solid var(--border);
    padding: 6px 8px;
}
td {
    padding: 5px 8px;
    border-bottom: 1px solid #eceef1;
}
.r {
    text-align: right;
}
tr.stale td {
    color: var(--ink-stale);
}
tr.sep td {
    border-top: 2px solid var(--border);
}
.chip {
    display: inline-block;
    font-size: 12px;
    font-weight: 600;
    color: #fff;
    background: var(--ink-primary);
    border-radius: 3px;
    padding: 1px 6px;
    margin-right: 4px;
}
.chip.deg {
    background: var(--amber);
}
@media (max-width: 640px) {
    .page { padding: 8px; gap: 8px; }
    .tables { overflow-x: auto; }
}
</style>
