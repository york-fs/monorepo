<script setup lang="ts">
import ChannelDialog from '@/components/ChannelDialog.vue'
import ChargeSummary from '@/components/ChargeSummary.vue'
import type { Selection } from '@/history/channel'
import { computed, ref } from 'vue'
import DevicesCard from '@/components/DevicesCard.vue'
import FaultBanner from '@/components/FaultBanner.vue'
import PackMatrix from '@/components/PackMatrix.vue'
import QualityTag from '@/components/QualityTag.vue'
import RelayStrip from '@/components/RelayStrip.vue'
import StatusBar from '@/components/StatusBar.vue'
import { devices, overview } from '@/domain/derived'
import { PACK, fmtAmps, fmtCelsius, fmtVolts } from '@/domain/names'
import HistoryChart, { type Trace } from '@/history/HistoryChart.vue'
import type { RollingHistory } from '@/history/rolling'
import type { Snapshot } from '@/telemetry/model'

defineEmits<{ segment: [index: number] }>()
const selection = ref<Selection | null>(null)
const props = defineProps<{ snap: Snapshot; history: RollingHistory; live: boolean }>()

// Last 10 minutes from the ESP32's rolling history (so it survives a page
// reload), drawn exactly like the Live graphs cell-voltage chart.
const WINDOW_S = 600
const range = computed(() => {
    const max = Math.max(1, props.history.newest.value)
    return { min: Math.max(0, max - WINDOW_S), max }
})
const voltTraces = computed<Trace[]>(() => {
    void props.history.revision.value
    const s = props.history.traces(range.value.min, range.value.max)
    return [
        { label: 'Highest cell', points: s.high, color: '#1f5fbf' },
        { label: 'Lowest cell', points: s.low, color: '#087c83', width: 1.5, fill: 'previous', fillColor: 'rgba(31, 95, 191, 0.16)' },
    ]
})

const o = computed(() => overview(props.snap))
const summary = computed(() => props.snap.bms.summary)
const current = computed(() => props.snap.bms.current)
const charger = computed(() => props.snap.charger)
const deviceFaults = computed(() => devices(props.snap).slice(1).flatMap(d => d.faults.map(f => d.name + ' · ' + f)))
const spread = computed(() => {
    const { minMv, maxMv, q } = summary.value
    return q === 'fresh' && minMv !== null && maxMv !== null && maxMv >= minMv ? (maxMv - minMv) + ' mV' : '—'
})
</script>

<template>
    <StatusBar :snap="snap" />
    <FaultBanner :snap="snap" />
    <div v-if="deviceFaults.length" class="faults" role="alert">{{ deviceFaults.join(' · ') }}</div>
    <main class="page">
        <section class="card readings num" aria-label="Charging overview">
            <div>
                <span>Charger output</span>
                <b>{{ charger.q === 'fresh' && charger.outV !== null ? charger.outV.toFixed(1) + ' V' : '—' }}</b>
                <small>{{ charger.q === 'fresh' && charger.outA !== null ? charger.outA.toFixed(1) + ' A' : '' }}<QualityTag :rx="charger" /></small>
            </div>
            <div>
                <span>HV+ / HV− · sign unconfirmed</span>
                <b>{{ current.q === 'fresh' ? fmtAmps(current.hvPosMa) : '—' }}</b>
                <small>{{ current.q === 'fresh' ? fmtAmps(current.hvNegMa) : '' }}<QualityTag :rx="current" /></small>
            </div>
            <div>
                <span>BMS high / low</span>
                <b>{{ summary.q === 'fresh' ? fmtVolts(summary.maxMv) : '—' }}</b>
                <small>{{ summary.q === 'fresh' ? fmtVolts(summary.minMv) : '' }}<QualityTag :rx="summary" /></small>
            </div>
            <div>
                <span>Cell spread</span>
                <b>{{ spread }}</b>
                <small :class="{ warn: o.degradedCells }">{{ o.segmentsReporting ? o.degradedCells + ' degraded' : '—' }}</small>
            </div>
            <div>
                <span>Balancing</span>
                <b>{{ o.segmentsReporting ? o.balancingCells + ' cells' : '—' }}</b>
                <small>{{ o.segmentsReporting }}/{{ PACK.fittedSegments }} reporting</small>
            </div>
            <div>
                <span>Hottest cell sensor</span>
                <b>{{ o.hottest ? fmtCelsius(o.hottest.c) : '—' }}</b>
                <small>{{ o.tempSegments }}/{{ PACK.fittedSegments }} segments fresh</small>
            </div>
        </section>
        <PackMatrix @inspect="selection = $event" :snap="snap" @segment="$emit('segment', $event)" />
        <PackMatrix @inspect="selection = $event" :snap="snap" temperature @segment="$emit('segment', $event)" />

        <ChannelDialog v-if="selection" :selection="selection" :history="history" :live="live" @close="selection = null" />
        <ChargeSummary :history="history" />
        <DevicesCard :snap="snap" />

        <RelayStrip :snap="snap" />

        <section class="card">
            <div class="card-head">
                <span>Cell voltage, last 10 minutes</span>
                <a class="more" href="#graphs">All live graphs →</a>
            </div>
            <HistoryChart
                :traces="voltTraces" :range="range" :cursor="-1" :markers="[]"
                y-label="Cell voltage (V)" :y-decimals="3" unit="V" :height="240" :min-span="0.05"
                x-title="Monitor uptime" no-zoom
            />
            <ul class="legend">
                <li><span class="sw" />Highest cell</li>
                <li><span class="sw lower" />Lowest cell</li>
                <li><span class="sw fill" />Spread between them</li>
                <li class="hint">Gaps: no fresh data</li>
            </ul>
        </section>
    </main>
</template>

<style scoped>
.page { display: grid; grid-template-columns: minmax(0, 1fr); gap: 10px; padding: 10px 18px 32px; max-width: 1600px; margin: auto; }
.readings { display: grid; grid-template-columns: 1fr 1.35fr repeat(3, 1fr) 1.15fr; padding: 10px 0; row-gap: 10px; }
.readings > div { display: grid; align-content: start; gap: 2px; padding: 0 clamp(8px, 1.15vw, 20px); border-left: 1px solid var(--border); }
.readings > div:first-child { border: none; }
.readings span { font-size: 12px; color: var(--ink-muted); font-weight: 550; }
.readings b { font-size: clamp(20px, 1.85vw, 32px); letter-spacing: -.035em; font-weight: 650; }
.readings small { font-size: 14px; color: var(--ink-secondary); }
.readings small.warn { color: var(--amber); }
.faults { color: white; background: var(--red); padding: 6px 20px; font-weight: 600; }
@media (max-height: 720px) {
    .page { gap: 6px; padding-top: 6px; }
    .readings { padding-block: 6px; }
}
@media (max-height: 640px) and (min-width: 1000px) {
    .readings b { font-size: 19px; }
    .page { gap: 4px; }
}
@media (max-width: 999px) {
    .readings { grid-template-columns: repeat(3, 1fr); }
    .page { padding-inline: 8px; }
}
@media (max-width: 600px) {
    .readings { grid-template-columns: repeat(2, 1fr); }
}
.hint {
    color: var(--ink-stale);
    font-size: 14px;
}
.more {
    color: var(--blue);
    font-weight: 600;
    text-decoration: none;
}
.legend {
    display: flex;
    flex-wrap: wrap;
    gap: 6px 18px;
    list-style: none;
    padding: 0;
    margin: 0 0 4px;
    font-size: 14px;
    color: var(--ink-secondary);
}
.legend li {
    display: inline-flex;
    align-items: center;
    gap: 6px;
}
.sw {
    width: 22px;
    border-top: 2px solid var(--blue);
}
.sw.lower {
    border-color: #087c83;
}
.sw.fill {
    border: 0;
    height: 10px;
    background: rgba(31, 95, 191, 0.16);
}
</style>
