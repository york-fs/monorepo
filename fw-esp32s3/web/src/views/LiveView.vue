<script setup lang="ts">
import { computed } from 'vue'
import DevicesCard from '@/components/DevicesCard.vue'
import FaultBanner from '@/components/FaultBanner.vue'
import QualityTag from '@/components/QualityTag.vue'
import RelayStrip from '@/components/RelayStrip.vue'
import StatusBar from '@/components/StatusBar.vue'
import { overview } from '@/domain/derived'
import { PACK, fmtAmps, fmtCelsius, fmtVolts } from '@/domain/names'
import HistoryChart, { type Trace } from '@/history/HistoryChart.vue'
import type { RollingHistory } from '@/history/rolling'
import type { Snapshot } from '@/telemetry/model'

const props = defineProps<{ snap: Snapshot; history: RollingHistory }>()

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
        { label: 'Highest cell', points: s.high, color: '#16191d' },
        { label: 'Lowest cell', points: s.low, color: '#16191d', dash: [6, 4], fill: 'previous', fillColor: 'rgba(31, 95, 191, 0.16)' },
    ]
})

const o = computed(() => overview(props.snap))
const summary = computed(() => props.snap.bms.summary)
const current = computed(() => props.snap.bms.current)
const vLive = computed(() => summary.value.q === 'fresh')
const iLive = computed(() => current.value.q === 'fresh')
const vHave = computed(
    () => summary.value.minMv !== null && summary.value.maxMv !== null && summary.value.minMv <= summary.value.maxMv,
)
</script>

<template>
    <StatusBar :snap="snap" />
    <FaultBanner :snap="snap" />

    <main class="page">
        <div class="cards">
            <section class="card">
                <div class="card-head">Cell voltage <QualityTag :rx="summary" /></div>
                <div class="key">Highest</div>
                <div class="big num" :class="{ stale: !vLive }">{{ vHave ? fmtVolts(summary.maxMv) : '--' }}</div>
                <div class="pair">
                    <span class="key">Lowest</span>
                    <span class="mid num" :class="{ stale: !vLive }">{{ vHave ? fmtVolts(summary.minMv) : '--' }}</span>
                </div>
                <div class="pair">
                    <span class="key">Spread</span>
                    <span class="mid num" :class="{ stale: !vLive }">
                        {{ vHave ? `${(summary.maxMv ?? 0) - (summary.minMv ?? 0)} mV` : '--' }}
                    </span>
                </div>
                <div v-if="o.degradedCells" class="note amber">
                    ! {{ o.degradedCells }} degraded cell reading{{ o.degradedCells === 1 ? '' : 's' }}
                </div>
            </section>

            <section class="card">
                <div class="card-head">Pack current <QualityTag :rx="current" /></div>
                <div class="key">HV+ sensor</div>
                <div class="big num" :class="{ stale: !iLive }">{{ fmtAmps(current.hvPosMa) }}</div>
                <div class="key">HV- sensor</div>
                <div class="big num" :class="{ stale: !iLive }">{{ fmtAmps(current.hvNegMa) }}</div>
                <div class="note">Sign not yet confirmed</div>
            </section>

            <section class="card">
                <div class="card-head">Hottest cell sensor</div>
                <div v-if="o.hottest && o.tempSegments < PACK.fittedSegments" class="key">
                    Partial ({{ o.tempSegments }} of {{ PACK.fittedSegments }} segments)
                </div>
                <div class="big num" :class="{ stale: !o.hottest }">{{ o.hottest ? fmtCelsius(o.hottest.c) : '--' }}</div>
                <div v-if="!o.hottest" class="note">No fresh readings</div>
                <div class="note">
                    Balancing: {{ o.segmentsReporting ? `${o.balancingCells} cells` : '--' }}
                </div>
            </section>
        </div>

        <DevicesCard :snap="snap" />

        <RelayStrip :snap="snap" />

        <section class="card">
            <div class="card-head">
                <span>Cell voltage, last 10 minutes</span>
                <a class="more" href="#graphs">All live graphs →</a>
            </div>
            <ul class="legend">
                <li><span class="sw" />Highest cell</li>
                <li><span class="sw dashed" />Lowest cell</li>
                <li><span class="sw fill" />Spread between them</li>
                <li class="hint">Gaps: no fresh data</li>
            </ul>
            <HistoryChart
                :traces="voltTraces" :range="range" :cursor="-1" :markers="[]"
                y-label="Cell voltage (V)" :y-decimals="3" unit="V" :height="240" :min-span="0.05"
                x-title="Monitor uptime" no-zoom
            />
        </section>
    </main>
</template>

<style scoped>
.page {
    display: grid;
    gap: 16px;
    padding: 16px 20px 32px;
    max-width: 1400px;
    margin: 0 auto;
}
.cards {
    display: grid;
    grid-template-columns: repeat(3, minmax(0, 1fr));
    gap: 16px;
}
@media (max-width: 900px) {
    .cards {
        grid-template-columns: 1fr;
    }
}
.key {
    color: var(--ink-muted);
    font-size: 15px;
    margin-top: 6px;
}
.big {
    font-size: 48px;
    font-weight: 500;
    line-height: 1.15;
}
.mid {
    font-size: 26px;
    font-weight: 500;
}
.sub {
    color: var(--ink-muted);
    font-size: 18px;
    margin: 4px 0 8px;
}
.pair {
    display: grid;
    grid-template-columns: 80px 1fr;
    align-items: baseline;
    margin-top: 6px;
}
.note {
    margin-top: 12px;
    color: var(--ink-stale);
    font-size: 14px;
}
.amber {
    color: var(--amber);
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
    border-top: 2px solid var(--ink-primary);
}
.sw.dashed {
    border-top-style: dashed;
}
.sw.fill {
    border: 0;
    height: 10px;
    background: rgba(31, 95, 191, 0.16);
}
</style>
