<script setup lang="ts">
import { computed } from 'vue'
import { observations, second } from '@/history/observations'
import { CHARGE_STATES } from '@/domain/names'
import { fmtElapsed } from '@/history/log'
import type { RollingHistory } from '@/history/rolling'
const props = defineProps<{ history: RollingHistory }>()
const report = computed(() => {
    const h = props.history
    h.revision.value
    const rows = h.samples(h.oldest(), h.newest.value)
    const end = rows.at(-1)
    if (!end) return null
    let i = rows.length - 1
    while (i && rows[i-1]!.session === end.session && rows[i-1]!.replay === end.replay) i--
    const data = rows.slice(i)
    return { start: second(data[0]!), end, ...observations(data) }
})
</script>
<template>
    <section v-if="report" class="card num">
        <header><b>Charging summary</b>
            <span>{{ report.end.replay ? 'Replay · ' : '' }}{{ report.end.session === null ? 'Unrecorded' : 'S' + String(report.end.session).padStart(4, '0') }}
                · Loaded samples · uptime {{ fmtElapsed(report.start * 1000) }} – {{ fmtElapsed(report.end.ms) }}</span>
            <button v-if="history.remote" @click="history.select(0)">Load up to 24 h</button>
        </header>
        <small v-if="history.status.value">{{ history.status.value }}</small>
        <div class="stats">
            <div><small>Last sampled phase</small>{{ CHARGE_STATES[report.end.phase-1] ?? '—' }}</div>
            <div v-for="key in (['high', 'low'] as const)" :key="key">
                <small>{{ key === 'high' ? 'Highest' : 'Lowest' }} cell · first → last fresh</small>
                {{ report.first?.values[key].toFixed(3) ?? '—' }} → {{ report.last?.values[key].toFixed(3) ?? '—' }} V
            </div>
            <div><small>Peak cell sensor · uptime</small>
                {{ report.peak ? report.peak.values.hot + ' °C · ' + fmtElapsed(report.peak.ms) : '—' }}
            </div>
        </div>
        <div class="faults">Reported faults · {{ report.faults.join(' · ') || 'None observed in available samples' }}</div>
    </section>
</template>
<style scoped>
header, .stats { display: flex; align-items: center; flex-wrap: wrap; gap: 10px 22px; }
header span, small, .faults { font-size: 12px; color: var(--ink-muted); }
.stats { margin: 14px 0; font-weight: 600; }
.stats div { flex: 1 1 190px; }
small { display: block; font-weight: 500; margin-bottom: 4px; }
button { color: var(--blue); border: 0; cursor: pointer; background: transparent; margin-left: auto; }
</style>
