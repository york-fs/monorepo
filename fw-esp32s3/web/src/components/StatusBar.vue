<script setup lang="ts">
import { computed } from 'vue'
import { CHARGE_STATES, fmtAge } from '@/domain/names'
import type { Snapshot } from '@/telemetry/model'

const props = defineProps<{ snap: Snapshot }>()

const charge = computed(() => {
    const c = props.snap.bms.charge
    const name = c.state === null ? 'Unknown' : (CHARGE_STATES[c.state] ?? 'Unknown')
    if (c.q === 'fresh') return { caption: 'Charge state', value: name, live: true }
    if (c.q === 'stale') return { caption: `Last: ${name}, ${fmtAge(c.ageMs)} ago`, value: 'No charge status', live: false }
    return { caption: 'Charge state', value: 'No charge status', live: false }
})

const bms = computed(() => {
    const s = props.snap.bms.status
    if (s.q === 'fresh') return { value: 'Receiving', live: true }
    if (s.q === 'stale') return { value: `STALE ${fmtAge(s.ageMs)}`, live: false }
    return { value: 'No data', live: false }
})

// Same words as the LCD header (stm32/App/ui.c).
const rec = computed(() => {
    const r = props.snap.recording
    switch (r.state) {
        case 'recording':
            return { value: `Recording S${String(r.session).padStart(4, '0')}`, cls: '' }
        case 'waiting':
            return { value: 'Waiting for BMS', cls: 'muted' }
        case 'formatting':
            return { value: 'Formatting card', cls: 'amber' }
        case 'card-error':
            return { value: 'SD card error', cls: 'amber' }
        case 'card-full':
            return { value: 'SD card full', cls: 'amber' }
        case 'unknown':
            return { value: 'Unknown', cls: 'stale' }
        default:
            return { value: 'No SD card', cls: 'stale' }
    }
})

const can = computed(() => {
    const c = props.snap.can
    if (props.snap.source !== 'can')
        return { caption: `CAN (${props.snap.source === 'mock' ? 'mockup data' : 'PC replay'})`, value: props.snap.source === 'mock' ? 'MOCKUP' : 'REPLAY', cls: 'amber' }
    const caption = `CAN ${c.bitrate / 1000} kbit/s`
    if (c.receiving === null) return { caption, value: 'Unknown', cls: 'stale' }
    if (c.busOff || c.errorPassive) return { caption, value: c.busOff ? 'Bus off' : 'Bus errors', cls: 'amber' }
    return { caption, value: c.receiving ? 'Receiving' : 'No traffic', cls: c.receiving ? '' : 'stale' }
})
</script>

<template>
    <div class="bar">
        <div class="field">
            <div class="caption">{{ charge.caption }}</div>
            <div class="value" :class="{ stale: !charge.live }">{{ charge.value }}</div>
        </div>
        <div class="field">
            <div class="caption">BMS data</div>
            <div class="value num" :class="{ stale: !bms.live }">{{ bms.value }}</div>
        </div>
        <div class="field">
            <div class="caption">{{ can.caption }}</div>
            <div class="value" :class="can.cls">{{ can.value }}</div>
        </div>
        <div class="field">
            <div class="caption">Recording</div>
            <div class="value" :class="rec.cls">{{ rec.value }}</div>
        </div>
    </div>
</template>

<style scoped>
.bar {
    display: grid;
    grid-template-columns: repeat(4, minmax(0, 1fr));
    background: var(--surface-tile);
    border-bottom: 1px solid var(--border);
}
.field {
    padding: 6px 20px;
}
.caption {
    color: var(--ink-muted);
    font-size: 12px;
}
.value {
    font-size: 16px;
    font-weight: 600;
    margin-top: 2px;
}
.amber {
    color: var(--amber);
}
.muted {
    color: var(--ink-muted);
}
@media (max-width: 640px) {
    .bar {
        grid-template-columns: repeat(2, minmax(0, 1fr));
    }
}
</style>
