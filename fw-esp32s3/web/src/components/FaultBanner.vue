<script setup lang="ts">
import { computed } from 'vue'
import { faultItems, overview } from '@/domain/derived'
import { PACK } from '@/domain/names'
import type { Snapshot } from '@/telemetry/model'

// BMS fault flags drive this banner. "No BMS faults reported" only while the
// BMS status is fresh; otherwise the fault state is unknown.
const props = defineProps<{ snap: Snapshot }>()

const state = computed(() => {
    const status = props.snap.bms.status
    if (status.q !== 'fresh')
        return {
            kind: 'unknown',
            text: status.q === 'missing' ? 'No BMS status received - fault state unknown' : 'BMS status STALE - fault state unknown',
        }
    const items = faultItems(props.snap)
    if (items.length) return { kind: 'fault', text: `BMS FAULT: ${items.join('; ')}` }
    const reporting = overview(props.snap).segmentsReporting
    return {
        kind: 'ok',
        text:
            reporting < PACK.fittedSegments
                ? `No BMS faults reported (segment detail fresh for ${reporting}/${PACK.fittedSegments})`
                : 'No BMS faults reported',
    }
})
</script>

<template>
    <div class="banner" :class="state.kind" role="status">
        <span class="icon" aria-hidden="true">{{ state.kind === 'fault' ? '⚠' : state.kind === 'ok' ? '✓' : '' }}</span>
        {{ state.text }}
    </div>
</template>

<style scoped>
.banner {
    padding: 14px 20px;
    font-size: 19px;
    font-weight: 500;
    background: var(--surface-tile);
    border-bottom: 1px solid var(--border);
}
.banner.fault {
    background: var(--red);
    color: #fff;
}
.banner.unknown {
    background: var(--surface-unknown);
}
.icon {
    display: inline-block;
    min-width: 1.4em;
}
</style>
