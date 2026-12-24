<script setup lang="ts">
import { computed } from 'vue'
import QualityTag from './QualityTag.vue'
import { PRECHARGE_STATES, RELAYS } from '@/domain/names'
import type { Snapshot } from '@/telemetry/model'

// Precharge board: state, the three relays (filled = CLOSED, outline = open,
// grey when stale) and tractive voltage. Same order as the LCD. Its flags
// are listed in the Devices card.
const props = defineProps<{ snap: Snapshot }>()
const p = computed(() => props.snap.precharge)
const have = computed(() => p.value.q !== 'missing')
const live = computed(() => p.value.q === 'fresh')
</script>

<template>
    <section class="card strip">
        <div class="block">
            <div class="card-head">Precharge <QualityTag :rx="p" /></div>
            <div class="state" :class="{ stale: !live }">
                {{ have && p.state !== null ? (PRECHARGE_STATES[p.state] ?? 'Unknown') : '--' }}
            </div>
        </div>
        <div class="relays">
            <div
                v-for="r in RELAYS"
                :key="r.bit"
                class="relay"
                :class="{ closed: have && p.relays & (1 << r.bit), stale: !live, none: !have }"
            >
                <div class="name">{{ r.label }}</div>
                <div class="pos">{{ !have ? '--' : p.relays & (1 << r.bit) ? 'CLOSED' : 'open' }}</div>
            </div>
        </div>
        <div class="block">
            <div class="card-head">Tractive voltage</div>
            <div class="state num" :class="{ stale: !live }">{{ have ? `${p.tractiveV} V` : '--' }}</div>
        </div>
    </section>
</template>

<style scoped>
.strip {
    display: grid;
    grid-template-columns: 1fr auto 1fr;
    align-items: center;
    gap: 24px;
}
.state {
    font-size: 26px;
    font-weight: 500;
}
.relays {
    display: flex;
    gap: 10px;
}
.relay {
    --ink: var(--ink-primary);
    width: 104px;
    padding: 8px 0;
    text-align: center;
    border: 2px solid var(--ink);
    border-radius: 6px;
    color: var(--ink);
}
.relay.stale {
    --ink: var(--ink-stale);
}
.relay.none {
    --ink: var(--border);
    color: var(--ink-stale);
}
.relay.closed {
    background: var(--ink);
    color: #fff;
}
.name {
    font-size: 15px;
}
.pos {
    font-size: 15px;
    font-weight: 600;
    margin-top: 2px;
}
@media (max-width: 980px) {
    .strip {
        grid-template-columns: 1fr;
    }
    .relays {
        flex-wrap: wrap;
    }
}
</style>
