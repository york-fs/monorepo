<script setup lang="ts">
import { computed } from 'vue'
import { devices } from '@/domain/derived'
import type { Snapshot } from '@/telemetry/model'

// BMS, precharge and Elcon charger: online/offline from each one's status
// frame (its heartbeat), then the faults it reports. Green dot = online,
// hollow grey = offline or never seen, red = the device reports a fault.
// Every state is also written out, never colour alone.
const props = defineProps<{ snap: Snapshot }>()
const list = computed(() => devices(props.snap))
</script>

<template>
    <section class="card">
        <div class="card-head">Devices on the cart bus</div>
        <div class="devices">
            <div v-for="d in list" :key="d.name" class="device">
                <div class="row">
                    <span
                        class="dot"
                        :class="d.link !== 'online' ? 'off' : d.faults.length ? 'fault' : 'on'"
                        aria-hidden="true"
                    />
                    <span class="name">{{ d.name }}</span>
                    <span class="word" :class="{ stale: d.link !== 'online' }">{{ d.word }}</span>
                </div>
                <div v-if="d.detail" class="detail num" :class="{ stale: d.link !== 'online' }">
                    {{ d.link === 'online' ? 'Output' : 'Last output' }} {{ d.detail }}
                </div>
                <ul class="msgs">
                    <li v-if="d.link !== 'online'" class="stale">
                        {{ d.link === 'missing' ? 'No status received' : 'No current status' }}: faults unknown
                    </li>
                    <template v-else>
                        <li v-for="f in d.faults" :key="f" class="fault">⚠ {{ f }}</li>
                        <li v-if="!d.faults.length" class="ok">No faults reported</li>
                        <li v-for="n in d.notes" :key="n" class="note">{{ n }}</li>
                    </template>
                </ul>
            </div>
        </div>
    </section>
</template>

<style scoped>
.devices {
    display: grid;
    grid-template-columns: repeat(3, minmax(0, 1fr));
    gap: 16px 24px;
    margin-top: 8px;
}
@media (max-width: 900px) {
    .devices {
        grid-template-columns: 1fr;
    }
}
.row {
    display: flex;
    align-items: center;
    gap: 10px;
    font-size: 20px;
}
.dot {
    width: 14px;
    height: 14px;
    border-radius: 50%;
    flex: none;
    border: 2px solid var(--ink-stale);
    background: transparent;
}
.dot.on {
    border-color: var(--green);
    background: var(--green);
}
.dot.fault {
    border-color: var(--red);
    background: var(--red);
}
.name {
    font-weight: 600;
}
.word {
    margin-left: 6px;
    font-weight: 500;
}
.detail {
    color: var(--ink-secondary);
    font-size: 15px;
    margin: 4px 0 0 24px;
}
.detail.stale {
    color: var(--ink-stale);
}
.msgs {
    list-style: none;
    padding: 0;
    margin: 8px 0 0 24px;
    font-size: 15px;
    display: grid;
    gap: 4px;
}
.fault {
    color: var(--red);
    font-weight: 600;
}
.ok {
    color: var(--ink-secondary);
}
.note {
    color: var(--ink-muted);
}
</style>
