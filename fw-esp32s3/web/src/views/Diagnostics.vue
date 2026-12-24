<script setup lang="ts">
import { computed, onBeforeUnmount, onMounted, shallowRef, ref } from 'vue'
import type { Scenario } from '@/telemetry/mock'
import type { Snapshot } from '@/telemetry/model'
import { fmtElapsed } from '@/history/log'
import type { RollingHistory } from '@/history/rolling'
import { observations } from '@/history/observations'

defineEmits<{ toggle: []; scenario: [scenario: Scenario] }>()
const props = defineProps<{
    demo: Scenario | null
    scenarios: { id: Scenario; label: string }[]
    saved: boolean
    snap: Snapshot | null
    history: RollingHistory
    malformed: number
    age: number | null
}>()
interface Info {
    fw: string; snapshots_ok: number; snapshots_bad: number; last_snapshot_age_ms: number
    history_capacity: number; detail_capacity: number; heap_free_bytes: number; uptime_ms: number; psram_free_bytes: number
    uart_errors: number; uart_overflows: number; long_lines: number
}
const info = shallowRef<Info>()
const error = ref('')
let timer: ReturnType<typeof setTimeout>
let controller: AbortController | undefined
async function poll() {
    if (!props.history.remote) return
    controller = new AbortController()
    const timeout = setTimeout(() => controller?.abort(), 4000)
    try {
        const r = await fetch('/api/info', { cache: 'no-store', signal: controller.signal })
        if (!r.ok) throw Error()
        info.value = await r.json()
        error.value = ''
    } catch {
        info.value = undefined
        error.value = 'ESP32 diagnostics unavailable · retrying'
    } finally {
        clearTimeout(timeout)
        if (controller) timer = setTimeout(poll, 2000)
    }
}
onMounted(poll)
onBeforeUnmount(() => { clearTimeout(timer); controller?.abort(); controller = undefined })
const events = computed(() => {
    const h = props.history
    h.revision.value
    return observations(h.samples(h.oldest(), h.newest.value)).events.slice(-300).reverse()
})
const fields = computed(() => {
    const i = info.value
    if (!i) return []
    return [
        ['ESP32 firmware', i.fw], ['U5G9 firmware', props.snap?.firmware ?? 'Unknown'],
        ['ESP32 uptime', fmtElapsed(i.uptime_ms)], ['Last valid UART snapshot', i.last_snapshot_age_ms < 0 ? 'Never' : i.last_snapshot_age_ms + ' ms ago'],
        ['Valid snapshots', i.snapshots_ok], ['Rejected snapshots', i.snapshots_bad],
        ['UART frame / parity errors', i.uart_errors], ['UART overflows', i.uart_overflows], ['Oversized lines', i.long_lines],
        ['Free internal heap', i.heap_free_bytes + ' B'], ['Free PSRAM', i.psram_free_bytes + ' B'],
        ['Overview / channel capacity', i.history_capacity + ' / ' + i.detail_capacity + ' samples'],
        ['Rejected by browser', props.malformed], ['Browser sample age', props.age === null ? '—' : props.age + ' ms'],
    ]
})
</script>
<template>
    <main>
        <section v-if="!saved" class="card">
            <div class="mode">
                <div>
                    <h2 id="demo-title">Demo mode</h2>
                    <p id="demo-help">Simulate readings in this browser tab. Live readings are hidden during the demo. SD logging is unaffected.</p>
                </div>
                <button class="switch" role="switch" :aria-checked="!!demo" aria-labelledby="demo-title"
                    aria-describedby="demo-help" @click="$emit('toggle')"><span /></button>
            </div>
            <div v-if="demo" class="scenarios" role="group" aria-label="Demo scenario">
                <button v-for="s in scenarios" :key="s.id" :aria-pressed="demo === s.id"
                    @click="demo !== s.id && $emit('scenario', s.id)">{{ s.label }}</button>
            </div>
        </section>
        <section class="card">
            <h2>{{ demo ? 'Simulated monitor' : 'Monitor diagnostics' }}</h2>
            <p v-if="!history.remote && !demo">Hardware diagnostics require a live connection.</p>
            <p v-if="error" role="status">{{ error }}</p>
            <dl class="num">
                <div v-for="[key, value] in fields" :key="key"><dt>{{ key }}</dt><dd>{{ value }}</dd></div>
                <template v-if="snap">
                    <div><dt>Monitor uptime at sample</dt><dd>{{ fmtElapsed(snap.tMs) }}</dd></div>
                    <div><dt>CAN at sample</dt><dd>{{ snap.can.bitrate / 1000 }} kbit/s · {{ snap.can.receiving === null ? 'Unknown' : snap.can.busOff ? 'Bus off' : snap.can.errorPassive ? 'Error passive' : snap.can.receiving ? 'Receiving' : 'No traffic' }}</dd></div>
                    <div><dt>BMS I²C errors</dt><dd>{{ snap.bms.status.q === 'fresh' ? snap.bms.status.i2cErrors : '—' }}</dd></div>
                </template>
            </dl>
        </section>
        <section class="card">
            <h2>Sampled events</h2>
            <p>Newest first · up to 300 events from loaded history · monitor uptime</p>
            <p v-if="!events.length">No events observed.</p>
            <div v-for="(event, i) in events" :key="i" class="entry"><time class="num">{{ fmtElapsed(event.x * 1000) }}</time>{{ event.text }}</div>
        </section>
    </main>
</template>
<style scoped>
main { max-width: 1320px; margin: auto; padding: 14px; display: grid; gap: 14px; }
h2 { font-size: 18px; margin: 0; }
dl { display: grid; grid-template-columns: repeat(auto-fit,minmax(205px,1fr)); gap: 18px; }
dt,p,time { color: var(--ink-muted); font-size: 13px; }
dd { margin: 4px 0 0; font-weight: 600; }
.entry { padding: 8px 0; border-top: 1px solid var(--border); font-size: 14px; }
time { display: inline-block; min-width: 90px; }
.mode, .scenarios { display: flex; gap: 10px; align-items: center; }
.mode { justify-content: space-between; }
.mode p { margin: 5px 0 0; }
button { cursor: pointer; }
.switch { flex: 0 0 48px; padding: 3px; border-radius: 20px; border: 0; background: var(--ink-muted); }
.switch span { display: block; border-radius: 50%; width: 21px; height: 21px; background: var(--surface-tile); }
.switch[aria-checked=true] { background: var(--blue); }
.switch[aria-checked=true] span { margin-left: auto; }
.scenarios { margin-top: 14px; flex-wrap: wrap; }
.scenarios button { border: 1px solid var(--border); background: var(--surface-page); border-radius: 6px; padding: 7px 12px; color: var(--ink-secondary); }
.scenarios button[aria-pressed=true] { color: var(--blue); border-color: currentColor; font-weight: 600; }
</style>
