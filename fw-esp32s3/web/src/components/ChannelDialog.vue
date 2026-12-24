<script setup lang="ts">
import { computed, onMounted, onBeforeUnmount, ref, shallowRef, watch } from 'vue'
import { SEGMENT_LETTERS } from '@/domain/names'
import HistoryChart from '@/history/HistoryChart.vue'
import { fmtElapsed } from '@/history/log'
import { channelId, channelStats, localReading, decodeChannel, type Reading, type Selection } from '@/history/channel'
import type { RollingHistory } from '@/history/rolling'

const props = defineProps<{ selection: Selection; history: RollingHistory; live: boolean }>()
defineEmits<{ close: [] }>()
const dialog = ref<HTMLDialogElement>()
const h = props.history, s = props.selection
const label = SEGMENT_LETTERS[s.segment] + (s.temperature ? ' T' : ' C') + s.channel
const rows = shallowRef<Reading[]>([])
const message = ref('Waiting for samples…')
const cursor = ref(-1)
const span = ref(7200)
let controller: AbortController | undefined
let timer: ReturnType<typeof setTimeout>
async function load() {
    const latest = h.at(h.newest.value)
    if (!latest || !h.remote) return
    const request = new AbortController()
    const timeout = setTimeout(() => request.abort(), 10000)
    controller = request
    const last = rows.value.at(-1)
    const since = last ? '&since=' + Math.floor(last.ms / 1000) : ''
    try {
        const r = await fetch(`/api/history?channel=${channelId(s)}&g=${latest.generation}${since}`, {
            signal: request.signal, cache: 'no-store',
        })
        if (!r.ok) throw Error('Channel history unavailable')
        const v = new DataView(await r.arrayBuffer())
        if (request.signal.aborted) return
        rows.value = rows.value.concat(decodeChannel(v, latest.generation, s)).slice(-7200)
        message.value = rows.value.length ? '' : 'Waiting for samples…'
    } catch {
        if (request === controller) message.value = 'History interrupted · retrying'
    } finally {
        clearTimeout(timeout)
        if (request === controller) timer = setTimeout(load, 2500)
    }
}
function stop() { clearTimeout(timer); controller?.abort(); controller = undefined }
watch(h.epoch, () => { stop(); rows.value = []; cursor.value = -1; message.value = 'Monitor restarted'; void load() })
watch(h.newest, () => { if (!controller) void load() })
onMounted(() => { dialog.value?.showModal(); void load() })
onBeforeUnmount(stop)
const visible = computed(() => {
    const all = h.remote ? rows.value : h.samples(h.newest.value - 7200, h.newest.value).map(r => localReading(r, s))
    const end = all.at(-1)
    if (!end) return []
    let i = all.length - 1
    while (i > 0 && all[i-1]!.session === end.session && all[i-1]!.replay === end.replay &&
        end.ms - all[i-1]!.ms < span.value * 1000) i--
    return all.slice(i)
})
const stats = computed(() => channelStats(visible.value, s.temperature))
const zoom = ref<{ min: number; max: number } | null>(null)
watch([span, h.epoch], () => zoom.value = null)
const range = computed(() => {
    const min = (visible.value[0]?.ms ?? 0) / 1000
    return { min, max: Math.max(min + 1, (visible.value.at(-1)?.ms ?? 0) / 1000) }
})
function setRange(min: number, max: number) {
    const width = Math.min(range.value.max - range.value.min, Math.max(1, max - min))
    const start = Math.max(range.value.min, Math.min(range.value.max - width, min))
    zoom.value = { min: start, max: start + width }
}
const unit = s.temperature ? '°C' : 'V'
const digits = s.temperature ? 0 : 3
const picked = computed(() => {
    const t = cursor.value
    if (t < 0) return stats.value.points.at(-1)
    return stats.value.points.find(p => Math.floor(p.x) === Math.floor(t) && p.y !== null)
})
</script>

<template>
    <dialog ref="dialog" :aria-label="label" @close="$emit('close')">
        <header>
            <h2>{{ s.temperature ? 'BMS channel' : 'Cell' }} {{ label }}</h2>
            <button @click="dialog?.close()">Close ×</button>
        </header>
        <div class="controls">
            <button v-for="n in [600, 3600, 7200]" :key="n" :aria-pressed="span === n" @click="span = n; cursor = -1">
                {{ n === 600 ? '10 min' : n / 3600 + ' h' }}
            </button>
            <button v-if="zoom" @click="zoom = null">Reset zoom</button>
            <button v-if="cursor >= 0" @click="cursor = -1">Latest</button>
        </div>
        <p v-if="h.remote && message" role="status">{{ message }}</p>
        <p class="num">{{ cursor < 0 ? 'Last sample' : 'Pinned' }} · {{ picked ? fmtElapsed(picked.x * 1000) : '—' }}
            <b>{{ picked?.y == null ? 'No reading' : picked.y.toFixed(digits) + ' ' + unit }}</b>
            <span v-if="!live && cursor < 0" class="tag"> STALE</span>
            <span v-if="visible.at(-1)?.replay"> · REPLAY</span>
        </p>
        <HistoryChart :traces="[{ label, color: '#3987db', points: stats.points }]" :range="zoom ?? range" @range="setRange" :cursor="cursor"
            :markers="[]" :unit="unit" :y-label="label + ' (' + unit + ')'" :height="245" :y-decimals="digits"
            :min-span="s.temperature ? 10 : 0.05" x-title="Monitor uptime" @cursor="cursor = $event" />
        <template v-if="!s.temperature">
            <p>Observed balancing <b>{{ stats.observed ? fmtElapsed(stats.balanced) : '—' }}</b> · {{ fmtElapsed(stats.observed) }} covered</p>
            <small>Only consecutive samples with matching fresh balance flags count. Gaps and transitions are excluded.</small>
        </template>
        <small v-else>Physical sensor position unconfirmed.</small>
        <small>Showing the latest recording or unrecorded interval within the selected window.</small>
    </dialog>
</template>
<style scoped>
dialog { width: min(840px,94vw); color: var(--ink-primary); background: var(--surface-tile); border: 1px solid var(--border); border-radius: 14px; }
dialog::backdrop { background: #07183188; }
header, .controls { display: flex; flex-wrap: wrap; gap: 6px; align-items: center; }
header { justify-content: space-between; margin-bottom: 12px; }
h2 { margin: 0; font-size: 20px; }
button { background: var(--surface-page); border: 1px solid var(--border); padding: 6px 10px; border-radius: 6px; cursor: pointer; color: inherit; }
button[aria-pressed=true] { color: var(--blue); border-color: currentColor; }
small { display: block; color: var(--ink-muted); margin-top: 6px; }
b { margin-left: 10px; }
</style>
