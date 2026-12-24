<script setup lang="ts">
import { computed, ref, shallowRef, watch } from 'vue'
import Diagnostics from '@/views/Diagnostics.vue'
import StatusBar from '@/components/StatusBar.vue'
import { dark } from '@/theme'
import LiveView from '@/views/LiveView.vue'
import PackView from '@/views/PackView.vue'
import SessionsView from '@/views/SessionsView.vue'
import HistoryView from '@/history/HistoryView.vue'
import LiveGraphs from '@/views/LiveGraphs.vue'
import { useRollingHistory } from '@/history/rolling'
import { chartSample } from '@/history/chartSample'
import { parseLog, type SessionLog } from '@/history/log'
import { useLiveTelemetry } from '@/telemetry/live'
import { useDemo } from '@/telemetry/demo'
import type { Scenario } from '@/telemetry/mock'
import type { Snapshot } from '@/telemetry/model'
import { decodeSnapshot } from '@/telemetry/wire'

// Live data when served by the cart's ESP32. Mock data with ?mock, or when
// running the dev server on a PC (`npm run dev`), for working on the views.
const params = new URLSearchParams(location.search)
const useMock = params.has('mock') || params.has('state') || import.meta.env.DEV

type Tab = 'live' | 'graphs' | 'pack' | 'sessions' | 'diagnostics'
// The tab follows the URL hash (#pack), so pages can be bookmarked.
const fromHash = (): Tab => (['live', 'graphs', 'pack', 'sessions', 'diagnostics'].includes(location.hash.slice(1)) ? (location.hash.slice(1) as Tab) : 'live')
const tab = ref<Tab>(fromHash())
watch(tab, (t) => window.history.replaceState(null, '', `${location.search}#${t}`))
window.addEventListener('hashchange', () => (tab.value = fromHash()))
const focus = ref(false)
async function chargingMode() {
    focus.value = !focus.value
    if (focus.value) {
        window.scrollTo(0, 0)
        if (document.fullscreenEnabled && !document.fullscreenElement)
            await document.documentElement.requestFullscreen().catch(() => {})
    } else if (document.fullscreenElement === document.documentElement) await document.exitFullscreen()
}
document.addEventListener('fullscreenchange', () => { if (!document.fullscreenElement) focus.value = false })
window.addEventListener('keydown', e => { if (e.key === 'Escape' && focus.value && !document.querySelector('dialog[open]')) void chargingMode() })
watch(tab, t => { if (t !== 'live' && focus.value) void chargingMode() })
const segment = ref(0) // preserve Pack selection across tab changes
function openSegment(index: number) {
    segment.value = index
    tab.value = 'pack'
    window.scrollTo(0, 0)
}
const scenarios: { id: Scenario; label: string }[] = [
    { id: 'live', label: 'Normal' },
    { id: 'fault', label: 'Fault' },
    { id: 'partial', label: 'Partial' },
    { id: 'stale', label: 'Stale' },
]

// ?snapshot=<url>: show one saved STM32 snapshot (wire format v1), no live feed.
// The file may hold the JSON alone or the whole link line ("J1,<crc32>,{...}").
const snapshotUrl = params.get('snapshot')
const saved = shallowRef<Snapshot | null>(null)
const snapshotError = ref<string | null>(null)
if (snapshotUrl)
    fetch(snapshotUrl)
        .then((r) => {
            if (!r.ok) throw new Error(`HTTP ${r.status}`)
            return r.text()
        })
        .then((t) => {
            saved.value = decodeSnapshot(t.trim().replace(/^J1,[0-9a-fA-F]{8},/, ''))
            if (!saved.value) snapshotError.value = `${snapshotUrl} is not a v1 snapshot.`
        })
        .catch((e: Error) => (snapshotError.value = `Could not load ${snapshotUrl}: ${e.message}`))

const hardware = useRollingHistory(!import.meta.env.DEV && !snapshotUrl)
const live = hardware.remote ? useLiveTelemetry(hardware) : null
const { demo: mock, select, rolling } = useDemo(hardware)
const initial = params.get('state')
if (useMock && !snapshotUrl) select(scenarios.find(s => s.id === initial)?.id ?? 'live')
watch(saved, s => { if (s) hardware.append(chartSample(s)) })

function toggleDemo() {
    if (mock.value) {
        select(null)
        const url = new URL(location.href)
        url.searchParams.delete('mock')
        url.searchParams.delete('state')
        window.history.replaceState(null, '', url)
    } else select('live')
}

/* ---- session viewer (Stage 5) ---- */
const openLog = shallowRef<SessionLog | null>(null)
/** Progress while a session downloads; null when idle. */
const loadMsg = ref<string | null>(null)
/** Why the last open failed. Shown above the Sessions list, never instead of it. */
const loadError = ref<string | null>(null)
watch(tab, () => (loadError.value = null))

let transfer: AbortController | undefined
function cancel() {
    transfer?.abort()
    transfer = undefined
    loadMsg.value = null
}
async function loadFrom(name: string, url: string, expected?: number) {
    cancel()
    const controller = new AbortController()
    transfer = controller
    const started = performance.now()
    loadMsg.value = `Waiting for the monitor to send ${name} (one download at a time)...`
    loadError.value = null
    tab.value = 'sessions'
    try {
        const r = await fetch(url, { signal: controller.signal })
        if (!r.ok) throw new Error(await r.text())
        const reader = r.body!.getReader()
        const decoder = new TextDecoder()
        const parts: string[] = []
        let got = 0
        for (;;) {
            const { done, value } = await reader.read()
            if (transfer !== controller) return
            if (done) break
            parts.push(decoder.decode(value, { stream: true }))
            got += value.length
            const rate = Math.round(got / 1024 * 1000 / Math.max(1, performance.now() - started))
            loadMsg.value = `Loading ${name} · ${expected ? Math.floor(100 * got / expected) + '% · ' : ''}${Math.round(got / 1024)} KB · ${rate} KB/s`
        }
        if (expected && got !== expected) throw Error('File size differs from the recording list. Refresh and retry.')
        parts.push(decoder.decode())
        openLog.value = parseLog(name, parts.join(''))
    } catch (e) {
        if (!controller.signal.aborted) loadError.value = `Could not open ${name}: ${(e as Error).message}`
    } finally {
        if (transfer === controller) { loadMsg.value = null; transfer = undefined }
    }
}
async function openFile(file: File) {
    cancel()
    tab.value = 'sessions'
    loadError.value = null
    openLog.value = null // the viewer must not keep the old session's charts, even under the same name
    try {
        openLog.value = parseLog(file.name, await file.text())
    } catch (e) {
        loadError.value = `Could not open ${file.name}: ${(e as Error).message}`
    }
}
// Drop a session CSV anywhere on the page to open it.
window.addEventListener('dragover', (e) => e.preventDefault())
window.addEventListener('drop', (e) => {
    e.preventDefault()
    const f = e.dataTransfer?.files[0]
    if (f) openFile(f)
})
// ?log=<url>: open a session log directly (testing, bookmarks).
const logUrl = params.get('log')
if (logUrl) loadFrom(logUrl.split('/').pop() ?? 'session.csv', logUrl)

const snap = computed(() => (mock.value ? mock.value.snap.value : live ? live.snap.value : saved.value))
const connected = computed(() => !!mock.value || !live || live.connected.value)
const linkSilent = computed(() => !mock.value && !!live?.linkSilent.value)
</script>

<template>
    <header class="top" :class="{ focus }">
        <div v-if="!focus" class="brand">Charger Monitor</div>
        <nav v-if="!focus" class="tabs">
            <button :class="{ on: tab === 'live' }" @click="tab = 'live'">Live</button>
            <button :class="{ on: tab === 'graphs' }" @click="tab = 'graphs'">Live graphs</button>
            <button :class="{ on: tab === 'pack' }" @click="tab = 'pack'">Pack</button>
            <button :class="{ on: tab === 'sessions' }" @click="tab = 'sessions'">Sessions</button>
            <button :class="{ on: tab === 'diagnostics' }" @click="tab = 'diagnostics'">Diagnostics</button>
        </nav>
        <button v-if="!focus" class="tool" @click="dark = !dark">{{ dark ? '☀ Light' : '☾ Dark' }}</button>
        <button v-if="tab === 'live'" class="tool" @click="chargingMode">{{ focus ? 'Exit charging view' : '⛶ Charging view' }}</button>
        <strong v-if="!mock" class="link" :class="{ online: connected && snap && !linkSilent && !snapshotUrl }">
            {{ snapshotUrl ? 'Saved snapshot' : !connected ? 'Reconnecting' : linkSilent ? 'Monitor silent' : !snap ? 'Waiting for monitor' : 'Monitor connected' }}
            <span v-if="live && live.age.value !== null" class="num"> · {{ (live.age.value / 1000).toFixed(1) }} s</span>
        </strong>
    </header>
    <div v-if="mock" class="mock" role="status">
        <strong>DEMO · Simulated data</strong>
        <span>{{ scenarios.find(s => s.id === mock?.scenario.value)?.label }}</span>
        <button @click="toggleDemo">Exit demo</button>
    </div>
    <div v-else-if="!live && !snapshotUrl" class="notice">Local preview · No hardware feed. Enable Demo mode in Diagnostics.</div>

    <div v-if="!connected" class="notice" role="status">
        Reconnecting to the charger monitor. Live readings are unavailable.
    </div>
    <div v-else-if="linkSilent" class="notice" role="status">
        Connected to the cart's Wi-Fi, but no recent monitor data has arrived. Last readings are stale.
    </div>
    <div v-if="snapshotError" class="notice" role="alert">{{ snapshotError }}</div>

    <StatusBar v-if="snap && (tab === 'sessions' || tab === 'diagnostics')" :snap="snap" />
    <KeepAlive :key="mock?.scenario.value ?? 'hardware'">
        <LiveGraphs v-if="tab === 'graphs'" :history="rolling" :snap="snap" :connected="connected && !linkSilent" />
    </KeepAlive>
    <template v-if="tab !== 'graphs'">
        <Diagnostics v-if="tab === 'diagnostics'" :key="mock ? 'demo' : 'hardware'"
            :demo="mock?.scenario.value ?? null" :scenarios="scenarios" :saved="!!snapshotUrl"
            @toggle="toggleDemo" @scenario="select" :snap="snap" :history="rolling" :malformed="live?.malformed.value ?? 0" :age="live?.age.value ?? null" />
        <main v-else-if="tab !== 'sessions' && !snap" class="todo">Waiting for data from the charger monitor...</main>
        <LiveView v-else-if="tab === 'live' && snap" :key="mock ? 'demo' : 'hardware'" :snap="snap" :history="rolling" :live="connected && !linkSilent" @segment="openSegment" />
        <PackView v-else-if="tab === 'pack' && snap" v-model="segment" :snap="snap" />
        <main v-else-if="mock && live" class="todo">
            Demo data stays in this tab. Exit demo to view SD recordings.
            <button class="tool" @click="toggleDemo">Exit demo</button>
        </main>
        <main v-else-if="loadMsg" class="todo">{{ loadMsg }} <button class="tool" @click="cancel">Cancel</button></main>
        <HistoryView
            v-else-if="openLog"
            :key="openLog.name"
            :log="openLog"
            @close="openLog = null"
            @live="((openLog = null), (tab = 'live'))"
        />
        <template v-else>
            <div v-if="loadError" class="notice error" role="alert">
                <span>{{ loadError }}</span>
                <button class="dismiss" @click="loadError = null">Back to sessions</button>
            </div>
            <SessionsView :mock="!!mock" @open="(n, bytes) => loadFrom(n, `/api/sessions/${n}`, bytes)" @file="openFile" />
        </template>
    </template>
</template>

<style scoped>
.top {
    display: flex;
    align-items: center;
    gap: 5px 10px;
    padding: 4px 20px;
    min-height: 46px;
    background: var(--surface-tile);
    border-bottom: 1px solid var(--border);
    flex-wrap: wrap;
}
.brand {
    font-weight: 700;
    font-size: 17px;
    letter-spacing: -.03em;
    border-left: 4px solid var(--blue);
    padding-left: 10px;
}
button {
    font: inherit;
    background: none;
    border: 0;
    padding: 7px 11px;
    font-size: 14px;
    border-radius: 6px;
    color: var(--ink-secondary);
    cursor: pointer;
}
button.on {
    color: var(--blue);
    background: color-mix(in srgb, var(--blue) 12%, var(--surface-tile));
    font-weight: 600;
}
.tabs {
    display: flex;
    flex-wrap: wrap;
    gap: 4px;
}
.link { margin-left: auto; font-size: 13px; color: var(--amber); }
.link.online { color: var(--green); }
.mock {
    position: sticky;
    top: 0;
    z-index: 10;
    display: flex;
    align-items: center;
    justify-content: center;
    gap: 10px;
    padding: 4px 8px;
    background: #ffda87;
    color: #402600;
    font-size: 13px;
}
.mock button {
    color: inherit;
    font-weight: 600;
    padding: 3px 8px;
    border: 1px solid currentColor;
}
.notice {
    padding: 10px 20px;
    background: var(--surface-unknown);
    border-bottom: 1px solid var(--border);
    font-weight: 500;
}
.notice.error {
    display: flex;
    flex-wrap: wrap;
    align-items: center;
    justify-content: space-between;
    gap: 8px 16px;
}
.notice .dismiss {
    border: 1px solid var(--border);
    background: var(--surface-tile);
    color: var(--ink-primary);
    font-size: 14px;
    padding: 6px 12px;
}
.todo {
    padding: 48px 20px;
    color: var(--ink-muted);
    text-align: center;
}
.tool { background: var(--surface-page); border: 1px solid var(--border); font-size: 12px; }
.top.focus { min-height: 36px; }
.link span { display: inline-block; min-width: 52px; }
@media (max-width: 800px) {
    .top { padding: 6px 9px; }
    .tabs { order: 5; width: 100%; overflow-x: auto; flex-wrap: nowrap; }
    .tabs button { flex: none; padding: 7px; font-size: 13px; }
    .brand { flex: 1 0 100%; font-size: 15px; }
    .link { font-size: 12px; }
    .mock { margin-left: 0; }
}
</style>
