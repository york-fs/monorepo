<script setup lang="ts">
import { computed, ref, shallowRef, watch } from 'vue'
import LiveView from '@/views/LiveView.vue'
import PackView from '@/views/PackView.vue'
import SessionsView from '@/views/SessionsView.vue'
import HistoryView from '@/history/HistoryView.vue'
import LiveGraphs from '@/views/LiveGraphs.vue'
import { useRollingHistory } from '@/history/rolling'
import { chartSample } from '@/history/chartSample'
import { parseLog, type SessionLog } from '@/history/log'
import { useLiveTelemetry } from '@/telemetry/live'
import { useMockTelemetry, type Scenario } from '@/telemetry/mock'
import type { Snapshot } from '@/telemetry/model'
import { decodeSnapshot } from '@/telemetry/wire'

// Live data when served by the cart's ESP32. Mock data with ?mock, or when
// running the dev server on a PC (`npm run dev`), for working on the views.
const params = new URLSearchParams(location.search)
const useMock = params.has('mock') || params.has('state') || import.meta.env.DEV

type Tab = 'live' | 'graphs' | 'pack' | 'sessions'
// The tab follows the URL hash (#pack), so pages can be bookmarked.
const fromHash = (): Tab => (['live', 'graphs', 'pack', 'sessions'].includes(location.hash.slice(1)) ? (location.hash.slice(1) as Tab) : 'live')
const tab = ref<Tab>(fromHash())
watch(tab, (t) => window.history.replaceState(null, '', `${location.search}#${t}`))
window.addEventListener('hashchange', () => (tab.value = fromHash()))
const segment = ref(0) // preserve Pack selection across tab changes
const scenarios: { id: Scenario; label: string }[] = [
    { id: 'live', label: 'Live' },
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

const mock = useMock && !snapshotUrl ? useMockTelemetry() : null
const rolling = useRollingHistory(!mock && !snapshotUrl)
const live = useMock || snapshotUrl ? null : useLiveTelemetry(rolling)
// Pick the requested scenario first, so the seeded history and the first live
// sample both come from it.
const initial = params.get('state')
if (mock && scenarios.some((s) => s.id === initial)) mock.setScenario(initial as Scenario)
if (mock) {
    mock.seedGraphs(s => rolling.append(chartSample(s)))
    watch(mock.snap, s => rolling.append(chartSample(s)), { immediate: true })
}
watch(saved, s => { if (s) rolling.append(chartSample(s)) })

/* ---- session viewer (Stage 5) ---- */
const openLog = shallowRef<SessionLog | null>(null)
/** Progress while a session downloads; null when idle. */
const loadMsg = ref<string | null>(null)
/** Why the last open failed. Shown above the Sessions list, never instead of it. */
const loadError = ref<string | null>(null)
watch(tab, () => (loadError.value = null))

async function loadFrom(name: string, url: string) {
    loadMsg.value = `Loading ${name}...`
    loadError.value = null
    tab.value = 'sessions'
    try {
        const r = await fetch(url)
        if (!r.ok) throw new Error(await r.text())
        // Stream so the user sees progress: logs come over the ESP32 at ~20 KB/s.
        const reader = r.body!.getReader()
        const parts: Uint8Array[] = []
        let got = 0
        for (;;) {
            const { done, value } = await reader.read()
            if (done) break
            parts.push(value)
            got += value.length
            loadMsg.value = `Loading ${name}: ${Math.round(got / 1024)} KB`
        }
        const text = new TextDecoder().decode(await new Blob(parts as BlobPart[]).arrayBuffer())
        openLog.value = parseLog(name, text)
        loadMsg.value = null
    } catch (e) {
        loadError.value = `Could not open ${name}: ${(e as Error).message}`
    } finally {
        loadMsg.value = null
    }
}
async function openFile(file: File) {
    tab.value = 'sessions'
    loadError.value = null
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

const snap = computed(() => (mock ? mock.snap.value : live ? live.snap.value : saved.value))
const connected = computed(() => (live ? live.connected.value : true))
const linkSilent = computed(() => (live ? live.linkSilent.value : false))
</script>

<template>
    <header class="top">
        <div class="brand">Charger Monitor</div>
        <nav class="tabs">
            <button :class="{ on: tab === 'live' }" @click="tab = 'live'">Live</button>
            <button :class="{ on: tab === 'graphs' }" @click="tab = 'graphs'">Live graphs</button>
            <button :class="{ on: tab === 'pack' }" @click="tab = 'pack'">Pack</button>
            <button :class="{ on: tab === 'sessions' }" @click="tab = 'sessions'">Sessions</button>
        </nav>
        <div v-if="mock" class="mock">
            <span>Mockup state</span>
            <button
                v-for="s in scenarios"
                :key="s.id"
                :class="{ on: mock.scenario.value === s.id }"
                @click="mock.setScenario(s.id)"
            >
                {{ s.label }}
            </button>
        </div>
    </header>

    <div v-if="!connected" class="notice" role="status">
        No connection to the charger monitor - reconnecting. Values below are ageing and will show as STALE.
    </div>
    <div v-else-if="linkSilent" class="notice" role="status">
        Connected to the cart's Wi-Fi, but the monitor has stopped sending data. Values below are ageing and will show
        as STALE.
    </div>
    <div v-if="snapshotError" class="notice" role="alert">{{ snapshotError }}</div>

    <LiveGraphs v-if="tab === 'graphs'" :history="rolling" :snap="snap" :connected="connected" />
    <main v-else-if="tab !== 'sessions' && !snap" class="todo">Waiting for data from the charger monitor...</main>
    <LiveView v-else-if="tab === 'live' && snap" :snap="snap" :history="rolling" />
    <PackView v-else-if="tab === 'pack' && snap" v-model="segment" :snap="snap" />
    <main v-else-if="loadMsg" class="todo">{{ loadMsg }}</main>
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
        <SessionsView :mock="!!mock" @open="(n) => loadFrom(n, `/api/sessions/${n}`)" @file="openFile" />
    </template>
</template>

<style scoped>
.top {
    display: flex;
    align-items: center;
    gap: 8px 24px;
    padding: 8px 20px;
    min-height: 56px;
    background: var(--surface-tile);
    border-bottom: 1px solid var(--border);
    flex-wrap: wrap;
}
.brand {
    font-weight: 700;
    font-size: 18px;
}
button {
    font: inherit;
    background: none;
    border: 0;
    padding: 8px 12px;
    border-radius: 6px;
    color: var(--ink-secondary);
    cursor: pointer;
}
button.on {
    color: var(--blue);
    background: color-mix(in srgb, var(--blue) 10%, white);
    font-weight: 600;
}
.tabs {
    display: flex;
    flex-wrap: wrap;
    gap: 4px;
}
.mock {
    margin-left: auto;
    display: flex;
    align-items: center;
    gap: 2px;
    font-size: 14px;
    color: var(--ink-stale);
    border: 1px dashed var(--border);
    border-radius: 8px;
    padding: 2px 4px 2px 10px;
}
.mock button {
    font-size: 14px;
    padding: 4px 10px;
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
</style>
