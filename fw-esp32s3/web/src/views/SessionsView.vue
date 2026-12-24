<script setup lang="ts">
import { computed, onMounted, ref } from 'vue'

// Sessions recorded on the monitor's SD card (listed by the STM32 through the
// ESP32). Completed files download as-is; the session still recording can be
// downloaded once it closes.
const props = defineProps<{ mock: boolean }>()
const emit = defineEmits<{ open: [name: string, bytes: number]; file: [file: File] }>()

interface SessionFile {
    name: string
    size: number
    date: string
    open: boolean
}
interface Session {
    id: string
    date: string
    open: boolean
    csv?: SessionFile
    can?: SessionFile
}

const files = ref<SessionFile[]>([])
const error = ref<string | null>(null)
const loading = ref(false)

const MOCK: SessionFile[] = [
    { name: 'S0001.CSV', size: 2_843_112, date: '2026-11-17T18:02', open: false },
    { name: 'S0001.CAN', size: 31_204_998, date: '2026-11-17T18:02', open: false },
    { name: 'S0002.CSV', size: 412_330, date: '2026-11-17T20:03', open: true },
]

async function refresh() {
    loading.value = true
    error.value = null
    try {
        if (props.mock) {
            files.value = MOCK
        } else {
            const r = await fetch('/api/sessions')
            const text = await r.text()
            let body: { files: SessionFile[]; error?: string }
            try {
                body = JSON.parse(text)
            } catch {
                body = { files: [], error: r.status === 503 ? 'busy' : 'error' }
            }
            // Pages are listed one at a time: drop a repeat if the folder changed in between.
            const seen = new Set<string>()
            files.value = (body.files ?? []).filter((f) => !seen.has(f.name) && seen.add(f.name))
            if (body.error) error.value = ERRORS[body.error] ?? ERRORS.error!
            if (body.error && files.value.length) error.value += ' The list below may be incomplete.'
        }
    } catch {
        error.value = 'Could not reach the monitor.'
    } finally {
        loading.value = false
    }
}

const ERRORS: Record<string, string> = {
    nocard: 'No SD card in the monitor.',
    busy: 'The monitor is busy with another request. Try again in a moment.',
    timeout: 'The monitor did not answer. Try again.',
    error: 'The monitor did not answer. Try again.',
}

const query = ref('')
const sort = ref('newest')
/** File times are UTC. Without a clock the monitor stamps 2026-01-01 00:00 (get_fattime in diskio.cc). */
function fileDate(date: string): string {
    const t = new Date(date + 'Z')
    if (date === '2026-01-01T00:00' || Number.isNaN(t.getTime())) return 'Clock not set'
    return t.toLocaleString([], { dateStyle: 'medium', timeStyle: 'short' })
}
const sessions = computed<Session[]>(() => {
    const byId = new Map<string, Session>()
    for (const f of files.value) {
        // A 0-byte file was interrupted before its first write: nothing to open.
        if (f.size === 0 && !f.open) continue
        const id = f.name.slice(0, 5)
        const s = byId.get(id) ?? { id, date: fileDate(f.date), open: false }
        if (f.name.endsWith('.CSV')) s.csv = f
        else s.can = f
        s.open ||= f.open
        byId.set(id, s)
    }
    const needle = query.value.trim().toLowerCase()
    return [...byId.values()].filter(s => [s.id, s.date, s.open ? 'recording' : 'ended'].join(' ').toLowerCase().includes(needle))
        .sort((a, b) => {
            if (sort.value === 'size') return (b.csv?.size ?? 0) - (a.csv?.size ?? 0)
            // Numbers only go up, and unlike dates they don't need the clock.
            return (sort.value === 'oldest' ? 1 : -1) * a.id.localeCompare(b.id)
        })
})

function size(bytes: number): string {
    if (bytes >= 1 << 20) return `${(bytes / (1 << 20)).toFixed(1)} MB`
    return `${Math.max(1, Math.round(bytes / 1024))} KB`
}

function pick(ev: Event) {
    const f = (ev.target as HTMLInputElement).files?.[0]
    if (f) emit('file', f)
}

onMounted(refresh)
</script>

<template>
    <main class="page">
        <section class="card">
            <div class="card-head">
                <span>Recorded sessions</span>
                <span class="actions">
                    <label class="refresh">
                        Open a file from this computer
                        <input type="file" accept=".csv,.CSV" hidden @change="pick" />
                    </label>
                    <button class="refresh" :disabled="loading" @click="refresh">{{ loading ? 'Loading…' : 'Refresh' }}</button>
                </span>
            </div>
            <div class="actions">
                <input v-model="query" placeholder="Session, date or status" aria-label="Search sessions" type="search" />
                <select v-model="sort" aria-label="Sort sessions">
                    <option value="newest">Newest</option><option value="oldest">Oldest</option>
                    <option value="size">Largest CSV</option>
                </select>
                <span class="note">{{ sessions.length }} sessions</span>
            </div>
            <p v-if="error" class="note">{{ error }}</p>
            <p v-else-if="!loading && sessions.length === 0" class="note">{{ query ? 'No matching sessions.' : 'No sessions on the card yet.' }}</p>
            <div v-if="sessions.length" class="table-scroll">
            <table>
                <thead>
                    <tr>
                        <th>Session</th>
                        <th>File date</th>
                        <th>Status</th>
                        <th></th>
                        <th class="r">Log (CSV)</th>
                        <th class="r">Raw CAN</th>
                    </tr>
                </thead>
                <tbody>
                    <tr v-for="s in sessions" :key="s.id">
                        <td class="num">{{ s.id }}</td>
                        <td class="num">{{ s.date }}</td>
                        <td>
                            <span v-if="s.open" class="rec">Recording</span>
                            <span v-else>Ended</span>
                        </td>
                        <td>
                            <button v-if="s.csv && !s.open" class="open" @click="emit('open', s.csv.name, s.csv.size)">Open</button>
                        </td>
                        <td class="r">
                            <a v-if="s.csv && !s.open" :href="`/api/sessions/${s.csv.name}`" :download="s.csv.name">
                                Download ({{ size(s.csv.size) }})
                            </a>
                            <span v-else-if="s.csv" class="stale">after it ends</span>
                        </td>
                        <td class="r">
                            <a v-if="s.can && !s.open" :href="`/api/sessions/${s.can.name}`" :download="s.can.name">
                                Download ({{ size(s.can.size) }})
                            </a>
                            <span v-else-if="s.can" class="stale">after it ends</span>
                            <span v-else class="stale">none</span>
                        </td>
                    </tr>
                </tbody>
            </table>
            </div>
            <p class="hint">
                Dates use the monitor's clock, which is set from this device when the page connects. A log without a
                final close record was interrupted (power loss or card removal). Format: cm-log v1.
            </p>
        </section>
    </main>
</template>

<style scoped>
.page {
    display: grid;
    gap: 16px;
    padding: 16px 20px 32px;
    max-width: 1100px;
    margin: 0 auto;
}
table {
    width: 100%;
    border-collapse: collapse;
    font-size: 16px;
}
th {
    text-align: left;
    font-weight: 500;
    color: var(--ink-muted);
    border-bottom: 1px solid var(--border);
    padding: 8px;
}
td {
    padding: 10px 8px;
    border-bottom: 1px solid #eceef1;
}
.r {
    text-align: right;
}
a {
    color: var(--blue);
    font-weight: 600;
    text-decoration: none;
}
.rec {
    font-weight: 600;
}
.note {
    color: var(--ink-muted);
}
.hint {
    color: var(--ink-stale);
    font-size: 14px;
    margin-top: 16px;
}
.card-head {
    flex-wrap: wrap;
}
.actions {
    display: flex;
    flex-wrap: wrap;
    gap: 8px;
}
.table-scroll {
    overflow-x: auto;
}
.table-scroll table {
    min-width: 640px;
}
.open {
    font: inherit;
    font-size: 14px;
    font-weight: 600;
    color: #fff;
    background: var(--blue);
    border: 0;
    border-radius: 6px;
    padding: 5px 14px;
    cursor: pointer;
}
.refresh {
    font: inherit;
    font-size: 14px;
    border: 1px solid var(--border);
    background: var(--surface-tile);
    border-radius: 6px;
    padding: 6px 12px;
    cursor: pointer;
}
input, select { font: inherit; padding: 8px; background: var(--surface-page); color: inherit; border: 1px solid var(--border); border-radius: 6px; }
.actions { align-items: center; margin-bottom: 8px; }
.page { grid-template-columns: minmax(0, 1fr); }
@media (max-width: 720px) {
    .page { padding: 8px; }
    table { min-width: 0 !important; font-size: 14px; }
    thead { display: none; }
    tr { display: flex; flex-wrap: wrap; align-items: center; border-top: 1px solid var(--border); padding: 6px 0; }
    td { border: 0; padding: 6px; }
    td:nth-child(5)::before { content: 'CSV · '; }
    td:nth-child(6)::before { content: 'CAN · '; }
}
</style>
