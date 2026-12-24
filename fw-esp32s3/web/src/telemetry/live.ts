import { ref, shallowRef } from 'vue'
import type { Snapshot } from './model'
import { ageSnapshot, decodeSnapshot, LINK_SILENT_MS } from './wire'
import type { RollingHistory } from '@/history/rolling'

export function useLiveTelemetry(rolling: RollingHistory, url = `ws://${location.host}/ws`) {
    const connected = ref(false), linkSilent = ref(false), malformed = ref(0)
    const snap = shallowRef<Snapshot | null>(null)
    const age = ref<number | null>(null)
    let last: Snapshot | null = null
    let lastAt = 0, openedAt = 0, wallAt = 0, responseAt = 0, pingAt = 0, clockAt = 0
    let current: WebSocket | undefined
    let retry: ReturnType<typeof setTimeout> | undefined

    function disconnect(ws: WebSocket) {
        if (ws !== current) return
        current = undefined
        connected.value = false
        rolling.connection(false)
        if (last) snap.value = ageSnapshot(last, performance.now() - lastAt, true)
        ws.close()
        retry = setTimeout(connect, 2000)
    }
    function sendClock(ws: WebSocket) {
        clockAt = performance.now()
        ws.send(`T,${Date.now()}`)
    }
    function connect() {
        clearTimeout(retry)
        const ws = new WebSocket(url)
        current = ws
        openedAt = performance.now()
        ws.onopen = () => {
            if (ws !== current) return
            openedAt = performance.now()
            responseAt = pingAt = openedAt
            connected.value = true
            linkSilent.value = !!last
            rolling.connection(true)
            sendClock(ws)
        }
        ws.onmessage = ev => {
            if (ws !== current) return
            responseAt = performance.now()
            if (ev.data === 'P') return
            const s = decodeSnapshot(String(ev.data), rolling.wire)
            if (!s) { malformed.value++; return }
            last = s
            lastAt = performance.now()
            wallAt = Date.now()
            age.value = 0
            linkSilent.value = false
            snap.value = s
            // The line can be lost, or the STM32 can lose its clock while we stay connected.
            if (!s.recording.rtcValid && lastAt - clockAt > 5000) sendClock(ws)
        }
        ws.onclose = ws.onerror = () => disconnect(ws)
    }
    // Some browsers suspend performance.now during sleep. A wall-clock gap
    // can invalidate the connection but must never make old readings younger.
    function check() {
        const now = performance.now()
        const gap = last ? Math.max(now - lastAt, Date.now() - wallAt) : now - openedAt
        if (last) age.value = Math.round(gap)
        if (connected.value && gap > LINK_SILENT_MS) linkSilent.value = true
        if (last && gap > 1500) snap.value = ageSnapshot(last, gap, !connected.value || linkSilent.value)
        if (!current) return
        if (now - (connected.value ? responseAt : openedAt) > 12000) disconnect(current)
        else if (connected.value && now - responseAt > 3000 && now - pingAt > 3000 && current.readyState === WebSocket.OPEN) {
            pingAt = now
            current.send('P')
        }
    }
    function resume() {
        check()
        if (!current || (linkSilent.value && performance.now() - responseAt > LINK_SILENT_MS)) {
            if (current) disconnect(current)
            connect()
        }
    }
    setInterval(check, 1000)
    if (typeof window !== 'undefined') {
        window.addEventListener('online', resume)
        window.addEventListener('pageshow', e => { if (e.persisted) resume() })
        document.addEventListener('visibilitychange', () => { if (!document.hidden) resume() })
    }
    connect()
    return { connected, linkSilent, snap, age, malformed }
}
