/**
 * Live feed from the cart: WebSocket /ws on the ESP32 that served this page.
 * Snapshots arrive twice a second. If they stop (link, ESP32 or Wi-Fi), the
 * last snapshot keeps ageing so values go STALE instead of freezing, and the
 * socket reconnects on its own.
 */
import { ref, shallowRef } from 'vue'
import type { Snapshot } from './model'
import { ageSnapshot, decodeSnapshot, LINK_SILENT_MS } from './wire'
import type { RollingHistory } from '@/history/rolling'

export function useLiveTelemetry(rolling: RollingHistory, url = `ws://${location.host}/ws`) {
    const connected = ref(false)
    /** Connected to the ESP32, but no snapshot from the STM32 for LINK_SILENT_MS. */
    const linkSilent = ref(false)
    const snap = shallowRef<Snapshot | null>(null)
    let last: Snapshot | null = null
    let lastAt = 0

    function connect() {
        const ws = new WebSocket(url)
        ws.onopen = () => {
            connected.value = true
            rolling.connection(true)
            // The monitor has no network time; give it this device's clock for the RTC.
            ws.send(`T,${Date.now()}`)
        }
        ws.onmessage = (ev) => {
            const s = decodeSnapshot(String(ev.data), rolling.wire)
            if (!s) return
            last = s
            lastAt = performance.now()
            linkSilent.value = false
            snap.value = s
        }
        ws.onclose = () => {
            connected.value = false
            rolling.connection(false)
            // Don't wait for the next ageing tick: nothing on screen is current any more.
            if (last) snap.value = ageSnapshot(last, performance.now() - lastAt, true)
            setTimeout(connect, 2000)
        }
        ws.onerror = () => ws.close()
    }

    // Age the last snapshot when updates stop arriving.
    setInterval(() => {
        if (!last) return
        const gap = performance.now() - lastAt
        linkSilent.value = connected.value && gap > LINK_SILENT_MS
        if (gap > 1500) snap.value = ageSnapshot(last, gap, !connected.value || gap > LINK_SILENT_MS)
    }, 1000)

    connect()
    return { connected, linkSilent, snap }
}
