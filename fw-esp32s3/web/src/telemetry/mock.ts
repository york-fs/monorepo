/**
 * Mock telemetry for the visual mockup: the four review states (live, fault,
 * partial, stale) with the same invented values as scripts/charger-monitor/replay_sim.py.
 */
import { ref, shallowRef } from 'vue'
import type { Rx, SegmentSnapshot, Snapshot } from './model'

export type Scenario = 'live' | 'fault' | 'partial' | 'stale'

const fresh = (ageMs = 40): Rx => ({ q: 'fresh', ageMs })
const stale = (ageMs: number): Rx => ({ q: 'stale', ageMs })
const missing: Rx = { q: 'missing', ageMs: null }

function cellMv(t: number, seg: number, cell: number): number {
    const offset = ((seg * 7 + cell * 13) % 23) - 11
    return Math.round(4140 + offset + 6 * Math.sin(t * 0.02 + seg * 1.3 + cell * 0.9))
}

function segment(t: number, seg: number, sc: Scenario, silentFor: number): SegmentSnapshot {
    const fitted = seg < 5
    const cells = Array.from({ length: 16 }, (_, c) => (fitted && c < 14 ? cellMv(t, seg, c) : null))
    const therms = Array.from({ length: 24 }, (_, ch) => {
        if (!fitted) return null
        if (ch < 4) return 34 + ch
        if (ch < 18) return sc === 'fault' && seg === 2 && ch === 9 ? 61 : 24 + ((seg * 5 + ch * 3) % 7)
        return null
    })
    const lo = Math.min(...cells.filter((v): v is number => v !== null))
    const balance = cells.reduce<number>((acc, v, c) => (v !== null && v > lo + 12 ? acc | (1 << c) : acc), 0)
    const rx = sc === 'stale' ? stale(silentFor) : sc === 'partial' && seg === 3 ? missing : fresh(40 + seg * 50)
    return {
        summary: rx,
        flags: !fitted ? 1 : sc === 'fault' && seg === 2 ? 1 << 9 : 0,
        degraded: 0,
        balance: fitted ? balance : 0,
        volt: [rx, rx, rx, rx],
        temp: [rx, rx, rx],
        cellMv: rx.q === 'missing' ? Array(16).fill(null) : cells,
        thermC: rx.q === 'missing' ? Array(24).fill(null) : therms,
    }
}

function snapshot(t: number, sc: Scenario): Snapshot {
    const silentFor = 14_000 + (t % 1) * 1000
    const segs = Array.from({ length: 10 }, (_, s) => segment(t, s, sc, silentFor))
    const all = segs.slice(0, 5).flatMap((g) => g.cellMv.filter((v): v is number => v !== null))
    const bmsRx = sc === 'stale' ? stale(silentFor) : fresh(15)
    const ma = 2400 + Math.round(40 * Math.sin(t * 2))
    return {
        tMs: Math.round(t * 1000),
        firmware: null,
        source: 'mock',
        can: { bitrate: 250_000, receiving: sc !== 'stale', errorPassive: false, busOff: false },
        recording: { state: 'recording', session: 12, rtcValid: true },
        bms: {
            status: { ...bmsRx, flags: sc === 'fault' ? 1 << 8 : 0, i2cErrors: 0 },
            current: { ...bmsRx, hvPosMa: ma, hvNegMa: ma - 35 },
            summary: { ...bmsRx, minMv: Math.min(...all), maxMv: Math.max(...all), minC: 24, maxC: sc === 'fault' ? 61 : 30 },
            charge: sc === 'stale' ? { ...stale(silentFor + 1000), state: 1 } : { ...fresh(300), state: 1 },
        },
        segments: segs,
        precharge: {
            ...(sc === 'stale' ? stale(3000) : fresh(10)),
            prechargeV: 287,
            tractiveV: 288,
            // What precharge.cc reports while the BMS charges: Precheck, with
            // the closed AIRs and the pack voltage flagged.
            flags: 0b111101,
            faults: null,
            relays: 0b1100,
            state: 1,
        },
        charger:
            sc === 'stale'
                ? { ...stale(silentFor), outV: 290.4, outA: 2.4, flags: 0 }
                : sc === 'partial'
                  ? { ...missing, outV: null, outA: null, flags: 0 }
                  : { ...fresh(400), outV: 290.4, outA: sc === 'fault' ? 0 : 2.4, flags: sc === 'fault' ? 0b00010 : 0 },
    }
}

/** Reactive mock feed: the current snapshot, plus seeded graph history. */
export function useMockTelemetry() {
    const scenario = ref<Scenario>('live')
    const snap = shallowRef<Snapshot>(snapshot(600, 'live'))
    let t = 600

    function rebuild() {
        snap.value = snapshot(t, scenario.value)
    }

    function setScenario(sc: Scenario) {
        scenario.value = sc
        rebuild()
    }

    rebuild()
    const timer = setInterval(() => {
        t += 1
        rebuild()
    }, 1000)

    // One 40 s telemetry dropout in the seeded history, to show a gap.
    function seedGraphs(append: (s: Snapshot) => void) {
        for (let i = 0; i < t; i++) {
            if (i < 280 || i > 320) append(snapshot(i, scenario.value))
        }
    }
    return { scenario, setScenario, snap, seedGraphs, stop: () => clearInterval(timer) }
}
