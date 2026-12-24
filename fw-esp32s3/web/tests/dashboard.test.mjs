import { after, test } from 'node:test'
import assert from 'node:assert/strict'
import { createServer } from 'vite'
import { createSSRApp, h } from 'vue'
import { renderToString } from 'vue/server-renderer'

// Hammer.js needs a browser. Capture the chart inputs at the canvas boundary for SSR.
const vite = await createServer({
    cacheDir: 'node_modules/.vite-tests',
    server: { middlewareMode: true, ws: false, hmr: false, watch: null },
    plugins: [{
        name: 'test-chart-inputs',
        enforce: 'pre',
        resolveId(id) {
            if (id.endsWith('/HistoryChart.vue')) return '\0chart-inputs'
        },
        load(id) {
            if (id === '\0chart-inputs') return `
                import { h } from 'vue'
                export default {
                    inheritAttrs: false,
                    props: ['traces', 'range', 'cursor', 'markers', 'phases'],
                    setup: p => () => h('output', { 'data-traces': p.traces.length,
                        'data-markers': p.markers.map(m => m.kind).join(','),
                        'data-fills': p.traces.map(t => t.fill).filter(Boolean).join(','),
                        'data-phases': p.phases?.length, 'data-end': p.range.max, 'data-cursor': p.cursor })
                }`
        },
    }],
})
after(() => vite.close())
const load = path => vite.ssrLoadModule('/src/' + path)
const { matrix } = await load('domain/matrix.ts')
const { useMockTelemetry } = await load('telemetry/mock.ts')
const { ageSnapshot, decodeSnapshot, LINK_SILENT_MS } = await load('telemetry/wire.ts')
const { useLiveTelemetry } = await load('telemetry/live.ts')
const { useRollingHistory } = await load('history/rolling.ts')
const { chartSample } = await load('history/chartSample.ts')
const { default: PackMatrix } = await load('components/PackMatrix.vue')

function mockFeed(t) {
    t.mock.method(globalThis, 'setInterval', () => 0)
    return useMockTelemetry()
}

test('fitted cells and BMS temperature channels exclude segment F and board sensors', t => {
    const feed = mockFeed(t)
    feed.setScenario('fault')
    const snap = feed.snap.value
    const cells = matrix(snap, false)
    assert.equal(cells.count, 70)
    assert.deepEqual(cells.rows.map(r => r.letter), [...'ABCDE'])
    assert.deepEqual(cells.columns, Array.from({ length: 14 }, (_, i) => i))
    const temperatures = matrix(snap, true)
    assert.deepEqual(temperatures.columns, cells.columns.map(c => c + 4))
    assert.equal(temperatures.max.id, 'C T9')
    assert.equal(temperatures.high, 61)
})

test('summary flags and voltage groups age independently', t => {
    const snap = mockFeed(t).snap.value
    const a = snap.segments[0]
    a.degraded = a.balance = 1
    const first = () => matrix(snap, false).rows[0].readings[0]
    assert.ok(first().balancing && first().degraded)
    a.summary = { q: 'stale', ageMs: 5000 }
    assert.ok(!first().balancing && !first().degraded)
    assert.equal(first().value, a.cellMv[0])
    a.volt[0] = a.summary
    assert.equal(first().value, null)
    assert.equal(matrix(snap, false).count, 66)
})

test('both rendered tables preserve missing and stale states', async t => {
    const feed = mockFeed(t)
    for (const state of ['live', 'partial', 'stale', 'fault']) {
        feed.setScenario(state)
        for (const temperature of [false, true]) {
            const html = await renderToString(createSSRApp({ render: () => h(PackMatrix, { snap: feed.snap.value, temperature }) }))
            assert.equal(html.match(/<td\b/g).length, 70)
            assert.ok(html.includes((state === 'partial' ? 56 : state === 'stale' ? 0 : 70) + '/70 fresh'))
            if (state === 'stale') assert.equal(html.match(/>\s*STALE\s*</g).length, 70)
        }
    }
})

test('a silent socket is detected even before the first snapshot', t => {
    let socket, tick, now = 0
    t.mock.method(globalThis, 'setInterval', fn => { tick = fn })
    t.mock.method(performance, 'now', () => now)
    const original = globalThis.WebSocket
    t.after(() => { globalThis.WebSocket = original })
    globalThis.WebSocket = class { constructor() { socket = this } send() {} }
    const feed = useLiveTelemetry({ connection() {} }, 'ws://test')
    socket.onopen()
    tick()
    assert.equal(feed.linkSilent.value, false)
    now = LINK_SILENT_MS + 1
    tick()
    assert.ok(feed.connected.value && feed.linkSilent.value)
})

test('disconnect invalidates even recent readings while preserving absent data', t => {
    const feed = mockFeed(t)
    assert.equal(ageSnapshot(feed.snap.value, 0, true).charger.q, 'stale')
    feed.setScenario('partial')
    const snap = ageSnapshot(feed.snap.value, 0, true)
    assert.equal(snap.charger.q, 'missing')
    assert.equal(snap.bms.charge.q, 'stale')
    assert.equal(snap.segments[3].summary.q, 'missing')
    assert.equal(matrix(snap, true).count, 0)
    assert.equal(matrix(snap, false).count, 0)
})

test('the inspection cursor and graph traces preserve the simulated dropout', t => {
    const history = useRollingHistory(false)
    mockFeed(t).seedGraphs(s => history.append(chartSample(s)))
    assert.equal(history.at(300), undefined)
    assert.ok(history.at(279) && history.at(321))
    const { high } = history.traces(0, 600)
    assert.ok(high.some(p => p.x > 279 && p.x < 321 && p.y === null))
})

test('overview and graphs share the latest history window and show device faults', async t => {
    const { default: LiveView } = await load('views/LiveView.vue')
    const { default: LiveGraphs } = await load('views/LiveGraphs.vue')
    const feed = mockFeed(t)
    feed.setScenario('fault')
    const snap = feed.snap.value
    const history = useRollingHistory(false)
    history.append(chartSample(snap))
    const overview = await renderToString(createSSRApp(LiveView, { snap, history, live: true }))
    assert.ok(overview.includes('BMS FAULT'))
    assert.ok(overview.includes('role="alert"'))
    assert.equal(overview.match(/<td\b/g).length, 140)
    const graphs = await renderToString(createSSRApp(LiveGraphs, { snap, history, connected: true }))
    assert.ok(graphs.includes('BMS FAULT'))
    assert.deepEqual([...graphs.matchAll(/data-traces="(\d)"/g)].map(m => m[1]), ['1', '2', '3', '2', '1', '3'])
    assert.match(graphs, /data-markers="fault"/)
    assert.equal(graphs.match(/data-end="600"/g).length, 5)
    assert.equal(graphs.match(/data-cursor="-1"/g).length, 6)
})

const { channelStats, decodeChannel, channelId } = await load('history/channel.ts')
const { decode } = await load('history/rolling.ts')
const { observations, rangeCsv } = await load('history/observations.ts')
const { parseLog, buildSeries, snapshotAt, faultBits, prechargeFaultEvents } = await load('history/log.ts')

test('CMD1 checks generation, channel, size and signed sensor sentinel', () => {
    const s = { segment: 4, channel: 17, temperature: true }
    assert.equal(channelId(s), 139)
    assert.equal(channelId({ segment: 4, channel: 13, temperature: false }), 69)
    const v = new DataView(new ArrayBuffer(40))
    ;[0x31444d43, 3, 139, 2].forEach((n, i) => v.setUint32(4*i, n, true))
    v.setInt32(20, -7, true)
    v.setInt32(32, -128, true)
    assert.deepEqual(decodeChannel(v, 3, s).map(r => r.value), [-7, null])
    assert.throws(() => decodeChannel(v, 4, s))
    assert.throws(() => decodeChannel(v, 3, { ...s, channel: 16 }))
    assert.throws(() => decodeChannel(new DataView(v.buffer, 0, 39), 3, s))
})

test('balance intervals exclude missing samples, transitions and recording changes', () => {
    const rows = [1, 1, 2, 1, 0, 0, 1, 1, 1].map((balance, i) => ({
        ms: (i >= 7 ? i+2 : i)*1000, balance, value: 4030, replay: false, session: i === 8 ? 2 : 1,
    }))
    const stats = channelStats(rows, false)
    assert.equal(stats.balanced, 1000)
    assert.equal(stats.observed, 2000)
    assert.equal(stats.points.filter(p => p.y === null).length, 2)
})

test('extended history decodes direct readings and exports gaps as blanks', () => {
    const v = new DataView(new ArrayBuffer(64))
    v.setUint16(36, 2904, true)
    v.setUint16(38, 24, true)
    v.setUint16(40, 288, true)
    v.setUint8(58, 2)
    v.setUint8(59, 2)
    v.setUint8(60, 1)
    const s = decode(v, 0)
    assert.equal(s.values.chargerV, 290.4)
    assert.equal(s.values.chargerA, 2.4)
    assert.equal(s.values.tractive, 288)
    assert.ok(rangeCsv([s]).includes('290.4,2.4,\r\n'))
})

test('phase shading stops at missing seconds and ignores stale charge state', t => {
    const s = chartSample(mockFeed(t).snap.value)
    const rows = [0, 1, 3, 4].map(i => ({ ...s, ms: i*1000, phase: i === 4 ? 0 : 2 }))
    assert.deepEqual(observations(rows).phases, [{ start: 0, end: 2, phase: 2 }, { start: 3, end: 4, phase: 2 }])
})

test('CSV samples retain leading quality digits and omit stale charger data', () => {
    const log = parseLog('example.csv', 'H,schema,cm-log,1\nH,columns,S,t_ms,A_vq,elc_q,elc_out_ma,elc_out_mv,pre_q,ts_v\nS,0,0012,2,2400,290400,2,288\nS,1000,0021,1,2400,290400,0,\n')
    const s = buildSeries(log)
    assert.equal(log.digits.get('A_vq')[0], '0012')
    assert.deepEqual(s.chargerA.map(p => p.y), [2.4, null])
    assert.deepEqual(s.chargerV.map(p => p.y), [290.4, null])
    assert.deepEqual(s.tractive.map(p => p.y), [288, null])
})

test('heartbeat keeps a silent monitor distinct from a dead socket', t => {
    let socket, tick, now = 0
    const sent = []
    t.mock.method(globalThis, 'setInterval', fn => { tick = fn })
    t.mock.method(globalThis, 'setTimeout', () => 0)
    t.mock.method(performance, 'now', () => now)
    const original = globalThis.WebSocket
    t.after(() => { globalThis.WebSocket = original })
    globalThis.WebSocket = class {
        static OPEN = 1
        readyState = 1
        constructor() { socket = this }
        send(data) { sent.push(data) }
        close() { this.readyState = 3 }
    }
    const feed = useLiveTelemetry({ connection() {} }, 'ws://test')
    socket.onopen()
    now = 4000
    tick()
    assert.equal(sent.at(-1), 'P')
    socket.onmessage({ data: 'P' })
    now = 13000
    tick()
    assert.ok(feed.connected.value && feed.linkSilent.value)
    assert.equal(feed.malformed.value, 0)
    now = 17000
    tick()
    assert.ok(!feed.connected.value)
    assert.equal(socket.readyState, 3)
})

test('mock exports stay labelled and matrix means ignore missing groups', t => {
    const feed = mockFeed(t)
    feed.setScenario('partial')
    const snap = feed.snap.value
    const data = matrix(snap, false)
    const values = snap.segments.slice(0,5).flatMap(g => g.cellMv.filter(v => v !== null))
    assert.equal(data.mean, values.reduce((a,b) => a+b, 0) / 56)
    assert.match(rangeCsv([chartSample(snap)]), /,mock,/)
})

test('demo scenarios have separate histories and exit restores the active feed', async t => {
    const { useDemo } = await load('telemetry/demo.ts')
    const feed = mockFeed(t)
    const hardware = useRollingHistory(false)
    const sample = { ...chartSample(feed.snap.value), mock: false, generation: 47 }
    hardware.append(sample)
    const { demo, select, rolling } = useDemo(hardware)
    assert.equal(rolling.value, hardware)
    select('live')
    const previous = demo.value
    assert.equal(rolling.value.at(600).mock, true)
    assert.equal(rolling.value.remote, false)
    select('fault')
    assert.notEqual(previous.history, rolling.value)
    assert.ok(demo.value.snap.value.bms.status.flags)
    select('partial')
    assert.equal(matrix(demo.value.snap.value, false).count, 56)
    select('stale')
    assert.equal(matrix(demo.value.snap.value, false).count, 0)
    hardware.append({ ...sample, ms: 601000, sequence: 602 })
    select(null)
    assert.equal(demo.value, null)
    assert.equal(rolling.value, hardware)
    assert.equal(rolling.value.newest.value, 601)
    assert.equal(rolling.value.at(600), sample)
    assert.ok(rolling.value.samples(0, 601).every(r => !r.mock))
})

test('Diagnostics renders an accessible switch and labels simulated readings', async t => {
    const { default: Diagnostics } = await load('views/Diagnostics.vue')
    const feed = mockFeed(t)
    const props = { saved: false, history: useRollingHistory(false), scenarios: [{ id: 'fault', label: 'Fault' }],
        malformed: 0, age: null, snap: feed.snap.value }
    const render = demo => renderToString(createSSRApp(Diagnostics, { ...props, demo }))
    assert.match(await render(null), /role="switch" aria-checked="false"/)
    const active = await render('fault')
    assert.match(active, /role="switch" aria-checked="true"/)
    assert.match(active, /Simulated monitor/)
    assert.match(active, /aria-pressed="true"[^>]*>Fault/)
})

test('arrows identify only the header channels on ties and disappear for a flat pack', async t => {
    const snap = mockFeed(t).snap.value
    for (const temperature of [false, true]) {
        const values = g => temperature ? g.thermC : g.cellMv
        const start = temperature ? 4 : 0
        for (const g of snap.segments) values(g).fill(temperature ? 25 : 4000)
        const render = () => renderToString(createSSRApp(PackMatrix, { snap, temperature }))
        assert.doesNotMatch(await render(), /class="arrow"/)
        values(snap.segments[1])[start]++
        values(snap.segments[2])[start]++
        const html = await render()
        assert.equal(html.match(/class="arrow"/g).length, 2)
        assert.match(html, /Inspect A [TC]\d+ [^"]+ minimum"/)
        assert.match(html, /Inspect B [TC]\d+ [^"]+ maximum"/)
    }
})

test('cart relays keep original wire bits and ignore unused bit 0 in all views', async t => {
    const { default: RelayStrip } = await load('components/RelayStrip.vue')
    const { devices } = await load('domain/derived.ts')
    const snap = mockFeed(t).snap.value
    snap.bms.charge = { q: 'missing', ageMs: null, state: null }
    snap.precharge.flags = 1
    snap.precharge.relays = 0b0101
    assert.deepEqual(devices(snap)[1].faults, [])
    assert.deepEqual(devices(snap)[1].notes, [])
    assert.deepEqual(observations([chartSample(snap)]).faults, [])
    const html = await renderToString(createSSRApp(RelayStrip, { snap }))
    assert.equal(html.match(/class="pos"/g).length, 3)
    assert.match(html, /AIR\+.*CLOSED.*AIR-.*open.*Precharge.*open/)
    snap.precharge.flags |= (1 << 2) | (1 << 5)
    assert.deepEqual(devices(snap)[1].faults, ['AIR+ closed'])
    assert.deepEqual(devices(snap)[1].notes, ['Waiting for TS voltage to fall'])
})

test('dense balancing events stay off plots and only envelopes are filled', async t => {
    const { default: LiveGraphs } = await load('views/LiveGraphs.vue')
    const history = useRollingHistory(false)
    const feed = mockFeed(t)
    feed.seedGraphs(s => history.append(chartSample(s)))
    assert.ok(observations(history.samples(0, 600)).events.some(e => e.kind === 'balance'))
    const html = await renderToString(createSSRApp(LiveGraphs, { snap: feed.snap.value, history, connected: true }))
    assert.doesNotMatch(html, /data-markers="[^"]*balance/)
    assert.equal(html.match(/data-fills="previous"/g).length, 2)
    assert.equal(html.match(/data-phases="2"/g).length, 5)
    assert.doesNotMatch(html, /data-fills="zero"/)
})

// Precheck with both AIRs closed and the pack voltage flagged, as precharge.cc
// reports it whenever the BMS charge heartbeat holds the AIRs closed.
const CHARGING = 0b111101
const WELDED = ['AIR+ closed', 'AIR- closed', 'Precharge sample voltage']

test('a normal charge shows no precharge faults, live or in the history', async t => {
    const { devices } = await load('domain/derived.ts')
    const snap = mockFeed(t).snap.value
    assert.equal(snap.precharge.flags, CHARGING)
    assert.deepEqual(devices(snap)[1].faults, [])
    // The STM32's own verdict wins, e.g. in the grace period after Complete.
    snap.bms.charge.state = 2
    assert.deepEqual(devices(snap)[1].faults, WELDED)
    snap.precharge.faults = 0
    assert.deepEqual(devices(snap)[1].faults, [])
    snap.precharge.faults = 1 << 2
    assert.deepEqual(devices(snap)[1].faults, ['AIR+ closed'])

    const row = chartSample(snap)
    const at = (s, phase, flags = CHARGING) => ({ ...row, ms: s * 1000, phase, faults: [0, 0, flags, 0] })
    // CV, then Complete with the AIRs opening within the grace period.
    assert.deepEqual(observations([at(0, 2), at(1, 2), at(2, 3), at(3, 3, 1 << 6), at(9, 3, 1 << 6)]).faults, [])
    // The AIRs stay closed: a fault once the grace period is over, though no flag changed.
    const welded = observations(Array.from({ length: 10 }, (_, i) => at(i, i < 2 ? 2 : 3)))
    assert.deepEqual(welded.events.filter(e => e.kind === 'fault'), [{ x: 7, kind: 'fault', text: 'Precharge · ' + WELDED.join(', ') }])
})

const HEADER = 'H,schema,cm-log,1\nH,source,can\nH,columns,S,t_ms,min_cell_mv,sum_q,chg_q,chg_state,pre_q,pre_flags\n'

test('session logs report charger and precharge faults but not a normal charge', () => {
    const row = (s, q, state, flags) => `S,${s * 1000},4000,2,${q},${state},2,${flags}\n`
    const log = parseLog('S0001.CSV', HEADER + 'E,0,PRECHARGE,Precheck,relays=0xC,flags=0x003D,AIR+ closed\n' +
        row(0, 2, 1, CHARGING) + 'E,500,CHARGER,flags=0x19,Hardware failure\n' + row(1, 2, 1, CHARGING) +
        'E,1200,PRECHARGE,Precheck,relays=0xC,flags=0x043D,AIR- open\nE,1300,PRECHARGE,Precheck,relays=0xC,flags=0x003D,\n' +
        [2, 3, 4, 5, 6, 7, 8].map(s => row(s, 2, 2, CHARGING)).join(''))
    assert.deepEqual(prechargeFaultEvents(log).map(e => [e.t, faultBits(e)]), [[1200, 1 << 10], [1300, 0], [7000, 0b11100]])
    assert.deepEqual(log.events.map(faultBits), [null, 1, null, null])
})

test('a log cut short mid-record loses only that record', () => {
    const whole = HEADER + 'S,0,4000,2,0,,0,\n'
    for (const tail of ['S,1000,4', 'S,', 'S,10', 'E', 'C', 'C,1', 'S,1000,4000,2,0,,0,']) {
        const log = parseLog('S0001.CSV', whole + tail)
        assert.deepEqual([log.t.length, log.durationMs, log.closed], [1, 0, null], tail)
    }
})

test('replay that starts mid-session marks the whole session', () => {
    const log = parseLog('S0001.CSV', HEADER + 'S,0,4000,2,0,,0,\nE,500,SOURCE,replay\n')
    assert.ok(log.replay)
    assert.equal(snapshotAt(log, 0).source, 'replay')
    assert.ok(!parseLog('S0001.CSV', HEADER + 'E,0,SOURCE,can\n').replay)
})

const J1 = (rtc, extra = {}) => JSON.stringify({
    v: 1, t: 1000, src: 'can', can: [250000, 1, 0, 0], rec: [3, 1, rtc], st: [2, 10, 0, 0], cur: [2, 10, 0, 0],
    sum: [2, 10, 4000, 4010, 20, 25], chg: [2, 10, 1], pre: [2, 10, 288, 288, CHARGING, 12, 1],
    seg: Array(6).fill([2, 10, 0, 0, 0, [2, 10, 2, 10, 2, 10, 2, 10], [2, 10, 2, 10, 2, 10], Array(16).fill(4000), Array(24).fill(25)]),
    ...extra,
})

test('snapshots carry the STM32 fault verdict and version when it sends them', () => {
    const s = decodeSnapshot(J1(1, { pf: 4, fw: '9.9' }))
    assert.deepEqual([s.precharge.faults, s.firmware], [4, '9.9'])
    const old = decodeSnapshot(J1(1))
    assert.deepEqual([old.precharge.faults, old.firmware], [null, null])
    assert.equal(ageSnapshot(s, 0, true).can.receiving, null)
    assert.equal(decodeSnapshot(J1(1, { rec: [9, 1, 1] })).recording.state, 'unknown')
})

test('the clock is sent again until the monitor has it', t => {
    let socket, now = 0
    const sent = []
    t.mock.method(globalThis, 'setInterval', () => 0)
    t.mock.method(performance, 'now', () => now)
    const original = globalThis.WebSocket
    t.after(() => { globalThis.WebSocket = original })
    globalThis.WebSocket = class { constructor() { socket = this } send(data) { sent.push(data[0]) } }
    useLiveTelemetry({ connection() {}, wire() {} }, 'ws://test')
    socket.onopen()
    for (now = 500; now <= 11000; now += 500) socket.onmessage({ data: J1(0) })
    assert.equal(sent.join(''), 'TTT')
    for (; now <= 30000; now += 500) socket.onmessage({ data: J1(1) })
    assert.equal(sent.length, 3)
})

test('stale readings are never shown as current', async t => {
    const { default: PackView } = await load('views/PackView.vue')
    const { default: ChannelDialog } = await load('components/ChannelDialog.vue')
    const feed = mockFeed(t)
    feed.setScenario('fault')
    const render = snap => renderToString(createSSRApp(PackView, { snap, modelValue: 2 }))
    assert.match(await render(feed.snap.value), /BMS FAULT: Overtemperature/)
    const lost = await render(ageSnapshot(feed.snap.value, 5000))
    assert.doesNotMatch(lost, /BMS FAULT: Overtemperature/)
    assert.match(lost, /Fault state unknown/)

    const history = useRollingHistory(false)
    history.append(chartSample(feed.snap.value))
    const dialog = live => renderToString(createSSRApp(ChannelDialog, { history, live, selection: { segment: 0, channel: 0, temperature: false } }))
    assert.doesNotMatch(await dialog(true), /STALE/)
    assert.match(await dialog(false), /STALE/)
})
