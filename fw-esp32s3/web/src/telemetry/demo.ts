import { computed, shallowRef, watch } from 'vue'
import { chartSample } from '@/history/chartSample'
import { useRollingHistory, type RollingHistory } from '@/history/rolling'
import { useMockTelemetry, type Scenario } from './mock'

// A demo only changes the selected view. The hardware feed retains its own
// history and continues to age and reconnect while the demo is visible.
export function useDemo(hardware: RollingHistory) {
    const demo = shallowRef<ReturnType<typeof start> | null>(null)
    function start(scenario: Scenario) {
        const source = useMockTelemetry()
        source.setScenario(scenario)
        const history = useRollingHistory(false)
        const append = (s: typeof source.snap.value) => history.append(chartSample(s))
        source.seedGraphs(append)
        const unwatch = watch(source.snap, append, { immediate: true, flush: 'sync' })
        return { ...source, history, stop() { unwatch(); source.stop() } }
    }
    function select(scenario: Scenario | null) {
        demo.value?.stop()
        demo.value = scenario ? start(scenario) : null
    }
    return { demo, select, rolling: computed(() => demo.value?.history ?? hardware) }
}
