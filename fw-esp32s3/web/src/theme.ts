import { ref, watch } from 'vue'
export const dark = ref(false)
if (typeof document !== 'undefined') {
    try { dark.value = localStorage.getItem('charger-theme') === 'dark' } catch { /* private browsing */ }
    watch(dark, enabled => {
        const theme = enabled ? 'dark' : 'light'
        document.documentElement.dataset.theme = theme
        try { localStorage.setItem('charger-theme', theme) } catch { /* storage disabled */ }
    }, { immediate: true, flush: 'sync' })
}
export function traceColor(color: string) {
    if (!dark.value) return color
    return ({ '#164885': '#87bcff', '#087c83': '#54dfcd', '#7541ac': '#c9a4ff', '#16191d': '#e4edf9',
        '#1f5fbf': '#81b6ff', '#5f6670': '#bdc7d4', '#3987db': '#87bcff', '#ab5414': '#ffb16c' } as Record<string, string>)[color] ?? color
}
