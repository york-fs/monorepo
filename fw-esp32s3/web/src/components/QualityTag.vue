<script setup lang="ts">
import type { Rx } from '@/telemetry/model'
import { fmtAge } from '@/domain/names'

// "STALE 3 s" / "NO DATA" beside a value; nothing while fresh. Same words as the LCD.
defineProps<{ rx: Rx }>()
</script>

<template>
    <span v-if="rx.q === 'stale'" class="tag">STALE {{ fmtAge(rx.ageMs) }}</span>
    <span v-else-if="rx.q === 'missing'" class="tag">NO DATA</span>
</template>
