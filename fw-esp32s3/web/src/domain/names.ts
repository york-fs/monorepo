/**
 * Names, pack map and formatting shared by every view. Labels match
 * shared/charger-monitor/cm_model.c so the LCD and the web use the same words.
 */

/** Pack map yfs27-pack-AE-v0 (shared/charger-monitor/cm_pack.h). */
export const PACK = {
    mapId: 'yfs27-pack-AE-v0',
    drawnSegments: 6,
    fittedSegments: 5,
    cells: 14,
    balancerTherms: 4,
    /** Cell thermistors fitted per segment: channels 4-17 (CM_PACK_CELL_THERMS). */
    cellTherms: 14,
} as const

/** Bits of the fitted cells in the balance and degraded masks. */
export const FITTED_CELL_MASK = (1 << PACK.cells) - 1

/** One past the last cell thermistor channel (18): channels 18-23 aren't fitted. */
export const CELL_THERM_END = PACK.balancerTherms + PACK.cellTherms

export const SEGMENT_LETTERS = ['A', 'B', 'C', 'D', 'E', 'F'] as const

/** Busbar where each BMS cell (C0-C13) is measured, from segment-sides.svg
 *  (same table as the LCD's ui_segment.cc). */
export const CELL_BUSBAR = ['A1', 'B4', 'A2', 'B5', 'A3', 'B6', 'A4', 'B7', 'A8', 'B3', 'A7', 'B2', 'A6', 'B1'] as const

/** Drawing label for each cell thermistor channel 4-17. PROVISIONAL: the
 *  dashboard's guessed order, not yet confirmed on the pack. */
export function thermistorLabel(channel: number): string {
    if (channel < PACK.balancerTherms) return `Balancer ${channel}`
    const i = channel - PACK.balancerTherms
    return i < 7 ? `A-T${i + 1}` : `B-T${i - 6}`
}

export const MASTER_FLAGS = [
    'CAN offline',
    'No config',
    'Deadline overrun',
    'Bad reference',
    'Overtemperature',
    'Bad current sensor',
    'Overcurrent (threshold)',
    'Overcurrent (measured)',
    'Segment error',
    'Bad segment count',
    'Bad EEPROM',
] as const
export const MASTER_FLAG_SEGMENT_ERROR = 8

export const SEGMENT_FLAGS = [
    'Disconnected',
    'Bad cell count',
    'Bad thermistor count',
    'Bad rail voltage',
    'Unreliable communication',
    'Unreliable measurement',
    'Undervoltage',
    'Overvoltage',
    'Undertemperature',
    'Overtemperature',
    'Balancer overtemperature',
] as const
export const SEGMENT_FLAG_DISCONNECTED = 0

export const PRECHARGE_FLAGS = [
    'Reserved',
    'Precharge closed',
    'AIR+ closed',
    'AIR- closed',
    'Precharge sample voltage',
    'Waiting for TS voltage to fall',
    'Waiting activation',
    'Shutdown open',
    'Precharge open',
    'AIR+ open',
    'AIR- open',
    'Deactivation',
    'Slow deviation',
    'Fast deviation',
    'Rate limit',
] as const

/** Bit 0 is unused on the cart. Keep original wire positions, as in cm_model.h. */
export const CART_PRE_FLAGS = 0xfffe
const PRECHARGE_FAULT_MASK = 0x379e
/** Closed AIRs and the pack voltage: reported throughout a normal charge (CM_PRE_CHARGING_FLAGS). */
const PRE_CHARGING_FLAGS = 0x1c

/** Whether a reported charge state means the BMS holds the AIRs closed. */
export const isCharging = (state: number | null | undefined) => state === 0 || state === 1

/** Precharge flags that are faults, by the same rule as the STM32's cm_pre_faults().
 *  `sinceCharging` is seconds since the BMS last reported CC or CV, Infinity if never. */
export const prechargeFaults = (flags: number, sinceCharging: number) =>
    flags & PRECHARGE_FAULT_MASK & (sinceCharging <= 5 ? ~PRE_CHARGING_FLAGS : ~0)

/** Elcon status bits (monorepo elcon::Status). */
export const ELCON_FLAGS = [
    'Hardware failure',
    'Overtemperature',
    'Input voltage fault',
    'Battery not detected',
    'Communication timeout',
] as const
/** Charger-reported faults; bits 3-4 are normal while not charging (CM_ELCON_FAULT_MASK). */
export const ELCON_FAULT_MASK = 0x07

export const PRECHARGE_STATES = ['LED check', 'Precheck', 'Standby', 'Precharge', 'Precharge hold', 'Active'] as const

/** Relay bit index and label, in on-screen order (same as the LCD). */
export const RELAYS = [
    { bit: 2, label: 'AIR+' },
    { bit: 3, label: 'AIR-' },
    { bit: 1, label: 'Precharge' },
] as const

export const CHARGE_STATES = ['CC', 'CV', 'Complete'] as const

export function flagNames(bits: number, names: readonly string[]): string[] {
    const out: string[] = []
    for (let b = 0; b < 16; b++) if (bits & (1 << b)) out.push(names[b] ?? `bit ${b}`)
    return out
}

export function bitCount(v: number): number {
    let n = 0
    for (; v; v &= v - 1) n++
    return n
}

export const fmtVolts = (mv: number | null) => (mv === null ? '--' : `${(mv / 1000).toFixed(3)} V`)
export const fmtAmps = (ma: number | null) => (ma === null ? '--' : `${(ma / 1000).toFixed(1)} A`)
export const fmtCelsius = (c: number | null) => (c === null ? '--' : `${c} °C`)
/** Compact age, the same as the LCD's ui_fmt_age(): "42 s", "59m", "23h", "12d". */
export function fmtAge(ms: number | null): string {
    if (ms === null) return ''
    const s = Math.floor(ms / 1000)
    if (s < 60) return `${s} s`
    if (s < 3600) return `${Math.floor(s / 60)}m`
    if (s < 100 * 3600) return `${Math.floor(s / 3600)}h`
    return `${Math.floor(s / 86400)}d`
}
