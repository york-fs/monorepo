/**
 * Live snapshot of the monitor, as the STM32 will send it through the ESP32.
 *
 * Mirrors shared/charger-monitor/cm_model.h. Freshness is decided on the STM32 (one set of
 * rules for the LCD, the log and this page); the browser only displays it.
 * A value is `null` when the BMS sent its "absent" sentinel or nothing has
 * been received yet.
 */

export type Quality = 'fresh' | 'stale' | 'missing'

/** STM32 logger states (logger.h order), plus 'unknown' while the browser has
 *  heard nothing from the monitor for a while. */
export type RecordingState = 'no-card' | 'card-error' | 'waiting' | 'recording' | 'formatting' | 'card-full' | 'unknown'

/** Receive state of one message group. */
export interface Rx {
    q: Quality
    /** Milliseconds since the last frame of this group, null if never received. */
    ageMs: number | null
}

export interface SegmentSnapshot {
    summary: Rx
    /** BMS segment flag bits (SEGMENT_FLAGS order). */
    flags: number
    /** Bit n = cell n voltage reading degraded (BMS-reported). */
    degraded: number
    /** Bit n = cell n balancer on (BMS-reported). */
    balance: number
    /** 4 groups of 4 cells (BMS 0x251). */
    volt: Rx[]
    /** 3 groups of 8 thermistor channels (BMS 0x252). */
    temp: Rx[]
    /** mV, 16 entries; null = absent. */
    cellMv: (number | null)[]
    /** °C, 24 entries; channels 0-3 are balancer thermistors; null = absent. */
    thermC: (number | null)[]
}

export interface Snapshot {
    /** Monitor uptime, ms. */
    tMs: number
    /** STM32 firmware version, null if it didn't say. */
    firmware: string | null
    /** Where the frames came from. Anything but 'can' is shown as such. */
    source: 'can' | 'replay' | 'mock'
    /** `receiving` is null while the link to the monitor is lost. */
    can: { bitrate: number; receiving: boolean | null; errorPassive: boolean; busOff: boolean }
    /** SD logging on the STM32 (logger.h). */
    recording: { state: RecordingState; session: number; rtcValid: boolean }
    bms: {
        status: Rx & { flags: number; i2cErrors: number }
        /** Two sensors, signed mA; sign convention unconfirmed. */
        current: Rx & { hvPosMa: number | null; hvNegMa: number | null }
        /** BMS summary 0x202. */
        summary: Rx & { minMv: number | null; maxMv: number | null; minC: number | null; maxC: number | null }
        /** 0x203, only sent while the BMS is in charge mode. */
        charge: Rx & { state: number | null }
    }
    /** The 6 drawn segments (A-F, shared/charger-monitor/cm_wire.c); the pack map says which are fitted. */
    segments: SegmentSnapshot[]
    precharge: Rx & {
        prechargeV: number | null
        tractiveV: number | null
        flags: number
        /** The flags that are faults, decided by the STM32. Null if it didn't say (older firmware, session logs). */
        faults: number | null
        /** RELAYS bits, 1 = closed. */
        relays: number
        state: number | null
    }
    /** Elcon charger (node 0xE5): its ~1 s status frame is also its heartbeat. */
    charger: Rx & {
        /** Output voltage reported by the charger, 0.1 V steps. */
        outV: number | null
        /** Output current reported by the charger, 0.1 A steps. */
        outA: number | null
        /** ELCON_FLAGS bits. */
        flags: number
    }
}
