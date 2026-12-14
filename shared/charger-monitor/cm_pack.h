/*
 * Pack map for the cart's pack, as confirmed by Finn on 17/11/2026.
 * Any change here needs a new CM_PACK_MAP_ID so logs stay interpretable.
 */
#ifndef CM_PACK_H
#define CM_PACK_H

#define CM_PACK_MAP_ID          "yfs27-pack-AE-v0"
#define CM_PACK_DRAWN_SEGMENTS  6  /* A-F on the pack drawing */
#define CM_PACK_FITTED_SEGMENTS 5  /* A-E fitted, BMS slots 0-4 */
#define CM_PACK_CELLS           14 /* cells fitted per segment, BMS cells 0-13 */
#define CM_PACK_CELL_THERMS     14 /* 7 per side, BMS channels 4-17; physical map unconfirmed */

#endif
