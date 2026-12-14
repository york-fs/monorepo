#ifndef CM_FILE_PROTOCOL_H
#define CM_FILE_PROTOCOL_H

/* Q1,READ without a size is the original 768-byte request. A newer ESP
 * explicitly requests a larger sector-aligned block. Old STM32s return 768. */
#define CM_FILE_DEFAULT_BYTES 768u
#define CM_FILE_MAX_BYTES    3072u
#define CM_FILE_REPLY_SIZE   (64u + 4u * ((CM_FILE_MAX_BYTES + 2u) / 3u))

#endif
