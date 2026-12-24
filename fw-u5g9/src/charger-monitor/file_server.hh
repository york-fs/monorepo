/*
 * Session file access for the ESP32 (protocol v1, docs/charger-monitor/link-protocol.md).
 * The STM32 stays the only reader/writer of the SD card; the ESP32 asks for a
 * listing or one bounded chunk at a time.
 *
 *   Q1,LIST                      -> L1,<name>,<size>,<YYYY-MM-DDTHH:MM>,<open 0|1>  ...  L1,END,<count>
 *   Q1,LIST,<start>              -> up to 32 L1 entries from index <start>, then
 *                                   L1,MORE,<next index> or L1,END,<total entries>
 *   Q1,READ,<name>,<offset>      -> D1,<name>,<offset>,<len>,<crc32 hex8>,<base64>   (len 0 = end of file)
 *   any failure                  -> E1,<code>,<detail>   (NOCARD, BUSY, NOFILE, BADREQ, IO)
 */
#pragma once

#include <stdbool.h>
#include <stdint.h>

/* Handles a "Q1,..." line. Returns false if the line isn't a file request. */
bool file_server_handle(const char *line);
void file_server_poll(uint32_t now);
void file_server_close(void);

/* Name of the session file open for download ("S0001.CSV"), or "" if none. */
const char *file_server_open_name(void);
