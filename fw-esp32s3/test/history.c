#include "cm_wire.h"
#include "history_sample.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>

int main(void)
{
    cm_model_t m;
    cm_model_init(&m);
    cm_wire_status_t status = {.session = 42, .rec_state = 3, .fw_version = "1.2.3"};
    cm_rx_t fresh = {.last_ms = 4000, .count = 1};
    m.elcon_rx = m.pre_rx = m.bms_charge_rx = m.bms_status_rx = fresh;
    m.charge_state = 1;
    m.elcon_out_dv = 2904;
    m.elcon_out_da = 24;
    m.pre_tractive_v = 288;
    m.bms_flags = 8;
    m.seg[4].summary_rx = m.seg[4].volt_rx[3] = m.seg[4].temp_rx[2] = fresh;
    m.seg[4].balance = 1 << 13;
    m.seg[4].flags = 4;
    m.seg[4].cell_mv[13] = 4100;
    m.seg[4].therm_c[17] = -10;
    m.seg[4].therm_c[18] = 99;
    m.seg[0].cell_mv[0] = 4101; /* absent group */
    history_sample_t r;
    detail_t d;
    char line[3072];
    size_t n = cm_wire_snapshot(&m, 4000, &status, line, sizeof line);
    assert(n && n < sizeof line);
    line[n] = 0;
    assert(history_decode(line + 12, &r, &d));
    assert(r.phase == 2 && r.charger_q == 2 && r.charger_dv == 2904 && r.charger_da == 24);
    assert(r.pre_q == 2 && r.tractive_v == 288 && r.bms_flags == 8 && r.segment_faults == 4);
    assert(r.recording == 3 && r.session == 42 && r.balance[4] == 8192 && r.balance[0] == UINT16_MAX);
    assert(d.mv[0] == UINT16_MAX && d.mv[69] == 4100 && d.temp[69] == -10);
    assert(r.hot_cell == -10 && r.cells_seen == 1);
    n = cm_wire_snapshot(&m, 9000, &status, line, sizeof line);
    assert(n && n < sizeof line);
    line[n] = 0;
    assert(history_decode(line + 12, &r, &d));
    assert(!r.phase && r.charger_q == 1 && r.pre_q == 1 && !r.segment_faults && !r.bms_flags);
    assert(d.mv[69] == UINT16_MAX && d.temp[69] == INT8_MIN && r.balance[4] == UINT16_MAX);
    puts("STM32 snapshot -> ESP32 history passed");
}
