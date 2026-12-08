#ifndef FHSS_CAD_BENCH_H
#define FHSS_CAD_BENCH_H

#include <stdbool.h>
#include <stdint.h>

bool fhss_cad_bench_enabled(void);
void fhss_cad_bench_enter(void);
void fhss_cad_bench_leave(void);
void fhss_cad_bench_command(uint8_t key);
void fhss_cad_bench_service(void);
void fhss_cad_bench_tx_done(void);

#endif
