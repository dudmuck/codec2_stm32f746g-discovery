#ifndef CODEC_LOOPBACK_H
#define CODEC_LOOPBACK_H

#include <stdbool.h>

struct OPUS_WRAPPER;

bool loopback_start(struct OPUS_WRAPPER *opus);
bool loopback_active(void);
void loopback_stop(void);
void loopback_next(void);
void loopback_service(void);

#endif
