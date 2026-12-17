#pragma once
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define MAX_FRAME 2048
typedef struct pico_endpoint pico_endpoint;
int pico_open(void);
void pico_close(void);
pico_endpoint *pico_declare(unsigned node, const char *name, const char *ns,
                            const char *topic, const char *type, unsigned depth,
                            int subscriber, int best_effort);
unsigned pico_matches(pico_endpoint *ep);
void pico_drop(pico_endpoint *ep);
size_t pico_take(pico_endpoint *ep, uint8_t *frame);
int pico_publish(pico_endpoint *ep, const uint8_t *frame, size_t size);

#ifdef __cplusplus
}
#endif
