#ifndef DIRECT_PAIR_H
#define DIRECT_PAIR_H
#include "position.h"
#include "incidence.h"
#define DIRECT_PAIR_WIRE_BYTES 16u
uint8_t direct_pair_mode(void);
uint8_t direct_pair_set_mode(uint8_t mode);
void direct_pair_compute(const Centroids *centroids, Position *out, uint8_t seen_mask);
const PositionDebug *direct_pair_debug(void);
const uint8_t *direct_pair_incidence(void);
void direct_pair_encode(uint8_t *out);
#endif
