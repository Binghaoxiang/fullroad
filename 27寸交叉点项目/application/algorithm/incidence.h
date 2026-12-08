#ifndef INCIDENCE_H
#define INCIDENCE_H
#include <stdint.h>
#include "centroid.h"

/* Experimental PPT complementary-ray model. Legacy mode is an independent
 * observer; direct geometry shares its selected centroid pairs with this model.
 * Config wire: H selector(0 auto/1 left/2 right), V selector(0 auto/1 top/2 bottom),
 * map(0 mechanical/1 product calibration), reserved=0, then 9 little-endian floats:
 * n0,n1,Theta,Phi,min_peak,top/bottom/left/right outward-difference offsets(mm).
 * Offsets belong to this experiment only; never written to geometry calibration. */
#define INCIDENCE_CONFIG_BYTES 40u
#define INCIDENCE_WIRE_BYTES 172u
uint8_t incidence_configure(const uint8_t *payload);
void incidence_encode(uint8_t *out, const Centroids *centroids, uint8_t seen_mask);
/* Direct geometry uses the same calibrated final centroid coordinates as the
 * product diagnostic. Optical zero offsets must never move line endpoints. */
void incidence_encode_direct(uint8_t *out, const Centroids *centroids, uint8_t seen_mask);
void incidence_reset_selection(void);
#endif
