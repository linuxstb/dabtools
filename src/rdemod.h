/*
 * Robust DAB mode I OFDM demodulator with soft-decision output.
 *
 * Replaces the hard-decision demodulator of rtl-dab (input_sdr.c). The
 * techniques follow a classic, well-behaved receiver design:
 *
 *  - acquisition: null-symbol detection via sliding energy, fractional
 *    frequency from the guard-interval correlation, integer carrier offset
 *    from a differential correlation with the phase reference symbol (PRS)
 *  - timing: channel impulse response from the PRS, aligned to the FIRST
 *    significant path (not the strongest one), so SFN echoes stay inside
 *    the guard interval; sampling clock drift is tracked and compensated
 *  - frequency: software NCO, no re-tuning of the hardware; guard-interval
 *    correlation summed over the whole frame, loop gain that decreases
 *    after lock and is frozen on bad frames
 *  - lock hysteresis: +1 per good frame, -40 per bad frame
 *  - D-QPSK soft bits: unnormalised differential product (implicit channel
 *    state weighting), normalised per symbol, erasures on signal drop-outs
 *
 * Output format is the common demapped_transmission_frame_t, one byte per
 * bit: 0 = strong '0', 255 = strong '1', 128 = erasure.
 */
#ifndef RDEMOD_H
#define RDEMOD_H

#include <stdint.h>
#include <stddef.h>
#include "dab.h"

/* Reads exactly len bytes of interleaved uint8 I/Q unless the stream ends. */
typedef size_t (*rdemod_read_fn)(void *ctx, uint8_t *dst, size_t len);

struct rdemod_cfg_t {
  float soft_amp;      /* mean soft-bit amplitude around 128 (default 40) */
  int backoff;         /* FFT window advance into the guard interval in samples (default 24) */
  float freq_range;    /* integer frequency search range in Hz (default 35000) */
  int verbose;         /* print status lines to stderr */
};

struct rdemod_t;

void rdemod_default_cfg(struct rdemod_cfg_t *cfg);
struct rdemod_t *rdemod_create(const struct rdemod_cfg_t *cfg, rdemod_read_fn read, void *read_ctx);
void rdemod_destroy(struct rdemod_t *d);

/* Request a full resynchronisation, e.g. after input samples were lost. */
void rdemod_resync(struct rdemod_t *d);

/* Demodulate the next transmission frame.
   Returns 1 if tf was filled, 0 if no frame is available yet (still
   acquiring), -1 at end of input. */
int rdemod_next_frame(struct rdemod_t *d, struct demapped_transmission_frame_t *tf);

/* Absolute input sample index of the frame returned last; the difference
   between two frames tells how many transmission frames were skipped. */
double rdemod_frame_position(const struct rdemod_t *d);

/* Number of synchronisation losses so far. */
unsigned long rdemod_resyncs(const struct rdemod_t *d);

/* Current frequency offset of the received signal in Hz. */
double rdemod_freq_offset(const struct rdemod_t *d);

#endif
