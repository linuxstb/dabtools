/*
 * Lossless single-producer / single-consumer ring buffer for raw uint8 IQ data.
 *
 * The RTL-SDR callback writes into it, the demodulator thread reads from it.
 * The reader blocks until enough data is available, so no sample block is
 * silently dropped (the original dab2eti overwrote its only input buffer
 * whenever the demodulator was busy, which caused sync losses).
 */
#ifndef IQ_RING_H
#define IQ_RING_H

#include <stdint.h>
#include <stddef.h>
#include <pthread.h>

struct iq_ring_t {
  uint8_t *buf;
  size_t size;      /* capacity in bytes */
  size_t rd;        /* read index */
  size_t fill;      /* bytes currently stored */
  uint64_t overflows;
  int eof;
  pthread_mutex_t lock;
  pthread_cond_t cond;
};

int iq_ring_init(struct iq_ring_t *r, size_t size);
void iq_ring_free(struct iq_ring_t *r);

/* Producer: never blocks. If the ring is full the new data is dropped and the
   overflow counter is incremented (the demodulator then resynchronises). */
void iq_ring_write(struct iq_ring_t *r, const uint8_t *data, size_t len);

/* Producer: no more data will follow. */
void iq_ring_set_eof(struct iq_ring_t *r);

/* Consumer: blocks until len bytes are available. Returns the number of bytes
   read, which is less than len only at end of stream. */
size_t iq_ring_read(struct iq_ring_t *r, uint8_t *dst, size_t len);

/* Consumer: number of overflows so far. */
uint64_t iq_ring_overflows(struct iq_ring_t *r);

#endif
