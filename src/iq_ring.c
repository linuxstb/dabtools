#include <stdlib.h>
#include <string.h>
#include "iq_ring.h"

int iq_ring_init(struct iq_ring_t *r, size_t size)
{
  memset(r, 0, sizeof(*r));
  r->buf = malloc(size);
  if (!r->buf)
    return -1;
  r->size = size;
  pthread_mutex_init(&r->lock, NULL);
  pthread_cond_init(&r->cond, NULL);
  return 0;
}

void iq_ring_free(struct iq_ring_t *r)
{
  free(r->buf);
  r->buf = NULL;
  pthread_mutex_destroy(&r->lock);
  pthread_cond_destroy(&r->cond);
}

void iq_ring_write(struct iq_ring_t *r, const uint8_t *data, size_t len)
{
  pthread_mutex_lock(&r->lock);
  if (r->fill + len > r->size) {
    r->overflows++;
  } else {
    size_t wr = (r->rd + r->fill) % r->size;
    size_t first = r->size - wr;
    if (first > len)
      first = len;
    memcpy(r->buf + wr, data, first);
    memcpy(r->buf, data + first, len - first);
    r->fill += len;
    pthread_cond_signal(&r->cond);
  }
  pthread_mutex_unlock(&r->lock);
}

void iq_ring_set_eof(struct iq_ring_t *r)
{
  pthread_mutex_lock(&r->lock);
  r->eof = 1;
  pthread_cond_broadcast(&r->cond);
  pthread_mutex_unlock(&r->lock);
}

size_t iq_ring_read(struct iq_ring_t *r, uint8_t *dst, size_t len)
{
  size_t done = 0;
  pthread_mutex_lock(&r->lock);
  while (done < len) {
    while (r->fill == 0 && !r->eof)
      pthread_cond_wait(&r->cond, &r->lock);
    if (r->fill == 0)
      break; /* eof */
    size_t n = len - done;
    if (n > r->fill)
      n = r->fill;
    size_t first = r->size - r->rd;
    if (first > n)
      first = n;
    memcpy(dst + done, r->buf + r->rd, first);
    memcpy(dst + done + first, r->buf, n - first);
    r->rd = (r->rd + n) % r->size;
    r->fill -= n;
    done += n;
  }
  pthread_mutex_unlock(&r->lock);
  return done;
}

uint64_t iq_ring_overflows(struct iq_ring_t *r)
{
  uint64_t n;
  pthread_mutex_lock(&r->lock);
  n = r->overflows;
  pthread_mutex_unlock(&r->lock);
  return n;
}
