/*
 * Robust DAB mode I OFDM demodulator with soft-decision output.
 * See rdemod.h for an overview.
 */
#include <complex.h>
#include <fftw3.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "rdemod.h"
#include "dab_tables.h"

/* Phase reference symbol, carriers k = -768..-1, 1..768 (sdr_prstab.c,
   verified against ETSI EN 300 401 tables 23/24). Defined in sdr_sync.c. */
extern double prs_static[1536][2];

#define T_F    196608   /* transmission frame */
#define T_NULL 2656     /* null symbol */
#define T_S    2552     /* OFDM symbol incl. guard */
#define T_U    2048     /* useful symbol part / FFT size */
#define T_G    504      /* guard interval */
#define N_SYM  76       /* PRS + 3 FIC + 72 MSC symbols */
#define N_CAR  1536
#define FS     2048000.0
#define CAR_SPACING 1000.0

#define BUF_CAP (4 * T_F)
#define READ_CHUNK 16384

#define LOCK_MAX      100
#define LOCK_PENALTY  40
#define Q_GOOD        10.0f   /* CIR peak / mean for a good frame */
#define Q_ACQUIRE     15.0f

enum { ST_ACQUIRE, ST_TRACK };

struct rdemod_t {
  struct rdemod_cfg_t cfg;
  rdemod_read_fn read;
  void *read_ctx;
  int eof;

  /* raw sample buffer: buf[i] holds absolute sample abs0 + i */
  float complex *buf;
  int64_t len;
  int64_t abs0;
  uint8_t raw[2 * READ_CHUNK];

  fftwf_complex *fin, *fout;
  fftwf_plan fwd, inv;

  int bin[N_CAR];          /* FFT bin of carrier c */
  int kidx[N_CAR];         /* signed carrier index of carrier c */
  float complex prs[N_CAR];
  float complex Y[2][N_CAR];
  float complex spec[T_U]; /* raw spectrum copy for the integer frequency search */
  float complex tmp[T_S + 8];
  float cir[T_U];

  int state;
  double frame_start;  /* absolute (fractional) sample index of the PRS symbol start */
  double freq;         /* estimated frequency offset of the signal in Hz */
  double freq_gain;
  double drift;        /* sampling clock offset: extra samples per frame */
  int lock_cnt;
  double sym_level;
  int acq_failures;
  double last_frame_pos;

  /* status */
  uint64_t frames;
  uint64_t good_frames;
  uint64_t resyncs;
  float q_last;
  int timing_last;
  double snr_db;
};

/* ------------------------------------------------------------------------- */
/* sample buffer                                                              */

/* Make sure the buffer holds all samples below abs_end. Old samples are
   dropped from the front if needed. Returns -1 at end of input. */
static int ensure(struct rdemod_t *d, int64_t abs_end)
{
  while (d->abs0 + d->len < abs_end) {
    if (d->eof)
      return -1;
    int64_t want = abs_end - (d->abs0 + d->len);
    if (want > READ_CHUNK)
      want = READ_CHUNK;
    if (d->len + want > BUF_CAP) {
      int64_t drop = d->len + want - BUF_CAP;
      memmove(d->buf, d->buf + drop, (size_t)(d->len - drop) * sizeof(float complex));
      d->len -= drop;
      d->abs0 += drop;
    }
    size_t got = d->read(d->read_ctx, d->raw, (size_t)want * 2);
    int64_t n = (int64_t)(got / 2);
    float complex *dst = d->buf + d->len;
    for (int64_t i = 0; i < n; i++)
      dst[i] = ((float)d->raw[2 * i] - 127.5f) / 128.0f +
               I * (((float)d->raw[2 * i + 1] - 127.5f) / 128.0f);
    d->len += n;
    if (n < want) {
      d->eof = 1;
      return -1;
    }
  }
  return 0;
}

/* Drop all samples below abs_keep. */
static void discard(struct rdemod_t *d, int64_t abs_keep)
{
  int64_t n = abs_keep - d->abs0;
  if (n <= 0)
    return;
  if (n >= d->len) {
    d->abs0 += d->len;
    d->len = 0;
    return;
  }
  memmove(d->buf, d->buf + n, (size_t)(d->len - n) * sizeof(float complex));
  d->len -= n;
  d->abs0 += n;
}

/* Copy n samples starting at absolute index n0, removing the estimated
   frequency offset (phase referenced to the absolute sample index). */
static void get_span(struct rdemod_t *d, int64_t n0, int n, float complex *out)
{
  double cyc = fmod(d->freq * (double)n0 / FS, 1.0);
  double complex rot = cexp(-I * 2.0 * M_PI * cyc);
  double complex step = cexp(-I * 2.0 * M_PI * d->freq / FS);
  const float complex *src = d->buf + (n0 - d->abs0);
  for (int m = 0; m < n; m++) {
    out[m] = src[m] * (float complex)rot;
    rot *= step;
    if ((m & 511) == 511)
      rot /= cabs(rot);
  }
}

/* FFT of one OFDM symbol whose guard interval starts at sym_start.
   The FFT window starts cfg.backoff samples before the end of the guard
   interval; the fractional part of the position is compensated in the
   frequency domain. Optionally accumulates the guard-interval correlation
   for the fine frequency estimate. Fills d->spec with the raw spectrum. */
static void fft_symbol(struct rdemod_t *d, double sym_start, float complex *Y, double complex *cp_acc)
{
  const int off = T_G - d->cfg.backoff;
  double ws = sym_start + off;
  int64_t n0 = (int64_t)floor(ws);
  double frac = ws - (double)n0;

  get_span(d, n0 - off, T_S, d->tmp);
  memcpy(d->fin, d->tmp + off, T_U * sizeof(fftwf_complex));
  fftwf_execute(d->fwd);
  memcpy(d->spec, d->fout, T_U * sizeof(fftwf_complex));

  for (int c = 0; c < N_CAR; c++) {
    float complex v = d->spec[d->bin[c]];
    if (frac != 0.0) {
      float ph = (float)(2.0 * M_PI * d->kidx[c] * frac / T_U);
      v *= cosf(ph) + I * sinf(ph);
    }
    Y[c] = v;
  }

  if (cp_acc) {
    double complex acc = 0;
    for (int m = T_G / 4; m < T_G; m++)
      acc += d->tmp[m] * conjf(d->tmp[m + T_U]);
    *cp_acc += acc;
  }
}

/* Channel impulse response from the PRS. Returns the quality (peak / mean)
   and the position of the first significant path relative to the window
   start (signed, in samples). */
static float channel_impulse_response(struct rdemod_t *d, const float complex *Yprs, int *first_path)
{
  memset(d->fin, 0, T_U * sizeof(fftwf_complex));
  float complex *fin = (float complex *)d->fin;
  for (int c = 0; c < N_CAR; c++)
    fin[d->bin[c]] = Yprs[c] * conjf(d->prs[c]);
  fftwf_execute(d->inv);

  const float complex *h = (const float complex *)d->fout;
  double sum = 0;
  float peak = 0;
  int ppos = 0;
  for (int n = 0; n < T_U; n++) {
    d->cir[n] = cabsf(h[n]);
    sum += d->cir[n];
    if (d->cir[n] > peak) {
      peak = d->cir[n];
      ppos = n;
    }
  }
  float mean = (float)(sum / T_U);
  if (mean <= 0) {
    *first_path = 0;
    return 0;
  }

  /* earliest path within 450 samples before the peak that exceeds the
     threshold; keeps SFN pre-echoes inside the guard interval */
  float thr = fmaxf(5.0f * mean, 0.1f * peak);
  int first = ppos;
  for (int n = ppos - 450; n < ppos; n++) {
    if (d->cir[(n + T_U) % T_U] > thr) {
      first = n;
      break;
    }
  }
  if (first > T_U / 2)
    first -= T_U;
  if (first < -T_U / 2)
    first += T_U;
  *first_path = first;
  return peak / mean;
}

/* Integer carrier offset from the differential correlation of the received
   PRS spectrum with the known PRS (insensitive to timing errors). */
static int integer_freq_offset(struct rdemod_t *d, float *ratio)
{
  int range = (int)(d->cfg.freq_range / CAR_SPACING);
  double best = 0, total = 0;
  int best_s = 0, count = 0;

  for (int s = -range; s <= range; s++) {
    double complex acc = 0;
    for (int c = 0; c < N_CAR - 1; c++) {
      if (d->kidx[c + 1] - d->kidx[c] != 1)
        continue; /* skip the gap at DC */
      int k1 = d->kidx[c] + s, k2 = d->kidx[c + 1] + s;
      if (k1 <= -T_U / 2 || k2 >= T_U / 2)
        continue;
      float complex a = d->spec[(k1 + T_U) % T_U] * conjf(d->spec[(k2 + T_U) % T_U]);
      float complex ref = d->prs[c] * conjf(d->prs[c + 1]);
      acc += a * conjf(ref);
    }
    double m = cabs(acc);
    total += m;
    count++;
    if (m > best) {
      best = m;
      best_s = s;
    }
  }
  *ratio = (count > 0 && total > 0) ? (float)(best / (total / count)) : 0.0f;
  return best_s;
}

/* ------------------------------------------------------------------------- */
/* acquisition                                                                */

static int acquire(struct rdemod_t *d)
{
  const int64_t a0 = d->abs0 + d->len; /* start on fresh samples */
  const int64_t search = T_F + T_NULL;

  if (d->acq_failures > 0 && d->acq_failures % 10 == 0)
    d->freq = 0; /* start over if we keep failing */

  if (ensure(d, a0 + search + 12 * T_S + T_S) < 0)
    return -1;

  /* null symbol: minimum of the sliding energy over T_NULL samples */
  const float complex *x = d->buf + (a0 - d->abs0);
  double *cs = malloc((size_t)(search + 1) * sizeof(double));
  cs[0] = 0;
  for (int64_t n = 0; n < search; n++) {
    float re = crealf(x[n]), im = cimagf(x[n]);
    cs[n + 1] = cs[n] + re * re + im * im;
  }
  double emin = 1e300;
  int64_t nmin = 0;
  for (int64_t n = 0; n + T_NULL <= search; n += 4) {
    double e = cs[n + T_NULL] - cs[n];
    if (e < emin) {
      emin = e;
      nmin = n;
    }
  }
  double emean = cs[search] / (double)search * T_NULL;
  free(cs);

  if (emean <= 0 || emin > 0.5 * emean) {
    d->acq_failures++;
    discard(d, a0 + T_F);
    return 0;
  }

  double s0 = (double)(a0 + nmin + T_NULL); /* PRS start */

  /* fractional frequency offset from the guard interval correlation */
  for (int it = 0; it < 2; it++) {
    double complex acc = 0;
    for (int i = 0; i < 12; i++)
      fft_symbol(d, s0 + i * T_S, d->Y[0], &acc);
    d->freq += -carg(acc) * FS / (2.0 * M_PI * T_U);
  }

  /* integer carrier offset */
  float ratio;
  fft_symbol(d, s0, d->Y[0], NULL);
  int s = integer_freq_offset(d, &ratio);
  if (ratio < 3.0f) {
    d->acq_failures++;
    discard(d, a0 + T_F / 2);
    return 0;
  }
  d->freq += s * CAR_SPACING;

  /* timing from the channel impulse response */
  int first;
  fft_symbol(d, s0, d->Y[0], NULL);
  float q = channel_impulse_response(d, d->Y[0], &first);
  if (q < Q_ACQUIRE) {
    d->acq_failures++;
    discard(d, a0 + T_F / 2);
    return 0;
  }

  d->frame_start = s0 + (first - d->cfg.backoff);
  d->freq_gain = 0.5;
  d->lock_cnt = 1;
  d->sym_level = 0;
  d->acq_failures = 0;
  d->state = ST_TRACK;
  if (d->cfg.verbose)
    fprintf(stderr, "rdemod: acquired, freq offset %+.1f Hz (integer %+d kHz, ratio %.1f), CIR quality %.1f\n",
            d->freq, s, ratio, q);
  return 1;
}

/* ------------------------------------------------------------------------- */
/* tracking                                                                   */

static void soft_demap(struct rdemod_t *d, const float complex *cur, const float complex *prev, uint8_t *dst)
{
  float complex z[N_CAR];
  double sum = 0;
  for (int c = 0; c < N_CAR; c++) {
    z[c] = cur[c] * conjf(prev[c]);
    sum += fabsf(crealf(z[c])) + fabsf(cimagf(z[c]));
  }

  int erase = 0;
  if (d->sym_level <= 0)
    d->sym_level = sum;
  if (sum <= 0 || sum < 0.15 * d->sym_level)
    erase = 1; /* signal drop-out: better no information than wrong information */
  d->sym_level = 0.95 * d->sym_level + 0.05 * sum;

  if (erase) {
    memset(dst, 128, 2 * N_CAR);
    return;
  }

  float scale = (float)(d->cfg.soft_amp * 2.0 * N_CAR / sum);
  for (int c = 0; c < N_CAR; c++) {
    int kk = rev_freq_deint_tab[c];
    int vr = 128 - (int)lrintf(scale * crealf(z[c]));
    int vi = 128 - (int)lrintf(scale * cimagf(z[c]));
    dst[kk] = (uint8_t)(vr < 0 ? 0 : vr > 255 ? 255 : vr);
    dst[N_CAR + kk] = (uint8_t)(vi < 0 ? 0 : vi > 255 ? 255 : vi);
  }
}

static double mean_power(struct rdemod_t *d, int64_t n0, int n)
{
  const float complex *x = d->buf + (n0 - d->abs0);
  double p = 0;
  for (int i = 0; i < n; i++)
    p += crealf(x[i]) * crealf(x[i]) + cimagf(x[i]) * cimagf(x[i]);
  return p / n;
}

static int track(struct rdemod_t *d, struct demapped_transmission_frame_t *tf)
{
  const double fs = d->frame_start;
  d->last_frame_pos = fs;
  const double eps = d->drift / T_F;
  const double sym_len = T_S * (1.0 + eps);

  if (ensure(d, (int64_t)floor(fs + N_SYM * sym_len) + T_S + 8) < 0)
    return -1;
  if ((int64_t)floor(fs) < d->abs0) {
    /* should not happen; samples of this frame were already dropped */
    d->state = ST_ACQUIRE;
    return 0;
  }

  double complex cp_acc = 0;
  int first = 0;
  float q = 0;

  tf->has_fic = 1;
  for (int i = 0; i < N_SYM; i++) {
    float complex *cur = d->Y[i & 1];
    fft_symbol(d, fs + i * sym_len, cur, &cp_acc);
    if (i == 0) {
      q = channel_impulse_response(d, cur, &first);
      continue;
    }
    uint8_t *dst = (i <= 3) ? tf->fic_symbols_demapped[i - 1] : tf->msc_symbols_demapped[i - 4];
    soft_demap(d, cur, d->Y[(i - 1) & 1], dst);
  }
  memset(tf->msc_filter, 1, sizeof(tf->msc_filter));

  /* SNR estimate: null symbol vs. PRS power */
  if ((int64_t)floor(fs) - T_NULL + 200 >= d->abs0) {
    int64_t n0 = (int64_t)floor(fs);
    double pn = mean_power(d, n0 - T_NULL + 200, T_NULL - 400);
    double ps = mean_power(d, n0, T_S);
    d->snr_db = (pn > 0 && ps > pn) ? 10.0 * log10((ps - pn) / pn) : -99.0;
  }

  int e = first - d->cfg.backoff; /* timing error in samples */
  int good = (q >= Q_GOOD) && (abs(e) < T_G / 2);

  d->frames++;
  d->q_last = q;
  d->timing_last = e;

  double next = fs + T_F * (1.0 + eps);
  if (good) {
    d->good_frames++;
    /* frequency loop with decreasing gain */
    double df = -carg(cp_acc) * FS / (2.0 * M_PI * T_U);
    d->freq += d->freq_gain * df;
    d->freq_gain = fmax(0.1, d->freq_gain * 0.9);

    /* timing loop: proportional correction plus drift integrator */
    double alpha = (abs(e) > 10) ? 1.0 : 0.3;
    next += alpha * e;
    d->drift += 0.02 * e;
    if (d->drift > 40)
      d->drift = 40;
    if (d->drift < -40)
      d->drift = -40;

    d->lock_cnt = d->lock_cnt + 1 > LOCK_MAX ? LOCK_MAX : d->lock_cnt + 1;
  } else {
    d->lock_cnt -= LOCK_PENALTY;
    if (d->lock_cnt <= 0) {
      d->state = ST_ACQUIRE;
      d->resyncs++;
      if (d->cfg.verbose)
        fprintf(stderr, "rdemod: sync lost (CIR quality %.1f, timing error %d)\n", q, e);
    }
  }

  d->frame_start = next;
  discard(d, (int64_t)floor(next) - T_NULL - 64);

  if (d->cfg.verbose && d->frames % 20 == 0)
    fprintf(stderr, "rdemod: lock %3d  SNR %5.1f dB  CIR q %6.1f  freq %+8.1f Hz  clock %+6.1f ppm  timing %+4d  good %llu/%llu  resyncs %llu\n",
            d->lock_cnt, d->snr_db, q, d->freq, d->drift / T_F * 1e6, e,
            (unsigned long long)d->good_frames, (unsigned long long)d->frames,
            (unsigned long long)d->resyncs);
  return 1;
}

/* ------------------------------------------------------------------------- */
/* public API                                                                 */

void rdemod_default_cfg(struct rdemod_cfg_t *cfg)
{
  cfg->soft_amp = 40.0f;
  cfg->backoff = 24;
  cfg->freq_range = 35000.0f;
  cfg->verbose = 0;
}

struct rdemod_t *rdemod_create(const struct rdemod_cfg_t *cfg, rdemod_read_fn read, void *read_ctx)
{
  struct rdemod_t *d = calloc(1, sizeof(*d));
  if (!d)
    return NULL;
  d->cfg = *cfg;
  if (d->cfg.backoff < 0)
    d->cfg.backoff = 0;
  if (d->cfg.backoff > T_G / 2)
    d->cfg.backoff = T_G / 2;
  d->read = read;
  d->read_ctx = read_ctx;
  d->buf = malloc(BUF_CAP * sizeof(float complex));
  d->fin = fftwf_malloc(T_U * sizeof(fftwf_complex));
  d->fout = fftwf_malloc(T_U * sizeof(fftwf_complex));
  if (!d->buf || !d->fin || !d->fout) {
    rdemod_destroy(d);
    return NULL;
  }
  d->fwd = fftwf_plan_dft_1d(T_U, d->fin, d->fout, FFTW_FORWARD, FFTW_MEASURE);
  d->inv = fftwf_plan_dft_1d(T_U, d->fin, d->fout, FFTW_BACKWARD, FFTW_MEASURE);

  int c = 0;
  for (int k = -N_CAR / 2; k <= N_CAR / 2; k++) {
    if (k == 0)
      continue;
    d->kidx[c] = k;
    d->bin[c] = (k + T_U) % T_U;
    d->prs[c] = (float)prs_static[c][0] + I * (float)prs_static[c][1];
    c++;
  }
  d->state = ST_ACQUIRE;
  return d;
}

void rdemod_destroy(struct rdemod_t *d)
{
  if (!d)
    return;
  if (d->fwd)
    fftwf_destroy_plan(d->fwd);
  if (d->inv)
    fftwf_destroy_plan(d->inv);
  fftwf_free(d->fin);
  fftwf_free(d->fout);
  free(d->buf);
  free(d);
}

void rdemod_resync(struct rdemod_t *d)
{
  d->state = ST_ACQUIRE;
  d->resyncs++;
  discard(d, d->abs0 + d->len);
}

int rdemod_next_frame(struct rdemod_t *d, struct demapped_transmission_frame_t *tf)
{
  if (d->state == ST_ACQUIRE) {
    int r = acquire(d);
    if (r <= 0)
      return r;
  }
  return track(d, tf);
}

double rdemod_frame_position(const struct rdemod_t *d)
{
  return d->last_frame_pos;
}

unsigned long rdemod_resyncs(const struct rdemod_t *d)
{
  return (unsigned long)d->resyncs;
}

double rdemod_freq_offset(const struct rdemod_t *d)
{
  return d->freq;
}
