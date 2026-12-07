/*
This file is part of rtl-dab
trl-dab is free software: you can redistribute it and/or modify
it under the terms of the GNU General Public License as published by
the Free Software Foundation, either version 3 of the License, or
(at your option) any later version.

Foobar is distributed in the hope that it will be useful,
but WITHOUT ANY WARRANTY; without even the implied warranty of
MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
GNU General Public License for more details.

You should have received a copy of the GNU General Public License
along with rtl-dab.  If not, see <http://www.gnu.org/licenses/>.


david may 2012
david.may.muc@googlemail.com

*/


#define _GNU_SOURCE

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include <pthread.h>
#include <signal.h>
#include <rtl-sdr.h>
#include <unistd.h>
#include "dab.h"
#include "input_sdr.h"
#include "input_wf.h"
#include "iq_ring.h"
#include "rdemod.h"

/* Wavefinder state */
static struct wavefinder_t  wf;

/* RTL-SDR device state */
static struct sdr_state_t sdr;
static rtlsdr_dev_t *dev = NULL;

volatile int do_exit = 0;

static pthread_t demod_thread;

#define AUTO_GAIN -100
#define DEFAULT_ASYNC_BUF_NUMBER 32
#define SAMPLE_RATE 2048000
#define RING_SIZE (16 * 1024 * 1024)  /* ~4 s of IQ data */

/* options */
static int opt_old_demod = 0;
static int opt_no_output = 0;
static struct rdemod_cfg_t rdemod_cfg;

/* sample source */
typedef size_t (*src_read_fn)(void *ctx, uint8_t *dst, size_t len);
static src_read_fn src_read;
static void *src_ctx;
static struct iq_ring_t ring;

static unsigned long eti_frames = 0;

static void sighandler(int signum)
{
  fprintf(stderr, "Signal caught, exiting!\n");
  (void)signum;
  do_exit = 1;
  /* The ring is closed by the main thread once rtlsdr_read_async() has
     returned; taking its mutex here could deadlock with the USB callback. */
  if (dev)
    rtlsdr_cancel_async(dev);
}

/* --------------------------------------------------------------------- */
/* sample sources                                                          */

static size_t ring_read(void *ctx, uint8_t *dst, size_t len)
{
  (void)ctx;
  return iq_ring_read(&ring, dst, len);
}

struct file_src_t {
  FILE *f;
  uint8_t pre[4096];
  size_t pre_len, pre_pos;
};

static size_t file_read(void *ctx, uint8_t *dst, size_t len)
{
  struct file_src_t *fs = ctx;
  size_t done = 0;
  if (do_exit)
    return 0;
  while (fs->pre_pos < fs->pre_len && done < len)
    dst[done++] = fs->pre[fs->pre_pos++];
  while (done < len) {
    size_t n = fread(dst + done, 1, len - done, fs->f);
    if (n == 0)
      break;
    done += n;
  }
  return done;
}

/* Open a raw uint8 IQ file. AbracaDABra .uff files (XML header) are
   recognised and the header is skipped. */
static int open_file_src(struct file_src_t *fs, const char *name)
{
  memset(fs, 0, sizeof(*fs));
  fs->f = strcmp(name, "-") ? fopen(name, "rb") : stdin;
  if (!fs->f) {
    perror(name);
    return -1;
  }
  fs->pre_len = fread(fs->pre, 1, sizeof(fs->pre), fs->f);
  if (fs->pre_len >= 5 && memcmp(fs->pre, "<?xml", 5) == 0) {
    size_t offset = 0;
    char *p = memmem(fs->pre, fs->pre_len, "Datablock Offset=\"", 18);
    if (p)
      offset = strtoul(p + 18, NULL, 10);
    if (offset == 0 || offset > fs->pre_len) {
      fprintf(stderr, "Unsupported file header in %s\n", name);
      return -1;
    }
    fs->pre_pos = offset;
    fprintf(stderr, "Skipping %zu byte XML header of %s\n", offset, name);
  }
  return 0;
}

static void rtlsdr_callback(uint8_t *buf, uint32_t len, void *ctx)
{
  (void)ctx;
  if (do_exit)
    return;
  iq_ring_write(&ring, buf, len);
}

static void eti_callback(uint8_t* eti)
{
  eti_frames++;
  if (!opt_no_output) {
    if (write(1, eti, 6144) != 6144)
      do_exit = 1;
  }
}

/* --------------------------------------------------------------------- */
/* new demodulator                                                         */

static void *rdemod_thread_fn(void *arg)
{
  struct dab_state_t *dab = arg;
  struct rdemod_t *rd = rdemod_create(&rdemod_cfg, src_read, src_ctx);
  uint64_t overflows = 0;
  unsigned long resyncs = 0;
  double last_pos = -1;

  if (!rd) {
    fprintf(stderr, "Failed to create demodulator\n");
    do_exit = 1;
    return NULL;
  }
  while (!do_exit) {
    uint64_t o = iq_ring_overflows(&ring);
    if (o != overflows) {
      fprintf(stderr, "Input overflow (demodulator too slow), resynchronising\n");
      overflows = o;
      rdemod_resync(rd);
    }
    int r = rdemod_next_frame(rd, &dab->tfs[dab->tfidx]);
    if (r < 0)
      break;
    if (r == 1) {
      /* transmission frames skipped while resynchronising: keep the ETI
         stream continuous in time (DABlin paces by its own clock and would
         otherwise play a burst of audio after the gap) */
      double pos = rdemod_frame_position(rd);
      if (last_pos >= 0) {
        long skipped = lround((pos - last_pos) / 196608.0) - 1;
        if (skipped > 0 && skipped < 1000)
          dab_fill_gap(dab, (int)skipped);
      }
      last_pos = pos;
    }
    if (rdemod_resyncs(rd) != resyncs) {
      /* the sample timing jumped: the CIF history is useless now */
      resyncs = rdemod_resyncs(rd);
      dab_reset_sync(dab);
      if (r == 1) {
        dab_fill_gap(dab, 1); /* this frame is dropped, its time slot is not */
        continue;
      }
    }
    if (r == 1)
      dab_process_frame(dab);
  }
  rdemod_destroy(rd);
  do_exit = 1;
  if (dev)
    rtlsdr_cancel_async(dev);
  return NULL;
}

/* --------------------------------------------------------------------- */
/* original demodulator (kept for comparison, option -o)                   */

/* Frequency correction of the original code: it re-tunes the receiver.
   Returns 1 if sdr->frequency was changed. */
static int old_freq_control(struct sdr_state_t *s)
{
  int prev = s->frequency;
  if (abs(s->coarse_freq_shift) > 1) {
    if (s->coarse_freq_shift < 0)
      s->frequency = s->frequency - 1000;
    else
      s->frequency = s->frequency + 1000;
  }
  if (abs(s->coarse_freq_shift) == 1) {
    if (s->coarse_freq_shift < 0)
      s->frequency = s->frequency - rand() % 1000;
    else
      s->frequency = s->frequency + rand() % 1000;
  }
  if (abs(s->coarse_freq_shift) < 1 && (fabs(s->fine_freq_shift) > 50)) {
    s->frequency = s->frequency + (s->fine_freq_shift / 3);
  }
  return s->frequency != (uint32_t)prev;
}

static void *old_demod_thread_fn(void *arg)
{
  struct dab_state_t *dab = arg;
  struct sdr_state_t *s = dab->device_state;
  const uint32_t f0 = s->frequency;
  double phase = 0;

  while (!do_exit) {
    size_t n = src_read(src_ctx, s->input_buffer, DEFAULT_BUF_LENGTH);
    if (n < DEFAULT_BUF_LENGTH)
      break;
    s->input_buffer_len = n;

    if (!dev && s->frequency != f0) {
      /* file input: emulate the re-tuning by a frequency shift */
      double df = (double)s->frequency - (double)f0;
      double step = -2.0 * M_PI * df / SAMPLE_RATE;
      for (size_t i = 0; i < n; i += 2) {
        double re = s->input_buffer[i] - 127.5, im = s->input_buffer[i + 1] - 127.5;
        double c = cos(phase), si = sin(phase);
        double r2 = re * c - im * si + 127.5, i2 = re * si + im * c + 127.5;
        s->input_buffer[i] = (uint8_t)(r2 < 0 ? 0 : r2 > 255 ? 255 : lrint(r2));
        s->input_buffer[i + 1] = (uint8_t)(i2 < 0 ? 0 : i2 > 255 ? 255 : lrint(i2));
        phase = fmod(phase + step, 2.0 * M_PI);
      }
    }

    int ok = sdr_demod(&dab->tfs[dab->tfidx], s);
    if (ok)
      dab_process_frame(dab);

    if (old_freq_control(s) && dev)
      rtlsdr_set_center_freq(dev, s->frequency);
  }
  do_exit = 1;
  if (dev)
    rtlsdr_cancel_async(dev);
  return NULL;
}

/* --------------------------------------------------------------------- */

static void install_signal_handlers(void)
{
  struct sigaction sigact;
  sigact.sa_handler = sighandler;
  sigemptyset(&sigact.sa_mask);
  sigact.sa_flags = 0;
  sigaction(SIGINT, &sigact, NULL);
  sigaction(SIGTERM, &sigact, NULL);
  sigaction(SIGQUIT, &sigact, NULL);
  sigaction(SIGPIPE, &sigact, NULL);
}

static void start_demod(struct dab_state_t *dab)
{
  if (opt_old_demod) {
    fprintf(stderr, "Using original demodulator\n");
    sdr_init(&sdr);
    pthread_create(&demod_thread, NULL, old_demod_thread_fn, (void *)dab);
  } else {
    pthread_create(&demod_thread, NULL, rdemod_thread_fn, (void *)dab);
  }
}

static int do_file_decode(struct dab_state_t* dab, const char *name, int frequency)
{
  static struct file_src_t fs;
  if (open_file_src(&fs, name) < 0)
    return 1;
  src_read = file_read;
  src_ctx = &fs;
  memset(&sdr, 0, sizeof(struct sdr_state_t));
  sdr.frequency = frequency;
  install_signal_handlers();
  start_demod(dab);
  pthread_join(demod_thread, NULL);
  return 0;
}

static int do_sdr_decode(struct dab_state_t* dab, int frequency, int gain)
{
  uint32_t dev_index = 0;
  int32_t device_count;
  int i,r;
  char vendor[256], product[256], serial[256];

  memset(&sdr,0,sizeof(struct sdr_state_t));
  sdr.frequency = frequency;

  /*---------------------------------------------------
    Looking for device and open connection
    ----------------------------------------------------*/
  device_count = rtlsdr_get_device_count();
  if (!device_count) {
    fprintf(stderr, "No supported devices found.\n");
    exit(1);
  }

  fprintf(stderr, "Found %d device(s):\n", device_count);
  for (i = 0; i < device_count; i++) {
    rtlsdr_get_device_usb_strings(i, vendor, product, serial);
    fprintf(stderr, "  %d:  %s, %s, SN: %s\n", i, vendor, product, serial);
  }
  fprintf(stderr, "\n");

  fprintf(stderr, "Using device %d: %s\n",dev_index, rtlsdr_get_device_name(dev_index));

  r = rtlsdr_open(&dev, dev_index);
  if (r < 0) {
    fprintf(stderr, "Failed to open rtlsdr device #%d.\n", dev_index);
    exit(1);
  }

  int gains[100];
  int count = rtlsdr_get_tuner_gains(dev, gains);
  fprintf(stderr, "Supported gain values (%d): ", count);
  for (i = 0; i < count; i++)
    fprintf(stderr, "%.1f ", gains[i] / 10.0);
  fprintf(stderr, "\n");

  /* Set the sample rate */
  r = rtlsdr_set_sample_rate(dev, SAMPLE_RATE);
  if (r < 0)
    fprintf(stderr, "WARNING: Failed to set sample rate.\n");

  /* Set the frequency. The new demodulator corrects frequency offsets in
     software and never re-tunes the receiver. */
  r = rtlsdr_set_center_freq(dev, sdr.frequency);
  if (r < 0)
    fprintf(stderr, "WARNING: Failed to set center freq.\n");
  else
    fprintf(stderr, "Tuned to %u Hz.\n", sdr.frequency);

  /* Setting gain */
  if (gain == AUTO_GAIN) {
    r = rtlsdr_set_tuner_gain_mode(dev, 0);
  } else {
    r = rtlsdr_set_tuner_gain_mode(dev, 1);
    r = rtlsdr_set_tuner_gain(dev, gain);
  }
  if (r != 0) {
    fprintf(stderr, "WARNING: Failed to set tuner gain.\n");
  } else if (gain == AUTO_GAIN) {
    fprintf(stderr, "Tuner gain set to automatic.\n");
  } else {
    fprintf(stderr, "Tuner gain set to %0.2f dB.\n", gain/10.0);
  }

  /* Reset endpoint (mandatory) */
  r = rtlsdr_reset_buffer(dev);

  install_signal_handlers();

  fprintf(stderr,"Waiting for sync...\n");

  src_read = ring_read;
  src_ctx = NULL;
  start_demod(dab);
  r = rtlsdr_read_async(dev, rtlsdr_callback, NULL,
                        DEFAULT_ASYNC_BUF_NUMBER, DEFAULT_BUF_LENGTH);

  if (do_exit) {
    fprintf(stderr, "\nUser cancel, exiting...\n");}
  else {
    fprintf(stderr, "\nLibrary error %d, exiting...\n", r);}
  do_exit = 1;
  iq_ring_set_eof(&ring);
  pthread_join(demod_thread, NULL);
  rtlsdr_close(dev);
  return 1;
}

static int do_wf_decode(struct dab_state_t* dab, int frequency)
{
  struct wavefinder_t *wf = dab->device_state;
  int displayed_lock = 0;

  wf_init(wf);
  wf_tune(wf, (frequency+500)/1000);  /* Round frequency to the nearest KHz */

  fprintf(stderr,"Waiting for sync...");

  /* Read (and discard) the first frame - we know it is missing the FIC symbols */
  wf_read_frame(wf,&dab->tfs[0]);
  if ((wf->sync_locked) && (!displayed_lock)) {
    fprintf(stderr,"LOCKED\n");
    displayed_lock = 1;
  }

  while (1) {
    wf_read_frame(wf,&dab->tfs[dab->tfidx]);
    dab_process_frame(dab);
  }
}


static void usage(void)
{
  fprintf(stderr,
    "Usage: dab2eti [options] frequency [gain]\n"
    "       dab2eti [options] -f file [frequency]\n"
    "\n"
    "  frequency   centre frequency in Hz, e.g. 178352000 for 5C\n"
    "  gain        tuner gain in tenths of dB (default: automatic)\n"
    "\n"
    "Options:\n"
    "  -f FILE     read raw uint8 I/Q at 2.048 MS/s from FILE ('-' = stdin)\n"
    "              instead of an RTL-SDR (AbracaDABra .uff headers are skipped)\n"
    "  -o          use the original rtl-dab demodulator (for comparison)\n"
    "  -v          print demodulator status to stderr\n"
    "  -n          do not write ETI to stdout (statistics only)\n"
    "  -a AMP      soft-bit amplitude, default %.0f\n"
    "  -b N        FFT window advance into the guard interval, default %d samples\n",
    rdemod_cfg.soft_amp, rdemod_cfg.backoff);
}

static void print_stats(struct dab_state_t *dab)
{
  fprintf(stderr, "dab2eti statistics: %lu frames, FIBs ok %lu/%lu (%.2f%%), FIC lock losses %lu, ETI frames %lu\n",
          dab->stat_frames, dab->stat_fibs_ok, dab->stat_fibs,
          dab->stat_fibs ? 100.0 * dab->stat_fibs_ok / dab->stat_fibs : 0.0,
          dab->stat_lock_losses, eti_frames);
}

int main(int argc, char* argv[])
{
  int frequency = 0;
  int gain = AUTO_GAIN;
  const char *file = NULL;
  struct dab_state_t* dab;
  int c;

  rdemod_default_cfg(&rdemod_cfg);

  while ((c = getopt(argc, argv, "+f:ovna:b:h")) != -1) {
    switch (c) {
    case 'f': file = optarg; break;
    case 'o': opt_old_demod = 1; break;
    case 'v': rdemod_cfg.verbose = 1; break;
    case 'n': opt_no_output = 1; break;
    case 'a': rdemod_cfg.soft_amp = atof(optarg); break;
    case 'b': rdemod_cfg.backoff = atoi(optarg); break;
    default: usage(); return 1;
    }
  }

  int npos = argc - optind;
  if ((!file && (npos < 1 || npos > 2)) || (file && npos > 1)) {
    usage();
    return 1;
  }
  if (npos >= 1) frequency = atoi(argv[optind]);
  if (npos >= 2) gain = atoi(argv[optind + 1]);

  if (iq_ring_init(&ring, RING_SIZE) < 0) {
    fprintf(stderr, "Out of memory\n");
    return 1;
  }

  if (file) {
    init_dab_state(&dab,&sdr,eti_callback);
    dab->device_type = DAB_DEVICE_RTLSDR;
    int r = do_file_decode(dab, file, frequency);
    print_stats(dab);
    return r;
  }

  if (wf_open(&wf,"/dev/wavefinder0") >= 0) {
    init_dab_state(&dab,&wf,eti_callback);
    dab->device_type = DAB_DEVICE_WAVEFINDER;
    do_wf_decode(dab,frequency);
  } else {
    init_dab_state(&dab,&sdr,eti_callback);
    dab->device_type = DAB_DEVICE_RTLSDR;
    do_sdr_decode(dab,frequency,gain);
    print_stats(dab);
  }
  return 0;
}
