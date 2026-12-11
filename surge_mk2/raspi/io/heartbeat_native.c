/*
 * E-Stop ハートビート（GPIO6、100Hz の矩形波）を GIL に縛られない C のスレッドで出す。
 * Python 側は `raspi/io/heartbeat_native.py`（初回の import でその機械がビルドし、ctypes で呼ぶ）。
 *
 * なぜ C か: Python のスレッドは GIL を取らないと 1 行も進めない。io_node のメインスレッドが
 * GC や大きな JSON 化などで GIL を握ると、その間トグルが止まる。Pi 5 の実測で、メインスレッドの
 * 176ms の GC がそのまま 176ms のエッジ間隔になり、SCHED_FIFO にしても変わらなかった
 * （2026-12-11）。STM32 は 50ms でラッチするので、止まっている車が E-Stop に入った。
 *
 * 安全の意味は Python 版（`raspi/io/gpio.py` の `Heartbeat`）と同じ:
 *   - メインループが `hb_kick` を `kick_timeout_ns` 呼ばなければ、意図的に波形を止める
 *   - プロセスが死ねばスレッドも死に、エッジが消える（ハードウェア PWM は使わない）
 *
 * GPIO は Linux の GPIO 文字デバイス（uAPI v2）で直接書く。gpiozero / lgpio とは別に
 * その 1 本だけを取るので、Python 側で同じピンを開かないこと。
 * Linux 以外（Mac のテスト）では GPIO を開けず、`gpio_fd = -1` のまま内部の電位だけを切り替える。
 */
#define _GNU_SOURCE
#include <errno.h>
#include <fcntl.h>
#include <pthread.h>
#include <sched.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <unistd.h>
#ifdef __linux__
#include <linux/gpio.h>
#include <sys/ioctl.h>
#endif

#define NS 1000000000LL

typedef struct {
  /* 設定（start の前に決める） */
  int64_t half_ns;          /* トグル間隔 */
  int64_t kick_timeout_ns;  /* <=0 なら kick を要求しない */
  int rt_priority;          /* <=0 なら SCHED_FIFO を試さない */
  int64_t warn_ns, estop_ns;
  int gpio_fd;              /* uAPI v2 のライン。-1 = GPIO なし（テスト） */

  /* スレッドと Python の両方が触る値（__atomic で読み書きする） */
  int running, stalled, thread_done, rt_ready, rt_result, rt_errno, level;
  int64_t last_kick_ns;
  int64_t edges, skipped, stalls, max_late_ns, max_gap_ns, gaps_warn, gaps_estop;
  int64_t write_errors, write_err_streak;
  int64_t late_hist[6]; /* <1, <2, <5, <10, <50, >=50 ms */

  pthread_t thread;
  int thread_started;
} hb_t;

#define LD(x) __atomic_load_n(&(x), __ATOMIC_ACQUIRE)
#define ST(x, v) __atomic_store_n(&(x), (v), __ATOMIC_RELEASE)
#define ADD(x, v) __atomic_add_fetch(&(x), (v), __ATOMIC_RELAXED)

static int64_t now_ns(void) {
  struct timespec ts;
  clock_gettime(CLOCK_MONOTONIC, &ts);
  return (int64_t)ts.tv_sec * NS + ts.tv_nsec;
}

static void sleep_until(int64_t t) {
#ifdef __linux__
  struct timespec ts = {(time_t)(t / NS), (long)(t % NS)};
  while (clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &ts, NULL) == EINTR) {
  }
#else
  int64_t d = t - now_ns();
  if (d > 0) {
    struct timespec ts = {(time_t)(d / NS), (long)(d % NS)};
    nanosleep(&ts, NULL);
  }
#endif
}

static void store_max(int64_t *p, int64_t v) {
  int64_t cur = LD(*p);
  while (v > cur && !__atomic_compare_exchange_n(p, &cur, v, 0, __ATOMIC_RELAXED, __ATOMIC_RELAXED)) {
  }
}

static int write_level(hb_t *h, int level) {
#ifdef __linux__
  if (h->gpio_fd >= 0) {
    struct gpio_v2_line_values v;
    memset(&v, 0, sizeof v);
    v.mask = 1;
    v.bits = level ? 1 : 0;
    return ioctl(h->gpio_fd, GPIO_V2_LINE_SET_VALUES_IOCTL, &v) == 0 ? 0 : -1;
  }
#endif
  (void)h;
  (void)level;
  return 0;
}

static void observe_late(hb_t *h, int64_t late) {
  store_max(&h->max_late_ns, late);
  double ms = (double)late / 1e6;
  int b = ms < 1 ? 0 : ms < 2 ? 1 : ms < 5 ? 2 : ms < 10 ? 3 : ms < 50 ? 4 : 5;
  ADD(h->late_hist[b], 1);
}

static void *loop(void *arg) {
  hb_t *h = (hb_t *)arg;
  if (h->rt_priority > 0) {
    struct sched_param sp;
    memset(&sp, 0, sizeof sp);
    sp.sched_priority = h->rt_priority;
    int r = pthread_setschedparam(pthread_self(), SCHED_FIFO, &sp);
    ST(h->rt_errno, r);
    ST(h->rt_result, r == 0 ? 1 : 0);
  }
  ST(h->rt_ready, 1);

  int64_t next = now_ns() + h->half_ns;
  int64_t last_edge = -1;
  while (LD(h->running)) {
    sleep_until(next);
    if (!LD(h->running)) break;
    int64_t now = now_ns();
    int64_t late = now - next;
    if (late > 0) observe_late(h, late);
    /* 大きく遅れたら取り戻そうとせず基準を今に置き直す（Python 版と同じ） */
    next = late > 4 * h->half_ns ? now + h->half_ns : next + h->half_ns;

    if (h->kick_timeout_ns > 0 && now - LD(h->last_kick_ns) > h->kick_timeout_ns) {
      /* メインループが固まっている。意図的に波形を止める */
      if (!LD(h->stalled)) {
        ST(h->stalled, 1);
        ADD(h->stalls, 1);
      }
      ADD(h->skipped, 1);
      continue;
    }
    ST(h->stalled, 0);
    int level = !LD(h->level);
    if (write_level(h, level) != 0) {
      ADD(h->write_errors, 1);
      ADD(h->write_err_streak, 1);
      continue; /* エッジは出ていない。間隔は次に書けたときに数える */
    }
    ST(h->write_err_streak, 0);
    ST(h->level, level);
    ADD(h->edges, 1);
    int64_t t = now_ns(); /* 書いた直後の時刻で間隔を測る */
    if (last_edge >= 0) {
      int64_t gap = t - last_edge;
      store_max(&h->max_gap_ns, gap);
      if (gap >= h->warn_ns) {
        ADD(h->gaps_warn, 1);
        if (gap >= h->estop_ns) ADD(h->gaps_estop, 1);
      }
    }
    last_edge = t;
  }
  ST(h->thread_done, 1);
  return NULL;
}

hb_t *hb_new(int64_t half_ns, int64_t kick_timeout_ns, int rt_priority, int64_t warn_ns, int64_t estop_ns) {
  hb_t *h = (hb_t *)calloc(1, sizeof(hb_t));
  if (!h) return NULL;
  h->half_ns = half_ns;
  h->kick_timeout_ns = kick_timeout_ns;
  h->rt_priority = rt_priority;
  h->warn_ns = warn_ns;
  h->estop_ns = estop_ns;
  h->gpio_fd = -1;
  h->rt_result = -1;
  return h;
}

/* `gpio` 番のラインを出力（Low）として取る。40 ピンの GPIO のチップ（ラベル `pinctrl-rp1`＝Pi 5、
 * `pinctrl-bcm*`＝Pi 3/4）を探す。成功 0、失敗は -errno。Linux 以外は -ENOSYS */
int hb_open_line(hb_t *h, int gpio) {
#ifdef __linux__
  int err = -ENODEV;
  for (int i = 0; i < 64; i++) {
    char path[32];
    snprintf(path, sizeof path, "/dev/gpiochip%d", i);
    int cfd = open(path, O_RDWR | O_CLOEXEC);
    if (cfd < 0) {
      if (errno == EACCES) err = -EACCES;
      continue;
    }
    struct gpiochip_info info;
    memset(&info, 0, sizeof info);
    if (ioctl(cfd, GPIO_GET_CHIPINFO_IOCTL, &info) != 0 || strncmp(info.label, "pinctrl-", 8) != 0 ||
        (unsigned)gpio >= info.lines) {
      close(cfd);
      continue;
    }
    struct gpio_v2_line_request req;
    memset(&req, 0, sizeof req);
    req.offsets[0] = (unsigned)gpio;
    req.num_lines = 1;
    strncpy(req.consumer, "surge-heartbeat", sizeof req.consumer - 1);
    req.config.flags = GPIO_V2_LINE_FLAG_OUTPUT;
    req.config.num_attrs = 1;
    req.config.attrs[0].attr.id = GPIO_V2_LINE_ATTR_ID_OUTPUT_VALUES;
    req.config.attrs[0].attr.values = 0;
    req.config.attrs[0].mask = 1;
    int r = ioctl(cfd, GPIO_V2_GET_LINE_IOCTL, &req);
    int e = errno;
    close(cfd);
    if (r != 0) return -e;
    h->gpio_fd = req.fd;
    return 0;
  }
  return err;
#else
  (void)h;
  (void)gpio;
  return -ENOSYS;
#endif
}

int hb_start(hb_t *h) {
  if (h->thread_started) return 0;
  ST(h->last_kick_ns, now_ns());
  ST(h->running, 1);
  ST(h->stalled, 0);
  ST(h->thread_done, 0);
  ST(h->rt_ready, 0);
  int r = pthread_create(&h->thread, NULL, loop, h);
  if (r != 0) {
    ST(h->running, 0);
    return -r;
  }
  h->thread_started = 1;
  return 0;
}

void hb_kick(hb_t *h) { ST(h->last_kick_ns, now_ns()); }

/* 波形を止める（これは E-Stop を発動させる操作）。ラインは Low にして手放す */
void hb_stop(hb_t *h) {
  ST(h->running, 0);
  if (h->thread_started) {
    pthread_join(h->thread, NULL);
    h->thread_started = 0;
  }
  if (h->gpio_fd >= 0) {
    write_level(h, 0);
    close(h->gpio_fd);
    h->gpio_fd = -1;
  }
}

void hb_free(hb_t *h) {
  if (!h) return;
  hb_stop(h);
  free(h);
}

/* 統計と状態を `out[HB_NSTAT]` に写す（順番は heartbeat_native.py の _FIELDS） */
#define HB_NSTAT 22
int hb_nstat(void) { return HB_NSTAT; }

void hb_get_stats(hb_t *h, int64_t *out) {
  int64_t v[HB_NSTAT] = {
      LD(h->edges), LD(h->skipped), LD(h->stalls), LD(h->max_late_ns), LD(h->max_gap_ns),
      LD(h->gaps_warn), LD(h->gaps_estop), LD(h->write_errors), LD(h->write_err_streak),
      LD(h->late_hist[0]), LD(h->late_hist[1]), LD(h->late_hist[2]), LD(h->late_hist[3]),
      LD(h->late_hist[4]), LD(h->late_hist[5]),
      LD(h->running), LD(h->stalled), LD(h->thread_done), LD(h->rt_ready), LD(h->rt_result),
      LD(h->rt_errno), LD(h->level)};
  memcpy(out, v, sizeof v);
}
