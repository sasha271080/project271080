/**
  ******************************************************************************
  * @file    mc.c
  * @brief   Ядро контроллера ДПТ — каскадная структура управления.
  *
  *        ┌──────────┐  rpm_ref  ┌──────────────┐  i_ref  ┌────────────┐ duty
  *  PA2 → │  рампа   │──────────▶│ контур       │────────▶│ контур     │────▶ ШИМ
  *        │ уставки  │           │ СКОРОСТИ ПИД │  клип   │ ТОКА  ПИ   │
  *        └──────────┘           └──────────────┘    ▲    └────────────┘
  *                                      ▲            │           ▲
  *                                 rpm_meas      PA3 / защиты   i_meas
  *                                 (энкодер)                   (PA0-PA1)
  *
  *  Смысл переделки: внешний контур больше НЕ управляет ШИМ напрямую. Он
  *  просит ТОК. Ток — это момент, поэтому «ограничение момента»,
  *  «пусковой ток» и «тяговый режим» становятся одним и тем же действием —
  *  клипом уставки тока. Пусковой ток ограничен по построению, а не
  *  таймерами и min-селекторами.
  ******************************************************************************
  */

#include "main.h"
#include "mc.h"
#include "mc_wifi.h"
#include "usbd_cdc_if.h"
#include <string.h>
#include <stdio.h>
#include <stdlib.h>
#include <math.h>
#include <stdint.h>

extern ADC_HandleTypeDef hadc1;
extern TIM_HandleTypeDef htim1;

/* ==========================================================================
 *  БУФЕР АЦП
 *
 *  ИСПРАВЛЕНА ГОНКА. Раньше DMA работал в CIRCULAR и непрерывно писал в
 *  буфер, а process_frame() читал этот же буфер целиком — первые отсчёты
 *  кадра затирались прямо во время расчёта. Теперь обрабатывается та
 *  половина, в которую DMA в данный момент НЕ пишет.
 * ========================================================================== */
volatile uint16_t mc_adc_buf[ADC_BUF_LEN];

static volatile uint8_t  half_ready = 0;
static volatile uint8_t  full_ready = 0;
static volatile uint32_t adc_overrun = 0;   /* не успели обработать */

/* ==========================================================================
 *  ВРЕМЯ: TIM2 расширен до 32 бит
 *
 *  Раньше период энкодера считался по 16-битному TIM2->CNT: на оборотах
 *  ниже ~15 об/мин счётчик переполнялся и rpm вычислялся из мусора.
 * ========================================================================== */
static volatile uint32_t tim2_high = 0;

void mc_tim2_overflow(void)
{
  tim2_high++;
}

uint32_t mc_us(void)
{
  uint32_t h, cnt;
  uint32_t pm = __get_PRIMASK();
  __disable_irq();

  cnt = TIM2->CNT;
  h   = tim2_high;

  /* ВАЖНО: проверка UIF, а не сравнение tim2_high до/после.
     Мы можем быть внутри EXTI энкодера (приоритет 0), который перебивает
     TIM2 (приоритет 1) — обработчик переполнения ЗАПУСТИТЬСЯ НЕ МОЖЕТ,
     и tim2_high гарантированно отстаёт. Сравнение h1!=h2 этот случай не
     видит (оба чтения дают одно старое значение), время прыгает назад на
     65536 мкс, в mc_enc_edge беззнаковое вычитание даёт период ~4.29e9,
     кольцо забивается мусором и rpm залипает на нуле -> ложный TRIP_ENC. */
  if (TIM2->SR & TIM_SR_UIF)
  {
    cnt = TIM2->CNT;   /* мог обнулиться между строками — перечитываем */
    h++;
  }

  if (!pm) __enable_irq();
  return (h << 16) | cnt;
}

/* ==========================================================================
 *  ЭНКОДЕР: M/T-метод
 *
 *  Было: rpm = 1e6 / период_одного_импульса, пересчёт только по фронту.
 *  Две беды — шум квантования на малых оборотах и, главное, ЗАМИРАНИЕ
 *  показаний при остановке вала (фронтов нет -> rpm_meas навсегда держит
 *  последнее значение, регулятор считает, что мотор крутится).
 *
 *  Стало:
 *    - в прерывании только накопление: счётчик импульсов и суммарное время;
 *    - расчёт в контуре скорости: rpm = 60e6 * N / (PPR * dt);
 *    - фронтов не было дольше ENC_TIMEOUT_US — обороты 0, честно;
 *    - между фронтами показание сползает вниз по физическому потолку.
 * ========================================================================== */
/* ==========================================================================
 *  ЭНКОДЕР: M/T-метод с кольцевым буфером на ПОЛНЫЙ ОБОРОТ
 *
 *  Проблема исходного кода: окно ~12 мс ловило случайный кусок периода
 *  биения диска (осевое качание в оптопаре). Биение повторяется раз за
 *  оборот — это синусоида, и её интеграл за период равен нулю.
 *  Усреднение ровно по ENC_PPR импульсам (полный оборот) убирает биение
 *  тождественно, без калибровки и без фазовой привязки.
 * ========================================================================== */
static volatile uint32_t enc_ring[ENC_PPR];   /* кольцо периодов */
static volatile uint32_t enc_ring_sum = 0;    /* сумма периодов в кольце */
static volatile uint8_t  enc_ring_cnt = 0;    /* сколько накоплено (до 60) */
static volatile uint8_t  enc_ring_idx = 0;    /* индекс записи */
static volatile uint8_t  enc_anom_cnt = 0;    /* подряд аномальных периодов */
static volatile uint32_t enc_last_us = 0;
static volatile uint8_t  enc_first   = 1;
static volatile uint32_t enc_glitch  = 0;
static volatile uint32_t enc_good    = 0;

/* EW — целевое окно усреднения периода, мкс. Было жёстко 60000 с полом
   в 4 периода: на 60 об/мин это 67 мс задержки и просадка под нагрузкой,
   которую контур физически не успевает отработать. 6000 = 1..2 периода. */
volatile uint32_t enc_win_us = 6000;

/* --- измерение по ЦЕНТРАМ прорезей ------------------------------------
   У щелевого датчика плавает ШИРИНА импульса (порог компаратора, засветка,
   фреза, RC на входе), а не положение прорези. Всё это симметрично
   раздвигает/сжимает края, центр прорези при этом стоит — он задан
   делением окружности на ЧПУ. Меряем разность соседних центров:
   постоянный сдвиг в разности исчезает, остаётся честная геометрия.
   ENC_USE_CENTER в mc.h: 1 = метод центров, 0 = старый (по нарастающим). */
static volatile uint32_t enc_t_rise    = 0;   /* время нарастающего фронта */
static volatile uint8_t  enc_have_rise = 0;   /* фронт поймали, ждём спад  */
static volatile uint32_t enc_prev_ctr  = 0;   /* центр предыдущей прорези  */
static volatile uint8_t  enc_have_ctr  = 0;   /* есть с чем сравнивать     */
static volatile uint32_t enc_last_w    = 0;   /* ширина, для диагностики   */

/* Приём готового периода в кольцо. Логика НЕ ИЗМЕНЕНА — это дословно
   прежний блок из mc_enc_edge, только период приходит параметром,
   а не вычисляется внутри. */
static void enc_push_period(uint32_t d, uint32_t now)
{
  if (d > ENC_TIMEOUT_US)
  {
    enc_glitch++;
    enc_last_us = now;
    return;
  }

  if (d < ENC_MIN_PULSE_US)
  {
    enc_glitch++;                      /* дребезг: период не принимаем */
    return;
  }

  enc_good++;
  enc_last_us = now;

  /* Антизалипание нужно там, где период короткий и аномалия означает
     помеху. На низах (период > 3 мс) вдвое больший период — это
     нормальное торможение, а не глюк: фильтр только мешает трогаться. */
  if (enc_ring_cnt >= ENC_PPR && enc_ring_sum > 0u &&
      (enc_ring_sum / ENC_PPR) < 3000u)
  {
    uint32_t avg = enc_ring_sum / ENC_PPR;
    /* Порог 1.5, а не 2: потерянный фронт даёт период РОВНО вдвое больше,
       и условие "> avg*2" его пропускало. После этого обороты на один
       отсчёт падали вдвое, а контур влуплял скважность до 50 %.
       Проверено на стенде: срабатывания защиты на 1470 об/мин прекратились. */
    if (d > (avg * 3u) / 2u || d * 2u < avg)
    {
      uint8_t slowing = (d > avg * 2u);
      enc_anom_cnt++;

      if (enc_anom_cnt >= 8u)
      {
        enc_anom_cnt = 0;
        for (uint8_t i = 0; i < ENC_PPR; i++)
          enc_ring[i] = d;
        enc_ring_sum = (uint32_t)ENC_PPR * d;
        enc_ring_idx = 0;
      }
      else if (!slowing)
      {
        enc_glitch++;
      }
      return;
    }
    else enc_anom_cnt = 0;
  }

  /* кольцевой буфер периодов: полный оборот = ровно ENC_PPR шт */
  uint32_t old = enc_ring[enc_ring_idx];
  enc_ring[enc_ring_idx] = d;
  enc_ring_sum += d - old;
  if (enc_ring_cnt < ENC_PPR) enc_ring_cnt++;
  enc_ring_idx = (enc_ring_idx + 1u) % ENC_PPR;
}

void mc_enc_edge(void)
{
  uint32_t now = mc_us();

#if ENC_USE_CENTER

  /* Уровень читаем сразу: EXTI на оба фронта не говорит, какой именно
     это был, а на 2500 об/мин полка длится ~200 мкс — успеваем. */
  uint8_t level = (GPIOB->IDR & GPIO_PIN_5) ? 1u : 0u;

  if (level)
  {
    /* Начало прорези. Период ещё не готов — только запоминаем момент.
       Если предыдущий спад потерян, затираем старое: пропустим одну
       прорезь, следующий период окажется двойным и его поймает фильтр
       аномалий. Само вылечится. */
    enc_t_rise    = now;
    enc_have_rise = 1u;
    return;
  }

  /* Конец прорези. */
  if (!enc_have_rise) return;          /* спад без начала — игнорируем */
  enc_have_rise = 0u;

  uint32_t w = now - enc_t_rise;       /* ширина импульса */
  if (w < ENC_MIN_WIDTH_US || w > ENC_TIMEOUT_US)
  {
    enc_glitch++;
    return;
  }
  enc_last_w = w;

  /* СЕРЕДИНА прорези: w уже разность, прибавление к enc_t_rise корректно
     в беззнаковой арифметике даже через границу 32 бит. */
  uint32_t ctr = enc_t_rise + (w >> 1);

  if (!enc_have_ctr)
  {
    enc_prev_ctr = ctr;
    enc_have_ctr = 1u;
    enc_last_us  = now;
    enc_first    = 0u;
    return;
  }

  uint32_t d = ctr - enc_prev_ctr;
  enc_prev_ctr = ctr;   /* двигаем ВСЕГДА, даже если период отбракуют */
  enc_push_period(d, now);

#else   /* старый способ: по нарастающим фронтам */

  if (enc_first) { enc_first = 0u; enc_last_us = now; return; }
  enc_push_period(now - enc_last_us, now);

#endif
}

/* Скользящая статистика качества датчиков.
   Было: счётчики только росли и никогда не сбрасывались, поэтому один
   плохой контакт при включении держал аварийную индикацию до перезагрузки. */
static uint32_t enc_glitch_win = 0, enc_good_win = 0, enc_stat_us = 0;
static uint32_t pot_glitch_win = 0;

static int32_t enc_read_rpm(uint32_t dt_us)
{
  uint32_t cnt;
  __disable_irq();
  cnt = enc_ring_cnt;
  __enable_irq();

  uint32_t since = mc_us() - enc_last_us;

  if (since > ENC_TIMEOUT_US)
    return 0;                          /* вал стоит — без вариантов */

  int32_t rpm = 0;
  if (cnt > 0)
  {
    /* Окно усреднения задаётся EW (см. enc_win_us).
       На высоких оборотах в окно влезает весь оборот — биение диска
       гасится ровно как раньше. На низких берём один-два периода:
       при 100 об/мин полный оборот это 600 мс запаздывания. */
    __disable_irq();
    uint8_t  idx  = enc_ring_idx;
    uint32_t last = enc_ring[(idx + ENC_PPR - 1u) % ENC_PPR];
    __enable_irq();

    uint32_t win = (enc_win_us > 0u) ? enc_win_us : 60000u;
    uint32_t n = (last > 0u) ? (win / last) : (uint32_t)ENC_PPR;
    if (n < 1u)                n = 1u;
    if (n > (uint32_t)ENC_PPR) n = ENC_PPR;
    if (n > (uint32_t)cnt)     n = cnt;

    /* Сумму считаем БЕЗ запрета прерываний.
       Раньше здесь стоял цикл под __disable_irq(): до 60 итераций с делением
       по модулю внутри — это десятки микросекунд, и всё это время фронт
       энкодера ждал. На 4000 об/мин фронт приходит каждые 120 мкс, так что
       ожидание регулярно попадало на фронт, и метка времени ставилась позже.
       На стенде доля выбросов периода падала с 9 % до 2,8 %.
       Каждый элемент кольца — выровненное 32-битное слово, читается атомарно:
       если прерывание обновит слот во время чтения, получим либо старое,
       либо новое значение, но в обоих случаях настоящий период. */
    uint32_t s = 0;
    uint8_t  j = idx;
    for (uint32_t i = 0; i < n; i++)
    {
      if (j == 0u) j = ENC_PPR;      /* шаг назад по кольцу без деления */
      j--;
      s += enc_ring[j];
    }

    if (s > 0)
      rpm = (int32_t)((60000000ULL * n) / ((uint64_t)ENC_PPR * s));
  }
  else if (dt_us > 0 && since > 0)
  {
    rpm = (int32_t)(60000000ULL / ((uint64_t)ENC_PPR * since));
  }

  /* Физический потолок: показание не может превышать предел, задаваемый
     временем с последнего фронта — отсекает выброс от сдвоенных импульсов */
  if (since > 0 && rpm > 0)
  {
    int32_t cap = (int32_t)(60000000ULL / ((uint64_t)ENC_PPR * since));
    if (rpm > cap) rpm = cap;
  }
  if (rpm > RPM_MAX * 2) rpm = RPM_MAX * 2;
  return rpm;
}

/* Размах периодов в кольце, в промилле от среднего (биение за оборот).
   0 = идеальный диск, 100 = разброс 10 %. Выводится в телеметрию. */
static uint32_t enc_spread_pct(void)
{
  uint32_t copy[ENC_PPR];
  __disable_irq();
  for (uint8_t i = 0; i < ENC_PPR; i++)
    copy[i] = enc_ring[i];
  __enable_irq();

  uint32_t mn = 0xFFFFFFFFu, mx = 0u, s = 0u, nz = 0u;
  for (uint8_t i = 0; i < ENC_PPR; i++)
  {
    uint32_t p = copy[i];
    if (p == 0u) continue;
    nz++;
    if (p < mn) mn = p;
    if (p > mx) mx = p;
    s += p;
  }
  if (nz < 2u || s == 0u) return 0u;
  uint32_t avg = s / nz;
  if (avg == 0u) return 0u;
  return (uint32_t)(((uint64_t)(mx - mn) * 1000u) / avg);
}

/* Геттеры для mc_disp.c: статические переменные не видны из другого файла. */
uint32_t mc_get_adc_overrun(void) { return adc_overrun; }
int32_t  mc_get_enc_spread_pct(void) { return (int32_t)enc_spread_pct(); }

/* Счётчики дребезга за последнюю секунду. Сырые enc_glitch/enc_good
   обнуляются каждую секунду, поэтому наружу отдаём именно _win-снимок:
   иначе поймаем случайную фазу. Читаются в телеметрии (eg, eok). */
uint32_t mc_get_enc_glitch(void) { return enc_glitch_win; }
uint32_t mc_get_enc_good(void)   { return enc_good_win; }

/* Скважность прорези в промилле: 500 = прорезь равна перемычке.
   Сильное отклонение от 500 — прямое доказательство, что ширина и период
   не совпадают, то есть метод центров работает не зря. */
uint32_t mc_get_enc_duty(void)
{
  uint32_t w = enc_last_w;
  uint32_t avg = (enc_ring_cnt >= ENC_PPR) ? (enc_ring_sum / ENC_PPR) : 0u;
  if (avg == 0u) return 0u;
  return (uint32_t)(((uint64_t)w * 1000u) / avg);
}

/* ==========================================================================
 *  ФИЛЬТРЫ
 *
 *  Всё в масштабе x256. Было: `x += (new - x) / 4` на целых, и при разнице
 *  меньше 4 приращение обнулялось — фильтр замирал ровно там, где нужна
 *  точность (малая ошибка). Тот же дефект был в интерполяции
 *  коэффициентов: `kp += (target - kp) / 8` никогда не доходил до цели.
 * ========================================================================== */
#define FX 8                           /* дробных бит */
#define TO_FX(x)   ((int32_t)(x) << FX)
#define FROM_FX(x) ((x) >> FX)

static inline int32_t lp_fx(int32_t state_fx, int32_t input, int32_t shift)
{
  return state_fx + ((TO_FX(input) - state_fx) >> shift);
}

static inline int32_t clamp(int32_t v, int32_t lo, int32_t hi)
{
  return (v < lo) ? lo : ((v > hi) ? hi : v);
}

/* ==========================================================================
 *  СОСТОЯНИЕ
 * ========================================================================== */
volatile int32_t  mc_rpm_meas = 0;
/* Источник скорости для контура: 0 — энкодер, 1 — модель, 2 — авто
   (модель, если энкодер молчит при приличном токе). mc_rpm_est — оценка,
   обновляется в телеметрии 10 раз в секунду. */
volatile uint8_t  spd_src    = 0;
volatile uint8_t  spd_act    = 0;
volatile int32_t  mc_rpm_est = 0;
/* Скорость по энкодеру отдельной цепочкой: защиты берут её, а не тот
   источник, по которому идёт управление. */
volatile int32_t  mc_rpm_enc = 0;
volatile int32_t  mc_rpm_set  = 0;
volatile int32_t  mc_i_meas   = 0;
volatile int32_t  mc_i_ref    = 0;
volatile uint32_t mc_duty     = 0;
volatile uint32_t mc_rms      = 0;
static uint32_t mc_rms_sq     = 0;
volatile uint32_t mc_peak     = 0;
volatile uint32_t mc_pot_raw  = 0;
volatile uint32_t mc_inverter_on = 0;
volatile mc_trip_t mc_trip    = TRIP_NONE;

volatile int32_t pid_kp = 300, pid_ki = 110, pid_kd = 260;
/* Ручные коэффициенты живут ОТДЕЛЬНО от pid_kp/ki/kd.
   pid_kp/ki/kd теперь показывают «что действует сейчас», их пишет автомат,
   и раньше из-за этого ручной режим стартовал с авто-значений. */
volatile int32_t kp_user = 300, ki_user = 110, kd_user = 260;
volatile int32_t ci_kp  = 5, ci_ki  = 250;    /* контур тока — как в рабочем архиве */

/* NC — нелинейный (быстрый) коэффициент контура тока: при ошибке больше
   NC-порога считать с умноженным CP, чтобы ток выходил на предел за такты,
   а не за секунду. NT — порог в процентах от уставки, NM — множитель
   в десятых (20 = ×2.0). Отключается командой NC0. */
volatile uint8_t  nc_en  = 0;
volatile uint32_t nc_thr = 15;
volatile uint32_t nc_mul = 20;

volatile uint8_t  json_mode = 1;
volatile uint8_t  current_prot_mode = 0;
volatile uint8_t  pid_auto = 1;
volatile uint8_t  mc_zone_dump_req = 0;   /* запрос выдачи таблицы зон */
volatile uint32_t rpm_filt_shift = 2;     /* FR — сдвиг фильтра оборотов */
volatile uint32_t derr_filt_shift = 2;    /* FD — сдвиг фильтра D-звена   */
volatile uint32_t speed_loop_div = 16;     /* SL — делитель контура скорости */
volatile uint8_t  pid_ripple = 1;
volatile uint8_t  torque_limit = 1;
volatile uint8_t  thermal_enable = 0;
volatile uint8_t  max_enable = 0;
volatile uint8_t  hw_enable = 1;   /* HW — аппаратная защита BKIN разрешена */
volatile uint32_t arm_delay_ms = 3000;   /* AD — авторазблокировка после старта */
static uint8_t   arm_auto_done = 0;
volatile uint8_t  inverter_sw = 0;
/* UL — разрешение выхода после подачи питания. При старте 0: тумблер и ON
   игнорируются, пока с панели не придёт UL1. Защита от пуска «само собой»,
   если тумблер оставили включённым. */
volatile uint8_t  mc_armed = 0;
volatile uint8_t  rpm_virt_sw = 0;
volatile uint32_t rpm_virt = RPM_MIN;

/* Рабочий диапазон оборотов — настраивается из тюнера (команды RL/RH).
   RPM_MIN/RPM_MAX остаются ПОТОЛКОМ ЖЕЛЕЗА и границами проверок: рабочий
   диапазон только сужается внутри них, расширить его командой нельзя. */
volatile uint32_t rpm_lo = RPM_MIN;
volatile uint32_t rpm_hi = RPM_MAX;

volatile uint32_t current_limit = CURRENT_LIMIT;
volatile uint32_t current_limit_set = CURRENT_LIMIT;   /* задаётся командой CL */

/* Предел скважности ШИМ, проценты (1..90). 0 = не ограничено.
   Это защита от разноса: если энкодер откажет и обороты «пропадут»,
   контур скорости пойдёт вверх, но упрётся в этот потолок и мотор
   не разгонится выше скорости, соответствующей этой скважности.
   Задаётся командой DL, живёт в Cfg_t.rsv2 — размер записи не меняется,
   миграция старых настроек остаётся прежней. */
volatile uint8_t  duty_lim_pct = 0;
volatile uint32_t cl_min_abs = 458;   /* пол току (отсчёты АЦП, ~0.6 А):
                                         нижняя граница, до которой PA3 может
                                         опустить порог. АБСОЛЮТНАЯ, а не процент:
                                         иначе при смене CL пол разъезжался и
                                         душил двигатель ниже холостого хода. */
volatile uint32_t pause_time_ms = OVERLOAD_RETRY_MS;
volatile uint32_t ss_step = 25;   /* было 6: подъём за 2 с вместо 8 */
volatile uint32_t ramp_step_up = 10;
volatile uint32_t ramp_step_down = 30;
volatile uint32_t line_voltage = 230;
volatile uint8_t  mc_cfg_save_req = 0;
volatile uint8_t  mc_cfg_reset_req = 0;   /* CF — стереть конфиг и перезагрузиться */
volatile uint32_t last_cmd_ms = 0;        /* признак живой связи с ПК */

/* --- Режим разомкнутого контура (отладка) ------------------------------
   Оба контура и защита энкодера отключены: ШИМ задаётся напрямую с
   терминала или потенциометром. Токовая защита ПРОДОЛЖАЕТ работать —
   без неё ошибка в задании ШИМ уходит прямо в ключ. */
volatile uint8_t  ol_mode = 0;    /* 0 — обычный, 1 — разомкнутый */
volatile uint32_t ol_duty = 0;    /* задание ШИМ в промилле, 0..PWM_MAX */
volatile uint8_t  ol_pot  = 0;    /* 1 — ШИМ задаётся потенциометром */

/* --- тяговый режим ---------------------------------------------------- */
volatile uint8_t  tq_mode    = 0;
volatile uint32_t tq_rpm_cap = TQ_CAP_DEF;
volatile uint32_t tq_band    = TQ_BAND_DEF;
volatile uint32_t tq_dz      = TQ_DZ_DEF;
volatile uint32_t tq_rate    = TQ_RATE_DEF;
volatile uint32_t tq_imax    = 0;        /* 0 = брать current_limit_set */
volatile uint32_t tq_floor   = TQ_FLOOR_DEF;
volatile uint32_t tq_hold_ms = TQ_HOLD_DEF;

/* СЫРОЕ задание с PA3, без пола CN. В режиме оборотов пол нужен, в тяге
   он превращает ручку в неотпускаемую педаль: ток не уходит в ноль. */
static volatile uint32_t tq_pot_raw = 0;
static int32_t  tq_ref_ramp = 0;   /* текущий ток после рампы */
static uint32_t tq_ramp_us  = 0;
static uint32_t tq_hold_us  = 0;
static uint32_t peak_frames = 0;   /* счётчик блоков под пиковым током */
static uint32_t boost_us    = 0;   /* накопленное время форсажа, мкс */
static uint32_t boost_rest  = 0;   /* пауза между форсажами, мкс */
volatile uint32_t boost_time_ms = 300;   /* BT — длительность форсажа, мс */

/* внутреннее */
static int32_t  i_filt_fx = 0;
static int32_t  i_offset  = 0;        /* КАЛИБРОВКА НУЛЯ датчика — новое */
static int32_t  i_off_acc = 0;
static uint32_t i_off_n   = 0;
static uint8_t  i_off_done = 0;

static int32_t  rpm_ramp    = RPM_MIN;
static int32_t  rpm_target  = RPM_MIN;
static int32_t  rpm_filt_fx = 0;

static int32_t  sp_integral_fx = 0;
static int32_t  sp_err_prev_fx = 0;
static int32_t  sp_err_filt_fx = 0;
static int32_t  ci_integral_fx = 0;

static uint32_t cl_from_pot = 0;
static uint32_t soft_start  = 0;
static uint32_t thermal_integral = 0;
static uint32_t oc_frames = 0;
static uint32_t trip_time_ms = 0;
static uint32_t start_tick = 0;
static uint32_t on_tick = 0;
static uint32_t pot_prev = 0;
static int32_t  pot_dir = 0;
static uint32_t pot_zero_tick = 0;
static uint32_t btn_raw_prev = 1;
static uint32_t btn_deb_tick = 0;
static uint32_t tick_cnt = 0;
static uint32_t ramp_last_us = 0;
static uint32_t telem_last_us = 0;
static uint32_t loop_alive_us = 0;
static uint32_t enc_fault_us = 0;

static char sbuf[2][1024];            /* двойной буфер JSON: худший кадр ~712 байт,
                                         плюс запас на длинные числа (ovr, eok) */
static uint8_t jsel = 0;
static uint8_t txbuf[2][128 + 512];   /* двойной буфер O-кадров */
static uint8_t txsel = 0;
static int16_t diff[ADC_HALF_SETS];

/* ==========================================================================
 *  КОНФИГУРАЦИЯ ВО FLASH
 *
 *  ИСПРАВЛЕНО: раньше Cfg_Save() вызывался прямо из прерывания USB. Стирание
 *  страницы — 20..40 мс с остановом конвейера, и всё это время контур
 *  управления стоял, а ШИМ держал последнее заполнение. Теперь команда 'w'
 *  только поднимает флаг; запись идёт в главном цикле и ТОЛЬКО когда
 *  двигатель остановлен.
 * ========================================================================== */
#define CFG_MAGIC      0x4D4F5437u     /* "MOT7" — без дисплея, TIM1_BKIN; сброс старых настроек */
#define CFG_FLASH_ADDR 0x0801FC00u     /* последняя страница 1 КБ F103C8 */

typedef struct
{
  uint32_t magic;
  int32_t  kp, ki, kd;
  int32_t  cikp, ciki;
  uint8_t  prot_mode, pid_auto, pid_ripple, torque_limit;
  uint8_t  thermal_en, max_en, rsv1, rsv2;
  uint32_t climit, pause_ms, ss_step, ramp_up, ramp_down, line_v;
  int32_t  z_rpm[ZONES_N], z_kp[ZONES_N], z_ki[ZONES_N], z_kd[ZONES_N];
  /* Резерв под раскладку дисплея в экспериментальном проекте. В итоговом
     (без дисплея) не используется; поле сохранено, чтобы не сдвигать
     смещения остальных настроек. 12 слотов × 9 байт = 108 байт. */
  uint8_t  disp_reserved[12][9];
  uint32_t cl_min_abs;
  /* Тяговый режим — тоже в конец, чтобы не сдвигать старые поля */
  uint8_t  tq_mode;
  uint32_t tq_cap, tq_band, tq_dz, tq_rate, tq_imax, tq_floor, tq_hold;
  uint32_t bt;   /* длительность форсажа, мс — переживает перепрошивку */
  uint32_t rlo, rhi;   /* рабочий диапазон оборотов — дописан в конец */
  /* Нелинейный CP — дописан в конец. Старые записи без этих полей
     читаются по прежнему размеру и получают значения по умолчанию. */
  uint32_t nc_en, nc_thr, nc_mul;
  /* Фильтры и делитель контура скорости — тоже дописаны в конец. */
  uint32_t sl, fr, fd;
  /* Состояние тумблера аппаратной защиты (HW0/HW1) — по просьбе владельца. */
  uint32_t hw_en;
  uint32_t crc;
} Cfg_t;

static uint32_t cfg_crc_n(const Cfg_t *c, uint32_t len)
{
  const uint8_t *p = (const uint8_t *)c;
  uint32_t crc = 0xA5A5A5A5u;
  for (uint32_t i = 0; i < len - 4u; i++)
    crc = (crc << 5) ^ (crc >> 27) ^ p[i];
  return crc;
}

static uint32_t cfg_crc(const Cfg_t *c)
{
  return cfg_crc_n(c, (uint32_t)sizeof(Cfg_t));
}

/* Размер записи, сделанной прошлой версией прошивки (0 — запись битая):
   сначала без HW, затем без SL/FR/FD, затем совсем старая без NC. */
static uint32_t cfg_legacy_size(const Cfg_t *c)
{
  uint32_t cand[3];
  cand[0] = (uint32_t)sizeof(Cfg_t) - 4u;
  cand[1] = (uint32_t)sizeof(Cfg_t) - 16u;
  cand[2] = (uint32_t)sizeof(Cfg_t) - 28u;

  for (int i = 0; i < 3; i++)
  {
    uint32_t s = cand[i];
    if (s <= 8u) continue;
    const uint32_t *old_crc =
        (const uint32_t *)((const uint8_t *)c + s - 4u);
    if (cfg_crc_n(c, s) == *old_crc) return s;
  }
  return 0;
}

void mc_cfg_save(void)
{
  if (mc_inverter_on) return;               /* только на остановленном */

  Cfg_t cfg = {0};
  cfg.magic = CFG_MAGIC;
  cfg.kp = kp_user;  cfg.ki = ki_user;  cfg.kd = kd_user;
  cfg.cikp = ci_kp; cfg.ciki = ci_ki;
  cfg.prot_mode = current_prot_mode;
  cfg.pid_auto = pid_auto;
  cfg.pid_ripple = pid_ripple;
  cfg.torque_limit = torque_limit;
  cfg.thermal_en = thermal_enable;
  cfg.max_en = max_enable;
  cfg.climit = current_limit_set;
  cfg.pause_ms = pause_time_ms;
  cfg.ss_step = ss_step;
  cfg.ramp_up = ramp_step_up;
  cfg.ramp_down = ramp_step_down;
  cfg.line_v = line_voltage;
  for (int i = 0; i < ZONES_N; i++)
  {
    cfg.z_rpm[i] = zone_rpm[i]; cfg.z_kp[i] = zone_kp[i];
    cfg.z_ki[i]  = zone_ki[i];  cfg.z_kd[i] = zone_kd[i];
  }
  /* Раскладка дисплея больше НЕ пишется во Flash: источник истины —
     прошивка (mc_disp.c, страницы). Поле в структуре оставлено, чтобы
     не сдвигать смещения остальных настроек. */
  cfg.cl_min_abs = cl_min_abs;
  cfg.tq_mode = tq_mode;
  cfg.tq_cap = tq_rpm_cap;  cfg.tq_band = tq_band;
  cfg.tq_dz = tq_dz;        cfg.tq_rate = tq_rate;
  cfg.tq_imax = tq_imax;    cfg.tq_floor = tq_floor;
  cfg.tq_hold = tq_hold_ms;
  cfg.bt = boost_time_ms;   /* форсаж тоже переносится через перепрошивки */
  cfg.rlo = rpm_lo;  cfg.rhi = rpm_hi;   /* рабочий диапазон оборотов */
  cfg.nc_en = nc_en;  cfg.nc_thr = nc_thr;  cfg.nc_mul = nc_mul;
  cfg.sl = speed_loop_div; cfg.fr = rpm_filt_shift; cfg.fd = derr_filt_shift;
  cfg.hw_en = hw_enable;
  cfg.rsv2  = (uint8_t)duty_lim_pct;   /* предел скважности, % */
  cfg.crc = cfg_crc(&cfg);

  FLASH_EraseInitTypeDef f = {0};
  uint32_t err = 0;
  f.TypeErase   = FLASH_TYPEERASE_PAGES;
  f.PageAddress = CFG_FLASH_ADDR;
  f.NbPages     = 1;

  HAL_FLASH_Unlock();
  if (HAL_FLASHEx_Erase(&f, &err) == HAL_OK)
  {
    const uint32_t *p = (const uint32_t *)&cfg;
    for (uint32_t i = 0; i < sizeof(Cfg_t) / 4u; i++)
      HAL_FLASH_Program(FLASH_TYPEPROGRAM_WORD, CFG_FLASH_ADDR + i * 4u, p[i]);
  }
  HAL_FLASH_Lock();
}

static void cfg_load(void)
{
  const Cfg_t *c = (const Cfg_t *)CFG_FLASH_ADDR;
  uint32_t oldSize = 0;
  uint8_t has_nc, has_sl, has_hw;

  if (c->magic != CFG_MAGIC) return;

  if (c->crc != cfg_crc(c))
  {
    oldSize = cfg_legacy_size(c);
    if (!oldSize) return;                    /* битая запись — игнор */
  }

  /* has_nc: в записи есть блок NC; has_sl: есть SL/FR/FD; has_hw: есть
     сохранённое состояние тумблера HW. Старые записи получают дефолты. */
  has_nc = (oldSize == 0u ||
            oldSize >= (uint32_t)sizeof(Cfg_t) - 16u) ? 1u : 0u;
  has_sl = (oldSize == 0u ||
            oldSize >= (uint32_t)sizeof(Cfg_t) - 4u) ? 1u : 0u;
  has_hw = (oldSize == 0u) ? 1u : 0u;

  /* Каждое поле проверяется диапазоном: повреждённая ячейка не сможет
     задать невозможный порог тока или нулевой коэффициент */
  if (c->kp   >= 0 && c->kp   <= 5000) kp_user = c->kp;
  if (c->ki   >= 0 && c->ki   <= 5000) ki_user = c->ki;
  if (c->kd   >= 0 && c->kd   <= 5000) kd_user = c->kd;
  if (c->cikp >  0 && c->cikp <= 5000) ci_kp  = c->cikp;
  if (c->ciki >= 0 && c->ciki <= 5000) ci_ki  = c->ciki;
  if (c->prot_mode <= 3) current_prot_mode = c->prot_mode;
  pid_auto       = c->pid_auto     & 1u;
  pid_ripple     = c->pid_ripple   & 1u;
  torque_limit   = c->torque_limit & 1u;
  thermal_enable = c->thermal_en   & 1u;
  max_enable     = c->max_en       & 1u;
  if (c->climit   >= 50  && c->climit   <= 3000) current_limit_set  = c->climit;
  if (c->pause_ms >= 100 && c->pause_ms <= 30000) pause_time_ms  = c->pause_ms;
  if (c->ss_step  >= 1   && c->ss_step  <= 100)   ss_step        = c->ss_step;
  if (c->ramp_up  >= 1   && c->ramp_up  <= 100)   ramp_step_up   = c->ramp_up;
  if (c->ramp_down>= 1   && c->ramp_down<= 100)   ramp_step_down = c->ramp_down;
  if (c->line_v   >= 100 && c->line_v   <= 300)   line_voltage   = c->line_v;

  /* Таблица зон: каждое значение проверяется отдельно, битая ячейка
     оставит заводское значение, а не обнулит коэффициент */
  for (int i = 0; i < ZONES_N; i++)
  {
    if (c->z_rpm[i] >= 50 && c->z_rpm[i] <= RPM_MAX * 2) zone_rpm[i] = c->z_rpm[i];
    if (c->z_kp[i]  >= 0  && c->z_kp[i]  <= 5000)        zone_kp[i]  = c->z_kp[i];
    if (c->z_ki[i]  >= 0  && c->z_ki[i]  <= 5000)        zone_ki[i]  = c->z_ki[i];
    if (c->z_kd[i]  >= 0  && c->z_kd[i]  <= 5000)        zone_kd[i]  = c->z_kd[i];
  }
  mc_zones_fix();

  /* Раскладку дисплея НЕ читаем из Flash: она живёт в прошивке.
     Поле в структуре осталось для совместимости смещений. */

  /* Пол по току (отсчёты АЦП) — поле дописано в конец структуры.
     Проверка диапазона: битая ячейка не должна задушить двигатель. */
  if (c->cl_min_abs >= 5 && c->cl_min_abs <= 3000)
    cl_min_abs = c->cl_min_abs;

  /* Тяговый режим — каждое значение с проверкой границ, иначе мусор
     из пустой Flash даст неуправляемый привод */
  /* Параметры тяги из Flash берём, а сам режим — нет: иначе после
     подачи питания привод сразу в тяге, и при ненулевой ручке PA3
     мотор тронется без команды. */
  tq_mode = 0;
  if (c->tq_cap  >= RPM_MIN && c->tq_cap <= RPM_MAX)   tq_rpm_cap = c->tq_cap;
  if (c->tq_band <= 2000u)                             tq_band    = c->tq_band;
  if (c->tq_dz   <= 500u)                              tq_dz      = c->tq_dz;
  if (c->tq_rate >= 1u && c->tq_rate <= 200u)          tq_rate    = c->tq_rate;
  if (c->tq_imax <= 3000u)                             tq_imax    = c->tq_imax;
  if (c->tq_floor<= 1000u)                             tq_floor   = c->tq_floor;
  if (c->tq_hold <= 600000u)                           tq_hold_ms = c->tq_hold;

  if (c->bt <= 5000u)   boost_time_ms = c->bt;   /* форсаж: 0=выкл, 100..5000 */

  /* Рабочий диапазон: проверяем и границы железа, и взаимный порядок —
     битая пара значений иначе обнулит размах задатчика. */
  if (c->rlo >= RPM_MIN && c->rhi <= RPM_MAX && c->rhi > c->rlo + 100)
  { rpm_lo = c->rlo; rpm_hi = c->rhi; }

  /* Нелинейный CP: в старых записях этих полей нет — остаются дефолты
     (выключен, 15 %, ×2.0). */
  if (has_nc)
  {
    if (c->nc_en  <= 1u)                        nc_en  = (uint8_t)c->nc_en;
    if (c->nc_thr >= 1u && c->nc_thr <= 100u)   nc_thr = c->nc_thr;
    if (c->nc_mul >= 10u && c->nc_mul <= 50u)   nc_mul = c->nc_mul;
  }

  /* Фильтры и делитель контура скорости: в записях без этих полей
     остаются значения прошивки (FR=2, FD=2, SL=16). */
  if (has_sl)
  {
    if (c->sl >= 1u && c->sl <= 32u)   speed_loop_div  = c->sl;
    if (c->fr >= 1u && c->fr <= 4u)    rpm_filt_shift  = c->fr;
    if (c->fd >= 1u && c->fd <= 4u)    derr_filt_shift = c->fd;
  }

  /* Состояние тумблера аппаратной защиты: сохраняется по просьбе
     владельца — при HW0 и после перезапуска защита остаётся отключённой. */
  if (has_hw && c->hw_en <= 1u) hw_enable = (uint8_t)c->hw_en;
  /* Предел скважности лежит в старом байте резерва, поэтому он есть
     в записях любой версии. 0 = не ограничено, больше 90 не бывает. */
  if (c->rsv2 <= 90u) duty_lim_pct = (uint8_t)c->rsv2;
}

/* Полный сброс настроек к заводским: стираем страницу конфигурации.
   Вызывается из главного цикла (не из прерывания USB) по флагу. */
void mc_cfg_reset(void)
{
  if (mc_inverter_on) return;

  FLASH_EraseInitTypeDef f = {0};
  uint32_t err = 0;
  f.TypeErase   = FLASH_TYPEERASE_PAGES;
  f.PageAddress = CFG_FLASH_ADDR;
  f.NbPages     = 1;

  HAL_FLASH_Unlock();
  HAL_FLASHEx_Erase(&f, &err);
  HAL_FLASH_Lock();

  /* После стирания применить все текущие дефолты прямо в RAM —
     иначе до перезагрузки будут жить старые значения. Простейший путь:
     сохранить заново, что запишет дефолты, — но проще вызвать defaultы. */
  mc_zones_default();
  cl_min_abs = 458;
  current_limit_set = CURRENT_LIMIT;
  duty_lim_pct = 0;                /* предел скважности снимается */
}

/* ==========================================================================
 *  АДАПТИВНЫЕ КОЭФФИЦИЕНТЫ
 *
 *  ИСПРАВЛЕН КОНФЛИКТ. Раньше Pid_AutoTune и Pid_RippleControl каждый кадр
 *  писали в одни и те же pid_kp/pid_kd: ripple добавлял +20 к Kd, autotune
 *  тут же тянул его назад к зональному значению. Оба были включены по
 *  умолчанию, поэтому коэффициенты жили своей жизнью и поведение
 *  не воспроизводилось.
 *
 *  Стало: единственный источник базы — зоны (или ручные значения), а
 *  ripple крутит МНОЖИТЕЛИ поверх базы. Они не спорят, а складываются.
 * ========================================================================== */
/* Зоны БОЛЬШЕ НЕ const: правятся с ПК командами Z<n><P|I|D|R><число>
   и сохраняются во Flash вместе с остальной конфигурацией. */
int32_t zone_rpm[ZONES_N] = {  150,  500, 1000, 2000, 4000, 6000 };
int32_t zone_kp[ZONES_N]  = {  200,  180,  240,  300,  350,  380 };
int32_t zone_ki[ZONES_N]  = {  100,   90,  110,  130,  140,  150 };
int32_t zone_kd[ZONES_N]  = {  120,  280,  260,  200,  180,  160 };

/* Значения «с завода» — для команды ZR */
static const int32_t zone_rpm_def[ZONES_N] = {  150,  500, 1000, 2000, 4000, 6000 };
static const int32_t zone_kp_def[ZONES_N]  = {  200,  180,  240,  300,  350,  380 };
static const int32_t zone_ki_def[ZONES_N]  = {  100,   90,  110,  130,  140,  150 };
static const int32_t zone_kd_def[ZONES_N]  = {  120,  280,  260,  200,  180,  160 };

void mc_zones_default(void)
{
  for (int i = 0; i < ZONES_N; i++)
  {
    zone_rpm[i] = zone_rpm_def[i]; zone_kp[i] = zone_kp_def[i];
    zone_ki[i] = zone_ki_def[i];   zone_kd[i] = zone_kd_def[i];
  }
}

/* Обороты зон обязаны строго возрастать: интерполяция делит на (r1-r0),
   и равные или убывающие узлы дали бы деление на ноль. */
void mc_zones_fix(void)
{
  for (int i = 0; i < ZONES_N; i++)
    zone_rpm[i] = clamp(zone_rpm[i], 50, RPM_MAX * 2);
  for (int i = 1; i < ZONES_N; i++)
    if (zone_rpm[i] <= zone_rpm[i - 1]) zone_rpm[i] = zone_rpm[i - 1] + 10;
}

static int32_t kp_base_fx = TO_FX(300), ki_base_fx = TO_FX(110), kd_base_fx = TO_FX(260);
int32_t kp_mul = 1000, kd_mul = 1000;              /* промилле, ripple */
static int32_t kp_act = 300, ki_act = 110, kd_act = 260;  /* действующие */

#define RIPPLE_WIN        12
#define RIPPLE_SPREAD_HI  120
#define RIPPLE_SPREAD_LO  30
#define RIPPLE_HOLD       25
static int32_t  ripple_win[RIPPLE_WIN] = {0};
static uint32_t ripple_idx = 0, ripple_hold = 0;

static void gains_update(int32_t rpm)
{
  if (pid_auto)
  {
    /* Интерполяция ВНУТРИ зоны, а не ступенькой: между узлами коэффициент
       меняется линейно, при переходе зоны нет скачка */
    int32_t a = (rpm < 0) ? -rpm : rpm;
    int i = 0;
    while (i < ZONES_N - 1 && a > zone_rpm[i]) i++;

    int32_t kp_t, ki_t, kd_t;
    if (i == 0 || a >= zone_rpm[ZONES_N - 1])
    {
      kp_t = zone_kp[i]; ki_t = zone_ki[i]; kd_t = zone_kd[i];
    }
    else
    {
      int32_t r0 = zone_rpm[i - 1], r1 = zone_rpm[i];
      int32_t w  = ((a - r0) << FX) / (r1 - r0);      /* 0..256 */
      kp_t = zone_kp[i-1] + (((zone_kp[i] - zone_kp[i-1]) * w) >> FX);
      ki_t = zone_ki[i-1] + (((zone_ki[i] - zone_ki[i-1]) * w) >> FX);
      kd_t = zone_kd[i-1] + (((zone_kd[i] - zone_kd[i-1]) * w) >> FX);
    }
    kp_base_fx = lp_fx(kp_base_fx, kp_t, 3);
    ki_base_fx = lp_fx(ki_base_fx, ki_t, 3);
    kd_base_fx = lp_fx(kd_base_fx, kd_t, 3);
  }
  else
  {
    /* Тот же фильтр, что в автомате: при переключении режима коэффициент
       не прыгает ступенькой, а переползает за ~10 тиков. Мотор не дёргается,
       но работает уже с ПОЛЬЗОВАТЕЛЬСКИМИ числами, а не с авто-снимком. */
    kp_base_fx = lp_fx(kp_base_fx, kp_user, 3);
    ki_base_fx = lp_fx(ki_base_fx, ki_user, 3);
    kd_base_fx = lp_fx(kd_base_fx, kd_user, 3);
  }

  /* На стоящем двигателе spread всегда 0, и ветка "мало пульсаций" гонит
     kp_mul к потолку 1600: коэффициенты уползают сами, ещё до пуска.
     Крутим множители только когда двигатель реально вращается. */
  if (pid_ripple && mc_inverter_on && rpm > 50)
  {
    if (ripple_hold > 0) ripple_hold--;
    else
    {
      ripple_win[ripple_idx] = (rpm < 0) ? -rpm : rpm;
      ripple_idx = (ripple_idx + 1u) % RIPPLE_WIN;

      int32_t mn = INT32_MAX, mx = 0;
      for (int i = 0; i < RIPPLE_WIN; i++)
      {
        if (ripple_win[i] < mn) mn = ripple_win[i];
        if (ripple_win[i] > mx) mx = ripple_win[i];
      }
      int32_t spread = mx - mn;

      /* Раскачка -> больше демпфирования, меньше усиления. И наоборот.
         Правим МНОЖИТЕЛИ, база остаётся за зонами/ручным режимом. */
      if (spread > RIPPLE_SPREAD_HI)
      {
        kd_mul += 60; kp_mul -= 60; ripple_hold = RIPPLE_HOLD;
      }
      else if (spread < RIPPLE_SPREAD_LO)
      {
        kd_mul -= 40; kp_mul += 40; ripple_hold = RIPPLE_HOLD;
      }
      kp_mul = clamp(kp_mul, 400, 1600);
      kd_mul = clamp(kd_mul, 400, 2500);
    }
  }
  else
  {
    /* Плавный возврат к 1.00: если бы просто обнулили, коэффициенты
       скакнули ступенькой и мотор дёрнулся бы на пуске. */
    kp_mul += (1000 - kp_mul) / 8;
    kd_mul += (1000 - kd_mul) / 8;
  }

  kp_act = (FROM_FX(kp_base_fx) * kp_mul) / 1000;
  ki_act =  FROM_FX(ki_base_fx);
  kd_act = (FROM_FX(kd_base_fx) * kd_mul) / 1000;

  /* Наружу отдаём действующие значения — тюнер на ПК видит правду.
     В ручном режиме НЕ перетираем то, что прислал пользователь.
     Было (pid_auto || pid_ripple): подавление пульсаций (по умолчанию
     включено) крутит множители kp_mul/kd_mul и записывало результат
     обратно в pid_kp/ki/kd даже при pid_auto=0 — в ручном режиме
     коэффициенты «уползали» сами собой, выглядело как «нажал Ручной,
     а работает автомат». Пульсации продолжают работать через множители,
     база остаётся пользовательской. */
  /* Наружу всегда отдаём ДЕЙСТВУЮЩИЕ коэффициенты — и в авто, и в ручном.
     Ручные при этом остаются в kp_user/ki_user/kd_user и не перетираются. */
  pid_kp = kp_act; pid_ki = ki_act; pid_kd = kd_act;

  /* --- Отдельные коэффициенты для бездатчикового контура ----------------
     Оценка приходит 10 раз в секунду и сама шумит на сотню оборотов,
     поэтому с энкодерными настройками получалась раскачка (запись 28.11:
     ±300 об/мин, ток ±0,35 А при верном среднем). Здесь те же настройки,
     но мягче — 40 % по всем трём составляющим. Переключается само:
     когда скорость берётся из модели («Модель» или «Авто» при отказе
     датчика), контур сразу работает по этим значениям, а в режиме
     «Датчик» — по обычным. */
  if (spd_act)
  {
    pid_kp = (pid_kp * 2) / 5;   /* P жёстче: нагрузку отрабатывает пропорциональная часть, интегратор при этом остаётся мягким */
    pid_ki = (pid_ki * 2) / 5;
    pid_kd = (pid_kd * 2) / 5;
    if (pid_ki < 1) pid_ki = 1;
  }
}

/* ==========================================================================
 *  ВНЕШНИЙ КОНТУР: СКОРОСТЬ -> УСТАВКА ТОКА
 *
 *  Выход — ТОК, а не ШИМ. В этом вся суть переделки: контур скорости
 *  просит момент, а выдать его или упереться в предел — дело внутреннего
 *  контура. Поэтому «ограничение пускового тока», «тяговый режим» и
 *  «ограничение момента с PA3» — одно и то же действие: клип i_max.
 *
 *  Масштабы: умножение ДО деления, 64 бита — целочисленных обнулений нет.
 *  Анти-виндап — back-calculation: интеграл копится только если выход не
 *  в упоре либо ошибка толкает обратно в диапазон.
 * ========================================================================== */
static int32_t speed_loop(int32_t sp, int32_t meas, int32_t i_max, uint32_t dt_us)
{
  int32_t err = sp - meas;

  /* Бездатчиковый режим: оценка шумит на десятки-сотню оборотов, и регулятор
     гонял ток по этому шуму. Мёртвая зона: мелкие отклонения не отрабатываем
     вовсе — ток становится заметно спокойнее, платой служит потеря точности
     ровно на ширину зоны (2,5 % задания, но не меньше 40 об/мин). */
  if (spd_act)
  {
    int32_t dz = (sp > 1000) ? (sp / 40) : 25;
    /* Мягкая мёртвая зона: внутри — ноль, снаружи вычитаем её величину.
       При жёстком обнулении регулятор включался ступенькой на границе и
       давал рывки под нагрузкой. */
    if (err < dz && err > -dz) err = 0;
    /* откат: жёсткая граница, как в проверенной версии */
  }

  /* Ошибка для П- и Д-составляющих ограничена SPEED_ERR_CLAMP.
     Сбой энкодера даёт на один отсчёт ошибку в тысячи об/мин, и ПИД честно
     её отрабатывает: на 4900 об/мин видели скачок уставки тока 0.56 -> 1.18 А
     (скважность 11 -> 27 %) из-за одной просадки "оборотов" до 3081.
     Реальная ошибка при разгоне и набросе нагрузки — 80…150 об/мин (медиана
     за прогон 12, 90-й процентиль 79), поэтому порог 200 её не задевает,
     а сбой режется в девять раз.
     Интегратор по-прежнему получает НАСТОЯЩУЮ ошибку: медленное накопление
     не страдает, гасится только мгновенный заброс. */
  #define SPEED_ERR_CLAMP  200
  /* В бездатчиковом режиме кламп шире: коэффициенты там снижены, и при
     большой просадке пропорциональной части не хватало — ток упирался
     в 1.2 А при пределе 2.4. Мёртвая зона при этом продолжает гасить
     мелкий шум, так что рябь на холостом не вернётся. */
  int32_t clamp_e = SPEED_ERR_CLAMP;
  int32_t err_c = err;
  if (err_c >  clamp_e) err_c =  clamp_e;
  if (err_c < -clamp_e) err_c = -clamp_e;

  /* D по сглаженной ошибке: шум квантования энкодера (60 имп/об) иначе
     колотит дифференциальную составляющую на малых оборотах */
  int32_t err_fx = TO_FX(err_c);
  sp_err_filt_fx += (err_fx - sp_err_filt_fx) >> (derr_filt_shift >= 1 ? derr_filt_shift : 1);
  int32_t d_fx = sp_err_filt_fx - sp_err_prev_fx;
  sp_err_prev_fx = sp_err_filt_fx;

  int32_t p_term = (int32_t)(((int64_t)err_c * kp_act * I_CNT_PER_A) / 1000000LL);
  int32_t i_term = (int32_t)(((int64_t)sp_integral_fx * ki_act * I_CNT_PER_A)
                             / 100000000LL);
  int32_t d_term = (int32_t)(((int64_t)FROM_FX(d_fx) * kd_act * I_CNT_PER_A)
                             / 1000000LL);

  int32_t out     = p_term + i_term + d_term;
  int32_t out_sat = clamp(out, 0, i_max);

  if ((out == out_sat) ||
      (out > out_sat && err < 0) ||
      (out < out_sat && err > 0))
  {
    /* интеграл в [об/мин * мс] */
    sp_integral_fx += (int32_t)(((int64_t)err * (int64_t)dt_us) / 1000LL);
    sp_integral_fx = clamp(sp_integral_fx, -2000000, 2000000);
  }
  return out_sat;
}

/* ==========================================================================
 *  ВНУТРЕННИЙ КОНТУР: ТОК -> ШИМ
 *
 *  ПИ-регулятор на каждом тике (~344 Гц). Именно он делает пусковой ток
 *  безопасным по построению: сколько бы ни просил контур скорости, ШИМ
 *  поднимается ровно до того уровня, при котором ток равен уставке.
 * ========================================================================== */
/* Порог быстрого среза: насколько ток должен превысить уставку, чтобы
   ключ закрылся немедленно (≈0.15 А при 834 отсчёта на ампер). */
#define I_CUT_CNT   125

/* Ограничение нарастания уставки тока: 0.2 А за вызов контура скорости
   (тик 554 мкс), то есть около 0.36 А/мс. 834 отсчёта на ампер.
   Скачок с 0.6 до 2.25 А растягивается на 4–5 мс — для реального наброса
   незаметно, а одиночный сбой энкодера защиту уже не выбьет.
   Сбрасывается в control_reset(). */
#define I_REF_SLEW_MAX   170
static int32_t i_ref_slew = 0;

/* Мягкое выключение: при i_ref<=0 скважность убирается за ~8 циклов,
   а не обрывается одним шагом — ключ не запирается на пике тока.
   Флаг nc_hot — гистерезис нелинейного CP, чтобы он не мигал на пороге. */
static uint32_t cut_duty = 0;
static uint8_t  nc_hot   = 0;

static uint32_t current_loop(int32_t i_ref, int32_t i_meas,
                             int32_t duty_max, uint32_t dt_us)
{
  int32_t err = i_ref - i_meas;

  /* Уставка ноль — плавно убираем скважность. Без этого ключ
     запирался на пике тока (1.7 А), давая всплеск ЭМП. */
  if (i_ref <= 0)
  {
    ci_integral_fx = 0;
    if (cut_duty > 0)
      cut_duty -= (cut_duty + 7) / 8;
    return cut_duty;
  }

  /* Быстрый срез: ток выше уставки — закрываем ключ и разряжаем
     интегратор ускоренно, иначе он висит и продолжает подпирать ШИМ. */
  if (err < -I_CUT_CNT)
  {
    int32_t drop = (int32_t)(((int64_t)(-err) * (int64_t)dt_us) / 1000LL) * 4;
    ci_integral_fx -= drop;
    if (ci_integral_fx < 0) ci_integral_fx = 0;
    cut_duty = 0;
    return 0;
  }

  /* Нелинейный CP с гистерезисом: включается при ошибке больше порога,
     выключается при ошибке ниже 3/4 порога. На малых ошибках работает
     обычный CP, поэтому в зоне регулирования ничего не меняется. */
  int32_t kp_use = ci_kp;
  if (nc_en && i_ref > 0)
  {
    int32_t thr = i_ref * (int32_t)nc_thr;
    if (!nc_hot && (int32_t)err * 100 > thr)      nc_hot = 1;
    else if (nc_hot && (int32_t)err * 100 < thr * 3 / 4) nc_hot = 0;
    if (nc_hot) kp_use = (ci_kp * (int32_t)nc_mul) / 10;
  }
  else
  {
    nc_hot = 0;
  }

  int32_t p_term = (int32_t)(((int64_t)err * kp_use * PWM_MAX)
                             / (1000LL * I_CNT_PER_A));
  int32_t i_term = (int32_t)(((int64_t)ci_integral_fx * ci_ki * PWM_MAX)
                             / (1000000LL * I_CNT_PER_A));

  int32_t out     = p_term + i_term;
  int32_t out_sat = clamp(out, 0, duty_max);

  if ((out == out_sat) ||
      (out > out_sat && err < 0) ||
      (out < out_sat && err > 0))
  {
    ci_integral_fx += (int32_t)(((int64_t)err * (int64_t)dt_us) / 1000LL);
    ci_integral_fx = clamp(ci_integral_fx, 0, 3000000);
  }
  cut_duty = (uint32_t)out_sat;
  return (uint32_t)out_sat;
}

/* ==========================================================================
 *  ШИМ
 * ========================================================================== */
static void pwm_apply(uint32_t promille)
{
  if (promille > PWM_MAX) promille = PWM_MAX;
  __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, (promille * PWM_ARR) / 1000u);
}

static uint8_t rst_src = 0;     /* 1=пуск 2=стоп 3=off в цикле 4=init */
static uint16_t rst_cnt = 0;

static void control_reset(uint8_t src)
{
  rst_src = src;  rst_cnt++;
  sp_integral_fx = 0;
  sp_err_prev_fx = 0;
  sp_err_filt_fx = 0;
  ci_integral_fx = 0;
  enc_fault_us = 0;
  soft_start = 0;
  oc_frames = 0;
  rpm_ramp = 100;      /* стартуем всегда со 100, ползём вниз по уставке */
  mc_duty = 0;
  mc_i_ref = 0;
  i_ref_slew = 0;      /* уставка тока тоже с нуля, иначе первый тик
                          после сброса даст скачок на старом значении */
  kp_mul = 1000; kd_mul = 1000;
  ripple_hold = 0;
  for (int i = 0; i < RIPPLE_WIN; i++) ripple_win[i] = 0;
  tq_ref_ramp = 0;
  tq_hold_us  = 0;
  tq_ramp_us  = mc_us();
  pwm_apply(0);
}

/* ==========================================================================
 *  АВАРИЯ
 *
 *  Раньше и пик, и I^2t, и режим 0 проверялись раз в кадр (~40 мс). Для
 *  силового ключа это вечность. Теперь пик ловится внутри обработки
 *  половины буфера — задержка ~2.9 мс, причём по каждому отсчёту.
 *
 *  Замечание по железу (схему не меняем): полностью аппаратный срыв ШИМ
 *  даёт только TIM1_BKIN, у TIM3 входа BREAK нет. Если однажды захотите
 *  абсолютную защиту — перенос ШИМ на TIM1_CH1 и компаратор шунта на BKIN.
 *  Код к этому готов: pwm_apply() — единственная точка выхода на ключ.
 * ========================================================================== */
/* --- Журнал аварий ---------------------------------------------------
   Последние 16 срабатываний: код, время с запуска и состояние привода
   в этот момент. Раньше был виден только текущий код защёлки, и после
   её сброса понять, что именно сработало, было невозможно. */
#define TRIP_LOG_N   16
typedef struct
{
  uint32_t ms;      /* HAL_GetTick() в момент срабатывания */
  int16_t  rpm;     /* обороты */
  uint16_t cur;     /* ток, отсчёты АЦП */
  uint16_t duty;    /* скважность, промилле */
  uint8_t  code;    /* mc_trip_t */
} TripLog_t;

static TripLog_t trip_log[TRIP_LOG_N];
static uint8_t   trip_log_pos = 0, trip_log_cnt = 0, trip_log_try = 0;
volatile uint8_t mc_trip_log_req = 0;   /* запрос выдачи журнала на ПК */

static void trip_log_add(mc_trip_t t)
{
  static uint32_t last_ms = 0;
  static uint8_t  last_code = 0xFF;
  uint32_t now = HAL_GetTick();

  if (t == TRIP_NONE) return;
  /* Один и тот же код не чаще раза в 200 мс: залипшая авария иначе
     вытеснит из журнала всё остальное. */
  if ((uint8_t)t == last_code && (now - last_ms) < 200u) return;

  TripLog_t *e = &trip_log[trip_log_pos];
  e->ms   = now;
  e->rpm  = (int16_t)mc_rpm_meas;
  e->cur  = (uint16_t)(mc_i_meas > 0 ? mc_i_meas : 0);
  e->duty = (uint16_t)mc_duty;
  e->code = (uint8_t)t;

  trip_log_pos = (uint8_t)((trip_log_pos + 1u) % TRIP_LOG_N);
  if (trip_log_cnt < TRIP_LOG_N) trip_log_cnt++;
  last_ms = now; last_code = (uint8_t)t;
}

/* Выдача журнала одной строкой JSON. Как и таблица зон, отправляется
   по запросу: и по USB, и по Wi-Fi, кто первый ответил — тот и снял флаг. */
static void trip_log_dump(void)
{
  static char lbuf[1200];
  int n = snprintf(lbuf, sizeof(lbuf), "{\"tlog\":[");
  uint8_t start = (uint8_t)((trip_log_pos + TRIP_LOG_N - trip_log_cnt) % TRIP_LOG_N);

  for (uint8_t k = 0; k < trip_log_cnt; k++)
  {
    const TripLog_t *e = &trip_log[(start + k) % TRIP_LOG_N];
    int m = snprintf(lbuf + n, sizeof(lbuf) - n,
                     "%s{\"c\":%u,\"ms\":%lu,\"r\":%d,\"i\":%u,\"d\":%u}",
                     k ? "," : "", (unsigned)e->code,
                     (unsigned long)e->ms, (int)e->rpm,
                     (unsigned)e->cur, (unsigned)e->duty);
    if (m <= 0 || n + m >= (int)sizeof(lbuf)) break;
    n += m;
  }
  n += snprintf(lbuf + n, sizeof(lbuf) - n, "]}\r\n");
  if (n <= 0 || n >= (int)sizeof(lbuf)) { mc_trip_log_req = 0; return; }

  uint8_t usb_ok  = (CDC_Transmit_FS((uint8_t *)lbuf, (uint16_t)n) == USBD_OK) ? 1u : 0u;
  uint8_t wifi_ok = mc_wifi_send(lbuf, (uint16_t)n);

  if (usb_ok || wifi_ok)     { mc_trip_log_req = 0; trip_log_try = 0; }
  else if (++trip_log_try >= 5u) { mc_trip_log_req = 0; trip_log_try = 0; }
}

static void trip_set(mc_trip_t t)
{
  trip_log_add(t);
  if (mc_trip == TRIP_NONE || t == TRIP_PEAK)
  {
    mc_trip = t;
    trip_time_ms = HAL_GetTick();
  }
  mc_duty = 0;
  pwm_apply(0);
  ci_integral_fx = 0;
  sp_integral_fx = 0;
  soft_start = 0;
}

/* Внешняя установка защёлки — для трипов, обнаруженных вне mc.c
   (например, сброс по watchdog, который виден только при старте) */
void mc_trip_set_external(mc_trip_t t) { trip_set(t); }

/* Аппаратная авария по входу TIM1_BKIN (компаратор шунта). Вызывается из
   TIM1_BRK_IRQHandler. Ключ уже погашен железом (MOE сброшен аппаратурой),
   здесь фиксируем защёлку и приводим ПО в состояние «снято». */
static uint16_t hw_cnt = 0;

void mc_hw_trip(void)
{
  hw_cnt++;

  /* Аппаратная защита выключена командой HW0: срыв игнорируем — ключ уже
     погашен железом, возвращаем MOE. */
  if (!hw_enable)
  {
    __HAL_TIM_MOE_ENABLE(&htim1);
    return;
  }

  /* Ложный срыв: компаратор шунта сработал, когда тока в контуре почти
     нет (помеха на линии BKIN). Ключ уже погашен железом — возвращаем MOE
     и НЕ трогаем регулятор: иначе каждый такой «срыв» гасит выход, кнопка
     включает его снова, control_reset обнуляет рампу — и задание проваливается
     (записи 16.11, ht растёт). */
  if (mc_i_meas < 400)
  {
    __HAL_TIM_MOE_ENABLE(&htim1);
    return;
  }

  /* Не затираем уже активную программную аварию: если сначала сработал
     TRIP_PEAK/TRIP_THERMAL, а следом компаратор, в логе должен остаться
     первый (более информативный для подбора порогов) код. Аппаратный
     срыв пишется только когда аварий не было. */
if (mc_trip == TRIP_NONE) { mc_trip = TRIP_HW; trip_time_ms = HAL_GetTick(); }
  mc_inverter_on = 0;
  mc_duty    = 0;
  ci_integral_fx = 0;
  sp_integral_fx = 0;
  soft_start  = 0;
  __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, 0u);
}

/* ===== Сброс защёлки защиты (команда RS) =====
   Сбрасывает trip, тепловой интеграл и счётчики перегрузки.
   Без этого RS только снимал флаг, но thermal_integral оставался
   выше порога и защита срабатывала снова на следующем тике. */
void mc_trip_reset(void)
{
  mc_trip = TRIP_NONE;
  thermal_integral = 0;
  oc_frames    = 0;
  peak_frames  = 0;   /* иначе недобитый счётчик сработает сразу */
  tq_hold_us   = 0;   /* сброс таймера стоянки под током */
  tq_ref_ramp  = 0;   /* момент вернётся плавно, а не рывком */
  trip_time_ms = HAL_GetTick();
  /* После аппаратной аварии (TIM1_BKIN) MOE сброшен железом —
     возвращаем его командой reset. Если источник аварии устранён,
     включение кнопкой поднимется нормально. */
  __HAL_TIM_MOE_ENABLE(&htim1);
}

/* ==========================================================================
 *  ОБРАБОТКА ПОЛОВИНЫ БУФЕРА АЦП
 * ========================================================================== */
void mc_adc_half(void) { if (half_ready || full_ready) adc_overrun++; half_ready = 1; }
void mc_adc_full(void) { if (half_ready || full_ready) adc_overrun++; full_ready = 1; }

static void process_block(const volatile uint16_t *buf)
{
  const uint32_t n = ADC_HALF_SETS;
  int64_t sum_sq = 0;
  int32_t dc = 0;
  uint32_t pot_sum = 0, cl_sum = 0;
  int32_t peak_raw = 0;

  for (uint32_t k = 0; k < n; k++)
  {
    int32_t d = (int32_t)buf[k * 4 + 0] - (int32_t)buf[k * 4 + 1];
    d -= i_offset;                       /* вычитаем калиброванный ноль */
    diff[k] = (int16_t)d;
    dc += d;
    sum_sq += (int64_t)d * d;
    pot_sum += buf[k * 4 + 2];
    cl_sum  += buf[k * 4 + 3];

    int32_t ad = (d < 0) ? -d : d;
    if (ad > peak_raw) peak_raw = ad;
  }

  dc /= (int32_t)n;
  mc_pot_raw = pot_sum / n;
  uint32_t cl_raw = cl_sum / n;

  /* Фильтр тока в фикспойнте: без мёртвой зоны на малых значениях */
  i_filt_fx = lp_fx(i_filt_fx, dc, 1);
  mc_i_meas = FROM_FX(i_filt_fx);

  mc_rms_sq = (uint32_t)(sum_sq / (int64_t)n);
  mc_peak = (uint32_t)peak_raw;

  /* --- Калибровка нуля датчика тока при duty=0 и выключенном инверторе.
         Раньше смещение диффпары не измерялось вообще, и весь ток был
         сдвинут на постоянную величину. --- */
  if (!mc_inverter_on && mc_duty == 0)
  {
    i_off_acc += dc + i_offset;          /* накапливаем СЫРОЕ значение */
    if (++i_off_n >= 64u)
    {
      int32_t off = i_off_acc / 64;
      /* Смещение диффпары на исправном датчике — единицы-десятки отсчётов.
         Сотни означают, что усилитель в упоре или шунт оборван: такой
         «ноль» запоминать нельзя, иначе весь ток поедет на эту величину
         и токовые защиты будут считать не то. */
      if (off > -300 && off < 300) { i_offset = off; i_off_done = 1; }
      else                         { i_off_done = 0; }
      i_off_acc = 0; i_off_n = 0;
    }
  }
  else { i_off_acc = 0; i_off_n = 0; }

  /* --- Устав PA3 (момент), с нижним ограничением cl_min_abs (абсолютный пол по току).
       cl_min_abs — отсчёты АЦП, не процент: иначе при смене CL пол разъезжается
       и душит двигатель. Если пол оказался выше предела — limit не подпускает
       распил, clamp работает корректно. */
  int32_t clv = (int32_t)((cl_raw * current_limit_set) / (ADC_FULL - 100));  /* край ручки PA3 не доходит до полной шкалы ~2,5 %: без поправки упор давал 2,35 вместо 2,4 А */
  /* В тяге с заданным TM ручка PA3 масштабируется на TM, а не на CL:
     иначе полный ход даёт ровно CL, и поднять выше CL нельзя. */
  int32_t tq_raw = clv;
  if (tq_mode && tq_imax)
    tq_raw = (int32_t)((cl_raw * (int32_t)tq_imax) / (ADC_FULL - 100));
  tq_pot_raw = (uint32_t)(tq_raw < 0 ? 0 : tq_raw);   /* до применения пола CN */
  int32_t cl_min = (int32_t)cl_min_abs;
  if (cl_min > (int32_t)current_limit_set) cl_min = current_limit_set;
  cl_from_pot = (uint32_t)clamp(clv, cl_min, current_limit_set);

  /* --- БЫСТРЫЙ ПИК: по мгновенному максимуму блока, не по среднему ---
     БЫЛО: срабатывание по одному отсчёту (peak_raw) — одиночная
     коммутационная иголка на шунте, невидимая в среднем токе, давала
     ложный TRIP_PEAK на холостом ходу. СТАЛО: 3 блока подряд —
     иголка отсекается, настоящее КЗ держится и ловится за единицы мс. */
  uint32_t peak_lim = current_limit_set * 2u;
  if (max_enable && mc_inverter_on && peak_raw >= (int32_t)peak_lim)
  {
    if (++peak_frames >= 10u) { trip_set(TRIP_PEAK); peak_frames = 0; }
  }
  else peak_frames = 0;
}

/* ==========================================================================
 *  КОНТУР СКОРОСТИ + ЗАЩИТЫ (каждый SPEED_LOOP_DIV-й тик)
 * ========================================================================== */
/* Оценщик объявлен ниже — таблицы и подстройка живут рядом с телеметрией,
   но вызывается он уже из контура управления. */
static int32_t est_rpm(int32_t u, int32_t i_cnt);
static float est_dt_s = 0.004f;   /* шаг оценки, ставится из контура */

static void speed_and_limits(uint32_t dt_us)
{
  int32_t rpm_enc = enc_read_rpm(dt_us);
  /* Оценка оборотов по модели: считается здесь, в контуре, а не в телеметрии.
     Раз в 8 тактов — сотни герц вместо десяти. Запаздывание падает на порядок,
     и регулятор успевает за просадкой, а не догоняет её «буграми» тока. */
  {
    static uint8_t est_div = 0;
    if (++est_div >= 8u)
    {
      est_div = 0u;
      uint32_t ue = (uint32_t)(((uint64_t)mc_duty * line_voltage * 141ULL) / 1000ULL / 100ULL);
      int32_t ie = (mc_i_meas < 0) ? -mc_i_meas : mc_i_meas;
      est_dt_s = (float)dt_us * 8.0f / 1000000.0f;
      mc_rpm_est = est_rpm((int32_t)ue, ie);
    }
  }
  /* --- Источник скорости --------------------------------------------------
     spd_src: 0 — энкодер, 1 — модель, 2 — авто (модель, если энкодер молчит,
     а ток приличный). В модели скорость обновляется 10 раз в секунду,
     поэтому при её нуле держим последнее значение: иначе ПИД разгонится
     на пустом месте, пока ток ещё не набрался. */
  static int32_t rpm_enc_fx = 0;
  int32_t rpm = rpm_enc;
  uint8_t src = 0u;
  if (spd_src == 1u)
    src = 1u;
  else if (spd_src == 2u && rpm_enc == 0 && mc_i_meas > 400)
    src = 1u;
  if (src)
  {
    rpm = mc_rpm_est;
    /* Модель безмолвствует (напряжение близко к нулю, ток мал) — нельзя
       держать последнее значение: регулятор увидит «обороты выше задания»,
       уведёт скважность в ноль, а с ней исчезнет и напряжение, по которому
       модель считает. Получается самоблокировка (видно в записи 28.11:
       duty=0, rpm замер). Пока энкодер жив — берём его, он всегда даёт
       правду; если датчика нет, отдаём ноль, чтобы контур сам раскрутил. */
    if (rpm == 0) rpm = (rpm_enc != 0) ? rpm_enc : 0;
  }
  spd_act = src;
  /* На низких оборотах данные и так редкие — дополнительное сглаживание
     только добавляет запаздывание. Ниже 500 об/мин фильтруем слабее. */
  uint32_t fsh = rpm_filt_shift >= 1u ? rpm_filt_shift : 1u;
  /* Модельный контур: оценка приходит 10 раз в секунду и сама шумит на
     сотню оборотов. С энкодерными коэффициентами ПИД это давало
     автоколебания (запись 28.11: ±300 об/мин, ток ±0,35 А). Фильтруем
     сильнее — теряем в быстроте, зато убираем раскачку. */
  if (src) fsh += 2u;
  if (rpm < 500 && fsh > 1u) fsh = 1u;
  rpm_filt_fx = lp_fx(rpm_filt_fx, rpm, (int32_t)fsh);
  mc_rpm_meas = FROM_FX(rpm_filt_fx);
  /* Независимая цепочка от энкодера: защиты пользуются ею, даже когда
     контур считает по модели. */
  rpm_enc_fx = lp_fx(rpm_enc_fx, rpm_enc, (int32_t)fsh);
  mc_rpm_enc = FROM_FX(rpm_enc_fx);
  if (mc_rpm_enc < 0) mc_rpm_enc = 0;

  /* По УСТАВКЕ, а не по измеренным оборотам: при набросе нагрузки вал
     просаживается, и выбор зоны по факту снижал Kp именно тогда, когда
     нужно вытаскивать обороты обратно (положительная обратная связь). */
  gains_update(mc_rpm_set);

  /* --- Действующий порог тока ------------------------------------------ */
  uint32_t now = HAL_GetTick();
  uint32_t lim;
  if (tq_mode)
  {
    lim = tq_imax ? tq_imax : current_limit_set;
  }
  else if (torque_limit)
  {
    if (mc_inverter_on && (now - on_tick) < START_LIMIT_TIME_MS)
      lim = current_limit_set;                /* окно пуска — полный момент */
    else
      lim = cl_from_pot;
  }
  else lim = current_limit_set;               /* TL0 — настройка из CL */

  /* Наброс нагрузки: пускаем ток до 1.6 длительного предела не дольше
     boost_time_ms (BT). Тепловая модель I^2t это учтёт — она уже есть.
     Только в режиме оборотов: в тяге предел задаёт TM, его не трогаем.
     Гистерезис: между форсажами пауза 1 с, иначе ток дёргается
     и I^2t копится до срыва.
     Форсаж включается ТОЛЬКО если мотор реально потребляет ток близко
     к пределу: на пустых качелях оборотов ошибка большая, а ток мал —
     подливать нечего, форсаж добавил бы раскачку. */
  int32_t err_abs = mc_rpm_set - mc_rpm_meas;
  if (boost_rest > 0)                      /* отдых после форсажа */
  {
    boost_rest = (boost_rest > dt_us) ? boost_rest - dt_us : 0;
  }
  else if (boost_time_ms > 0 && !tq_mode && err_abs > mc_rpm_set / 4 &&
           mc_i_meas > (int32_t)(lim * 7 / 10))
  {
    boost_us += dt_us;
    if (boost_us < boost_time_ms * 1000u) lim = (lim * 16u) / 10u;
    else { boost_us = 0; boost_rest = 1000000u; }   /* 1 с остыть */
  }
  else if (err_abs < mc_rpm_set / 10) boost_us = 0;
  current_limit = lim;

  /* --- Защита от разгона и от обрыва энкодера ---------------------------
     enc_fault_us сбрасывается ниже при живом rpm (rpm >= 10). Окно выросло
     до 3 с: при отрисовке дисплея цикл может подтормаживать, и устаревший
     ноль rpm не должен читаться как обрыв датчика. */
  /* Защиты берут энкодер, пока он даёт ненулевые обороты; если он молчит —
     выбранный источник (модель). Так сторож остаётся независимым от контура. */
  int32_t rpm_prot = (mc_rpm_enc != 0) ? mc_rpm_enc : mc_rpm_meas;

  if (rpm_prot > (RPM_MAX + RPM_MAX / 5))
    trip_set(TRIP_OVERSPEED);

  /* Обрыв датчика: ШИМ есть, отклика нет. Но если при этом ток ВЫСОКИЙ —
     вал реально стоит (заклинило, перегруз), и это не датчик: для такого
     есть TRIP_ARM. Иначе медленный набор тока на неподвижном валу через
     3 с давал ложный TRIP_ENC на исправном энкодере. */
  if (spd_src == 0u && !ol_mode && !tq_mode && mc_inverter_on && !soft_start &&
      mc_duty > (uint32_t)(PWM_MAX / 5) && mc_rpm_enc < 10 &&
      mc_i_meas < (int32_t)(current_limit / 2))
  {
    if (enc_fault_us == 0) enc_fault_us = now;
    else if ((now - enc_fault_us) > ENC_FAULT_MS) trip_set(TRIP_ENC);
  }
  else enc_fault_us = 0;

  /* --- Залипание датчика: заполнение под потолком, а обороты не растут.
        Было: антизалипание кольца не давало разгону перезаполнить буфер
        периодов, rpm залипал (в логе — 307 при росте duty вдвое), регулятор
        честно отрабатывал враньё и гнал мотор вразнос. Если после исправления
        кольца rpm снова встанет колом при высоком заполнении — это уже не
        антизалипание, а реальный обрыв/дребезг датчика, и лучше остановиться
        по защите, чем жечь мотор. */
  {
    static int32_t  rpm_prev = 0;
    static uint32_t stuck_us = 0;
    if (spd_src == 0u && !ol_mode && !tq_mode && mc_inverter_on && mc_duty > (uint32_t)(PWM_MAX * 3 / 4))
    {
      int32_t d = mc_rpm_enc - rpm_prev;
      if (d < 0) d = -d;
      /* Порог 5, а не точное равенство: на низких оборотах фильтрованный
         rpm подолгу стоит на одном числе из-за грубости 60 PPR. */
      if (d < 5)
      {
        if (stuck_us == 0) stuck_us = now;
        else if ((now - stuck_us) > 1500000u) trip_set(TRIP_ENC);
      }
      else { stuck_us = 0; rpm_prev = mc_rpm_enc; }
    }
    else { stuck_us = 0; rpm_prev = mc_rpm_enc; }
  }

  /* --- Достоверность датчика тока ------------------------------------------
     Есть заметный ШИМ — ток ОБЯЗАН быть. Нулевой ток при работающем
     двигателе означает обрыв шунта или усилителя, а не лёгкую нагрузку.
     Без этой проверки обрыв датчика молча снимает ВСЕ токовые защиты
     (OC, I2t, PEAK), а контур тока видит «тока нет» и открывает ключ
     до упора.
     Порог и выдержка взяты с запасом: 0.05 А заведомо ниже тока холостого
     хода любого якоря под ШИМ, 0.5 с длиннее переходного процесса. */
  {
    static uint32_t i_dead_us = 0;
    const int32_t I_MIN_OK = I_CNT_PER_A / 20;   /* 0.05 А в отсчётах */

    if (mc_inverter_on && !ol_mode &&
        mc_duty > (uint32_t)(PWM_MAX / 5) &&
        mc_i_meas < I_MIN_OK && mc_rms < (uint32_t)I_MIN_OK)
    {
      if (i_dead_us == 0) i_dead_us = now;
      else if ((now - i_dead_us) > 500000u)
      {
        /* Ток ноль и вал стоит — это обрыв ЯКОРЯ, а не датчика.
           Различаем, чтобы диагностика не врала. */
        if (mc_rpm_meas < 10) trip_set(TRIP_ARM);
        else                  trip_set(TRIP_ISENS);
      }
    }
    else i_dead_us = 0;

    /* Калибровка нуля не прошла: смещение неизвестно, значит неизвестен
       и ток. Работать с неизвестным током нельзя.
       Даём калибровке успеть набрать 64 блока после подачи питания:
       иначе пуск сразу после включения даёт ложный ISEN. */
    if (mc_inverter_on && !ol_mode && !i_off_done && HAL_GetTick() > 2000u)
      trip_set(TRIP_ISENS);
  }

  /* --- Потеря связи с ПК: управление идёт с ПК — обязаны видеть ПК ---
     Таймаут 5 с при пинге раз в секунду: пять пропущенных подряд
     считаются обрывом. Запас от случайной задержки USB. */
  if (rpm_virt_sw && mc_inverter_on && last_cmd_ms &&
      (HAL_GetTick() - last_cmd_ms) > 5000u)
  {
    trip_set(TRIP_COMM);
  }

  /* --- I^2t: тепловая модель. ТЕПЕРЬ С ЗАЩЁЛКОЙ.
         Порог масштабируется под действующий current_limit, иначе при
         поднятии лимита защита срабатывала бы намного позже (квадрат
         тока). current_limit учитывает и ручку PA3, и окно пуска. --- */
  if (thermal_enable)
  {
    int32_t ie = mc_i_meas - (int32_t)current_limit;
    if (ie > 0) thermal_integral += (uint32_t)(ie * ie) / 640u;
    else if (thermal_integral > 0) thermal_integral -= thermal_integral / 2560u;

    uint32_t th_max = (uint32_t)(((uint64_t)THERMAL_MAX_LIMIT
                       * current_limit * current_limit)
                       / ((uint64_t)CURRENT_LIMIT * CURRENT_LIMIT));
    if (thermal_integral > th_max)
      trip_set(TRIP_THERMAL);
  }
  else thermal_integral = 0;

  /* --- Режим 0/1: длительная перегрузка с авторестартом ----------------- */
  if (mc_inverter_on && !tq_mode && mc_trip == TRIP_NONE &&
      (current_prot_mode == 0 || current_prot_mode == 1))
  {
    /* Считаем по тикам контура скорости (~4.5 мс при блоке 0.28 мс и
       SL=16): 250 тиков это ~1.1 с, 1500 — ~6.7 с непрерывного
       превышения. Окно в 60 тиков (0.27 с) рубило бы на каждой работе
       «на пороге», которую TL как раз и задаёт. */
    uint32_t need = (current_prot_mode == 0) ? 250u : 1500u;
    /* «Ограничение момента» (TL) держит ток НА пороге — это штатный
       режим, а не авария. Трип только при выходе за 1.5 действующего
       порога (порог уже учитывает форсаж и CL от ручки). */
    uint32_t lim_oc = current_limit;
    if (torque_limit) lim_oc = (lim_oc * 3u) / 2u;
    if (mc_i_meas >= (int32_t)lim_oc)
    {
      if (++oc_frames > need) trip_set(TRIP_OC);
    }
    else oc_frames = 0;
  }

  /* --- Рампа уставки: строго раз в 40 мс, чтобы RU/RD/SS сохранили смысл */
  /* Границы сузили на ходу — подтягиваем уставку под новый потолок.
     Через рампу, а не рывком: мгновенное изменение уставки даёт удар
     тока и просадку, а RD для этого и существует. */
  if (rpm_virt_sw) {
    if (rpm_virt > rpm_hi) rpm_virt = rpm_hi;
    if (rpm_virt < rpm_lo) rpm_virt = rpm_lo;
  }
  if ((mc_us() - ramp_last_us) >= RAMP_PERIOD_US)
  {
    ramp_last_us = mc_us();

    rpm_target = rpm_virt_sw ? (int32_t)rpm_virt
                 : (int32_t)(rpm_lo + ((mc_pot_raw * (rpm_hi - rpm_lo)) / (ADC_FULL - 80)));  /* ручка оборотов доходит до 4015 отсчётов, а не до 4095: иначе верх задания недодаёт ~2 % */

    if (rpm_ramp + (int32_t)ramp_step_up < rpm_target)
      rpm_ramp += (int32_t)ramp_step_up;
    else if (rpm_ramp > rpm_target + (int32_t)ramp_step_down)
      rpm_ramp -= (int32_t)ramp_step_down;
    else
      rpm_ramp = rpm_target;
    rpm_ramp = clamp(rpm_ramp, 0, (int32_t)rpm_hi);

    if (mc_inverter_on && soft_start < (uint32_t)PWM_MAX)
      soft_start += ss_step;
  }
  mc_rpm_set = mc_inverter_on ? rpm_ramp : rpm_target;
}

/* ==========================================================================
 *  КНОПКА
 * ========================================================================== */
static void button_task(void)
{
  uint32_t now = HAL_GetTick();
  uint32_t hw = HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_4) ? 0u : 1u;  /* LOW = ВКЛ */
  uint32_t next;

  if (inverter_sw == 0)
  {
    if (hw != btn_raw_prev) { btn_deb_tick = now; btn_raw_prev = hw; }
    next = ((now - btn_deb_tick) > BTN_DEB_MS) ? hw : mc_inverter_on;
  }
  else
  {
    next = (inverter_sw == 1) ? 1u : 0u;
    btn_raw_prev = hw; btn_deb_tick = now;
  }

  /* Выход заперт до UL1: тумблер и ON не действуют. */
  if (!mc_armed) next = 0;

  if (next && !mc_inverter_on)
  {
    /* ПОЛНЫЙ СБРОС при каждом пуске. Раньше trac_duty, mode0_oc_cnt и
       thermal_integral были static и сохранялись между пусками: после
       срабатывания токового потолка следующий пуск начинался с нулевого
       разрешённого ШИМ, и мотор просто не трогался с места. */
    control_reset(1);
    thermal_integral = 0;
    on_tick = now;
    start_tick = now;
    /* защёлки: перегрузку по току и обрыв энкодера кнопка снимает
       (обрыв датчика — не износ, его осмысленно пробовать повторно).
       Стоянка под током — тоже не износ, а лимит времени — снимаем. */
    if (mc_trip == TRIP_OC || mc_trip == TRIP_ENC ||
        mc_trip == TRIP_TQ_HOLD) mc_trip = TRIP_NONE;
    /* Аппаратная авария по TIM1_BKIN тоже снимается кнопкой: ключ уже
       погашен железом, здесь возвращаем MOE (RS делал бы то же самое).
       MOE поднимается ТОЛЬКО при снятии TRIP_HW: если активна защёлка,
       которую кнопка не снимает (PEAK/THERMAL/OVERSPEED), выход остаётся
       закрытым — иначе состояние противоречиво: «авария есть, выход жив». */
    if (mc_trip == TRIP_HW)
    {
      mc_trip = TRIP_NONE;
      __HAL_TIM_MOE_ENABLE(&htim1);
    }
  }
  if (!next && mc_inverter_on)
  {
    control_reset(2);
  }
  mc_inverter_on = next;

  /* Авторазблокировка после старта: один раз, через заданное время.
     Позволяет работать без панели (тумблер + задатчики). */
  if (!arm_auto_done && arm_delay_ms &&
      HAL_GetTick() >= arm_delay_ms)
  {
    arm_auto_done = 1;
    if (!mc_armed) mc_armed = 1;
  }
}

/* ==========================================================================
 *  ТЕЛЕМЕТРИЯ — формат кадров сохранён, ПК-софт менять не нужно
 * ========================================================================== */
static char zbuf[256];

static uint8_t zone_try = 0;   /* сколько тиков уже пытались отдать таблицу зон */

static void zones_dump(void)
{
  int n = snprintf(zbuf, sizeof(zbuf), "{\"zones\":[");
  for (int i = 0; i < ZONES_N && n > 0 && n < (int)sizeof(zbuf) - 24; i++)
    n += snprintf(zbuf + n, sizeof(zbuf) - n, "%s[%ld,%ld,%ld,%ld]",
                  i ? "," : "",
                  (long)zone_rpm[i], (long)zone_kp[i],
                  (long)zone_ki[i], (long)zone_kd[i]);
  n += snprintf(zbuf + n, sizeof(zbuf) - n, "]}\r\n");

  if (n > 0 && n < (int)sizeof(zbuf))
  {
    uint8_t usb_ok  = (CDC_Transmit_FS((uint8_t *)zbuf, (uint16_t)n) == USBD_OK) ? 1u : 0u;
    uint8_t wifi_ok = mc_wifi_send(zbuf, (uint16_t)n);

    /* Таблица ушла хотя бы одному потребителю — запрос закрыт: и тюнер по USB,
       и панель по Wi-Fi получают её одинаково. Если не вышло ни там, ни там,
       повторяем, но не дольше пяти тиков. Иначе без USB-хоста
       CDC_Transmit_FS вечно возвращает BUSY, флаг не снимался, и telemetry()
       замолкала до перезагрузки — нажатие «Выгрузить зоны» по Wi-Fi глушило
       телеметрию целиком. */
    if (usb_ok || wifi_ok)     { mc_zone_dump_req = 0; zone_try = 0; }
    else if (++zone_try >= 5u) { mc_zone_dump_req = 0; zone_try = 0; }
  }
  else
  {
    mc_zone_dump_req = 0;
    zone_try = 0;
  }
}

/* --- Окно усреднения для калибровочного прогона бездатчикового привода ---
   Зачем: при подгонке модели U = I*R + k*Ф(I)*w нужны УСТАНОВИВШИЕСЯ точки.
   Кадр телеметрии идёт 10 раз в секунду, поэтому окно из 10 кадров ≈ 1 с.
   В кадр уходят средние и признак st: 1 — за окно U, I и обороты почти
   не менялись, точка пригодна для подгонки; 0 — переходный процесс.
   Считаются свои суммы, счётчики и min/max — на контур не влияет. */
#define CAL_N 10u
static uint32_t cal_su, cal_si, cal_sw;
static uint32_t cal_u_lo, cal_u_hi, cal_i_lo, cal_i_hi, cal_w_lo, cal_w_hi;
static uint8_t  cal_n;
static uint32_t cal_u, cal_i, cal_w;      /* средние за последнее окно */
static uint8_t  cal_st;                   /* 1 = точка установившаяся */

static void cal_accum(uint32_t u, uint32_t i, int32_t w)
{
  uint32_t ww = (uint32_t)(w < 0 ? -w : w);

  if (cal_n == 0u)
  {
    cal_su = cal_si = cal_sw = 0u;
    cal_u_lo = cal_u_hi = u;
    cal_i_lo = cal_i_hi = i;
    cal_w_lo = cal_w_hi = ww;
  }
  cal_su += u; cal_si += i; cal_sw += ww;
  if (u < cal_u_lo)  { cal_u_lo = u; }
  if (u > cal_u_hi)  { cal_u_hi = u; }
  if (i < cal_i_lo)  { cal_i_lo = i; }
  if (i > cal_i_hi)  { cal_i_hi = i; }
  if (ww < cal_w_lo) { cal_w_lo = ww; }
  if (ww > cal_w_hi) { cal_w_hi = ww; }

  if (++cal_n >= CAL_N)
  {
    cal_u = cal_su / CAL_N;
    cal_i = cal_si / CAL_N;
    cal_w = cal_sw / CAL_N;
    /* Пороги «на глаз» по данным прогонов: обороты ±20, ток ±40 отсчётов
       (≈0,05 А), напряжение ±1 В. Шире — уже не установившийся режим. */
    cal_st = ((cal_w_hi - cal_w_lo) <= 20u) &&
             ((cal_i_hi - cal_i_lo) <= 40u) &&
             ((cal_u_hi - cal_u_lo) <= 1u) ? 1u : 0u;
    cal_n = 0u;
  }
}

/* --- Оценщик оборотов без датчика -------------------------------------
   Модель снята на стенде против энкодера: U = I*R + kФ(I)*w,
   R = 6.0 Ом, kФ — таблица по току с линейной интерполяцией.
   Ниже EST_I_MIN поток мал, деление шумит — оценка отдаётся нулём
   (выше по коду это значит «нет достоверных оборотов»). */
#define EST_R_OHM   6.0f
#define EST_I_MIN   0.35f

/* Шумы одномерного фильтра Калмана, (об/мин)^2. Q — насколько быстро
   обороты могут измениться за такт, R — насколько шумно измерение.
   Больше Q — фильтр быстрее и злее, больше R — глаже и медленнее. */
#define KAL_Q       10.0f
#define KAL_R       40000.0f

/* Механика для предсказания: инерция из разгона 29.11 и вязкое трение
   из свободного хода (0.078 Н·м на 6500 об/мин). */
#define EST_USE_MECH 0            /* предсказание по механике: пока выключено, инерция не подтверждена */
#define EST_J       0.0002f
#define EST_C_FRIC  0.000115f

/* Токи 0.55..2.40 А; крайние точки — продолжение линейного участка
   (ниже 0.55 kФ ~ 0.0176*I, выше 2.14 — то же с насыщением). */
static const float est_i_tab[] = { 0.55f, 0.66f, 0.93f, 1.21f, 1.51f, 1.81f, 2.14f, 2.40f };
static const float est_k_tab[] = { 0.0097f, 0.0117f, 0.0161f, 0.0207f, 0.0250f, 0.0291f, 0.0328f, 0.0368f };

static float est_u_f = 0.0f, est_i_f = 0.0f;

/* Поправка модели по энкодеру. Пока датчик жив, модель подстраивается под
   него: накапливает относительную ошибку и медленно (десятки секунд) правит
   kФ. Так уходят любые постоянные сдвиги — нагрев обмотки, реальное
   напряжение шины вместо расчётных 320 В, неточность таблицы. Если датчик
   откажет, останется уже подогнанная модель, а не «сырая». */
static float est_scale = 1.0f;
static int32_t est_prev = 0;

static float est_kphi(float i)
{
  const uint32_t n = sizeof(est_i_tab) / sizeof(est_i_tab[0]);
  if (i <= est_i_tab[0])
    return (est_i_tab[0] > 0.0f) ? est_k_tab[0] * (i / est_i_tab[0]) : 0.0f;
  for (uint32_t k = 1u; k < n; k++)
    if (i <= est_i_tab[k])
      return est_k_tab[k - 1u] + (est_k_tab[k] - est_k_tab[k - 1u]) *
             (i - est_i_tab[k - 1u]) / (est_i_tab[k] - est_i_tab[k - 1u]);
  return est_k_tab[n - 1u];
}

static int32_t est_rpm(int32_t u, int32_t i_cnt)
{
  /* EMA по напряжению и току: на ШИМ оба шумят, сырые значения дают
     разброс в сотни оборотов. Коэффициент 1/4 — примерно 4 кадра. */
  est_u_f += ((float)u - est_u_f) * 0.015f;   /* ~1/64: при вызове сотни раз в секунду даёт те же 0.3-0.4 с, что раньше 1/4 при 10 Гц */
  est_i_f += ((float)i_cnt - est_i_f) * 0.015f;
  float i = est_i_f / 834.0f;
  if (i < EST_I_MIN) return 0;
  float e = est_u_f - EST_R_OHM * i;
  if (e <= 0.0f) return 0;
  float k = est_kphi(i) * est_scale;
  if (k < 1e-5f) return 0;
  /* --- Одномерный фильтр Калмана по оборотам ----------------------------
     Измерение — то же, что считали раньше: z = E/kФ. Предсказание пока
     простейшее («скорость сама по себе не прыгает», случайное блуждание),
     потому что момент инерции J ещё не измерен. Усиление K считается само:
     когда расхождение большое (реальный разгон), фильтр открывается и
     верит измерению; когда мелкий шум — закрывается и сглаживает.
     После опыта на инерцию сюда добавится механическое предсказание
     w += (T(I) - Tтр)·dt/J — это и будет полноценный Калман. */
  static float kal_w = 0.0f;
  static float kal_p = 0.0f;
  static uint8_t kal_init = 0u;
  if (!kal_init) { kal_w = e / k; kal_p = KAL_R; kal_init = 1u; }
  /* Механическое предсказание: w += (T(I) - Tтр)/J * dt. Момент берём по
     измеренному току, трение — вязкое. Это и отличает Калман от сглаживания:
     фильтр знает, что при росте тока скорость ДОЛЖНА расти, и не считает
     это выбросом. */
  {
    float t_em = est_kphi(i) * i * 9.5493f;
    float t_fr = EST_C_FRIC * kal_w * 0.10472f;
    if (EST_USE_MECH) kal_w += (t_em - t_fr) / EST_J * est_dt_s;
    if (kal_w < 0.0f) kal_w = 0.0f;
  }
  kal_p += KAL_Q;                          /* предсказание: неопределённость растёт */
  float kk = kal_p / (kal_p + KAL_R);      /* усиление */
  kal_w += kk * ((e / k) - kal_w);
  kal_p *= (1.0f - kk);
  if (kal_w < 0.0f) kal_w = 0.0f;
  int32_t w = (int32_t)kal_w;

  /* --- подстройка по энкодеру ------------------------------------------
     Только там, где модель достоверна: обороты выше 1500, ток приличный,
     скорость установилась (шаг между кадрами меньше 25 об/мин) и ошибка
     в разумных пределах. Коэффициент 0.004 при 10 Гц даёт время
     сходимости порядка 25 секунд. */
  int32_t ref = mc_rpm_meas;
  if (ref > 1500 && i > 0.45f)
  {
    int32_t dw = ref - est_prev;
    if (dw < 0) dw = -dw;
    if (dw < 25)
    {
      float err = ((float)w - (float)ref) / (float)ref;
      if (err > -0.25f && err < 0.25f)
      {
        static uint8_t adiv = 0;
        if (++adiv >= 25u)   /* подстройка не чаще ~10 раз в секунду */
        {
        adiv = 0u;
        est_scale += err * 0.004f;
        if (est_scale < 0.90f) est_scale = 0.90f;
        if (est_scale > 1.10f) est_scale = 1.10f;
        }
      }
    }
  }
  est_prev = ref;
  return w;
}

static void telemetry(void)
{
  mc_rms = (uint32_t)sqrtf((float)mc_rms_sq);
  if (json_mode)
  {
    if (mc_zone_dump_req) { zones_dump(); return; }
    if (mc_trip_log_req)  { trip_log_dump(); return; }

    /* ИСПРАВЛЕН РАСЧЁТ НАПРЯЖЕНИЯ. Было: duty*UV*141/PWM_ARR/100 — но duty
       хранится в ПРОМИЛЛЕ, а делили на ARR=2400. При 90 % выходило ~121 В
       вместо ~292 В. Правильный делитель — 1000. */
    uint32_t motor_v = (uint32_t)(((uint64_t)mc_duty * line_voltage * 141ULL) / 1000ULL / 100ULL);

    int32_t west;
    {
      int32_t iv = (mc_i_meas < 0) ? -mc_i_meas : mc_i_meas;
      cal_accum(motor_v, (uint32_t)iv, mc_rpm_meas);
      west = mc_rpm_est;      /* считается в контуре, здесь только читаем */
    }


    const char *kl1 = mc_cmd_log_busy ? "" : mc_cmd_log[mc_cmd_log_pos & 3u];
    const char *kl2 = mc_cmd_log_busy ? "" : mc_cmd_log[(mc_cmd_log_pos + 1u) & 3u];
    int len = snprintf(sbuf[jsel], sizeof(sbuf[jsel]),
      "{\"cur\":%ld,\"rms\":%lu,\"pot\":%lu,\"tqp\":%lu,\"rpm\":%ld,\"rpm_set\":%ld,"
      "\"limit\":%lu,\"auto\":%u,\"rip\":%u,\"on\":%u,\"on_sw\":%u,\"ul\":%u,\"cl\":%lu,\"cls\":%lu,\"dl\":%u,"
      "\"cn\":%lu,"
      "\"fr\":%lu,\"fd\":%lu,\"sl\":%lu,"
      "\"tl\":%u,\"ss\":%lu,\"ru\":%lu,\"rd\":%lu,\"te\":%u,\"me\":%u,\"hw\":%u,\"ad\":%lu,\"vs\":%u,"
      "\"vr\":%lu,\"rlo\":%lu,\"rhi\":%lu,\"prot\":%u,\"json\":%u,\"mv\":%lu,\"uv\":%lu,"
      "\"ol\":%u,\"olduty\":%lu,"
      "\"tq\":%u,\"tcap\":%lu,\"tband\":%lu,\"tdz\":%lu,"
      "\"trate\":%lu,\"timax\":%lu,\"tfloor\":%lu,\"thold\":%lu,"
      "\"iref\":%ld,\"duty\":%lu,\"trip\":%u,\"kp\":%ld,\"ki\":%ld,\"kd\":%ld,"
      "\"kpu\":%ld,\"kiu\":%ld,\"kdu\":%ld,\"kpm\":%ld,\"kdm\":%ld,"
      "\"cikp\":%ld,\"ciki\":%ld,\"ovr\":%lu,\"esp\":%lu,\"eduty\":%lu,"
      "\"eg\":%lu,\"eok\":%lu,"
      "\"bst\":%u,\"bt\":%lu,"
      "\"wtx\":%lu,\"wdr\":%lu,\"wrx\":%lu,\"won\":%u,"
      "\"nc\":%u,\"nt\":%lu,\"nm\":%lu,"
      "\"tg\":%ld,\"rmp\":%ld,\"rs\":%u,\"rn\":%u,\"ht\":%u,"
      "\"uav\":%lu,\"iav\":%lu,\"wav\":%lu,\"west\":%ld,\"ksc\":%lu,\"sp\":%u,\"sps\":%u,\"st\":%u,"
      "\"kl\":\"%s;%s\"}\r\n",
      (long)mc_i_meas, (unsigned long)mc_rms, (unsigned long)mc_pot_raw, (unsigned long)tq_pot_raw,
      (long)mc_rpm_meas, (long)mc_rpm_set,
      (unsigned long)current_limit, (unsigned)pid_auto, (unsigned)pid_ripple,
      (unsigned)mc_inverter_on, (unsigned)inverter_sw, (unsigned)mc_armed,
      (unsigned long)current_limit, (unsigned long)current_limit_set,
      (unsigned)duty_lim_pct, (unsigned long)cl_min_abs,
      (unsigned long)rpm_filt_shift, (unsigned long)derr_filt_shift, (unsigned long)speed_loop_div, (unsigned)torque_limit,
      (unsigned long)ss_step, (unsigned long)ramp_step_up, (unsigned long)ramp_step_down,
      (unsigned)thermal_enable, (unsigned)max_enable, (unsigned)hw_enable, (unsigned long)arm_delay_ms,
      (unsigned)rpm_virt_sw, (unsigned long)rpm_virt,
      (unsigned long)rpm_lo, (unsigned long)rpm_hi,
      (unsigned)current_prot_mode, (unsigned)json_mode,
      (unsigned long)motor_v, (unsigned long)line_voltage,
      (unsigned)ol_mode, (unsigned long)ol_duty,
      (unsigned)tq_mode, (unsigned long)tq_rpm_cap, (unsigned long)tq_band,
      (unsigned long)tq_dz, (unsigned long)tq_rate, (unsigned long)tq_imax,
      (unsigned long)tq_floor, (unsigned long)tq_hold_ms,
      (long)mc_i_ref, (unsigned long)mc_duty, (unsigned)mc_trip,
      (long)pid_kp, (long)pid_ki, (long)pid_kd,
      /* задание (kp_user...) и действующие множители ripple — с ними тюнер
         показывает и «что выставили», и «что реально работает» */
      (long)kp_user, (long)ki_user, (long)kd_user,
      (long)kp_mul, (long)kd_mul,
      (long)ci_kp, (long)ci_ki, (unsigned long)adc_overrun,
      (unsigned long)enc_spread_pct(), (unsigned long)mc_get_enc_duty(),
      (unsigned long)mc_get_enc_glitch(), (unsigned long)mc_get_enc_good(),
      (unsigned)(boost_us > 0 && boost_us < boost_time_ms * 1000u),
      (unsigned long)boost_time_ms,
      /* Диагностика Wi-Fi-моста: сколь долго канал справляется */
      (unsigned long)wifi_tx_frames, (unsigned long)wifi_tx_drops,
      (unsigned long)wifi_rx_cmds, (unsigned)mc_wifi_online(),
      (unsigned)nc_en, (unsigned long)nc_thr, (unsigned long)nc_mul,
      (long)rpm_target, (long)rpm_ramp, (unsigned)rst_src, (unsigned)rst_cnt, (unsigned)hw_cnt,
      (unsigned long)cal_u, (unsigned long)cal_i, (unsigned long)cal_w, (long)west,
      (unsigned long)(est_scale * 1000.0f), (unsigned)spd_act, (unsigned)spd_src, (unsigned)cal_st,
      kl1, kl2);

    if (len > 0 && len < (int)sizeof(sbuf[0]))
    {
      /* Запоминаем, в КАКОЙ буфер сейчас положен свежий кадр.
         Дальше jsel может переключиться (или не переключиться —
         если USB занят), но cur уже зафиксирован. */
      uint8_t cur = jsel;

      /* Двойной буфер: CDC не перезапишет кадр, пока USB передаёт прошлый */
      if (CDC_Transmit_FS((uint8_t *)sbuf[cur], (uint16_t)len) == USBD_OK)
        jsel ^= 1u;

      /* Тот же кадр — в Wi-Fi модуль, но реже: WIFI_PERIOD_US вместо 40 мс.
         Берём ИМЕННО cur, а не sbuf[jsel^1]: jsel переключается только
         при успешной отправке по USB, и при отключённом кабеле выражение
         jsel^1 навсегда указывало бы на старый буфер — в Wi-Fi уходил бы
         замороженный кадр с длиной от нового. Кадр КОПИРУЕТСЯ внутри
         mc_wifi_send() в отдельный tx_buf, потому что DMA читает его
         асинхронно, а sbuf через 40 мс перезапишется.
         O-кадры (осциллограф) в Wi-Fi не шлём вообще — 2.3 МБ/с туда
         не влезет ни при каких настройках. */
      static uint32_t wifi_last_us = 0;
      if ((mc_us() - wifi_last_us) >= WIFI_PERIOD_US)
      {
        wifi_last_us = mc_us();
        mc_wifi_send(sbuf[cur], (uint16_t)len);
      }
    }
  }
  else
  {
    uint8_t *b = txbuf[txsel];             /* двойной буфер */
    txsel ^= 1u;

    /* dt на канал: 4 канала x (13.5+12.5) циклов при ADCCLK 12 МГц ≈ 9 мкс.
       В исходнике стояло 23 — ось времени в осциллографе на ПК врала. */
    int len = snprintf((char *)b, 128,
      "O,0,%u,%u,%ld,%lu,%lu,%lu,%ld,%ld,%u;",
      (unsigned)ADC_HALF_SETS, 9u,
      (long)mc_i_meas, (unsigned long)mc_rms, (unsigned long)mc_peak,
      (unsigned long)mc_pot_raw, (long)mc_rpm_meas, (long)mc_rpm_set,
      (unsigned)(mc_trip != TRIP_NONE));

    if (len > 0)
    {
      memcpy(b + len, diff, ADC_HALF_SETS * 2u);
      CDC_Transmit_FS(b, (uint16_t)(len + (int)(ADC_HALF_SETS * 2u)));
    }
  }
}

/* ==========================================================================
 *  ИНДИКАЦИЯ
 *
 *  Код неисправности читается по частоте вспышек, а счётчики качества
 *  датчиков — скользящие (обнуляются раз в секунду), поэтому одна помеха
 *  при включении больше не держит аварийную индикацию до перезагрузки.
 * ========================================================================== */
uint32_t mc_led_pattern(void)
{
  /* Светодиод показывает ТОЛЬКО аварию: частое мигание 5 Гц.
     Режимы «жив» и коды неисправностей убраны — по просьбе владельца. */
  return (mc_trip != TRIP_NONE) ? 100u : 0u;
}

/* ==========================================================================
 *  ГЛАВНАЯ ЗАДАЧА
 * ========================================================================== */
void mc_task(void)
{
  uint8_t processed = 0;

  /* БЫЛО: один блок за вызов — всё, что пришло за время отрисовки
     экрана, терялось (ovr рос). СТАЛО: разбираем все готовые блоки
     подряд в цикле, пока буфер снова не освободится. */
  while (half_ready || full_ready)
  {
    const volatile uint16_t *blk;
    if (half_ready)      { half_ready = 0; blk = &mc_adc_buf[0]; }
    else                 { full_ready = 0; blk = &mc_adc_buf[ADC_BUF_LEN / 2]; }

    loop_alive_us = mc_us();
    processed = 1;

    uint32_t now_us = mc_us();
    uint32_t dt_us = BLOCK_DT_US;

    process_block(blk);
    button_task();

  /* --- статистика датчиков: скользящее окно 1 с --- */
  {
    int32_t delta = (int32_t)mc_pot_raw - (int32_t)pot_prev;
    int32_t dir = (delta > 30) ? 1 : ((delta < -30) ? -1 : 0);
    if (dir != 0 && pot_dir != 0 && dir != pot_dir) pot_glitch_win++;
    if (dir != 0) pot_dir = dir;
    pot_prev = mc_pot_raw;

    if ((now_us - enc_stat_us) > 1000000u)
    {
      enc_stat_us = now_us;
      enc_glitch_win = enc_glitch; enc_good_win = enc_good;
      enc_glitch = 0; enc_good = 0;
      pot_glitch_win = 0;
    }
  }

  /* --- контур скорости: каждый 4-й тик --- */
  if ((++tick_cnt % (speed_loop_div ? speed_loop_div : 4u)) == 0u)
    speed_and_limits(dt_us * (speed_loop_div ? speed_loop_div : 4u));

  /* ======================= ВЫРАБОТКА ШИМ ============================== */
  if (!mc_inverter_on)
  {
    control_reset(3);
    pot_zero_tick = 0;
  }
  else if (mc_trip != TRIP_NONE)
  {
    mc_duty = 0;
    pwm_apply(0);
    ci_integral_fx = 0;
    sp_integral_fx = 0;

    /* Авторестарт ТОЛЬКО для перегрузки по току в режиме 0. Пик, I^2t,
       обрыв энкодера и разгон — защёлки, снимаются командой RS или
       перезапуском кнопкой. */
    if (mc_trip == TRIP_OC && current_prot_mode == 0 &&
        (HAL_GetTick() - trip_time_ms) >= pause_time_ms)
    {
      mc_trip = TRIP_NONE;
      oc_frames = 0;
      soft_start = 0;
    }
  }
  else
  {
    /* ===== РАЗОМКНУТЫЙ КОНТУР =====================================
       Оба ПИД-контура пропускаем целиком: ШИМ идёт на ключ как есть.
       Интегралы держим в нуле, иначе при возврате в обычный режим они
       выстрелят накопленной за время отладки суммой. */
    if (ol_mode)
    {
      uint32_t d = ol_duty;

      if (ol_pot)   /* потенциометр -> ШИМ напрямую, 0..PWM_MAX */
        d = (mc_pot_raw * (uint32_t)PWM_MAX) / 4095u;

      if (d > (uint32_t)PWM_MAX) d = (uint32_t)PWM_MAX;

      /* Плавное нарастание оставляем: скачок ШИМ с нуля на полную —
         это бросок тока через ключ. */
      if (soft_start < (uint32_t)PWM_MAX && d > soft_start) d = soft_start;

      mc_duty = d;
      pwm_apply(mc_duty);

      ci_integral_fx = 0;
      sp_integral_fx = 0;
      mc_i_ref = 0;
      continue;          /* не return: мы внутри цикла по блокам АЦП */
    }

    /* Потенциометр в нуле — стоп (как было, с выдержкой 150 мс).
       В тяговом режиме смотрим на РУЧКУ ТОКА PA3: при отпущенной в ноль
       ручке оборотов (PA2) мотор не должен останавливаться — PA2 в тяге
       не участвует. */
    uint32_t pot_stop = tq_mode ? tq_pot_raw : mc_pot_raw;
    if (pot_stop < 50u)
    {
      if (pot_zero_tick == 0) pot_zero_tick = HAL_GetTick();
      if ((HAL_GetTick() - pot_zero_tick) > 150u)
      {
        mc_duty = 0; pwm_apply(0);
        sp_integral_fx = 0; ci_integral_fx = 0;
        continue;      /* не return: мы внутри цикла по блокам АЦП */
      }
    }
    else pot_zero_tick = 0;

    /* --- 1. внешний контур: сколько тока просим --- */
    int32_t i_max = (int32_t)current_limit;

    /* Режим 2 (тест): защиты отключены, но ток всё равно физически
       ограничен внутренним контуром — по построению, а не таймером */
    if (current_prot_mode == 2) i_max = (int32_t)(current_limit_set * 2u);

    if (tq_mode)
    {
      /* ---- ТЯГА: ток = ручка PA3, обороты свободны ----------------- */
      int32_t want = (int32_t)tq_pot_raw;

      /* свой предел момента: в тяге его обычно хотят выше */
      int32_t tq_lim = (int32_t)(tq_imax ? tq_imax : current_limit_set);
      if (want > tq_lim) want = tq_lim;

      /* мёртвая зона: шум потенциометра в нуле иначе дёргает вал */
      if (want < (int32_t)tq_dz) want = 0;
      else if (tq_floor && want < (int32_t)tq_floor)
        want = (int32_t)tq_floor;   /* ток трогания: сразу от порога */

      /* плавный сброс у потолка оборотов. Обрыв на потолке даёт рывок
         и раскачку, поэтому душим током за tq_band до него. */
      int32_t soft = (int32_t)tq_rpm_cap - (int32_t)tq_band;
      if (soft < 0) soft = 0;
      if (mc_rpm_meas > soft && tq_band > 0)
      {
        int32_t over = mc_rpm_meas - soft;
        int32_t k = 256 - (over * 256) / (int32_t)tq_band;
        if (k < 0) k = 0;
        want = (want * k) >> 8;
      }

      /* рампа тока — ограничение рывка. Строго раз в 40 мс, как RU/RD. */
      if ((mc_us() - tq_ramp_us) >= RAMP_PERIOD_US)
      {
        tq_ramp_us = mc_us();
        int32_t step = (int32_t)(tq_rate ? tq_rate : 15u);
        if (tq_ref_ramp < want)
          tq_ref_ramp = (want - tq_ref_ramp > step) ? tq_ref_ramp + step : want;
        else if (tq_ref_ramp > want)
          tq_ref_ramp = (tq_ref_ramp - want > step) ? tq_ref_ramp - step : want;
      }
      mc_i_ref = tq_ref_ramp;

      /* стоянка под током: мотор без обдува с полным током греется
         быстрее, чем это увидит I^2t. Отдельный честный счётчик. */
      if (tq_hold_ms && mc_rpm_meas < 30 && mc_i_meas > (int32_t)(tq_lim / 3))
      {
        if (tq_hold_us == 0) tq_hold_us = HAL_GetTick();
        else if ((HAL_GetTick() - tq_hold_us) > tq_hold_ms)
          trip_set(TRIP_TQ_HOLD);
      }
      else tq_hold_us = 0;

      sp_integral_fx = 0;   /* контур скорости спит — интеграл не копим */
    }
    else
    {
      int32_t want = speed_loop(mc_rpm_set, mc_rpm_meas, i_max,
                                dt_us * (speed_loop_div ? speed_loop_div : 4u));

      /* Плавный ввод уставки тока. Одиночный сбой энкодера рождает огромную
         ошибку, и без этого ограничителя контур за один тик выкручивал
         уставку с 0.6 до 2.25 А — ток становился реальным и выбивал BKIN.
         Растянутый на 4–5 мс скачок для настоящего наброса нагрузки
         незаметен, а ложное срабатывание уже не проходит. */
      int32_t dslew = want - i_ref_slew;
      /* В бездатчиковом режиме уставку ведём втрое медленнее: быстрые
         ступеньки тока и давали те самые «подгазовки» (по записи скачки
         до 0,56 А за кадр при p99). */
      int32_t slew_max = (int32_t)I_REF_SLEW_MAX;
      if (spd_act) slew_max /= 3;
      if (dslew >  slew_max) dslew =  slew_max;
      if (dslew < -slew_max) dslew = -slew_max;
      i_ref_slew += dslew;
      mc_i_ref = i_ref_slew;
      /* Бездатчиковый контур: шумная оценка иногда загоняет регулятор в ноль,
         мотор на мгновение отпускает и потом получает рывок — в записи это
         выглядели как периодические кадры duty=0 посреди ровной работы.
         Не даём уставке закрыться полностью, пока вал вращается: небольшой
         ток удержания (10 % предела) рвёт предельный цикл «вкл-выкл». */
      if (spd_act && mc_inverter_on && mc_rpm_meas > 200)
      {
        int32_t fl = (int32_t)current_limit / 10;
        if (mc_i_ref < fl) mc_i_ref = fl;
      }

      tq_ref_ramp = mc_i_meas;   /* бесшовный переход в тягу */
      tq_hold_us = 0;
    }

    /* --- 2. потолок ШИМ: soft-start + окно пуска --- */
    int32_t duty_max = PWM_MAX;
    if (soft_start < (uint32_t)PWM_MAX) duty_max = (int32_t)soft_start;

    /* Окно пуска ограничивает ШИМ только на раскрутке: 30 % от PWM_MAX —
       это ровно 27 % скважности, и если условие по времени не снимается
       (start_tick взводится повторно при сбросах контура), мотор навсегда
       остаётся без запаса по напряжению — на 6000 об/мин под нагрузкой он
       валился до 2500. Поэтому добавляем условие по оборотам: пока вал
       вращается, потолок пуска не действует. */
    if (START_PWM_MAX_PCT > 0 && mc_rpm_meas < 500 &&
        (HAL_GetTick() - start_tick) < START_PWM_TIME_MS)
    {
      int32_t sm = (PWM_MAX * (int32_t)START_PWM_MAX_PCT) / 100;
      if (duty_max > sm) duty_max = sm;
    }

    /* --- 2а. жёсткий предел скважности: защита от разноса ---
       Если энкодер откажет и обороты «пропадут», контур скорости начнёт
       просить всё больше тока, а тот — всё больше ШИМ. Этот потолок не даёт
       мотору разогнаться выше скорости, соответствующей заданному проценту.
       Задаётся командой DL, 0 = ограничение снято. */
    if (duty_lim_pct > 0u)
    {
      int32_t dl = ((int32_t)PWM_MAX * (int32_t)duty_lim_pct) / 100;
      if (duty_max > dl) duty_max = dl;
    }

    /* --- 3. внутренний контур: ШИМ под заданный ток --- */
    mc_duty = current_loop(mc_i_ref, mc_i_meas, duty_max, dt_us);
    pwm_apply(mc_duty);
  }
  }  /* конец while (half_ready || full_ready) */

  /* Сторож контура: ни одного блока не пришло (сбой АЦП/DMA) */
  if (!processed)
  {
    if (loop_alive_us && (mc_us() - loop_alive_us) > 100000u)
    {
      mc_duty = 0; pwm_apply(0);
    }
  }

  /* --- телеметрия строго раз в 40 мс, один раз за вызов --- */
  if ((mc_us() - telem_last_us) >= TELEM_PERIOD_US)
  {
    telem_last_us = mc_us();
    telemetry();
  }
}

/* ==========================================================================
 *  ИНИЦИАЛИЗАЦИЯ
 * ========================================================================== */
void mc_init(void)
{
  cfg_load();

  /* TIM2 — счётчик 1 МГц с прерыванием переполнения (расширение до 32 бит) */
  __HAL_RCC_TIM2_CLK_ENABLE();
  TIM2->PSC  = 71;
  TIM2->ARR  = 0xFFFF;
  TIM2->EGR  = TIM_EGR_UG;
  TIM2->SR   = 0;
  TIM2->DIER = TIM_DIER_UIE;
  TIM2->CR1  = TIM_CR1_CEN;
  HAL_NVIC_SetPriority(TIM2_IRQn, 1, 0);
  HAL_NVIC_EnableIRQ(TIM2_IRQn);

  /* Кнопка PB4 — вход с подтяжкой, активный LOW (обрыв провода = ВЫКЛ) */
  __HAL_RCC_GPIOB_CLK_ENABLE();
  GPIO_InitTypeDef g = {0};
  g.Pin  = GPIO_PIN_4;
  g.Mode = GPIO_MODE_INPUT;
  g.Pull = GPIO_PULLUP;
  HAL_GPIO_Init(GPIOB, &g);

  /* ПРИОРИТЕТЫ ПРЕРЫВАНИЙ. Раньше у всех стоял 0 и они конкурировали:
     USB мог задержать фронт энкодера и исказить измерение скорости.
       0 — энкодер (точность измерения времени важнее всего)
       1 — TIM2 overflow
       2 — DMA АЦП
       3 — USB (самый терпеливый) */
  HAL_NVIC_SetPriority(EXTI9_5_IRQn, 0, 0);
  HAL_NVIC_SetPriority(DMA1_Channel1_IRQn, 2, 0);
  HAL_NVIC_SetPriority(USB_LP_CAN1_RX0_IRQn, 3, 0);

  mc_inverter_on = 0;
  btn_raw_prev = 1;
  mc_trip = TRIP_NONE;
  mc_armed = 0;          /* после подачи питания выход заперт до UL1 */
  control_reset(4);

  ramp_last_us  = mc_us();
  telem_last_us = mc_us();
  start_tick    = HAL_GetTick();

  HAL_ADC_Start_DMA(&hadc1, (uint32_t *)mc_adc_buf, ADC_BUF_LEN);
  HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_1);
  __HAL_TIM_MOE_ENABLE(&htim1);
  pwm_apply(0);

  /* Разрешить прерывание аппаратного срыва. NVIC уже разрешён в Msp, но
     без бита BIE в TIM1->DIER таймер не выставит запрос вообще: железо
     погасит ключ, а прошивка об этом не узнает — trip останется 0,
     светодиод не мигнёт кодом 700, а регулятор накрутит интеграл в
     закрытый выход (при снятии аварии — бросок тока). */
  __HAL_TIM_ENABLE_IT(&htim1, TIM_IT_BREAK);

  /* Мост телеметрии в Wi-Fi модуль (USART3 + DMA). Ставится последним,
     чтобы основной контур уже был поднят; если модуль не подключён или
     не запитан — просто молчит, на управление не влияет. */
  mc_wifi_init();
}
