/*
 * 2040gen_v3.cpp — многочастотный генератор RP2040 с предварительным расчётом PLL-групп.
 *
 * Основа:
 * RU0AOG, RP2040_Climate_Beacon/src/vfo/vfo_1tone.cpp
 * https://github.com/ru0aog/RP2040_Climate_Beacon
 *
 * Изменено 2026-12-13:
 * - сохранён тракт PLL_USB -> GPOUT и общий MASH 1-1;
 * - сохранён поиск PLL/GPOUT-параметров;
 * - добавлены предварительный расчёт до 10 частот и распределение по PLL-группам;
 * - добавлены режимы PRBS-дизеринга с выбором в скетче;
 * - удалены VFO, FSK, Serial-диагностика и внешние core_sync/LED-зависимости;
 * - Core 1 обслуживается слабой loop1() от библиотеки;
 * - парковка Core 1 для перенастройки PLL реализована внутри библиотеки.
 *
 * Лицензия: GNU AGPL-3.0. См. LICENSE в этом каталоге.
 */

#define DDS_V3_LIBRARY_BUILD
#include "2040gen_v3.h"

#include <math.h>
#include <limits.h>
#include <string.h>

#include "pico/stdlib.h"
#include "hardware/clocks.h"
#include "hardware/pll.h"
#include "hardware/gpio.h"
#include "hardware/vreg.h"
#include "hardware/structs/clocks.h"
#include "hardware/structs/pll.h"
#include "hardware/structs/ssi.h"
#include "hardware/sync.h"

// ---------------------------------------------------------------------------
// Параметры, сохранённые из vfo_1tone
// ---------------------------------------------------------------------------

#define DDS_XOSC_HZ         RP2040GEN_XOSC_HZ
#define DDS_SYS_HZ          192000000u
#define DDS_SYS_FBDIV       96u
#define DDS_SYS_P1          6u
#define DDS_SYS_P2          1u
#define DDS_SYS_VSEL        VREG_VOLTAGE_1_15

#define DDS_USB_HZ          48000000u
#define DDS_ADC_HZ          48000000u
#define DDS_RTC_HZ          46875u

#define DDS_FREQ_MIN_HZ     499u
#define DDS_FREQ_MAX_HZ     255000000u

#define DDS_VCO_MIN_HZ      400000000ULL
#define DDS_VCO_MAX_HZ      3500000000ULL
#define DDS_PLL_OUT_MAX     752000000ULL
#define DDS_CLEAN_ERR_HZ    10
#define DDS_MAX_FREQUENCIES 10
#define DDS_MAX_PLL_GROUPS  10
#define DDS_MAX_CANDIDATES  19

struct DdsPllConfig {
    uint32_t refdiv;
    uint32_t fbdiv;
    uint32_t p1;
    uint32_t p2;
    uint32_t gpout_div_q8;
    uint32_t dither_step;
};

struct DdsPlan {
    DdsPllConfig pll;
    uint32_t f_act_hz;
    int32_t err_hz;
    bool clean;
    bool valid;
};

struct DdsTone {
    DdsPlan plan;
    uint8_t group;
};

struct DdsGroup {
    DdsPllConfig pll;
    bool valid;
};

static DdsTone dds_tones[DDS_MAX_FREQUENCIES];
static DdsGroup dds_groups[DDS_MAX_PLL_GROUPS];
static uint8_t dds_tone_count = 0;
static uint8_t dds_group_count = 0;
static int8_t dds_active_group = -1;
static bool dds_plan_ready = false;

// ---------------------------------------------------------------------------
// Состояние генератора
// ---------------------------------------------------------------------------

static volatile bool dds_inited = false;
static volatile bool dds_running = false;
static uint8_t dds_pin = 21;
static clock_handle_t dds_clk_idx = clk_gpout0;
static bool dds_output_selected = false;
static bool dds_gpio_muxed = false;

static volatile uint32_t dds_target_div_q8 = 256;
static volatile uint32_t dds_target_step = 0;
static volatile bool dds_tone_changed = false;
static volatile bool dds_dither_reset = false;


// Сигналы для безопасной остановки Core 1 во время перестройки PLL_SYS.
static volatile bool dds_core1_ready = false;
static volatile bool dds_core1_pause_request = false;
static volatile bool dds_core1_paused = false;

// По умолчанию используется исходный MASH 1-1.
// Настройка из пользовательского заголовка заменяет этот обработчик до setup().
// prev1/prev2 соответствуют двум битам PRBS перед seed 0x7FFFFFFF.
static DdsV3MashState dds_mash_state = { 0u, 0u, 0u, 0x7FFFFFFFu, 1u, 1u };
static bool dds_mash_enabled = true;
static DdsV3DitherSource dds_dither_source = nullptr;
static int8_t dds_mash_min_corr = -1;
static int8_t dds_mash_max_corr = 2;

extern "C" void dds_v3_register_mash_config(
    bool enabled, DdsV3DitherSource source,
    int8_t min_corr, int8_t max_corr) {
    dds_mash_enabled = enabled;
    dds_dither_source = source;
    dds_mash_min_corr = min_corr;
    dds_mash_max_corr = max_corr;
}

// Общая ступень MASH 1-1. phase_dither — знаковая добавка
// к первому аккумулятору с учётом переполнения и заёма.
extern "C" int32_t dds_v3_mash_11_tick(
    DdsV3MashState* state, uint32_t step, int32_t phase_dither) {
    uint32_t phase = state->acc1 + step;
    int32_t carry1 = (phase < state->acc1) ? 1 : 0;

    if (phase_dither > 0) {
        const uint32_t next = phase + (uint32_t)phase_dither;
        if (next < phase) ++carry1;
        phase = next;
    } else if (phase_dither < 0) {
        const uint32_t amount = (uint32_t)(-phase_dither);
        if (phase < amount) --carry1;
        phase -= amount;
    }
    state->acc1 = phase;

    const uint32_t acc2_next = state->acc2 + state->acc1;
    const uint32_t carry2 = (acc2_next < state->acc2) ? 1u : 0u;
    state->acc2 = acc2_next;

    const int32_t corr =
        carry1 + (int32_t)carry2 - (int32_t)state->carry2_prev;
    state->carry2_prev = carry2;
    return corr;
}

// ---------------------------------------------------------------------------
// Core 1: автоматический MASH-сервис и парковка на время инициализации
// ---------------------------------------------------------------------------

void __not_in_flash_func(dds_poll)(void) {    
    if (!dds_running) return;    
    
    static uint32_t l_div_q8 = 256;
    static uint32_t l_step = 0;
    static uint32_t poll_cnt = 0;
    static volatile uint32_t* div_reg = nullptr;
    if (div_reg == nullptr) {    
        div_reg = &clocks_hw->clk[dds_clk_idx].div;    
    }    
    
    // Разряженный опрос смены тона (раз в 64 итерации — как в tg_poll)    
    if ((poll_cnt & ((1u << 6) - 1u)) == 0u) {    
        if (__builtin_expect(dds_tone_changed, 0)) {      
            div_reg  = &clocks_hw->clk[dds_clk_idx].div;      
            l_div_q8 = dds_target_div_q8;      
            l_step   = dds_target_step;      
            if (dds_dither_reset) {
                dds_mash_state.acc1 = 0;
                dds_mash_state.acc2 = 0;
                dds_mash_state.carry2_prev = 0;
                dds_dither_reset = false;
            }
            if (!dds_mash_enabled || !l_step) *div_reg = l_div_q8;
            dds_tone_changed = false;    
        }    
    }    
    poll_cnt++;    
    
    if (!l_step || !dds_mash_enabled) return;

    const int32_t phase_dither = dds_dither_source
        ? dds_dither_source(&dds_mash_state) : 0;
    const int32_t corr =
        dds_v3_mash_11_tick(&dds_mash_state, l_step, phase_dither);

    // Для MASH + PRBS corr находится в пределах -2..+2;
    // планировщик оставляет запас в DIV под эти поправки.
    int32_t div = (int32_t)l_div_q8 + corr;  
    if (div < 512) div = 512;         // дробь при int<2 запрещена  
    if (div > 0xFFFFFF) div = 0xFFFFFF;  
    *div_reg = (uint32_t)div;  
}    
  


void __not_in_flash_func(loop1)(void) __attribute__((weak));

void __not_in_flash_func(loop1)(void) {
    dds_core1_ready = true;

    if (dds_core1_pause_request) {
        dds_core1_paused = true;
        while (dds_core1_pause_request) {
            tight_loop_contents();
        }
        dds_core1_paused = false;
    }

    if (dds_running) {
        dds_poll();
    } else {
        sleep_ms(1);
    }
}

static bool wait_core1_flag(volatile bool* flag, bool expected, uint32_t timeout_us) {
    const uint32_t started = time_us_32();

    while (*flag != expected) {
        if ((uint32_t)(time_us_32() - started) >= timeout_us) {
            return false;
        }
        tight_loop_contents();
    }
    return true;
}

static bool dds_pause_core1(void) {
    if (!dds_core1_ready) return false;
    dds_core1_pause_request = true;
    if (wait_core1_flag(&dds_core1_paused, true, 250000u)) return true;
    dds_core1_pause_request = false;
    return false;
}

static void dds_resume_core1(void) {
    dds_core1_pause_request = false;
    wait_core1_flag(&dds_core1_paused, false, 250000u);
}

// ---------------------------------------------------------------------------
// GPOUT: соответствие выводов тактовым каналам RP2040
// ---------------------------------------------------------------------------

static bool dds_output_for_index(
    uint8_t output_idx, uint8_t* pin, clock_handle_t* clk_idx
) {
    switch (output_idx) {
        case 0: *pin = 21; *clk_idx = clk_gpout0; return true;
        case 1: *pin = 23; *clk_idx = clk_gpout1; return true;
        case 2: *pin = 24; *clk_idx = clk_gpout2; return true;
        case 3: *pin = 25; *clk_idx = clk_gpout3; return true;
        default: return false;
    }
}

// ---------------------------------------------------------------------------
// Перестройка системного PLL. Код выполняется из RAM.
// ---------------------------------------------------------------------------

static void __not_in_flash_func(dds_set_flash_div)(uint32_t clk_sys_hz) {
    const uint32_t FLASH_SAFE_MAX_HZ = 48000000u;
    uint32_t baud = (clk_sys_hz + FLASH_SAFE_MAX_HZ - 1) / FLASH_SAFE_MAX_HZ;

    baud = (baud + 1u) & ~1u;
    if (baud < 2u) baud = 2u;
    if (baud > 34u) baud = 34u;

    ssi_hw->ssienr = 0;
    ssi_hw->baudr = baud;
    ssi_hw->ssienr = 1;
}

static bool __not_in_flash_func(dds_set_pll_sys)(
    uint32_t fbdiv, uint32_t p1, uint32_t p2, uint32_t out_hz
) {
    const uint32_t xosc = DDS_XOSC_HZ;

    clock_configure(
        clk_sys,
        CLOCKS_CLK_SYS_CTRL_SRC_VALUE_CLKSRC_CLK_SYS_AUX,
        CLOCKS_CLK_SYS_CTRL_AUXSRC_VALUE_XOSC_CLKSRC,
        xosc,
        xosc
    );

    pll_init(pll_sys, 1, xosc * fbdiv, p1, p2);

    uint32_t timeout = 20000;
    while (!(pll_sys_hw->cs & PLL_CS_LOCK_BITS) && --timeout) {
        tight_loop_contents();
    }
    if (!timeout) return false;

    dds_set_flash_div(out_hz);

    clock_configure(
        clk_sys,
        CLOCKS_CLK_SYS_CTRL_SRC_VALUE_CLKSRC_CLK_SYS_AUX,
        CLOCKS_CLK_SYS_CTRL_AUXSRC_VALUE_CLKSRC_PLL_SYS,
        out_hz,
        out_hz
    );

    busy_wait_us(10);
    return true;
}

// ---------------------------------------------------------------------------
// Перенастройка PLL_USB прямой записью регистров — исходная логика
// ---------------------------------------------------------------------------

static bool __not_in_flash_func(dds_set_pll_usb)(
    const DdsPllConfig* cfg, uint32_t* out_hz
) {
    const uint32_t xosc = DDS_XOSC_HZ;
    const uint32_t refdiv = (cfg->refdiv == 0) ? 1u : cfg->refdiv;

    const uint32_t ints = save_and_disable_interrupts();

    pll_usb_hw->pwr = PLL_PWR_PD_BITS | PLL_PWR_VCOPD_BITS |
                      PLL_PWR_POSTDIVPD_BITS | PLL_PWR_DSMPD_BITS;

    pll_usb_hw->fbdiv_int = cfg->fbdiv;
    pll_usb_hw->cs = (pll_usb_hw->cs & ~PLL_CS_REFDIV_BITS) |
                     (refdiv << PLL_CS_REFDIV_LSB);
    pll_usb_hw->prim = (cfg->p1 << PLL_PRIM_POSTDIV1_LSB) |
                       (cfg->p2 << PLL_PRIM_POSTDIV2_LSB);

    pll_usb_hw->pwr = PLL_PWR_POSTDIVPD_BITS | PLL_PWR_DSMPD_BITS;

    uint32_t timeout = 100000;
    while (!(pll_usb_hw->cs & PLL_CS_LOCK_BITS) && --timeout) {
        tight_loop_contents();
    }

    if (!timeout) {
        restore_interrupts(ints);
        return false;
    }

    pll_usb_hw->pwr = 0;
    restore_interrupts(ints);

    *out_hz = (uint32_t)((uint64_t)xosc * cfg->fbdiv /
                         ((uint64_t)refdiv * cfg->p1 * cfg->p2));
    return true;
}

// ---------------------------------------------------------------------------
// Единый расчёт PLL_USB + GPOUT для заданной частоты.
// Поиск PLL и построение PLL-групп используют одну и ту же функцию.
// ---------------------------------------------------------------------------

// Минимальный делитель в формате Q8.
// Выше 40 МГц разрешаем D >= 2; ниже сохраняем ограничение,
// защищающее от чрезмерно большого шага одного LSB для FSK.
static uint32_t dds_min_div_q8(uint32_t freq_hz) {
    uint32_t d_min;

    if (freq_hz >= 40000000u) {
        d_min = 2u;
    } else {
        d_min = (uint32_t)(DDS_PLL_OUT_MAX / freq_hz);
        if (d_min > 16u) d_min = 16u;
        if (d_min < 2u) d_min = 2u;
    }

    return d_min * 256u;
}

// Оценка с лексикографическим приоритетом:
// 1) чистый статический тон с ошибкой <= DDS_CLEAN_ERR_HZ;
// 2) минимальная абсолютная ошибка в герцах;
// 3) отсутствие нежелательного CLEAN + активный MASH;
// 4) минимальное отклонение MASH step от ближайшего целого узла.
//
// Вес ошибки выбран так, чтобы 1 Гц всегда был важнее любой разницы MASH.
static uint64_t dds_plan_score(const DdsPlan* p) {
    const uint64_t ae = (p->err_hz < 0)
        ? (uint64_t)(-(int64_t)p->err_hz)
        : (uint64_t)p->err_hz;

    const uint64_t step = p->pll.dither_step;
    const uint64_t step_dist =
        (step < (0xFFFFFFFFULL - step)) ? step : (0xFFFFFFFFULL - step);

    const bool clean_static =
        p->clean && (p->pll.dither_step == 0u) &&
        (ae <= DDS_CLEAN_ERR_HZ);

    const uint64_t clean_preference = clean_static ? 0ULL : (1ULL << 56);
    const uint64_t clean_dither_penalty =
        (p->clean && p->pll.dither_step != 0u) ? (1ULL << 30) : 0ULL;

    // Максимальный MASH-штраф меньше веса 1 Гц ошибки:
    // точность несущей всегда имеет приоритет над качеством дизеринга.
    return clean_preference +
           (ae * (1ULL << 31)) +
           clean_dither_penalty +
           (step_dist >> 14);
}

// Рассчитать оптимальный делитель и MASH для одной частоты
// на уже заданной конфигурации PLL_USB.
static DdsPlan dds_plan_on_pll(uint32_t freq_hz, const DdsPllConfig* pll) {
    DdsPlan best;
    memset(&best, 0, sizeof(best));

    if (!freq_hz || !pll || !pll->refdiv || !pll->fbdiv ||
        !pll->p1 || !pll->p2) {
        return best;
    }

    // Та же целочисленная формула, что и в dds_set_pll_usb().
    const uint64_t xosc = DDS_XOSC_HZ;
    const uint64_t pll_den =
        (uint64_t)pll->refdiv * pll->p1 * pll->p2;
    const uint64_t pll_num = xosc * pll->fbdiv;

    // Проверяем предел по точному отношению, до целочисленного деления.
    if (pll_num > (uint64_t)DDS_PLL_OUT_MAX * pll_den) return best;

    const uint64_t pll_out = pll_num / pll_den;
    if (!pll_out) return best;

    const uint64_t fl = (pll_out * 256ULL) / freq_hz;
    const uint64_t candidates[4] = {
        fl,
        fl + 1ULL,
        fl & ~0xFFULL,
        (fl & ~0xFFULL) + 256ULL
    };

    const double ideal = (double)pll_out * 256.0 / (double)freq_hz;
    const uint32_t min_div_q8 = dds_min_div_q8(freq_hz);
    uint64_t best_score = UINT64_MAX;

    for (uint8_t i = 0; i < 4; ++i) {
        uint64_t dq8 = candidates[i];

        if (dq8 < 256ULL || dq8 > 0xFFFFFFULL) continue;

        double rem = ideal - (double)dq8;
        uint32_t step = 0;

        if (rem >= 1.0 - 1e-9) {
            ++dq8;
            if (dq8 > 0xFFFFFFULL) continue;
        } else if (rem > 0.0) {
            step = (uint32_t)(rem * 4294967296.0 + 0.5);
            if (!step) step = 1u;
        }

        // Snap-to-clean: малый остаток не требует MASH-дизеринга.
        if (step < (1u << 26)) {
            step = 0;
        } else if (step > (0xFFFFFFFFu - (1u << 26))) {
            ++dq8;
            if (dq8 > 0xFFFFFFULL) continue;
            step = 0;
        }

        if (!dds_mash_enabled) step = 0;

        // При активном MASH оставляем запас под возможные поправки DIV.
        if (step) {
            const uint64_t low_margin =
                (dds_mash_min_corr < 0) ? (uint64_t)(-dds_mash_min_corr) : 0ULL;
            const uint64_t high_margin =
                (dds_mash_max_corr > 0) ? (uint64_t)dds_mash_max_corr : 0ULL;
            const uint64_t div_min = (uint64_t)min_div_q8 + low_margin;
            const uint64_t div_max = 0xFFFFFFULL - high_margin;
            if (dq8 < div_min || dq8 > div_max) continue;
        } else {
            if (dq8 < min_div_q8 || dq8 > 0xFFFFFFULL) continue;
        }
        if ((dq8 & 0xFFu) && dq8 < 512ULL) continue;

        const double eff = (double)dq8 +
                           (double)step / 4294967296.0;
        const uint32_t actual =
            (uint32_t)((double)pll_out * 256.0 / eff + 0.5);
        const int64_t err64 = (int64_t)actual - (int64_t)freq_hz;
        const uint64_t abs_err = (err64 < 0)
            ? (uint64_t)(-err64)
            : (uint64_t)err64;

        if (abs_err > 20000ULL) continue;

        DdsPlan plan;
        memset(&plan, 0, sizeof(plan));
        plan.pll = *pll;
        plan.pll.gpout_div_q8 = (uint32_t)dq8;
        plan.pll.dither_step = step;
        plan.f_act_hz = actual;
        plan.err_hz = (int32_t)err64;
        plan.clean = ((dq8 & 0xFFu) == 0u);
        plan.valid = true;

        const uint64_t score = dds_plan_score(&plan);
        if (score < best_score) {
            best = plan;
            best_score = score;
        }
    }

    return best;
}

// Перебор конфигураций PLL_USB. Все варианты делителя и MASH
// рассчитываются только в dds_plan_on_pll(), без дублирования формул.
DdsPlan dds_find_nearest(uint32_t freq_hz) {
    DdsPlan best;
    memset(&best, 0, sizeof(best));

    if (!freq_hz) return best;

    const uint64_t xosc = DDS_XOSC_HZ;
    uint64_t best_score = UINT64_MAX;

    for (uint32_t refdiv = 1; refdiv <= 63; ++refdiv) {
        if (xosc < (uint64_t)refdiv * 1000000ULL) break;

        for (uint32_t p1 = 1; p1 <= 7; ++p1) {
            for (uint32_t p2 = 1; p2 <= p1; ++p2) {
                const uint32_t pd = p1 * p2;

                // Границы FBDIV вычисляются по полному отношению XOSC/REFDIV,
                // без предварительного усечения ref_hz = XOSC / REFDIV.
                uint64_t fb_lo =
                    ((uint64_t)DDS_VCO_MIN_HZ * refdiv + xosc - 1ULL) / xosc;
                uint64_t fb_hi =
                    ((uint64_t)DDS_VCO_MAX_HZ * refdiv) / xosc;
                const uint64_t fb_need_num =
                    (uint64_t)freq_hz * pd * refdiv;
                const uint64_t fb_need =
                    (fb_need_num + xosc - 1ULL) / xosc;

                if (fb_need > fb_lo) fb_lo = fb_need;
                if (fb_hi > 320ULL) fb_hi = 320ULL;
                if (fb_lo < 16ULL) fb_lo = 16ULL;
                if (fb_lo > fb_hi) continue;

                for (uint32_t fb = (uint32_t)fb_lo;
                     fb <= (uint32_t)fb_hi; ++fb) {
                    DdsPllConfig pll;
                    memset(&pll, 0, sizeof(pll));
                    pll.refdiv = refdiv;
                    pll.fbdiv = fb;
                    pll.p1 = p1;
                    pll.p2 = p2;

                    const DdsPlan plan = dds_plan_on_pll(freq_hz, &pll);
                    if (!plan.valid) continue;

                    const uint64_t score = dds_plan_score(&plan);
                    if (score < best_score) {
                        best = plan;
                        best_score = score;
                    }
                }
            }
        }
    }

    return best;
}


// ---------------------------------------------------------------------------
// Инициализация тактовых доменов — вызывается автоматически при первом тоне
// ---------------------------------------------------------------------------

static bool dds_init(void) {
    if (dds_inited) return true;

    // Arduino-Pico запускает Core 1 перед setup(). Ждём loop1() библиотеки
    // и паркуем его, чтобы безопасно изменить PLL_SYS и делитель flash.
    if (!wait_core1_flag(&dds_core1_ready, true, 250000u)) {
        return false; // Пользовательский loop1() занял Core 1.
    }

    dds_core1_pause_request = true;
    if (!wait_core1_flag(&dds_core1_paused, true, 250000u)) {
        dds_core1_pause_request = false;
        return false;
    }

    vreg_set_voltage(DDS_SYS_VSEL);
    busy_wait_us(500);

    // Сохраняем периферийный домен на исходном PLL_USB на время
    // перенастройки PLL_SYS.
    clock_configure(
        clk_peri,
        0,
        CLOCKS_CLK_PERI_CTRL_AUXSRC_VALUE_CLKSRC_PLL_USB,
        48000000u,
        48000000u
    );

    const uint32_t ints = save_and_disable_interrupts();
    const bool pll_ok = dds_set_pll_sys(
        DDS_SYS_FBDIV, DDS_SYS_P1, DDS_SYS_P2, DDS_SYS_HZ
    );
    restore_interrupts(ints);

    if (!pll_ok) {
        vreg_set_voltage(VREG_VOLTAGE_DEFAULT);
        dds_core1_pause_request = false;
        wait_core1_flag(&dds_core1_paused, false, 250000u);
        return false;
    }

    // Переводим USB/ADC/RTC на PLL_SYS. PLL_USB после этого свободен
    // для генерации ВЧ. clk_peri переводим на XOSC, чтобы APB не зависела
    // от перестраиваемого PLL_USB.
    clock_configure(
        clk_usb,
        0,
        CLOCKS_CLK_USB_CTRL_AUXSRC_VALUE_CLKSRC_PLL_SYS,
        DDS_SYS_HZ,
        DDS_USB_HZ
    );
    busy_wait_us(50);

    clock_configure(
        clk_adc,
        0,
        CLOCKS_CLK_ADC_CTRL_AUXSRC_VALUE_CLKSRC_PLL_SYS,
        DDS_SYS_HZ,
        DDS_ADC_HZ
    );

    clock_configure(
        clk_rtc,
        0,
        CLOCKS_CLK_RTC_CTRL_AUXSRC_VALUE_CLKSRC_PLL_SYS,
        DDS_SYS_HZ,
        DDS_RTC_HZ
    );

    clock_configure(
        clk_peri,
        0,
        CLOCKS_CLK_PERI_CTRL_AUXSRC_VALUE_XOSC_CLKSRC,
        12000000u,
        12000000u
    );

    dds_inited = true;
    dds_core1_pause_request = false;

    return wait_core1_flag(&dds_core1_paused, false, 250000u);
}


// dds_plan_on_pll() и dds_plan_score() выше являются общими
// для поиска PLL и построения многотонального плана.

static bool dds_same_pll(const DdsPllConfig* a, const DdsPllConfig* b) {
    return a->refdiv == b->refdiv && a->fbdiv == b->fbdiv &&
           a->p1 == b->p1 && a->p2 == b->p2;
}

static bool dds_add_candidate(DdsPllConfig* candidates, uint8_t* count,
                              const DdsPllConfig* pll) {
    for (uint8_t i = 0; i < *count; ++i) {
        if (dds_same_pll(&candidates[i], pll)) return true;
    }
    if (*count >= DDS_MAX_CANDIDATES) return false;
    candidates[*count] = *pll;
    ++(*count);
    return true;
}

// ---------------------------------------------------------------------------
// Разбиение произвольного списка на PLL-группы.
// Сначала проверяются PLL от каждой заданной частоты и от середин
// интервалов между соседними частотами. Выбирается PLL, которая
// качественно покрывает максимум ещё не распределённых частот.
// ---------------------------------------------------------------------------

static bool dds_build_plan(const uint32_t* frequencies, uint8_t count) {
    dds_plan_ready = false;
    dds_tone_count = 0;
    dds_group_count = 0;
    if (!frequencies || count == 0 || count > DDS_MAX_FREQUENCIES) return false;

    DdsPllConfig candidates[DDS_MAX_CANDIDATES];
    uint8_t candidate_count = 0;
    uint8_t order[DDS_MAX_FREQUENCIES];

    for (uint8_t i = 0; i < count; ++i) {
        if (frequencies[i] < DDS_FREQ_MIN_HZ ||
            frequencies[i] > DDS_FREQ_MAX_HZ) return false;
        order[i] = i;
        DdsPlan p = dds_find_nearest(frequencies[i]);
        if (!p.valid) return false;
        dds_add_candidate(candidates, &candidate_count, &p.pll);
    }

    // Сортировка индексов по частоте; исходный порядок массива не меняется.
    for (uint8_t i = 0; i < count; ++i) {
        for (uint8_t j = i + 1; j < count; ++j) {
            if (frequencies[order[j]] < frequencies[order[i]]) {
                uint8_t t = order[i]; order[i] = order[j]; order[j] = t;
            }
        }
    }

    for (uint8_t i = 0; i + 1 < count; ++i) {
        const uint32_t a = frequencies[order[i]];
        const uint32_t b = frequencies[order[i + 1]];
        const uint32_t mid = a + (b - a) / 2u;
        DdsPlan p = dds_find_nearest(mid);
        if (p.valid) dds_add_candidate(candidates, &candidate_count, &p.pll);
    }

    bool assigned[DDS_MAX_FREQUENCIES] = { false };
    uint8_t assigned_count = 0;
    memset(dds_tones, 0, sizeof(dds_tones));
    memset(dds_groups, 0, sizeof(dds_groups));
    dds_group_count = 0;

    while (assigned_count < count) {
        int best_candidate = -1;
        uint8_t best_covered = 0;
        uint64_t best_worst = UINT64_MAX;
        uint64_t best_total = UINT64_MAX;

        for (uint8_t c = 0; c < candidate_count; ++c) {
            uint8_t covered = 0;
            uint64_t worst = 0;
            uint64_t total = 0;
            for (uint8_t i = 0; i < count; ++i) {
                if (assigned[i]) continue;
                DdsPlan p = dds_plan_on_pll(frequencies[i], &candidates[c]);
                if (!p.valid) continue;
                const uint64_t score = dds_plan_score(&p);
                ++covered;
                if (score > worst) worst = score;
                total += score;
            }
            if (!covered) continue;
            if (covered > best_covered ||
                (covered == best_covered && worst < best_worst) ||
                (covered == best_covered && worst == best_worst &&
                 total < best_total)) {
                best_candidate = c;
                best_covered = covered;
                best_worst = worst;
                best_total = total;
            }
        }

        if (best_candidate < 0) return false;

        const uint8_t group = dds_group_count;
        const uint8_t assigned_before = assigned_count;
        dds_groups[group].pll = candidates[best_candidate];
        dds_groups[group].valid = true;

        for (uint8_t i = 0; i < count; ++i) {
            if (assigned[i]) continue;
            DdsPlan p = dds_plan_on_pll(frequencies[i],
                                        &candidates[best_candidate]);
            if (!p.valid) continue;
            dds_tones[i].plan = p;
            dds_tones[i].group = group;
            assigned[i] = true;
            ++assigned_count;
        }

        // Выбранная PLL обязана распределить хотя бы одну новую частоту.
        if (assigned_count == assigned_before) return false;
        ++dds_group_count;
    }

    dds_tone_count = count;
    dds_plan_ready = true;
    dds_active_group = -1;
    return true;
}


// ---------------------------------------------------------------------------
// Выбор выхода и применение заранее рассчитанной частоты
// ---------------------------------------------------------------------------

// ---------------------------------------------------------------------------
// Публичный интерфейс
// ---------------------------------------------------------------------------

class_2040_gen_v3 i2040gen_v3;

bool class_2040_gen_v3::out(uint8_t output_idx) {
    uint8_t new_pin;
    clock_handle_t new_clk_idx;
    if (!dds_output_for_index(output_idx, &new_pin, &new_clk_idx)) return false;

    stop();
    if (dds_gpio_muxed) {
        gpio_set_function(dds_pin, GPIO_FUNC_SIO);
        gpio_set_dir(dds_pin, GPIO_IN);
    }
    dds_pin = new_pin;
    dds_clk_idx = new_clk_idx;
    dds_output_selected = true;
    dds_gpio_muxed = false;
    dds_active_group = -1;
    return true;
}

bool class_2040_gen_v3::setFrequencyImpl(const uint32_t* frequencies_hz, uint8_t count) {
    stop();
    if (!dds_output_selected) return false;
    if (!dds_inited && !dds_init()) return false;
    return dds_build_plan(frequencies_hz, count);
}

bool class_2040_gen_v3::start(uint8_t index) {
    if (!dds_plan_ready || index >= dds_tone_count || !dds_output_selected)
        return false;

    const DdsTone& tone = dds_tones[index];
    const bool pll_changed = (dds_active_group != (int8_t)tone.group);

    if (pll_changed) {
        if (dds_running) {
            hw_clear_bits(&clocks_hw->clk[dds_clk_idx].ctrl,
                          CLOCKS_CLK_GPOUT0_CTRL_ENABLE_BITS);
            dds_running = false;
        }
        const DdsPllConfig& pll = dds_groups[tone.group].pll;
        uint32_t pll_out_hz = 0;
        if (!dds_pause_core1()) return false;
        const bool pll_ok = dds_set_pll_usb(&pll, &pll_out_hz);
        if (!pll_ok) {
            dds_resume_core1();
            return false;
        }

        hw_write_masked(
            &clocks_hw->clk[dds_clk_idx].ctrl,
            CLOCKS_CLK_GPOUT0_CTRL_AUXSRC_VALUE_CLKSRC_PLL_USB
                << CLOCKS_CLK_GPOUT0_CTRL_AUXSRC_LSB,
            CLOCKS_CLK_GPOUT0_CTRL_AUXSRC_BITS
        );
        clocks_hw->clk[dds_clk_idx].div = tone.plan.pll.gpout_div_q8;
        dds_active_group = (int8_t)tone.group;
        dds_dither_reset = true;
        dds_resume_core1();
    }

    dds_target_div_q8 = tone.plan.pll.gpout_div_q8;
    dds_target_step = dds_mash_enabled ? tone.plan.pll.dither_step : 0;
    dds_tone_changed = true;

    const double carrier_hz =
        (double)(DDS_XOSC_HZ * (uint64_t)dds_groups[tone.group].pll.fbdiv /
        ((uint64_t)dds_groups[tone.group].pll.refdiv *
         dds_groups[tone.group].pll.p1 * dds_groups[tone.group].pll.p2)) *
        256.0 /
        ((double)tone.plan.pll.gpout_div_q8 +
         (double)tone.plan.pll.dither_step / 4294967296.0);
    clock_set_reported_hz(dds_clk_idx, (uint32_t)lrint(carrier_hz));

    if (!dds_gpio_muxed) {
        gpio_set_function(dds_pin, GPIO_FUNC_GPCK);
        dds_gpio_muxed = true;
    }

    hw_set_bits(&clocks_hw->clk[dds_clk_idx].ctrl,
                CLOCKS_CLK_GPOUT0_CTRL_ENABLE_BITS);
    dds_running = true;
    return true;
}

void class_2040_gen_v3::stop() {
    if (!dds_output_selected || !dds_running) return;
    hw_clear_bits(&clocks_hw->clk[dds_clk_idx].ctrl,
                  CLOCKS_CLK_GPOUT0_CTRL_ENABLE_BITS);
    dds_running = false;
}
