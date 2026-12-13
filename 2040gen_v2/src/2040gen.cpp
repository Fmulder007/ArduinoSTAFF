/*
 * 2040gen.cpp — изолированный односигнальный генератор RP2040.
 *
 * Основа:
 * RU0AOG, RP2040_Climate_Beacon/src/vfo/vfo_1tone.cpp
 * https://github.com/ru0aog/RP2040_Climate_Beacon
 *
 * Изменено 2026-12-13:
 * - оставлен PLL_USB -> GPOUT и исходный MASH-1-1;
 * - оставлен исходный поиск PLL/GPOUT-параметров;
 * - удалены VFO, FSK, Serial-диагностика и внешние core_sync/LED-зависимости;
 * - Core 1 обслуживается слабой loop1() от библиотеки;
 * - парковка Core 1 для перенастройки PLL реализована внутри библиотеки.
 *
 * Лицензия: GNU AGPL-3.0. См. LICENSE в этом каталоге.
 */

#include "2040gen.h"

#include <math.h>
#include <limits.h>
#include <stdlib.h>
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

#define DDS_DITHER_EN       1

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
#define DDS_PLL_OUT_MAX     750000000ULL
#define DDS_CLEAN_ERR_HZ    10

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

static double calibrated_xosc_hz(void) {
    return (double)DDS_XOSC_HZ;
}

// ---------------------------------------------------------------------------
// Состояние генератора
// ---------------------------------------------------------------------------

static volatile bool dds_inited = false;
static volatile bool dds_running = false;
static uint8_t dds_pin = 21;
static uint8_t dds_output_idx = 0;
static clock_handle_t dds_clk_idx = clk_gpout0;
static volatile bool dds_configured = false;
static bool dds_output_selected = false;

static volatile uint32_t dds_target_div_q8 = 256;
static volatile uint32_t dds_target_step = 0;
static volatile bool dds_tone_changed = false;
static volatile bool dds_dither_reset = false;


// Сигналы для безопасной остановки Core 1 во время перестройки PLL_SYS.
static volatile bool dds_core1_ready = false;
static volatile bool dds_core1_pause_request = false;
static volatile bool dds_core1_paused = false;

// ---------------------------------------------------------------------------
// Core 1: автоматический MASH-сервис и парковка на время инициализации
// ---------------------------------------------------------------------------

void __not_in_flash_func(dds_poll)(void) {    
    if (!dds_running) return;    
    
    static uint32_t l_div_q8     = 256;    
    static uint32_t l_step       = 0;    
    static uint32_t l_acc1       = 0;    
    static uint32_t l_acc2       = 0;    
    static uint32_t l_carry2_prv = 0;    
    static uint32_t poll_cnt     = 0;    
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
            if (dds_dither_reset) {          // только tune_raw    
                l_acc1 = 0; l_acc2 = 0; l_carry2_prv = 0;    
                dds_dither_reset = false;    
            }    
            dds_tone_changed = false;    
        }    
    }    
    poll_cnt++;    
    
    if (!l_step) {                    // CLEAN-тон: делитель статичен    
        *div_reg = l_div_q8;    
        return;    
    }    
    
    // MASH-1-1: вторая ступень интегрирует остаток первой  
    uint32_t carry1 = __builtin_add_overflow(l_acc1, l_step, &l_acc1) ? 1u : 0u;  
    uint32_t carry2 = __builtin_add_overflow(l_acc2, l_acc1, &l_acc2) ? 1u : 0u;  
    int32_t corr = (int32_t)carry1 + (int32_t)carry2 - (int32_t)l_carry2_prv;  
    l_carry2_prv = carry2;  
  
    // corr в -1..+2; применяем к младшим 8 битам делителя с переносом  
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
// Поиск параметров PLL_USB + делителя GPOUT
// Формулы и алгоритм перенесены из vfo_1tone без изменения.
// ---------------------------------------------------------------------------

DdsPlan dds_find_nearest(uint32_t freq_hz) {  
    DdsPlan best; memset(&best, 0, sizeof(best));  
    DdsPlan best_clean; memset(&best_clean, 0, sizeof(best_clean));  
    best.err_hz = INT32_MAX; best_clean.err_hz = INT32_MAX;    
    uint64_t best_score = UINT64_MAX;    
    uint64_t best_clean_score = UINT64_MAX;    
  
    uint64_t xosc = calibrated_xosc_hz();  
    uint64_t f = freq_hz;  
  
    // Перебор refdiv -> postdiv -> fbdiv. refdiv>1 даёт мелкий шаг VCO.  
    for (uint32_t refdiv = 1; refdiv <= 63; refdiv++) {  
        uint64_t ref_hz = xosc / refdiv;  
        if (ref_hz < 1000000u) break;          // вход VCO < 1 МГц — стоп  
        for (uint32_t p1 = 1; p1 <= 7; p1++) {  
            for (uint32_t p2 = 1; p2 <= p1; p2++) {   // p2<=p1: SDK требует  
                uint32_t pd = p1 * p2;  
                uint64_t fb_lo = (DDS_VCO_MIN_HZ + ref_hz - 1) / ref_hz;  
                uint64_t fb_hi = DDS_VCO_MAX_HZ / ref_hz;  
                uint64_t fb_need = (f * pd + ref_hz - 1) / ref_hz;  
                if (fb_need > fb_lo) fb_lo = fb_need;  
                if (fb_hi > 320) fb_hi = 320;  
                if (fb_lo < 16) fb_lo = 16;  
                if (fb_lo > fb_hi) continue;  
  
                for (uint32_t fb = (uint32_t)fb_lo; fb <= (uint32_t)fb_hi; fb++) {  
                    uint64_t pll_out = ref_hz * fb / pd;  
                    if (pll_out > DDS_PLL_OUT_MAX) continue;  
  
                    uint64_t fl = (pll_out * 256ULL) / f;  
                    uint64_t cand[4] = { fl, fl + 1,  
                                         fl & ~0xFFULL,  
                                         (fl & ~0xFFULL) + 256 };  
                    // Идеальный делитель 24.8 для этой частоты — нужен  
                    // для остатка дизера (16 бит, как в vfo_1tone_grid)  
                    double ideal = (double)pll_out * 256.0 / (double)f;  
                    for (int c = 0; c < 4; c++) {      
                        uint64_t dq8 = cand[c];      
                        if (dq8 < 256 || dq8 > 0xFFFFFFULL) continue;      
                        if ((dq8 & 0xFFu) && dq8 < 512) continue; // дробь при int<2  
                        // Гейт на малый делитель: при D<D_min один LSB frac    
                        // = f/(256*D) слишком велик для FSK. Адаптивно:    
                        // если pll_out_max/f < 16 (ВЧ, ~47+ МГц), порог    
                        // опускается до физически достижимого D_max —    
                        // иначе на 50 МГц нет ни одного кандидата.    
                        uint32_t d_min = (uint32_t)(DDS_PLL_OUT_MAX / f);    
                        if (d_min > 16) d_min = 16;    
                        if (d_min < 2)  d_min = 2;    
                        if (dq8 < d_min * 256u) continue;    
                        // Эффективный делитель с дизером: dq8 + step/65536.  
                        // Дизер только добавляет (carry -> +1 LSB), поэтому  
                        // при rem<0 притянуть вниз нельзя — step=0.  
                        double rem = ideal - (double)dq8;          // -1..+1        
                        uint32_t st = 0;        
                        if (rem >= 1.0 - 1e-9) {                   // rem~1: перенос в div          
                            dq8 += 1;          
                            if (dq8 > 0xFFFFFFULL) continue;       // вышли за 24.8          
                            if ((dq8 & 0xFFu) && dq8 < 512) continue; // дробь при int<2      
                            st = 0;          
                        } else if (rem > 0.0) {        
                            st = (uint32_t)(rem * 4294967296.0 + 0.5);        
                            if (st == 0u) st = 1u;                 // rem>0 -> минимум 1        
                        }        
                        // Snap-to-clean: остаток < ~1.5% LSB — не дизерим.  
                        // Калиброванный XOSC (+23 ppm) сдвигает ideal с целого  
                        // узла на ~0.003 — без широкого snap чистый тон  
                        // превращается в дизерный «холм».  
                        if (st < (1u << 26)) st = 0;  
                        else if (st > (0xFFFFFFFFu - (1u << 26))) {  
                            dq8 += 1;                 // rem~1 снизу: перенос  
                            if (dq8 > 0xFFFFFFULL) continue;  
                            if ((dq8 & 0xFFu) && dq8 < 512) continue;  
                            st = 0;  
                        }        
#if !DDS_DITHER_EN    
                        st = 0;   // обходочка: ближайший узел div_q8, без дизера    
#endif    
                        double eff = (double)dq8 + (double)st / 4294967296.0;      
                        uint64_t fa = (uint64_t)((double)pll_out * 256.0 / eff + 0.5);    
                        int64_t err = (int64_t)fa - (int64_t)f;      
                        uint64_t aerr = (err < 0) ? (uint64_t)(-err) : (uint64_t)err;    
                        bool clean = ((dq8 & 0xFFu) == 0);    
    
                        // Скоринг как в vfo_dds: ошибка частоты + штраф за      
                        // дизер. step_dist = расстояние step до ближайшего      
                        // целого узла (0..2^31). step=0 -> чистый статичный      
                        // делитель; step~2^31 -> максимальный «холм».      
                        // Вес усилен: сдвиг >>14 — 1% LSB (~43 млн) ~ +2600 ед.    
                        // Узел с малым step побеждает даже ценой ошибки в    
                        // десятки Гц — для FSK 170 Гц это приемлемо, а полка    
                        // дизера критичнее точности несущей.    
                        // Мягкий потолок ошибки: ±20 кГц — отсекает совсем  
                        // дикие промахи, но пропускает step=0-узлы с err в  
                        // единицы кГц. Чистая линия важнее точности несущей:  
                        // на 2м дизерный тон = шумовой горб (swing~113 кГц).  
                        if (aerr > 20000) continue;  
                        uint64_t step_dist = (st < (0xFFFFFFFFu - st))        
                                             ? st : (0xFFFFFFFFu - st);        
                        uint64_t score = aerr + (step_dist >> 14);        
                        // Жёсткий штраф: frac==0 при step!=0 — худший случай    
                        // (как в vfo_dds: frac=0 + step>0 -> +1<<42).    
                        if (clean && st != 0) score += (1ULL << 30);    
    
                        if (score < best_score) {      
                            best_score = score;  
                            best.pll.refdiv = refdiv; best.pll.fbdiv = fb;    
                            best.pll.p1 = p1; best.pll.p2 = p2;    
                            best.pll.gpout_div_q8 = (uint32_t)dq8;    
                            best.pll.dither_step = st;    
                            best.f_act_hz = (uint32_t)fa;    
                            best.err_hz = (int32_t)err;    
                            best.clean = clean; best.valid = true;    
                        }    
                        if (clean && score < best_clean_score) {      
                            best_clean_score = score;  
                            best_clean.pll.refdiv = refdiv; best_clean.pll.fbdiv = fb;    
                            best_clean.pll.p1 = p1; best_clean.pll.p2 = p2;    
                            best_clean.pll.gpout_div_q8 = (uint32_t)dq8;    
                            best_clean.pll.dither_step = st;    
                            best_clean.f_act_hz = (uint32_t)fa;    
                            best_clean.err_hz = (int32_t)err;    
                            best_clean.clean = true; best_clean.valid = true;    
                        }    
                        if (clean && err == 0 && st == 0) return best_clean;    
                    }  
                }  
            }  
        }  
    }  // refdiv  
  
    // CLEAN-ветка принимается только с нулевым step — иначе это    
    // дизерный узел с целым frac, который даёт «холм» хуже обычного.    
    if (best_clean.valid && best_clean.pll.dither_step == 0 &&    
        llabs(best_clean.err_hz) <= DDS_CLEAN_ERR_HZ)    
        return best_clean;    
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

// ---------------------------------------------------------------------------
// Применение одной частоты
// ---------------------------------------------------------------------------

static bool dds_apply_frequency(uint32_t frequency_hz, uint8_t output_idx) {
    uint8_t new_pin;
    clock_handle_t new_clk_idx;
    if (!dds_output_for_index(output_idx, &new_pin, &new_clk_idx)) return false;

    const DdsPlan plan = dds_find_nearest(frequency_hz);
    if (!plan.valid) return false;

    uint32_t pll_out_hz = 0;
    if (!dds_set_pll_usb(&plan.pll, &pll_out_hz)) return false;

    const double carrier_hz =
        (double)pll_out_hz * 256.0 /
        ((double)plan.pll.gpout_div_q8 +
         (double)plan.pll.dither_step / 4294967296.0);

    const bool output_changed =
        !dds_output_selected || (output_idx != dds_output_idx);

    // Переназначаем GPIO только при действительной смене выхода.
    if (output_changed && dds_output_selected) {
        hw_clear_bits(
            &clocks_hw->clk[dds_clk_idx].ctrl,
            CLOCKS_CLK_GPOUT0_CTRL_ENABLE_BITS
        );
        gpio_set_function(dds_pin, GPIO_FUNC_SIO);
        gpio_set_dir(dds_pin, GPIO_IN);
    }

    dds_pin = new_pin;
    dds_clk_idx = new_clk_idx;
    dds_output_idx = output_idx;
    dds_output_selected = true;

    // clock_configure() включает GPOUT внутри себя. Здесь настраиваем
    // AUXSRC и DIV напрямую, не поднимая ENABLE ни на один момент.
    hw_clear_bits(
        &clocks_hw->clk[dds_clk_idx].ctrl,
        CLOCKS_CLK_GPOUT0_CTRL_ENABLE_BITS
    );
    clocks_hw->clk[dds_clk_idx].div = plan.pll.gpout_div_q8;
    hw_write_masked(
        &clocks_hw->clk[dds_clk_idx].ctrl,
        CLOCKS_CLK_GPOUT0_CTRL_AUXSRC_VALUE_CLKSRC_PLL_USB
            << CLOCKS_CLK_GPOUT0_CTRL_AUXSRC_LSB,
        CLOCKS_CLK_GPOUT0_CTRL_AUXSRC_BITS
    );
    clock_set_reported_hz(dds_clk_idx, (uint32_t)lrint(carrier_hz));

    dds_target_div_q8 = plan.pll.gpout_div_q8;
#if DDS_DITHER_EN
    dds_target_step = plan.pll.dither_step;
#else
    dds_target_step = 0;
#endif
    dds_dither_reset = true;
    dds_tone_changed = true;

    // ENABLE всё ещё сброшен; физический сигнал появится только в start().
    if (output_changed) {
        gpio_set_function(dds_pin, GPIO_FUNC_GPCK);
    }

    dds_configured = true;
    dds_running = false;
    return true;
}

// ---------------------------------------------------------------------------
// Публичный интерфейс
// ---------------------------------------------------------------------------

RP2040Gen gen2040;

bool RP2040Gen::setFrequency(uint32_t frequency_hz) {
    return setFrequency(frequency_hz, dds_output_idx);
}

bool RP2040Gen::setFrequency(uint32_t frequency_hz, uint8_t output_idx) {
    if (frequency_hz < DDS_FREQ_MIN_HZ || frequency_hz > DDS_FREQ_MAX_HZ) {
        return false;
    }

    if (output_idx > 3) return false;
    if (!dds_inited && !dds_init()) return false;

    // Новая частота только настраивается. Перед расчётом выключаем
    // предыдущую генерацию и до явного start() больше её не включаем.
    if (dds_output_selected) {
        hw_clear_bits(
            &clocks_hw->clk[dds_clk_idx].ctrl,
            CLOCKS_CLK_GPOUT0_CTRL_ENABLE_BITS
        );
    }
    dds_running = false;

    return dds_apply_frequency(frequency_hz, output_idx);
}

bool RP2040Gen::start() {
    if (!dds_configured) return false;
    if (dds_running) return true;

    hw_set_bits(
        &clocks_hw->clk[dds_clk_idx].ctrl,
        CLOCKS_CLK_GPOUT0_CTRL_ENABLE_BITS
    );
    dds_running = true;
    return true;
}

void RP2040Gen::stop() {
    if (!dds_configured || !dds_running) return;

    hw_clear_bits(
        &clocks_hw->clk[dds_clk_idx].ctrl,
        CLOCKS_CLK_GPOUT0_CTRL_ENABLE_BITS
    );
    dds_running = false;
}
