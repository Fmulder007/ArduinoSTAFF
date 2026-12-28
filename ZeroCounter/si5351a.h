/*
 * 28.12.2026, 20:02 (UTC+10) — UD0DAB и Котик: выбор I²C-шины через TwoWire.
 *
 * Инициализация:
 *   Si5351 si;        // по умолчанию Wire1 (I²C1)
 *   Si5351 si(Wire);  // Wire — I²C0
 *   Si5351 si(Wire1); // Wire1 — I²C1
 *
 * Выбранную шину инициализирует основной скетч до первого обращения к Si5351.
 * Библиотека не вызывает begin(), setSDA(), setSCL() или setClock().
 * Все транзакции выполняются через переданный объект TwoWire; поэтому Si5351
 * и OLED могут совместно использовать одну шину при последовательных вызовах.
 */

/*
 * 28.12.2026, 10:54 (CET) — UD0DAB и Котик добавили режим CLK2_XTAL_BYPASS.
 *
 * Включение:  si.clk2_xtal_enable(1);
 * Выключение: si.clk2_xtal_enable(0);
 *
 * Режим CLK2_XTAL_BYPASS напрямую выводит частоту кварца Si5351 на CLK2,
 * минуя PLL и MultiSynth. Пока режим включён, штатные операции библиотеки
 * могут пересчитывать и сохранять обычную конфигурацию CLK2, но не могут
 * перезаписать регистр управления CLK2 (18) и нарушить прямой вывод кварца.
 * При выключении режима последняя сохранённая штатная конфигурация CLK2
 * автоматически восстанавливается.
 */

// Full-featured library for Si5351
// version 1.0
// (c) Andrew Bilokon, UR5FFR
// mailto:ban.relayer@gmail.com
// http://dspview.com
// https://github.com/andrey-belokon

#ifndef SI5351A_H
#define SI5351A_H

#include <Wire.h>
#include <inttypes.h>

#define SI5351_CLK_DRIVE_2MA  0
#define SI5351_CLK_DRIVE_4MA  1
#define SI5351_CLK_DRIVE_6MA  2
#define SI5351_CLK_DRIVE_8MA  3

#define SI5351_CRYSTAL_LOAD             183
#define SI5351_CRYSTAL_LOAD_MASK        (3<<6)
#define SI5351_CRYSTAL_LOAD_0PF         (0<<6)
#define SI5351_CRYSTAL_LOAD_6PF         (1<<6)
#define SI5351_CRYSTAL_LOAD_8PF         (2<<6)
#define SI5351_CRYSTAL_LOAD_10PF        (3<<6)

/*
   Feequency plan:
   CLK0 - PLL_A, multisynth integer
   CLK1 - PLL_B, multisynth integer
   CLK2 - PLL_B, multisynth integer or fractional
   if CLK1 == 0 --> CLK2 - PLL_B, multisynth integer
*/

class Si5351 {
  private:
    TwoWire &i2c_bus;
    uint16_t freq_div[3] = {0, 0, 0};
    uint8_t freq_rdiv[3] = {0, 0, 0};
    uint8_t power[3] = {SI5351_CLK_DRIVE_8MA, SI5351_CLK_DRIVE_8MA, SI5351_CLK_DRIVE_8MA};
    uint32_t freq[3] = {0, 0, 0};
    bool clk2_xtal_mode = false;
    uint8_t clk2_control = 0x80;
    uint32_t xtal_freq, freq_pll_b;
    uint8_t need_reset_pll;


    static uint32_t VCOFreq_Mid;

    void si5351_write_reg(uint8_t reg, uint8_t data);
    void si5351_write_regs(uint8_t synth, uint32_t P1, uint32_t P2,
                           uint32_t P3, uint8_t rDiv, bool divby4);
    void si5351_setup_msynth_abc(uint8_t synth, uint8_t a,
                                 uint32_t b, uint32_t c, uint8_t rDiv);
    void si5351_setup_msynth_int(uint8_t synth, uint32_t divider, uint8_t rDiv);
    void si5351_setup_msynth(uint8_t synth, uint32_t pll_freq);

    void update_freq12(uint8_t freq1_changed);
    void update_freq_quad();
    void disable_out(uint8_t clk_num); // 0,1,2
    void set_control(uint8_t clk_num, uint8_t ctrl); // 0,1,2
  public:
    void cload(uint8_t xtal_load_c);
    void update_freq(uint8_t clk_num);
    static uint32_t VCOFreq_Max;
    static uint32_t VCOFreq_Min;

    // По умолчанию используется Wire1; для I²C0 передать Wire.
    explicit Si5351(TwoWire &wire = Wire1) : i2c_bus(wire) {
      xtal_freq = 270000000;
    }

    // power 0=2mA, 1=4mA, 2=6mA, 3=8mA
    void setup(uint8_t power1 = 0, uint8_t power2 = 0, uint8_t power3 = 0);

    // 1 = разрешить выход, 0 = отключить выход (CLK0, CLK1, CLK2).
    void out_enable(uint8_t clk0, uint8_t clk1, uint8_t clk2);

    // CLK2_XTAL_BYPASS: 1 — прямой вывод кварца на CLK2, 0 — возврат
    // к последней штатной конфигурации CLK2.
    void clk2_xtal_enable(uint8_t enable);

    // out xtal freq to CLK0
    void out_calibrate_freq();

    // change out power
    void set_power(uint8_t clk_num, uint8_t value);
    void set_power(uint8_t power1, uint8_t power2, uint8_t power3);

    // set xtal freq
    void set_xtal_freq(uint32_t freq);

    // pass zero frequency for disable out
    // return true if PLL was reset
    uint8_t set_freq(uint32_t f0, uint32_t f1, uint32_t f2);
    uint8_t set_freq(uint32_t f0, uint32_t f1);
    uint8_t set_freq(uint32_t f0);

    // CLK0,CLK1 in qudrature, CLK2 = f2
    // return true if PLL was reset
    uint8_t set_freq_quadrature(uint32_t f01, uint32_t f2);

    // check that freq set corrected
    uint8_t is_freq_ok(uint8_t clk_num);
};

#endif
