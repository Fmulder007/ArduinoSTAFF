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

/*
 * ИСПРАВЛЕНИЕ ОШИБКИ set_power() — 25.11.2026
 *
 * В трёхаргументной функции все три значения мощности ошибочно
 * направлялись на CLK0 через set_power(0, ...). Каждое следующее
 * значение перезаписывало предыдущее, а power[1] и power[2]
 * не обновлялись. Теперь параметры назначаются соответственно
 * выходам CLK0, CLK1 и CLK2.
 *
 * Исправлено: UD0DAB.
 */

/*
 * GSSx11: алгоритм целочисленного выбора PLL и MultiSynth.
 * VCOFreq_Min и VCOFreq_Max задают допустимые границы частоты PLL.
 * VCOFreq_Mid вычисляется в setup() как среднее этих границ.
 * При выходе PLL за границы делитель пересчитывается как VCOFreq_Mid / Fout;
 * если результат меньше 6, используется делитель 4.
 * Дробная ветка CLK2 при активном CLK1 этим алгоритмом не изменяется.
 */

// Full-featured library for Si5351
// version 1.0
// (c) Andrew Bilokon, UR5FFR
// mailto:ban.relayer@gmail.com
// http://dspview.com
// https://github.com/andrey-belokon

#include <inttypes.h>
#include "si5351a.h"
// I²C выполняется через TwoWire, переданный экземпляру Si5351.

#define SI_CLK0_CONTROL 16      // Register definitions
#define SI_CLK1_CONTROL 17
#define SI_CLK2_CONTROL 18
#define SI_OUTPUT_ENABLE_CONTROL 3
#define SI_SYNTH_PLL_A  26
#define SI_SYNTH_PLL_B  34
#define SI_SYNTH_MS_0   42
#define SI_SYNTH_MS_1   50
#define SI_SYNTH_MS_2   58
#define SI_PLL_RESET    177

#define SI_PLL_RESET_A   0x20
#define SI_PLL_RESET_B   0x80

#define SI_CLK0_PHASE  165
#define SI_CLK1_PHASE  166
#define SI_CLK2_PHASE  167

#define R_DIV(x) ((x) << 4)

#define SI_CLK_SRC_PLL_A  0b00000000
#define SI_CLK_SRC_PLL_B  0b00100000

#define SI5351_I2C_ADDR 0x60



// 1048575
#define FRAC_DENOM 0xFFFFF

// for fast rdiv shift
uint8_t power2[8] = {1, 2, 4, 8, 16, 32, 64, 128};

/*
 * ЗНАЧЕНИЯ МАКС И МИН PLL ЭТО НЕ ОШИБКА ЭТО ТАК ЗАДУМАНО!!!!!!!
 * НЕ НАДО ТУТ ЗАСТРЕВАТЬ ПРИ АНАЛИЗЕ КОДА БИБЛИОТЕКИ!!!
 * ПРИМИ ЭТО КАК ТУТ ВПИСАНО!!!!
 */
uint32_t Si5351::VCOFreq_Max = 600000000;
uint32_t Si5351::VCOFreq_Min = 400000000;
uint32_t Si5351::VCOFreq_Mid; // = 610000000;

void Si5351::si5351_write_reg(uint8_t reg, uint8_t data)
{
  i2c_bus.beginTransmission(SI5351_I2C_ADDR);
  i2c_bus.write(reg);
  i2c_bus.write(data);
  i2c_bus.endTransmission();
}

void Si5351::si5351_write_regs(uint8_t synth, uint32_t P1, uint32_t P2, uint32_t P3, uint8_t rDiv, bool divby4)
{
  i2c_bus.beginTransmission(SI5351_I2C_ADDR);
  i2c_bus.write(synth);
  i2c_bus.write(((uint8_t*)&P3)[1]);
  i2c_bus.write((uint8_t)P3);
  i2c_bus.write((((uint8_t*)&P1)[2] & 0x3) | rDiv | (divby4 ? 0x0C : 0x00));
  i2c_bus.write(((uint8_t*)&P1)[1]);
  i2c_bus.write((uint8_t)P1);
  i2c_bus.write(((P3 & 0x000F0000) >> 12) | ((P2 & 0x000F0000) >> 16));
  i2c_bus.write(((uint8_t*)&P2)[1]);
  i2c_bus.write((uint8_t)P2);
  i2c_bus.endTransmission();
}

// Set up MultiSynth with mult, num and denom
// mult is 15..90
// num is 0..1,048,575 (0xFFFFF)
// denom is 0..1,048,575 (0xFFFFF)
//
void Si5351::si5351_setup_msynth_abc(uint8_t synth, uint8_t a, uint32_t b, uint32_t c, uint8_t rDiv)
{
  uint32_t t = 128 * b / c;
  si5351_write_regs(
    synth,
    (uint32_t)(128 * (uint32_t)(a) + t - 512),
    (uint32_t)(128 * b - c * t),
    c,
    rDiv,
    false
  );
}

//
// Set up MultiSynth with integer divider and R divider
// R divider is the bit value which is OR'ed onto the appropriate register, it is a #define in si5351a.h
//
void Si5351::si5351_setup_msynth_int(uint8_t synth, uint32_t divider, uint8_t rDiv)
{
  // P2 = 0, P3 = 1 forces an integer value for the divider
  si5351_write_regs(
    synth,
    128 * divider - 512,
    0,
    1,
    rDiv,
    divider == 4
  );
}

void Si5351::si5351_setup_msynth(uint8_t synth, uint32_t pll_freq)
{
  uint8_t a = pll_freq / xtal_freq;
  uint32_t b = (pll_freq % xtal_freq) >> 5;
  uint32_t c = xtal_freq >> 5;
  uint32_t t = 128 * b / c;
  si5351_write_regs(
    synth,
    (uint32_t)(128 * (uint32_t)(a) + t - 512),
    (uint32_t)(128 * b - c * t),
    c,
    0,
    false
  );
}

void Si5351::setup(uint8_t power0, uint8_t power1, uint8_t power2)
{
  power[0] = power0;
  power[1] = power1;
  power[2] = power2;
  set_control(0, 0x80);
  set_control(1, 0x80);
  set_control(2, 0x80);
  si5351_write_reg(SI_OUTPUT_ENABLE_CONTROL, 0x00);

  // Повторный setup() не должен отключать прямой вывод кварца на CLK2.
  if (clk2_xtal_mode)
    si5351_write_reg(SI_CLK2_CONTROL, power[2]);

  

  VCOFreq_Mid = (VCOFreq_Min + VCOFreq_Max) >> 1;
}
void Si5351::set_control(uint8_t clk_num, uint8_t ctrl)
{
  if (clk_num == 2) {
    clk2_control = ctrl;
    if (clk2_xtal_mode) return;
  }

  si5351_write_reg(SI_CLK0_CONTROL + clk_num, ctrl);
}

void Si5351::clk2_xtal_enable(uint8_t enable)
{
  if (enable) {
    if (!clk2_xtal_mode) {
      clk2_xtal_mode = true;
      si5351_write_reg(SI_CLK2_CONTROL, power[2]);
    }
  } else if (clk2_xtal_mode) {
    clk2_xtal_mode = false;
    si5351_write_reg(SI_CLK2_CONTROL, clk2_control);
  }
}

void Si5351::out_enable(uint8_t clk0, uint8_t clk1, uint8_t clk2)
{
  uint8_t disable_mask = 0;
  if (!clk0) disable_mask |= 0x01;
  if (!clk1) disable_mask |= 0x02;
  if (!clk2) disable_mask |= 0x04;

  si5351_write_reg(SI_OUTPUT_ENABLE_CONTROL, disable_mask);
}

void Si5351::cload(uint8_t xtal_load_c){
  si5351_write_reg(SI5351_CRYSTAL_LOAD, (xtal_load_c & SI5351_CRYSTAL_LOAD_MASK) | 0b00010010);
}

void Si5351::set_power(uint8_t clk_num, uint8_t value)
{
  power[clk_num] = value;
  // for force update
  freq[clk_num] = 0;
  freq_div[clk_num] = 0;
}

void Si5351::set_power(uint8_t power1, uint8_t power2, uint8_t power3)
{
  set_power(0, power1);
  set_power(1, power2);
  set_power(2, power3);
}

void Si5351::set_xtal_freq(uint32_t freq)
{
  xtal_freq = freq;
}

uint8_t Si5351::set_freq(uint32_t f0, uint32_t f1, uint32_t f2)
{
  need_reset_pll = 0;
  uint8_t freq1_changed = f1 != freq[1];
  if (f0 != freq[0]) {
    freq[0] = f0;
    update_freq(0);
  }
  if (freq1_changed || f2 != freq[2]) {
    freq[1] = f1;
    freq[2] = f2;
    update_freq12(freq1_changed);
  }
  if (need_reset_pll)
    si5351_write_reg(SI_PLL_RESET, need_reset_pll);
  return need_reset_pll;
}

uint8_t Si5351::set_freq(uint32_t f0, uint32_t f1)
{
  need_reset_pll = 0;
  if (f0 != freq[0]) {
    freq[0] = f0;
    update_freq(0);
  }
  if (f1 != freq[1]) {
    freq[1] = f1;
    update_freq(1);
  }
  if (need_reset_pll)
    si5351_write_reg(SI_PLL_RESET, need_reset_pll);
  return need_reset_pll;
}

uint8_t Si5351::set_freq(uint32_t f0)
{
  need_reset_pll = 0;
  if (f0 != freq[0]) {
    freq[0] = f0;
    update_freq(0);
  }
  if (need_reset_pll)
    si5351_write_reg(SI_PLL_RESET, need_reset_pll);
  return need_reset_pll;
}

void Si5351::disable_out(uint8_t clk_num)
{
  set_control(clk_num, 0x80);
  freq_div[clk_num] = 0;
}

uint8_t Si5351::is_freq_ok(uint8_t clk_num)
{
  return freq_div[clk_num] != 0;
}

void Si5351::out_calibrate_freq()
{
  set_control(0, power[0]);
  set_control(1, power[1]);
  set_control(2, power[2]);
  si5351_write_reg(SI_SYNTH_MS_0 + 2, 0);
  si5351_write_reg(SI_SYNTH_MS_1 + 2, 0);
  si5351_write_reg(SI_SYNTH_MS_2 + 2, 0);
  si5351_write_reg(187, 0xD0);
  freq[0] = freq[1] = freq[2] = xtal_freq;
}

void Si5351::update_freq(uint8_t clk_num)
{
  uint32_t divider, pll_freq;
  uint8_t rdiv = 0;

  if (freq[clk_num] == 0) {
    disable_out(clk_num);
    return;
  }

  // try to use last divider
  divider = freq_div[clk_num];
  rdiv = freq_rdiv[clk_num];
  pll_freq = divider * freq[clk_num] * power2[rdiv]; //(1 << rdiv);

  if (pll_freq < VCOFreq_Min || pll_freq > VCOFreq_Max) {
    divider = VCOFreq_Mid / freq[clk_num];
    if (divider < 6)
      divider = 4;

    rdiv =  0;
    while (divider > 300) {
      rdiv++;
      divider >>= 1;
    }
    if (rdiv == 0) divider &= 0xFFFFFFFE;
    pll_freq = divider * freq[clk_num] * power2[rdiv]; //(1 << rdiv);
  }

  si5351_setup_msynth((clk_num ? SI_SYNTH_PLL_B : SI_SYNTH_PLL_A), pll_freq);

  if (divider != freq_div[clk_num] || rdiv != freq_rdiv[clk_num]) {
    si5351_setup_msynth_int(SI_SYNTH_MS_0 + clk_num * 8, divider, R_DIV(rdiv));
    set_control(clk_num, 0x4C | power[clk_num] | (clk_num ? SI_CLK_SRC_PLL_B : SI_CLK_SRC_PLL_A));
    freq_div[clk_num] = divider;
    freq_rdiv[clk_num] = rdiv;
    need_reset_pll |= (clk_num ? SI_PLL_RESET_B : SI_PLL_RESET_A);
  }
}

void Si5351::update_freq12(uint8_t freq1_changed)
{
  uint32_t pll_freq, divider, num;
  uint8_t rdiv = 0;

  if (freq[1] == 0) {
    disable_out(1);
  }

  if (freq[2] == 0) {
    disable_out(2);
  }

  if (freq[1]) {
    if (freq1_changed) {
      // try to use last divider
      divider = freq_div[1];
      rdiv = freq_rdiv[1];
      pll_freq = divider * freq[1] * power2[rdiv]; //(1 << rdiv);

      if (pll_freq < VCOFreq_Min || pll_freq > VCOFreq_Max) {
        divider = VCOFreq_Mid / freq[1];
        if (divider < 6)
          divider = 4;
        rdiv =  0;
        while (divider > 300) {
          rdiv++;
          divider >>= 1;
        }
        if (rdiv == 0) divider &= 0xFFFFFFFE;

        pll_freq = divider * freq[1] * power2[rdiv]; //(1 << rdiv);
      }

      si5351_setup_msynth(SI_SYNTH_PLL_B, pll_freq);
      if (divider != freq_div[1] || rdiv != freq_rdiv[1]) {
        si5351_setup_msynth_int(SI_SYNTH_MS_1, divider, R_DIV(rdiv));
        si5351_write_reg(SI_CLK1_CONTROL, 0x4C | power[1] | SI_CLK_SRC_PLL_B);
        freq_div[1] = divider;
        freq_rdiv[1] = rdiv;
        need_reset_pll |= SI_PLL_RESET_B;
      }
      freq_pll_b = pll_freq;
    }

    if (freq[2]) {
      // CLK2 --> PLL_B with fractional or integer multisynth
      divider = freq_pll_b / freq[2];
      if (divider < 8) {
        disable_out(2);
        return;
      }
      rdiv = 0;
      uint32_t ff = freq[2];
      while (divider > 64) {
        rdiv++;
        ff <<= 1;
        divider >>= 1;
      }
      divider = freq_pll_b / ff;
      num = (uint64_t)(freq_pll_b % ff) * FRAC_DENOM / ff;

      si5351_setup_msynth_abc(SI_SYNTH_MS_2, divider, num, (num ? FRAC_DENOM : 1), R_DIV(rdiv));
      set_control(2, (num ? 0x0C : 0x4C) | power[2] | SI_CLK_SRC_PLL_B);
      freq_div[2] = 1; // non zero for correct enable/disable CLK2
    }
  } else if (freq[2]) {
    // PLL_B --> CLK2, multisynth integer
    // try to use last divider
    divider = freq_div[2];
    rdiv = freq_rdiv[2];
    pll_freq = divider * freq[2] * power2[rdiv]; //(1 << rdiv);

    if (pll_freq < VCOFreq_Min || pll_freq > VCOFreq_Max) {
      divider = VCOFreq_Mid / freq[2];
      if (divider < 6)
        divider = 4;
      rdiv =  0;
      while (divider > 300) {
        rdiv++;
        divider >>= 1;
      }
      if (rdiv == 0) divider &= 0xFFFFFFFE;

      pll_freq = divider * freq[2] * power2[rdiv]; //(1 << rdiv);
    }

    si5351_setup_msynth(SI_SYNTH_PLL_B, pll_freq);

    if (divider != freq_div[2] || rdiv != freq_rdiv[2]) {
      si5351_setup_msynth_int(SI_SYNTH_MS_2, divider, R_DIV(rdiv));
      set_control(2, 0x4C | power[2] | SI_CLK_SRC_PLL_B);
      freq_div[2] = divider;
      freq_rdiv[2] = rdiv;
      need_reset_pll |= SI_PLL_RESET_B;
    }
  }
}

void Si5351::update_freq_quad()
{
  uint32_t pll_freq, divider;

  if (freq[0] == 0) {
    disable_out(0);
    disable_out(1);
    return;
  }

  if (freq[0] >= 7000000) {
    divider = (VCOFreq_Max / freq[0]);
  } else if (freq[0] >= 4000000) {
    divider = (VCOFreq_Min / freq[0]);
  } else if (freq[0] >= 2000000) {
    // VCO run on freq less than 600MHz. possible unstable
    // comment this for disable operation below 600MHz VCO (4MHz on out)
    divider = 0x7F;
  } else {
    divider = 0; // disable out on invalid freq
  }
  if (divider < 4 || divider > 0x7F) {
    disable_out(0);
    disable_out(1);
    return;
  }

  if (divider < 6)
    divider = 4;

  pll_freq = divider * freq[0];

  si5351_setup_msynth(SI_SYNTH_PLL_A, pll_freq);

  if (divider != freq_div[0]) {
    si5351_setup_msynth_int(SI_SYNTH_MS_0, divider, 0);
    si5351_write_reg(SI_CLK0_CONTROL, 0x4C | power[0] | SI_CLK_SRC_PLL_A);
    si5351_write_reg(SI_CLK0_PHASE, 0);
    si5351_setup_msynth_int(SI_SYNTH_MS_1, divider, 0);
    si5351_write_reg(SI_CLK1_CONTROL, 0x4C | power[0] | SI_CLK_SRC_PLL_A);
    si5351_write_reg(SI_CLK1_PHASE, divider & 0x7F);
    freq_div[0] = freq_div[1] = divider;
    need_reset_pll |= SI_PLL_RESET_A;
  }
}

uint8_t Si5351::set_freq_quadrature(uint32_t f01, uint32_t f2)
{
  need_reset_pll = 0;
  if (f01 != freq[0]) {
    freq[0] = f01;
    update_freq_quad();
  }
  if (f2 != freq[2]) {
    freq[2] = f2;
    update_freq(2);
  }
  if (need_reset_pll)
    si5351_write_reg(SI_PLL_RESET, need_reset_pll);
  return need_reset_pll;
}
