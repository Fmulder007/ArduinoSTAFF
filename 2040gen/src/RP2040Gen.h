#pragma once

#include <stdint.h>

#ifndef RP2040GEN_XOSC_HZ
#define RP2040GEN_XOSC_HZ 12000000UL
#endif

// Standalone RP2040 PLL_USB + CLK_GPOUT RF generator.
// One generator instance/output is supported at a time.
class RP2040Gen {
public:
    // Start the generator on GP21 by default. Supported pins: GP21, GP23, GP24, GP25.
    bool begin(uint32_t frequencyHz, uint8_t gpioPin = 21);

    // Change the generated frequency without changing the output pin.
    bool setFrequency(uint32_t frequencyHz);

    // Disable the GPOUT output. Clock domains remain configured for the generator.
    void stop();

    // Call continuously from loop1() only when the sketch already uses Core 1.
    // In a sketch without setup1()/loop1(), the library runs this service itself.
    void poll();
};
