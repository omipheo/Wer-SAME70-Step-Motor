#include "dm556t_driver.h"
#include "pio_config.h"
#include "timer.h"
#include <instance/piod.h>

void dm556t_init(void) {
    // Ensure PMC clock for PIOD is enabled (done in sys_init now)
    
    // Configure pins as outputs and ensure PIO controller has control (PIO_PER)
    PIO_PinSetOutput(PIOD, DM556T_PULSE_PIN);
    PIO_PinSetOutput(PIOD, DM556T_DIR_PIN);
    PIO_PinSetOutput(PIOA, DM556T_EN_PIN);

    // Initial State:
    PIO_PinClear(PIOD, DM556T_PULSE_PIN);
    PIO_PinClear(PIOD, DM556T_DIR_PIN);
    
    // DM556T Enable pin is often Active LOW (Low = Enabled).
    // The user mentioned EN waveform is pulsing. 
    // Let's set it to a known state.
    PIO_PinClear(PIOA, DM556T_EN_PIN); 
}

void dm556t_enable(bool enable) {
    // If Active LOW: enable=true -> Pin CLEAR, enable=false -> Pin SET
    // If Active HIGH: enable=true -> Pin SET, enable=false -> Pin CLEAR
    // The user's waveform shows EN pulsing, which shouldn't happen if it's a steady state.
    if (enable) {
        PIO_PinClear(PIOA, DM556T_EN_PIN);
    } else {
        PIO_PinSet(PIOA, DM556T_EN_PIN);
    }
}

void dm556t_step(bool dir, uint32_t steps, uint32_t step_delay_us) {
    // Set Direction
    if (dir) {
        PIO_PinSet(PIOD, DM556T_DIR_PIN);
    } else {
        PIO_PinClear(PIOD, DM556T_DIR_PIN);
    }

    // Direction Setup Time (DM556T: >5us)
    delay_us(10); 

    // Pulse Generation
    for (uint32_t i = 0; i < steps; i++) {
        PIO_PinSet(PIOD, DM556T_PULSE_PIN);
        delay_us(step_delay_us); // High time
        
        PIO_PinClear(PIOD, DM556T_PULSE_PIN);
        delay_us(step_delay_us); // Low time
    }
}

void dm556t_test_loop(void) {
    dm556t_init();
    
    // Enable the driver
    dm556t_enable(true); 
    
    // Wait for driver to stabilize
    delay_ms(100);

    while (1) {
        // Move One Direction
        dm556t_step(true, 400, 500);
        
        delay_ms(500);
        
        // Move Opposite Direction
        dm556t_step(false, 400, 500);
        
        delay_ms(500);
    }
}
