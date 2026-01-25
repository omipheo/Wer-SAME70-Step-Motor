#include "dm556t_driver.h"
#include "pio_config.h"
#include "timer.h"
#include <instance/piod.h>

void dm556t_init(void) {
    // Configure pins as outputs
    PIO_PinSetOutput(PIOD, DM556T_PULSE_PIN);
    PIO_PinSetOutput(PIOD, DM556T_DIR_PIN);
    PIO_PinSetOutput(PIOD, DM556T_EN_PIN);

    // Initial State:
    PIO_PinClear(PIOD, DM556T_PULSE_PIN);
    PIO_PinClear(PIOD, DM556T_DIR_PIN);
    // Determine default state for Enable pin based on driver logic
    // Usually Low = Disable, High = Enable or floating = Enable.
    // Starting with Low (Disabled/Safe state if Active High)
    PIO_PinClear(PIOD, DM556T_EN_PIN); 
}

void dm556t_enable(bool enable) {
    if (enable) {
        PIO_PinSet(PIOD, DM556T_EN_PIN);
    } else {
        PIO_PinClear(PIOD, DM556T_EN_PIN);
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
