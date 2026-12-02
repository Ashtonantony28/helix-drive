/* HIL link: interrupt-driven UART carrying framed sensor samples in and actuation/acks out (ADR 0004).
 * On the real joint board the same interfaces are fed by the ADC-complete ISR and the CAN-FD driver. */
#ifndef HELIX_HIL_LINK_H
#define HELIX_HIL_LINK_H

#include <stddef.h>
#include <stdint.h>
#include <zephyr/kernel.h>

#include "frame.h"

extern struct k_msgq g_sensor_q;
extern struct k_msgq g_cmd_q;

int hil_link_init(void);
int hil_link_send(const uint8_t *payload, size_t len);
uint32_t hil_link_rx_errors(void);
uint32_t hil_link_sensor_drops(void);

#endif /* HELIX_HIL_LINK_H */
