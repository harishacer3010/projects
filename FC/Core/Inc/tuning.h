/*
 * tuning.h -- live PID tuning over USART1 (BLE / Bluetooth UART module)
 *
 * Text protocol, one command per line (terminated by '\n' or '\r').
 * Lines are assembled byte by byte, so a command may arrive split into
 * several BLE packets (e.g. 20 bytes each) without any problem.
 *
 *   $GET                    -> {"p":{"roll_kp":0.8,...}}          all gains
 *   $SET,<name>,<value>     -> {"ack":"set","n":"roll_kp","v":0.9}
 *   $SAVE                   -> {"ack":"save"}      flash write   (disarmed only)
 *   $LOAD                   -> {"ack":"load"}      flash reload  (disarmed only)
 *   $DEFAULT                -> {"ack":"default"}   factory gains (disarmed only)
 *   $PING                   -> {"ack":"ping"}
 *
 *   Optional checksum "*HH" = XOR of every char between '$' and '*' (2 hex digits).
 *   Example:  $SET,roll_kp,0.9*3C
 *
 *   Errors: {"err":"chk|fmt|unknown|range|armed|flash|noflash"}
 *           "range" also carries "n","min","max".
 */
#ifndef INC_TUNING_H_
#define INC_TUNING_H_

#include "main.h"

/* 1 = SET accepted while armed (live in-flight tuning, values are range limited)
 * 0 = SET only accepted while disarmed                                          */
#ifndef TUNING_WHILE_ARMED
#define TUNING_WHILE_ARMED 1
#endif

void tuning_init(void);   /* after MX_USART1_UART_Init(), before the main loop */
void tuning_poll(void);   /* call every loop, BEFORE print_json()              */

#endif /* INC_TUNING_H_ */
