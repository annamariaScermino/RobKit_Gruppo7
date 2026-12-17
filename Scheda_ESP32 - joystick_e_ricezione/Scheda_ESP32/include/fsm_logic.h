/**
 * @file    fsm_logic.h
 * @brief   Macchina a stati dell'ESP32-S3 (ponte CAN <-> UART verso G0).
 */
#ifndef FSM_LOGIC_H
#define FSM_LOGIC_H

/** Da chiamare una volta in setup(): apre la UART verso il G0. */
void fsm_logic_init(void);

/** Da chiamare in loop(): esegue un passo della macchina a stati. */
void fsm_logic(void);

#endif /* FSM_LOGIC_H */
