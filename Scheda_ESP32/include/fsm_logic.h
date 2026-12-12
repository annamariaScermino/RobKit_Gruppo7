/**
 * @file    fsm_logic.h
 * @brief   Macchina a stati dell'ESP32-S3 del rover (nodo CAN + ricevitore ESP-NOW).
 */
#ifndef FSM_LOGIC_H
#define FSM_LOGIC_H

/** Da chiamare una volta in setup(): avvia la ricezione ESP-NOW del radiocomando. */
void fsm_logic_init(void);

/** Da chiamare in loop(): esegue un passo della macchina a stati. */
void fsm_logic(void);

#endif /* FSM_LOGIC_H */
