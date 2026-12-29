/**
 * @file    fsm_logic.h
 * @brief   Macchina a stati dell'ESP32-S3 del rover (nodo CAN + ricevitore ESP-NOW).
 */
#ifndef FSM_LOGIC_H
#define FSM_LOGIC_H

/* 1 = test a coppie Ping-Pong (TX 0x040 ogni 500 ms senza ESP-NOW, log 1 Hz); 0 = bridge ESP-NOW rover */
#ifndef CAN_PAIR_TEST_MODE
#define CAN_PAIR_TEST_MODE  1
#endif

/** Da chiamare una volta in setup(): avvia la ricezione ESP-NOW del radiocomando (se CAN_PAIR_TEST_MODE == 0). */
void fsm_logic_init(void);

/** Da chiamare in loop(): esegue un passo della macchina a stati. */
void fsm_logic(void);

#endif /* FSM_LOGIC_H */
