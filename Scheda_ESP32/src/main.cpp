/**
 * @file    main.cpp
 * @brief   ESP32-S3 del rover: avvio e ciclo principale. La logica è in fsm_logic.cpp.
 */
#include <Arduino.h>
#include "fsm_logic.h"

void setup() {
  Serial.begin(115200);   /* console su USB */
  fsm_logic_init();
}

void loop() {
  fsm_logic();
}
