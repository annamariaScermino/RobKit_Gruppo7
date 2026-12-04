#include <Arduino.h>
#include "driver/twai.h"

#define CAN_TX_PIN 4
#define CAN_RX_PIN 5
#define UART_RX_PIN 42
#define UART_TX_PIN 43


void setup() {
  Serial.begin(115200);

  Serial2.begin(115200, SERIAL_8N1, UART_RX_PIN, UART_TX_PIN);

  twai_general_config_t g_config = TWAI_GENERAL_CONFIG_DEFAULT(
      (gpio_num_t)CAN_TX_PIN, 
      (gpio_num_t)CAN_RX_PIN, 
      TWAI_MODE_NORMAL
  );
  
  twai_timing_config_t t_config = TWAI_TIMING_CONFIG_500KBITS();
  
  twai_filter_config_t f_config = TWAI_FILTER_CONFIG_ACCEPT_ALL();

  // Installa e avvia il CAN
  // Si deve provare collegando la scheda al PC
  if (twai_driver_install(&g_config, &t_config, &f_config) == ESP_OK && twai_start() == ESP_OK) {
    Serial.println("Driver CAN avviato correttamente");
  } else {
    Serial.println("Errore avvio driver CAN");
  }
}

void loop() {
  // put your main code here, to run repeatedly:
}
