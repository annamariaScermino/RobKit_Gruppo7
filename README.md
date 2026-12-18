# RobKit_Gruppo7

## Comunicazione

Architettura di riferimento: `physical_architecture.svg` (cartella architettura del progetto).

Tutte le schede del rover stanno sullo stesso bus CAN (classico, 500 kbit/s,
ID standard, 8 byte, 120 Ω ai due capi). Non ci sono più collegamenti UART
nella catena di comunicazione.

| Scheda | Ruolo | Interfaccia CAN |
|---|---|---|
| H7 (STM32H725) | master, FreeRTOS | MCP2515 su SPI5 |
| G4 (STM32G474) | supervisione, temperatura | FDCAN1 (PA11/PA12) |
| G40 (STM32G474) | controllo motori: PI di velocità, encoder TIM3/TIM4, Sabertooth 2x12 su LPUART1 | FDCAN2 (PB13 TX, PB12 RX) |
| ESP32-S3 rover | riceve il radiocomando via ESP-NOW e lo mette sul CAN | TWAI (GPIO4 TX, GPIO5 RX) |

Il radiocomando è una seconda ESP32-S3 (joystick e pulsanti, progetto
PlatformIO `Scheda_ESP32_joystick`) che manda un pacchetto ESP-NOW ogni 20 ms
all'ESP32 del rover (progetto `Scheda_ESP32_rover`), più un
pacchetto comando quando si preme un pulsante. Joystick montati ruotati di 180°:
J2 asse X = velocità, J1 = sterzo. P1 = MANUALE/AUTOPILOT, P2 = retromarcia
diretta o con rotazione di 180°, P3 = E-STOP, P1+P2 tenuti 1 s = riarmo
(dettagli in `Scheda_ESP32_joystick/REPORT_JOYSTICK.md`). L'ESP32 del rover mette tutto
nello 0x040 (`Scheda_ESP32_rover/src/remote_rx.c`); un comando fa partire subito uno
0x040 in più. Il formato dei pacchetti è in `espnow_protocol.h`, uguale nei due
progetti. L'ESP32 non manda lo 0x010: E-STOP, riarmo, AUTOPILOT e
rotazione di 180° li devono gestire i supervisori (H7, G4), non ancora fatto;
per ora l'H7 smette solo di guidare col joystick in E-STOP e AUTOPILOT.

### ID CAN

ID più basso = più prioritario. Formato e funzioni in `can_comm.h` / `can_comm.c`,
uguali in tutte le schede (H7, G4, G40, ESP32). Numeri a 16 bit little-endian
(byte basso prima). In ogni frame B6 è il numero di sequenza del mittente
(0..255, serve a contare i frame persi); nei byte di flag il bit7 resta libero
per la parità.

| ID | Nome | Da -> a | Periodo | B0 | B1 | B2 | B3 | B4 | B5 | B6 | B7 |
|---|---|---|---|---|---|---|---|---|---|---|---|
| 0x010 | stop | supervisore (H7, o G4 se l'H7 è morta)* -> G40 | a evento | causa | 0 | 0 | 0 | 0 | id mittente | seq | CRC |
| 0x020 | heartbeat H7 | H7 -> tutti | 20 ms | v_ref L | v_ref H | w_ref L | w_ref H | flag | k | seq | mode |
| 0x021 | heartbeat G4 | G4 -> tutti | 20 ms | v_ref L | v_ref H | w_ref L | w_ref H | flag | k | seq | mode |
| 0x030 | comando motori | H7 -> G40 | 20 ms | v_sx L | v_sx H | v_dx L | v_dx H | flag | id master | seq | CRC |
| 0x040 | radiocomando | ESP32 -> H7, G4 | 20 ms e a ogni comando | j1_x | j1_y | j2_x | j2_y | flag | eventi pulsanti + modo | seq | età ESP-NOW |
| 0x050 | stato motori | G40 -> H7, G4 | dopo ogni 0x030, almeno ogni 20 ms | vel_sx L | vel_sx H | vel_dx L | vel_dx H | flag | eco seq 0x030 | seq | CRC |

- **0x010**: (*) previsto dal progetto; per ora lo manda solo l'H7 nella prova
  `CAN_HW_TEST` 3. Il passaggio alla G4 quando l'H7 è morta è da fare.
- **0x030**: v_sx, v_dx riferimenti di velocità in impulsi/s (int16, la G40
  limita a ±1506). Flag bit0 = ENABLE: a 0 i motori restano fermi.
  Flag bit1 = REARM: con ENABLE a 0 cancella uno stop 0x010.
- **0x040**: assi in percento (int8, -100..+100). Flag bit0 = LINK_OK
  (pacchetto ESP-NOW arrivato da meno di 100 ms), bit1 = J1_SW, bit2 = J2_SW,
  bit3..5 = BTN1..BTN3 premuti. B5 bit0..2 = pressioni di BTN1..BTN3 dall'ultimo
  frame; B5 bit3..6 = modo del radiocomando: bit3 retromarcia con rotazione di
  180°, bit4 E-STOP (lo 0x010 lo deve mandare il supervisore), bit5 rotazione
  di 180° in corso, bit6 AUTOPILOT; bit7 libero. In E-STOP gli assi sono a 0. B7 = età dell'ultimo pacchetto ESP-NOW in unità di 10 ms (255 = mai o
  troppo vecchio). Senza link l'ESP32 manda assi, pulsanti e modo a 0 e LINK_OK a 0.
- **0x050**: velocità misurate in impulsi/s (int16). Flag bit0 = ENABLE
  (riferimenti dal CAN applicati), bit1 = STOP attivo, bit2 = TIMEOUT (nessun
  0x030 da 200 ms). B5 = seq dell'ultimo 0x030 ricevuto: l'H7 lo usa per
  misurare il tempo di andata e ritorno.

### CRC end-to-end

Nei frame critici 0x010, 0x030 e 0x050 il byte B7 è un CRC-8/AUTOSAR
(polinomio 0x2F, init 0xFF, xor finale 0xFF, check "123456789" = 0xDF),
calcolato su ID (byte alto, byte basso) e B0..B6, con tabella `const` in flash.
Il CRC-15 del CAN protegge solo il filo; questo copre anche la SPI tra H7 e
MCP2515 e gli errori dentro le schede, e scarta un frame finito sotto l'ID
sbagliato. Insieme al numero di sequenza (B6) e ai timeout.

Chi riceve ricalcola il CRC e lo confronta con B7:
- G40: 0x030 sbagliato scartato (se continua scatta il timeout di 200 ms);
  0x010 sbagliato applicato lo stesso, perché fermarsi è sempre sicuro;
- H7 e G4: 0x050 (e 0x010 sulla G4) sbagliato scartato.
Gli scarti si contano in `crc_err`.

### Sicurezza della G40

La G40 ferma i motori (PWM a 0 e integrali del PI azzerati) se:
- arriva uno 0x010: resta ferma finché il master non manda uno 0x030 con
  REARM a 1 ed ENABLE a 0 (riarmo esplicito, dopo che il supervisore ha visto
  STOP nello 0x050), poi riparte col primo 0x030 con ENABLE a 1. Un 0x030
  normale con ENABLE a 0 non cancella lo stop;
- lo 0x030 ha ENABLE a 0;
- non arriva uno 0x030 da 200 ms (anche all'accensione).

In caso di errore grave (`Error_Handler`) manda al Sabertooth velocità 0 a
tutti e due i motori.

### Sabertooth 2x12 (Packetized Serial)

La G40 comanda il Sabertooth su LPUART1 (PC1 TX -> S1, 38400 8N1) in
Packetized Serial (`Scheda_G40/Core/Src/sabertooth.c`). Ogni pacchetto è
indirizzo, comando, dato e checksum = (indirizzo + comando + dato) & 0x7F.
M1 = motore sinistro (comandi 0/1), M2 = destro (comandi 4/5), dato 0..127.

DIP switch: 1 e 2 OFF (Packetized Serial), 3 secondo la batteria
(OFF = taglio litio attivo), 4, 5 e 6 ON (indirizzo 128).

All'accensione (senza bloccare il ciclo, il CAN parte subito) la G40 aspetta
1,5 s, manda 0xAA (autobaud), dopo 0,5 s ferma i motori e imposta il timeout
seriale del Sabertooth a 200 ms (comando 14). Se la G40 si blocca o il filo si
stacca, il Sabertooth ferma i motori da solo. Ogni secondo la G40 rimanda 0xAA
e il timeout, così se il Sabertooth si riavvia da solo (calo della batteria)
riparte entro un secondo. `g_sabertooth_stats` (Live Watch) conta pacchetti,
errori di invio e dice se l'avvio è finito (`ready`).

In `Scheda_G40/Core/Src/main.c`, `USE_CAN_REF` a 1 prende i riferimenti dal
CAN; a 0 torna la sequenza a gradini di prova (lo stato 0x050 parte comunque).

### Test

Test software sul PC: `sh Scheda_G4/Tests/run_tests.sh` (deve stampare
`TUTTI I TEST PASSATI`). Prove hardware al banco: `docs/test_can.md`.
