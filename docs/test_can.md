# Test del CAN

Due livelli: i test software girano sul PC, quelli hardware al banco con le
schede collegate. Mappa degli ID e formato dei frame nel README.

## 1. Test software (PC)

Dalla cartella del repo:

```
sh Scheda_G4/Tests/run_tests.sh
```

Deve finire con `TUTTI I TEST PASSATI`. Lo script:

- controlla che `can_comm.h` e `can_comm.c` siano identici su H7, G4, G40 ed ESP32;
- `test_can_comm`: formato di tutti i frame, numeri di sequenza (persi,
  doppi, giro 255 -> 0), priorità degli ID, CRC-8 (valore di controllo 0xDF,
  tutti gli errori su 1, 2 e 3 bit del frame, ID sbagliato);
- `test_can_g40`: nodo motori con una HAL FDCAN finta (filtro, riferimenti,
  risposta 0x050 con l'eco, timeout 200 ms, stop e riarmo, frame errati,
  CRC sbagliato su 0x030 scartato, stop con CRC sbagliato applicato).

Su Windows serve gcc (MSYS2 o MinGW); in alternativa si lanciano a mano i
comandi gcc scritti in testa ai file di test.

## 2. Test hardware (banco)

**Prima di tutto: ruote sollevate da terra** in ogni prova con i motori.

I contatori si leggono col debugger di STM32CubeIDE (Live Watch):
`g_h7_stats` (H7), `g_can_stats` (G4), `g_can_g40_stats` (G40). L'ESP32 li
stampa ogni secondo sulla seriale a 115200.

Le prove 2.5-2.8 si attivano sull'H7 con `CAN_HW_TEST` (in
`Scheda_H7/Src/fsm_logic.c` o come simbolo del progetto): 0 normale,
1 motori, 2 CRC, 3 stop, 4 timeout. Finite le prove rimettere 0.

| # | Prova | Come | Risultato atteso |
|---|---|---|---|
| 2.1 | Terminazione | Schede spente: ohmmetro tra CANH e CANL | circa 60 Ω (due 120 Ω ai capi). 120 Ω = ne manca una; 40 Ω o meno = troppe (togliere il jumper sui moduli in mezzo) |
| 2.2 | Loopback H7 | Compilare con `CAN_H7_LOOPBACK`, bus scollegato | `hb_h7_loop.rx_ok` sale di 50 al secondo, `rx_lost` 0, `spi_err` 0 |
| 2.3 | Loopback G4 | Compilare con `CAN_G4_LOOPBACK` | `hb_g4_loop.rx_ok` sale di 50 al secondo, `rx_lost` 0 |
| 2.4 | Bus completo, a riposo | Tutte le schede, `CAN_HW_TEST` 0 | `rx_ok` di 0x020, 0x021, 0x030 e 0x050 sale di circa 50 al secondo sui nodi che li ricevono (la G40 riceve solo 0x030; 0x010 resta a 0), `rx_lost` e `crc_err` a 0, `tec`/`rec` a 0, `bus_off` 0. G40: flag di 0x050 senza STOP e TIMEOUT. H7: `rtt_count` sale, `rtt_max_us` sotto 10-12 ms (la G40 legge ogni 10 ms) |
| 2.5 | Motori dal CAN | `CAN_HW_TEST` 1 | ciclo di 12 s: fermo, avanti, indietro, ruote opposte a 300 imp/s. In `g_h7_stats.motor_last` vel_sx/vel_dx seguono il riferimento |
| 2.6 | CRC sbagliato | `CAN_HW_TEST` 2 | `g_can_g40_stats.crc_err` e `motor_cmd.rx_lost` salgono di 1 al secondo (il frame scartato); sull'H7 sale anche `rtt_mismatch`; nessun TIMEOUT, i motori non si fermano |
| 2.7 | Stop dal supervisore | `CAN_HW_TEST` 3 | ogni 5 s: `g_can_g40_stats.stop.rx_ok` +1; per 0,5 s motori fermi e flag STOP in 0x050 anche se l'H7 manda ENABLE 1 (lo stop resta finché non c'è il riarmo); poi 100 ms con REARM (riarmo esplicito) e i motori ripartono |
| 2.8 | Timeout comandi | `CAN_HW_TEST` 4 | ogni 5 s per 1 s niente 0x030: dopo 200 ms flag TIMEOUT, motori fermi, `timeouts` +1; poi ripartono |
| 2.9 | Scheda staccata | A bus attivo staccare CANH/CANL della G4, poi riattaccare | H7 ed ESP32: 0x021 non sale più, poi riprende; `rx_lost` conta il buco. Nessun bus-off sugli altri |
| 2.10 | H7 spenta | Spegnere l'H7 con `CAN_HW_TEST` 1 | entro 200 ms la G40 va in TIMEOUT e ferma i motori |
| 2.11 | Disturbo sul bus | Cortocircuito breve CANH-CANL (un attimo, con un filo) | `tec`/`rec` salgono e poi tornano a 0; se si va in bus-off `bus_off` sale (sulla G40 a ogni giro finché dura il disturbo) e il nodo riparte da solo |
| 2.12 | Radiocomando | Radiocomando acceso, poi spento | 0x040 con LINK_OK a 1 e assi che seguono i joystick (`g_h7_stats.remote_last`); spento: LINK_OK a 0 entro 120 ms (timeout 100 ms + periodo 20 ms), assi a 0 |

Annotare per ogni prova data, firmware (commit) e valori letti.
