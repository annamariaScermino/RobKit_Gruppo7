# Report Tecnico — Lettura ADC in Millivolt e Curva Expo del Controller ESP32-S3

## 1. Contesto e Problema Riscontrato

Sul firmware del controller ESP-NOW (`env:controller_espnow`, ESP32-S3-DevKitC-1, joystick alimentati a **3.3 V** su pin **ADC1**):

1. Inizialmente la lettura degli assi analogici avveniva tramite `analogRead(pin)` assumendo un range fisso `0 .. 4095` con mappatura puramente lineare verso `[-500, +500]`.
2. Durante le prove su banco è emerso che il joystick della velocità (`J2`) tendeva a **saturare precocemente a `±500`** prima del fine corsa fisico e risultava poco modulabile alle inclinazioni intermedie.
3. Inoltre i due moduli joystick sono stati **ruotati fisicamente di 180°** (mantenendo il sinistro `J1` per lo sterzo a 360° e il destro `J2` per la velocità), richiedendo l'inversione software di tutti e 4 gli assi.

---

## 2. Perché siamo passati alla lettura in Millivolt (`analogReadMilliVolts`)

### Limiti di `analogRead()` grezzo su ESP32-S3
- L'ADC SAR dell'ESP32-S3 non è perfettamente lineare, soprattutto vicino agli estremi della scala (`0` e `4095`), e soffre di variazioni di offset/guadagno da chip a chip.
- Con attenuazione `ADC_11db`, la tensione massima realmente misurabile dall'ADC1 dell'ESP32-S3 è circa **3.13 V** (non 3.30 V pieni): oltre questa soglia la conversione satura.

### Vantaggi di `analogReadMilliVolts(pin)`
Sostituendo `analogRead()` con `analogReadMilliVolts()` in `src/controller/input_manager.cpp`:
- Viene sfruttata automaticamente la **calibrazione di fabbrica memorizzata negli eFuse** dell'ESP32-S3 (curve fitting Espressif), ottenendo una lettura molto più lineare e ripetibile.
- Tutti i parametri (`center`, `min`, `max`, `deadzone`) sono espressi in **millivolt reali (`mV`)**, rendendo immediata la diagnostica hardware e la calibrazione.

### Misure reali su banco e calibrazione
Dalla diagnostica seriale sui joystick alimentati a 3.3 V sono stati rilevati:
- **Centro a riposo**: `J1 ≈ (1511, 1594) mV`, `J2 ≈ (1519, 1528) mV` (autocalibrato ad ogni avvio con media su `CALIB_SAMPLES = 32` campioni).
- **Zona morta**: `JOY_DEADZONE_MV = 40 mV` — mantiene stabilmente a `0` tutti gli assi a riposo senza oscillazioni.
- **Escursione reale ai fine corsa**: **`0 mV .. 3133 mV`** su tutti gli assi.
- **Limiti configurati** in `src/controller/controller_config.h`: `MIN_MV = 10 mV`, `MAX_MV = 3120 mV` (sfruttano l'intero range utile misurato dall'ADC, lasciando un micro-margine ai bordi per garantire sempre il raggiungimento di `±500`).

*(Nota hardware: l'eventuale tratto meccanico residuo dove la tensione resta fissa a `0 mV` o `3133 mV` è dovuto al fine corsa elettrico del potenziometro e al tetto di `3133 mV` dell'ADC ESP32-S3; non può essere recuperato aumentando la scala numerica `±500`.)*

---

## 3. Perché abbiamo introdotto la Curva Expo (`JOY_SPEED_EXPO`)

### Problema della mappatura lineare
Con una risposta puramente lineare ($y = x$):
- Piccole inclinazioni dello stick attorno al centro producono già variazioni elevate di velocità, rendendo meno preciso il controllo a bassa velocità e nelle manovre fini.
- Dato che la corsa elettrica utile di un modulo joystick compatto è relativamente corta, la percezione soggettiva è di passare troppo rapidamente da fermo alla velocità massima.

### Funzione applicata
Sull'asse normalizzato $x \in [-1, +1]$ (calcolato dopo calibrazione di centro/estremi, deadzone e inversione 180°) applichiamo la curva cubica progressiva (**Expo**, standard nei radiocomandi RC):

$$y = (1 - \alpha)\,x + \alpha\,x^3$$

con parametro configurato **`JOY_SPEED_EXPO = 0.4f`** ($\alpha = 0.4$), poi riscalato su `[-500, +500]`:

| Inclinazione utile ($x$) | Risposta lineare ($\alpha = 0.0$) | Risposta Expo ($\alpha = 0.4$) | Risposta Expo ($\alpha = 0.6$) |
|---:|---:|---:|---:|
| 25% (`0.25`) | `125` | **`78`** | `55` |
| 50% (`0.50`) | `250` | **`175`** | `138` |
| 75% (`0.75`) | `375` | **`309`** | `277` |
| 100% (`1.00`) | `500` | **`500`** | `500` |

### Perché $\alpha = 0.4$ (e non $0.6$)
- Con $\alpha = 0.6$ la curva era molto dolce vicino al centro ma troppo ripida nell'ultimo 25% di corsa (`277 → 500`), accentuando la sensazione di salto verso il massimo.
- Con **`α = 0.4`** si ottiene un compromesso bilanciato: buona sensibilità alle basse velocità e progressione più uniforme fino a `±500`.

### Perché l'Expo è applicata solo a `J2` (velocità) e NON a `J1` (sterzo)
Lo sterzo su 360° viene calcolato in `src/controller/main_controller.cpp` tramite `atan2(j1_y, j1_x)`. Applicare una curva non lineare separatamente agli assi $X$ e $Y$ di `J1` distorcerebbe l'angolo calcolato (schiacciandolo verso gli assi cardinali $0^\circ, 90^\circ, 180^\circ, 270^\circ$). Per questo **`J1` resta lineare** mentre **l'Expo è applicata solo a `J2`**.

---

## 4. Filtro EMA (`JOY_EMA_ENABLED = 1`, `JOY_EMA_ALPHA = 0.3f`)

### Scopo del filtro
Oltre alla media locale su `ADC_SAMPLES = 8` campioni per singola lettura, abbiamo introdotto un filtro **EMA (Exponential Moving Average)** in `src/controller/input_manager.cpp` sui valori in millivolt prima della normalizzazione:

$$y_t = \alpha \cdot x_t + (1 - \alpha) \cdot y_{t-1}$$

con $\alpha = 0.3$ e periodo di campionamento $T = 20\text{ ms}$ (50 Hz), inizializzato all'avvio sullo zero calibrato (`axis_center_mv`) per evitare transitori al boot.

Vantaggi riscontrati nei test:
- **Soppressione del rumore residuo (jitter)** dell'ADC e dei micro-tremori della mano alle inclinazioni intermedie.
- **Transizioni più fluide (rampa naturale)**: nelle variazioni brusche dello stick o al rilascio improvviso da `500` a `0`, il comando converge dolcemente con una costante di tempo $\tau \approx T / \alpha \approx 67\text{ ms}$, riducendo strappi meccanici ed elettrici verso i motori pur mantenendo una buona reattività.

### Analogia con il Gradient Decay / Momentum nel Machine Learning
Riscrivendo la formula dell'EMA in forma incrementale:

$$y_t = y_{t-1} + \alpha \cdot (x_t - y_{t-1})$$

si nota subito l'equivalenza matematica con il decadimento esponenziale usato nell'ottimizzazione a discesa del gradiente (**Momentum**, **RMSProp**, **Adam** — spesso chiamato *exponential moving average* / *gradient decay*):
- A differenza di un gradiente puro (che è una derivata e amplifica gli scatti improvvisi), l'EMA esegue una **media pesata con decadimento esponenziale** della storia recente: ogni campione passato perde peso secondo $(1 - \alpha)^k$.
- Proprio come in **Momentum / Adam** il decadimento esponenziale dei gradienti smorza le oscillazioni rumorose tra un passo e l'altro e stabilizza la traiettoria di aggiornamento, sul controller l'EMA smorza il rumore dell'ADC e stabilizza la traiettoria del comando di velocità e sterzo.

---

## 5. Riepilogo Configurazione Attuale (`controller_config.h`)

- **Lettura ADC**: `analogReadMilliVolts()` con `ADC_11db` e media su `ADC_SAMPLES = 8` campioni.
- **Filtro temporale**: EMA attivo (`JOY_EMA_ENABLED = 1`, `JOY_EMA_ALPHA = 0.3f`, $\tau \approx 67\text{ ms}$ a 50 Hz).
- **Calibrazione**: centro automatico all'avvio (`32` campioni), estremi `10 .. 3120 mV`, deadzone `40 mV`.
- **Orientamento hardware (180°)**: `JOY_J1_X_INVERT = 1`, `JOY_J1_Y_INVERT = 1`, `JOY_J2_X_INVERT = 1`, `JOY_J2_Y_INVERT = 1`.
- **Scala e Expo**: `JOY_SCALE_MAX = 500`, `JOY_SPEED_EXPO = 0.4f` (solo su `J2`).
- **Pulsanti (`GPIO10..12`, interrupt `FALLING` + debounce a stati)**:
  - **`P1` (`GPIO10`)**: toggle modalità di guida **`MANUALE` (default) ↔ `AUTOPILOT`** (`SUP_CMD_SET_DRIVE_MODE`, `MODE_FLAG_AUTOPILOT`); in combo `P1 + P2` (1 s) esegue il recovery da E-STOP.
  - **`P2` (`GPIO11`)**: toggle modalità retromarcia **`DIRETTA` (default) ↔ `ROTAZIONE 180°`** (`SUP_CMD_SET_REVERSE_MODE`).
  - **`P3` (`GPIO12`)**: frenata di emergenza **E-STOP** con priorità massima (`SUP_CMD_EMERGENCY_STOP` × 3, resetta la guida a `MANUALE`).
