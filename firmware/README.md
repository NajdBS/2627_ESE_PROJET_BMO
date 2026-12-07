# Firmware — Robot BMO (STM32G474 + FreeRTOS)

Documentation technique du logiciel embarqué du robot BMO.  
Les schémas ci-dessous sont générés depuis [`docs/BMO_Firmware_RTOS_Diagrams.drawio`](../docs/BMO_Firmware_RTOS_Diagrams.drawio).

---

## 1. Architecture logicielle & FreeRTOS (Préemptive)

Le firmware est structuré en **3 couches** afin d'isoler complètement la logique applicative des registres STM32 :

- **`Src/main.c`** : configure les horloges HAL (`170 MHz`, tick HAL sur **`TIM6`**), puis crée les tâches par ordre de priorité.
- **`BSP/`** : encapsule tout le matériel dans un singleton privé `bsp_ctx`, exécute la boucle temps réel à **100 Hz** (`10 ms`) et gère l'écran OLED en **DMA non bloquant**.
- **`App/` (Objet Actif)** : n'inclut **aucun** en-tête HAL. Toute action passe par [`BSP/bsp.h`](BSP/bsp.h).

![Architecture FreeRTOS BMO](../docs/images/01_architecture_freertos.png)

### Tableau des tâches FreeRTOS ([`Inc/FreeRTOSConfig.h`](Inc/FreeRTOSConfig.h))

Ordonnancement **préemptif** (`configUSE_PREEMPTION = 1`), tick `1000 Hz`, Heap `16 Ko` (`heap_4`).

| Tâche | Priorité | Pile (mots 32 bits) | Cadence / Déclenchement | Rôle |
| :--- | :---: | :---: | :--- | :--- |
| **`Tmr Svc`** | **4** *(max)* | `256` | Sur échéance timer | Daemon des timers one-shot ; poste `EVT_TIMER` dans `app.events` |
| **`BSP`** | **3** | `512` | Périodique **10 ms (100 Hz)** (`vTaskDelayUntil`) | Capteurs, odométrie 2D, PI vitesse, émission d'événements |
| **`APP`** | **2** | `512` | Événementielle (`xQueueReceive`) | Objet Actif : exécute la machine à états (sans attente active) |
| **`DISPLAY`** | **1** | `256` | Sémaphore `display_request` | Envoi framebuffer OLED (`1 Ko`) sur `I2C2` via DMA (`ulTaskNotifyTake`) |
| **`IDLE`** | **0** *(min)* | `128` | Quand toutes les tâches bloquent | Tâche repos FreeRTOS |

---

## 2. Préemption & Pipeline DMA OLED

Ce chronogramme illustre comment les priorités (`4 > 3 > 2 > 1 > 0`) garantissent que l'affichage I2C (lent) ne retarde jamais la boucle de contrôle moteur à `10 ms` :

![Chronogramme de préemption FreeRTOS](../docs/images/02_chronogramme_preemption.png)

Zoom sur la synchronisation non bloquante de l'écran OLED (sémaphore binaire + notification DMA depuis l'interruption `I2C2_EV`) :

![Pipeline DMA OLED](../docs/images/04_pipeline_dma_oled.png)

---

## 3. Machine à États Finis (FSM) de la mission

Toute la logique décisionnelle se trouve dans `app_handle_event()` dans [`App/app.c`](App/app.c).  
Point clé : **la couleur est vérifiée pince ouverte (`VERIFY_COLOR`) avant toute fermeture (`GRABBING`)**, ce qui permet de laisser les canettes bleues sur place sans les saisir.

![Machine à États Finis BMO](../docs/images/03_machine_a_etats_fsm.png)

| État | Action principale | NeoPixel |
| :--- | :--- | :--- |
| `IDLE` | Attente bouton utilisateur ou BLE `START` | Éteinte |
| `SEARCH` | Scan LiDAR 360° (`15..95 mm`) hors zones Rouge/Verte et canettes ignorées | Cyan |
| `APPROACH` | Alignement et avance à `100 mm/s` vers la cible verrouillée (`4` scans) | Orange |
| `VERIFY_COLOR` | Frein actif, LED blanche, lecture `APDS-9960` pendant max `5 s` | Blanc |
| `GRABBING` | Fermeture de la pince (`1 s`) pour canette **Rouge** ou **Verte** | Rouge / Vert |
| `DELIVER` | Navigation odométrique 2D à `150 mm/s` vers zone Rouge (`-Y`) ou Verte (`+Y`) | Rouge / Vert |
| `RELEASE` | Ouverture pince, compteur `+1`, recul `150 mm`, pivot vers `(0, 0)` | Magenta |
| `AVOID` | Canette **Bleue** ou **Inconnue** : mémorise `(X, Y)`, recul `150 mm`, pivot `±120°` | Bleu / Jaune |
| `ERROR_LOW_BAT` | Arrêt d'urgence moteurs + buzzer erreur | Rouge |

---

## 4. Asservissement en Cascade & Odométrie 2D

Le contrôle moteur associe une **boucle externe de cap (10 Hz)** et une **boucle interne de vitesse PI + Feedforward par roue (100 Hz)** :

![Asservissement en Cascade et Odométrie 2D](../docs/images/05_asservissement_cascade.png)

| Paramètre | Valeur calibrée | Fichier |
| :--- | :--- | :--- |
| Mode PWM & fréquence | `Slow Decay @ 20 kHz`, linéaire (`MIN_PERMILLE = 0`) | [`BSP/drv8833/drv8833.h`](BSP/drv8833/drv8833.h) |
| Trim moteur gauche | `BSP_MOTOR_LEFT_SCALE = 0.96f` | [`BSP/bsp.h`](BSP/bsp.h) |
| Encodeurs | `2800 ticks/tour`, diamètre `43.0 mm` | [`BSP/encoder/encoder.h`](BSP/encoder/encoder.h) |
| Entraxe effectif | `BSP_WHEELBASE_MM = 153.0f` | [`BSP/bsp.h`](BSP/bsp.h) |
| Gains PI vitesse (100 Hz) | `KP = 2.5`, `KI = 12.0`, `KD = 0.0`, anti-windup | [`BSP/bsp.c`](BSP/bsp.c#L59-L63) |
| Feedforward & rampe | `KFF = 3.4`, `FF_OFFSET = 50.0`, `ACCEL = 500 mm/s²` | [`BSP/bsp.c`](BSP/bsp.c#L65-L67) |
| Mémoire canettes ignorées | `8` emplacements max, rayon `150 mm` | [`BSP/bsp.h`](BSP/bsp.h#L53-L55) |

---

## 5. Cartographie matérielle & Drivers BSP

| Driver | Bus / Timer STM32 | Adresse / Pins | Rôle |
| :--- | :--- | :--- | :--- |
| `drv8833` + `pid` | `TIM3` (`20 kHz`) | `PA6, PA7, PB0, PB1`, `PA4` (`nSLEEP`) | Ponts en H moteurs gauche/droite |
| `encoder` | `TIM2`, `TIM4` | `PA0/PA1`, `PB6/PB7` | Distance et vitesse roues |
| `ydlidar_x2` | `USART1` DMA + `TIM16` | `PC5` RX, `PA12` PWM | Scan LiDAR 360° |
| `vl53l0x` (x3) | `I2C3` | `0x30` (`PC2`), `0x31` (`PC3`), `0x32` (`PB13`) | 2 ToF sol + 1 ToF centre pince |
| `apds9960` | `I2C3` | `0x39` (`PC8/PC9`) | Capteur couleur RGB + proximité |
| `servo` | `TIM8` CH1 (`50 Hz`) | `PC6` | Pince de préhension |
| `neopixel` | `TIM15` CH1 DMA | `PB14` | Anneau 12 LEDs RGB |
| `ssd1306` + `bmo_screen` | `I2C2` DMA | `0x3C` (`PA8/PA9`) | OLED 128×64 (visages BMO + radar) |
| `buzzer` | `TIM17` CH1 | `PB5` | Effets sonores |
| `ble` | `USART3` + `USART2` | `PB10/PB11`, `PA10` (`BLE_EN`) | Commandes sans fil et console debug |
| `bq25896` & `bq27220` | `I2C1` | `0x6B` & `0x55` (`PB8/PB9`) | Chargeur LiPo, Boost 5 V et jauge |

---

## 6. Options & Compilation

### Flags utiles

- `APP_ENABLE_TERM_MAP` ([`App/app.c`](App/app.c#L60)) : `0` par défaut (`1` pour réactiver la carte ASCII via `MAP`).
- `BMO_SEARCH_SHOW_RADAR_MAP` ([`App/app.c`](App/app.c#L46)) : `1` pour le radar OLED en mode `SEARCH`, `0` pour l'animation des yeux.
- `BSP_SPEED_TEST` / `BSP_SPEED_LOG` ([`BSP/bsp.c`](BSP/bsp.c#L62-L70)) : `1` pour régler `KP`, `KI`, `KFF`, `FO` au terminal (`V 150`, `H`, `?`).
- `BSP_TOF_CLIFF_ENABLE` ([`BSP/bsp.h`](BSP/bsp.h#L32)) : `0` par défaut (`1` pour freiner sur bord de table).

### Build (CMake + Ninja + GCC ARM)

```powershell
cmake -B firmware/build/Debug -S firmware -G Ninja
cmake --build firmware/build/Debug
```

Empreinte mémoire (`Debug` avec `-Og -g3`) :
- **RAM** : `25 864 B / 128 KB` (**19,73 %**)
- **FLASH** : `97 512 B / 128 KB` (**74,40 %**)
