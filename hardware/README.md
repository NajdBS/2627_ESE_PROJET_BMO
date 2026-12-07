# Hardware — Robot BMO (PCB STM32G474)

<p align="center">
  <img src="images/pcb_3d_iso_kicad.png" alt="Vue 3D KiCad de la carte principale du robot BMO" width="620">
</p>

> **Statut au 07/12/2026** : carte fabriquée et assemblée (composants CMS) par JLCPCB, connecteurs soudés. L'alimentation est validée bloc par bloc (5 V, chargeur, 3,3 V), et la carte démarre sur l'USB-C comme sur batterie. `TEST_01` (HSI) et `TEST_02` (HSE + PLL) sont validés avec une vidéo et une capture UART ; les autres tests restent à documenter.
>
> Logiciel : [README Firmware](../firmware/README.md) · Tests de la carte : [hardware_tests](hardware_tests/README.md)

## Sommaire

- [Fiche technique](#fiche-technique)
- [1. Conception électronique (KiCad)](#1-conception-électronique-kicad)
- [2. Routage PCB & Soudage](#2-routage-pcb--soudage)
- [3. Validation matérielle & Tests unitaires PCB](#3-validation-matérielle--tests-unitaires-pcb)
- [4. Alimentation](#4-alimentation)
- [5. Problèmes rencontrés et corrections](#5-problèmes-rencontrés-et-corrections)
- [6. Reste à compléter](#6-reste-à-compléter)

---

## Fiche technique

| Élément | Valeur | Source |
| :--- | :--- | :--- |
| Microcontrôleur | STM32G474RBT3 (LQFP64), Cortex-M4 + FPU, 170 MHz max, 128 Ko de Flash, 128 Ko de RAM | DS12288 p.1, [`STM32G474xx_FLASH.ld:58-59`](../firmware/STM32G474xx_FLASH.ld#L58-L59) |
| Horloge | quartz HSE 16 MHz (Y1) + PLL, repli sur l'oscillateur interne HSI | `BMO/FAB/BMO_bom.csv`, [`main.c:181-203`](../firmware/Src/main.c#L181-L203) |
| Circuit imprimé | 4 couches, 82,0 × 89,5 mm, 1,6 mm d'épaisseur | `BMO.kicad_pcb` |
| Routage | 1 259 segments de piste, 565 vias | `BMO.kicad_pcb` |
| Énergie | USB-C 5 V, chargeur + boost 5 V BQ25896, jauge BQ27220, LDO 3,3 V AP2112K, batterie Li-ion 18650 à 1 cellule (Samsung SDI INR18650-35E) | feuille Power (4/5), photo de l'étape 6 (3.1) |
| Motorisation | double pont en H DRV8833, 2 motoréducteurs avec encodeurs, servo de pince | feuille Motors (5/5) |
| Capteurs | IMU MPU-6050 soudée sur la carte, couleur APDS-9960, 3 ToF VL53L0X, LiDAR YDLIDAR X2 | feuille Sensors (3/5), [`bsp.c:303-305`](../firmware/BSP/bsp.c#L303-L305) |
| Interface | écran OLED SSD1306, anneau NeoPixel 12 LEDs, buzzer (connecteur EXT), module BLE, boutons RESET / USER / ON-OFF, LED STATUS | feuilles 2/5, 3/5 et 4/5 |
| Fabrication | PCB et assemblage CMS par JLCPCB, connecteurs traversants soudés à la main | [`BMO/FAB/`](https://github.com/NajdBS/2627_ESE_PROJET_BMO/tree/main/BMO/FAB) |

---

## 1. Conception électronique (KiCad)

Le projet KiCad 10 est dans le dossier [`BMO/`](https://github.com/NajdBS/2627_ESE_PROJET_BMO/tree/main/BMO) à la racine du dépôt (branche `main`). Le schéma est hiérarchique : une feuille racine relie quatre blocs.

**Schéma complet en PDF vectoriel (zoomable)** : [docs/BMO_schema_complet.pdf](docs/BMO_schema_complet.pdf)

| Feuille | Contenu |
| :--- | :--- |
| 1/5 `BMO.kicad_sch` (racine) | liaisons entre les quatre blocs |
| 2/5 `STM32G474RBT3.kicad_sch` | STM32G474RBT3 (U1), quartz 16 MHz (Y1), filtre de VDDA/VREF+ (ferrite L1), connecteur de programmation SWD STDC14 (J2), boutons RESET (SW2) et USER (SW1), LED STATUS (D1), connecteur d'extension EXT (J1) |
| 3/5 `Sensors.kicad_sch` | IMU MPU-6050 (U2), ToF gauche et droit (J3, J4), capteur couleur (J5), OLED (J8), LiDAR X2 (J7), module BLE (J9), NeoPixel (J6) avec adaptation 3,3 V → 5 V par SN74AHCT1G125 (U3) |
| 4/5 `Power.kicad_sch` | USB-C (J10) + protection ESD USBLC6 (U4), chargeur BQ25896 (U7), jauge BQ27220 (U6), LDO AP2112K-3.3 (U5), diode idéale (Q1, Q2), activation du boost (Q3), cavaliers JP1 à JP3, LEDs d'état, bouton et connecteur ON/OFF (SW3, J12), batterie (J11) |
| 5/5 `Motors.kicad_sch` | double pont en H DRV8833 (U8), résistances de mesure 0,2 Ω (R29, R30), moteurs gauche et droit (J13, J15), servo de pince (J14) |

| 1/5 Racine | 2/5 STM32G474RBT3 |
| :---: | :---: |
| <img src="images/sch_1_racine.png" alt="Feuille racine du schéma" width="420"> | <img src="images/sch_2_stm32g474.png" alt="Feuille STM32G474RBT3" width="420"> |
| **3/5 Capteurs** | **4/5 Alimentation** |
| <img src="images/sch_3_capteurs.png" alt="Feuille capteurs" width="420"> | <img src="images/sch_4_alimentation.png" alt="Feuille alimentation" width="420"> |
| **5/5 Moteurs** | |
| <img src="images/sch_5_moteurs.png" alt="Feuille moteurs" width="420"> | |

**Vérifications** (kicad-cli 10.0.4, 07/12/2026) : ERC 0 erreur (2 avertissements de bibliothèque) ; DRC 0 erreur, 0 connexion manquante. La comparaison schéma/PCB donne 10 avertissements, tous dus aux 5 points de test renommés sur le PCB (`VBUS`, `5V`, `SYS`, `VBAT`, `3V3A` au lieu de `VBUS1`, `5V1`…).

### Vues 3D

| Dessus | Dessous |
| :---: | :---: |
| <img src="images/pcb_3d_dessus_kicad.png" alt="Vue 3D KiCad, face dessus" width="380"> | <img src="images/pcb_3d_dessous_kicad.png" alt="Vue 3D KiCad, face dessous" width="380"> |

---

## 2. Routage PCB & Soudage

### Empilement 4 couches

| Couche | Rôle |
| :--- | :--- |
| F.Cu (dessus) | composants et signaux |
| In1.Cu | plan de masse GND continu : chemin de retour court sous chaque piste |
| In2.Cu | plans d'alimentation +3.3V, +5V et VBUS |
| B.Cu (dessous) | signaux et remplissage GND |

| Routage, plans de cuivre masqués | Routage avec les plans de cuivre |
| :---: | :---: |
| <img src="images/pcb_routage_sans_plans.png" alt="Routage sans les plans" width="380"> | <img src="images/pcb_routage_avec_plans.png" alt="Routage avec les plans" width="380"> |

Fichiers de fabrication JLCPCB (Gerber, BOM, CPL) : [`BMO/FAB/`](https://github.com/NajdBS/2627_ESE_PROJET_BMO/tree/main/BMO/FAB).

### Carte reçue de JLCPCB

<img src="images/photo_carte_recue.jpg" alt="Carte reçue avec les composants CMS montés" width="360">

Composants CMS montés par JLCPCB. À la réception, les connecteurs traversants ne sont pas soudés et les cavaliers JP1, JP2 et JP3 sont ouverts (voir 3.1).

### Carte soudée, sur batterie

<img src="images/photo_carte_soudee_batterie.jpg" alt="Carte soudée sur la plaque du robot, alimentée par une cellule 18650" width="360">

Connecteurs traversants (JST XH) soudés, carte montée sur la plaque du robot et alimentée par une cellule Li-ion 18650 sur J11, sans câble USB (étape 6 du 3.1).

**À compléter** : photo du PCB nu, reprises éventuelles.

---

## 3. Validation matérielle & Tests unitaires PCB

### 3.1 Première mise sous tension, bloc par bloc

Les cavaliers à souder JP1, JP2 et JP3 sont ouverts à la livraison. Ils coupent l'alimentation en trois blocs, que l'on ferme un par un avec une alimentation de laboratoire limitée en courant : si un bloc est en court-circuit, la limite protège la carte et on sait quel bloc chercher.

| Étape | Action | Résultat | Photo |
| :---: | :--- | :--- | :---: |
| 1 | Alimentation de laboratoire Metrix AX 503 réglée à 5,0 V, limite de courant réglée à 0,70 A (sortie en court-circuit) | 05,0 V affiché, puis 0,70 A avec le voyant LIMIT | [a](images/alim_1_generateur_5V.jpg) · [b](images/alim_2_limite_0A70.jpg) |
| 2 | JP1 soudé (USB-C → VBUS). 5 V appliqué sur le point de test `VBUS`, masse sur un trou de fixation | LED D3 « 5V » allumée : la diode idéale Q1/Q2 alimente le rail +5V | [c](images/alim_3_JP1_D3.jpg) |
| 3 | JP2 soudé (+5V → entrée VBUS du BQ25896) | LED D2 « PG » (verte) allumée : PG au niveau bas, l'entrée est reconnue bonne (SLUSC76C p.5). LED D4 « CHG » (orange) allumée : STAT au niveau bas (voir la note) | [d](images/alim_4_JP2_D2_D4.jpg) |
| 4 | JP3 soudé (SYS → LDO AP2112K-3.3) | LED D5 « 3V3 » allumée | [e](images/alim_5_JP3_D5.jpg) |
| 5 | Mesure au multimètre Agilent U3402A sur le point de test `3V3A` (après la ferrite L1) | **3,3003 V** continu | [f](images/alim_6_3V3A_3V3003.jpg) |
| 6 | Batterie Li-ion 18650 (Samsung SDI INR18650-35E) branchée sur J11, sans câble USB | LEDs D3 « 5V », D5 « 3V3 » et D1 « STATUS » allumées, D2 et D4 éteintes : le boost du BQ25896 fournit le +5V et le programme du STM32 tourne sur batterie. Sans entrée USB, PG et STAT restent hauts (SLUSC76C p.5) | [g](images/photo_carte_soudee_batterie.jpg) |

| Après JP1 | Après JP2 | Après JP3 | Mesure sur 3V3A |
| :---: | :---: | :---: | :---: |
| <img src="images/alim_3_JP1_D3.jpg" alt="D3 5V allumée" height="190"> | <img src="images/alim_4_JP2_D2_D4.jpg" alt="D2 PG et D4 CHG allumées" height="190"> | <img src="images/alim_5_JP3_D5.jpg" alt="D5 3V3 allumée" height="190"> | <img src="images/alim_6_3V3A_3V3003.jpg" alt="Multimètre 3,3003 V" height="190"> |
| D3 « 5V » | D2 « PG » + D4 « CHG » | D5 « 3V3 » | 3,3003 V |

À noter :

- **Chemin USB-C** : le point de test `VBUS` est après JP1, donc l'étape 2 ne testait pas le connecteur. Sur la vidéo du `TEST_02` (3.2), la carte est alimentée seulement par un câble USB-C sur J10, sans batterie (J11 vide) : D3 « 5V » et D5 « 3V3 » sont allumées. Le chemin J10 → JP1 → +5V fonctionne ; la tension sur `TP4` (côté connecteur) n'est pas encore mesurée.
- **D4 « CHG » à l'étape 3** : elle s'allume alors qu'aucune batterie n'est branchée (J11 pas encore soudé). D'après la datasheet, STAT au niveau bas signifie « charge en cours », et un défaut fait clignoter STAT à 1 Hz (SLUSC76C p.5). Hypothèse : le chargeur voit les condensateurs de BAT (C37, C38) comme une batterie vide. À confirmer en branchant l'USB-C avec la batterie : D4 doit rester allumée pendant la charge, puis s'éteindre à la fin.
- **3,3003 V** : écart de +0,3 mV par rapport à 3,3 V.

### 3.2 Tests unitaires `TEST_00` à `TEST_13`

La suite bare-metal [`pcb_tests.c`](hardware_tests/pcb_tests.c) / [`pcb_tests.h`](hardware_tests/pcb_tests.h) teste chaque bloc seul, avant le firmware FreeRTOS (mode d'emploi : [hardware_tests/README.md](hardware_tests/README.md)). La sortie `printf` passe par USART2 (ST-Link VCP, 115200 bauds). La liste compte 14 scénarios, de `TEST_00` à `TEST_13` ([`pcb_tests.h:14-27`](hardware_tests/pcb_tests.h#L14-L27)).

| Test | Ce qui est vérifié | Résultat |
| :--- | :--- | :---: |
| `TEST_00_I2C_SCANNER` | présence des composants sur les 3 bus I2C (adresses en 3.3) | à compléter |
| `TEST_01_HSI_BLINK` | oscillateur interne HSI (16 MHz) + PLL à 170 MHz, LED STATUS (PA5) | **OK** : LED toutes les 500 ms, « HSI LED OK (170 MHz) » |
| `TEST_02_HSE_BLINK` | quartz HSE (PF0/PF1) + PLL 170 MHz (voir le point 7 de la section 5) | **OK** : LED toutes les 250 ms, « HSE + PLL OK (170 MHz) » |
| `TEST_03_BUTTONS_LEDS` | boutons USER (PC13) et ON/OFF (PA11), entrées `MOT_nFAULT`, `CHARGER_INT`, `FG_GPOUT` | à compléter |
| `TEST_04_UART_VCP_BLE` | USART2 vers le PC (PA2/PA3), USART3 vers le module BLE (PC10/PC11), `BLE_EN` (PA10) | à compléter |
| `TEST_05_OLED_DISPLAY` | affichage sur l'OLED SSD1306 (I2C2, `0x3C`) | à compléter |
| `TEST_06_BUZZER_PWM` | notes PWM sur le buzzer, TIM17_CH1 (PB5) | à compléter |
| `TEST_07_SERVO_PINCE` | servo de pince à 0, 90 et 180°, TIM8_CH1 (PC6) | à compléter |
| `TEST_08_MOTORS_DRV8833` | moteurs DC par le DRV8833, TIM3_CH1 à CH4 (PA6/PA7, PB0/PB1), `MOT_nSLEEP` (PA4) | à compléter |
| `TEST_09_ENCODERS` | encodeurs en quadrature, TIM2 (PA0/PA1) et TIM4 (PB6/PB7) | à compléter |
| `TEST_10_NEOPIXEL_RING` | anneau de 12 LEDs WS2812B, TIM15_CH1 + DMA (PB14) | à compléter |
| `TEST_11_SENSORS_RAW` | lecture brute du MPU-6050, de l'APDS-9960 et des ToF gauche et droit | à compléter |
| `TEST_12_POWER_BATTERY` | jauge BQ27220, chargeur BQ25896, commande du boost 5 V | à compléter |
| `TEST_13_LIDAR_X2` | trames du YDLIDAR X2 sur USART1 + DMA (PC5), moteur du LiDAR TIM16_CH1 (PA12) | à compléter |

#### Preuves : `TEST_01` et `TEST_02`

Carte alimentée par l'USB-C, sortie UART lue avec HTerm (COM15 = ST-Link VCP, 115200 bauds, 8N1).

| Test | LED STATUS (D1) | Sortie UART |
| :--- | :---: | :---: |
| `TEST_01_HSI_BLINK` | <img src="images/test01_hsi_led_status.gif" alt="LED STATUS qui clignote pendant le TEST_01" width="300"> | <img src="images/test01_hsi_uart.png" alt="HTerm : HSI LED OK (170 MHz)" width="480"> |
| `TEST_02_HSE_BLINK` | <img src="images/test02_hse_led_status.gif" alt="LED STATUS qui clignote pendant le TEST_02" width="260"> | <img src="images/test02_hse_uart.png" alt="HTerm : HSE + PLL OK (170 MHz)" width="480"> |

- **Horloge des deux tests** : 170 MHz par la PLL dans les deux cas, SYSCLK = source / PLLM × 85 / 2. `TEST_01` part du HSI 16 MHz avec PLLM = /4 (même réglage que le repli HSI du firmware, [`main.c:193-203`](../firmware/Src/main.c#L193-L203)). `TEST_02` part du quartz Y1 de 16 MHz : pour obtenir 170 MHz, PLLM doit aussi valoir /4.
- **Durées mesurées image par image sur les vidéos (30 images/s)** : la LED change d'état toutes les 499,8 ms pour `TEST_01` (`HAL_Delay(500)`, [`pcb_tests.c:119-123`](hardware_tests/pcb_tests.c#L119-L123)) et toutes les 250,7 ms pour `TEST_02` (`HAL_Delay(250)`, [`pcb_tests.c:140-143`](hardware_tests/pcb_tests.c#L140-L143)).
- `HAL_Delay` et le débit de l'UART sont calculés à partir de la fréquence que le firmware croit avoir. Des durées justes et un texte lisible à 115200 bauds montrent que l'horloge réelle est bien de 170 MHz : le firmware flashé pour `TEST_02` utilise donc PLLM = /4. Avec PLLM = /2 (réglage du code du dépôt, point 7 de la section 5), on aurait 340 MHz, la LED changerait d'état toutes les 125 ms et le texte serait illisible.

### 3.3 Bus I2C et adresses

| Bus | Broches STM32 | Pull-ups | Composants (adresse 7 bits) |
| :--- | :--- | :--- | :--- |
| I2C1 (énergie) | PB8 SCL, PB9 SDA | R1, R3 : 4,7 kΩ | chargeur BQ25896 `0x6B`, jauge BQ27220 `0x55` |
| I2C2 (écran) | PA9 SCL, PA8 SDA | R5, R6 : 2,2 kΩ (non montées au schéma, mais présentes dans la BOM JLCPCB : à vérifier sur la carte) | OLED SSD1306 `0x3C` |
| I2C3 (capteurs) | PC8 SCL, PC9 SDA | R7, R8 : 2,2 kΩ | MPU-6050 `0x68`, APDS-9960 `0x39`, VL53L0X gauche `0x30`, droit `0x31`, pince `0x32` |

Sources : netlist KiCad, [`pcb_tests.c:63-72`](hardware_tests/pcb_tests.c#L63-L72), [`bsp.c:303-305`](../firmware/BSP/bsp.c#L303-L305). Les VL53L0X démarrent tous à l'adresse `0x29` : le firmware les allume un par un avec leur broche XSHUT (PC2, PC3, PB13) et donne à chacun sa propre adresse.

### 3.4 Calibration des moteurs (valeurs du firmware)

| Paramètre | Valeur | Fichier |
| :--- | :--- | :--- |
| Pilotage du DRV8833 | slow decay, PWM à 20 kHz | [`drv8833.h:15-18`](../firmware/BSP/drv8833/drv8833.h#L15-L18) |
| Correction de vitesse du moteur gauche | × 0,96 (rapport droite/gauche mesuré) | [`bsp.h:40`](../firmware/BSP/bsp.h#L40) |
| Résolution des encodeurs | 2 800 ticks par tour de roue (comptage en quadrature ×4) | [`encoder.h:15-16`](../firmware/BSP/encoder/encoder.h#L15-L16) |
| Diamètre de roue | 43 mm | [`encoder.h:17`](../firmware/BSP/encoder/encoder.h#L17) |
| Entraxe effectif | 153 mm (calibré) | [`bsp.h:39`](../firmware/BSP/bsp.h#L39) |

Un tick correspond à π × 43 / 2 800 ≈ 0,048 mm de déplacement de la roue.

---

## 4. Alimentation

### 4.1 Arbre d'alimentation

```mermaid
flowchart LR
    USB["USB-C J10<br>5 V"] -->|JP1| VBUS["VBUS"]
    VBUS -->|diode idéale Q1 + Q2| P5["+5V"]
    P5 -->|JP2| CHG["Chargeur BQ25896<br>U7"]
    CHG -.->|boost OTG sur batterie| P5
    CHG ==>|charge sur USB, shunt R21 10 mΩ| BAT["Batterie Li-ion 18650<br>J11"]
    BAT -->|décharge sur batterie| CHG
    GAUGE["Jauge BQ27220<br>U6"] -.->|mesure| BAT
    CHG -->|SYS puis JP3| LDO["LDO AP2112K-3.3<br>U5"]
    LDO --> P33["+3.3V"]
    P33 -->|ferrite L1| P33A["+3V3A"]
    P5 --> L5["DRV8833 moteurs, servo,<br>LiDAR, NeoPixel, BLE"]
    P33 --> L33["STM32G474, MPU-6050,<br>capteurs I2C, OLED"]
    P33A --> LA["VDDA et VREF+<br>du STM32"]
```

- **Sur USB** : le 5 V de l'USB-C passe par JP1, puis par une diode idéale (Q1 + Q2) vers le rail +5V. Le BQ25896 prend son entrée sur ce +5V (JP2) et charge la batterie.
- **Sur batterie** : le BQ25896 passe en boost (mode OTG) et produit lui-même le +5V. Q3 interdit ce mode tant que l'USB est branché : VBUS présent, Q3 conduit et tire la broche OTG à 0 ; VBUS absent, Q3 est bloqué et R19 tire OTG vers SYS. Le firmware doit aussi activer `OTG_CONFIG` (point 5 de la section 5).
- La diode idéale empêche le boost de renvoyer du courant vers le connecteur USB.
- Le 3,3 V vient du LDO AP2112K-3.3, alimenté par SYS (JP3). La partie analogique du STM32 (VDDA, VREF+) est filtrée par la ferrite L1 (600 Ω à 100 MHz) : c'est le rail +3V3A.
- La jauge BQ27220 mesure le courant de la batterie sur le shunt R21 de 10 mΩ.

### 4.2 Rails et points de test

| Rail | Produit par | Alimente | Point de test | Mesuré |
| :--- | :--- | :--- | :---: | :--- |
| USB 5 V | connecteur USB-C J10 | JP1 | `TP4` | D3 allumée sur USB-C seul (3.2), tension à mesurer |
| VBUS | USB, après JP1 | diode idéale Q1/Q2, grille de Q3 | `VBUS` | 5,0 V appliqué (alimentation de laboratoire) |
| +5V | diode idéale (USB) ou boost du BQ25896 (batterie) | DRV8833 (VM), servo, LiDAR, NeoPixel (via U3), BLE, connecteur EXT, entrée du BQ25896 (JP2) | `5V` | D3 allumée |
| SYS | BQ25896 | LDO (JP3), LEDs D2 et D4 | `SYS` | à mesurer |
| BAT | batterie J11, à travers le shunt R21 | BQ25896, BQ27220 | `VBAT` | à mesurer |
| +3.3V | LDO AP2112K-3.3 | STM32, MPU-6050, capteurs I2C, OLED, encodeurs | `3V3` | D5 allumée |
| +3V3A | +3.3V après la ferrite L1 | VDDA et VREF+ du STM32 | `3V3A` | **3,3003 V** |

### 4.3 Dimensionnement

| Point | Valeur | Calcul et source |
| :--- | :--- | :--- |
| Limite de courant d'entrée du chargeur (broche ILIM, R18 = 470 Ω) | 0,755 A typique (0,68 à 0,83 A) | I = K<sub>ILIM</sub> / R<sub>ILIM</sub> = 355 / 470, avec K<sub>ILIM</sub> = 320 / 355 / 390 A·Ω (SLUSC76C p.5 et p.10) |
| Tension du boost sur batterie | 4,998 V | REG0A = `0x72` ([`bq25896.c:89`](../firmware/BSP/bq25896/bq25896.c#L89)), SLUSC76C p.10 |
| Limite de courant du boost | 1,2 A réglée, déclenchement entre 1,2 et 1,65 A | REG0A[2:0] = `010`, SLUSC76C p.10 |

> **Point de vigilance (non mesuré)** : sur batterie, tout le rail +5V (2 moteurs, servo, LiDAR, NeoPixel, BLE) passe par le boost du BQ25896, limité à 1,2 A. Le courant réel en mouvement (démarrage des moteurs, servo et LiDAR en même temps) reste à mesurer.

---

## 5. Problèmes rencontrés et corrections

| # | Problème | Cause | Correction | Statut |
| :---: | :--- | :--- | :--- | :---: |
| 1 | Connecteur USB-C indisponible chez JLCPCB | GCT USB4105-GF-A (LCSC C3020560) en rupture de stock | remplacé par la référence LCSC C5184243 sur la même empreinte, position vérifiée dans l'aperçu JLCPCB | corrigé (`4fc2788`, `18526c3`) |
| 2 | Composants décalés ou tournés dans l'aperçu d'assemblage JLCPCB | origines et rotations des empreintes JLCPCB différentes de celles de KiCad | fichier CPL corrigé (26 lignes), puis USB-C J10 et jauge U6 recentrés | corrigé (`18526c3`, `a72739e`) |
| 3 | Le STM32 peut démarrer sur son bootloader au lieu du programme | PB8 est aussi la broche BOOT0, tirée au 3,3 V par R1 (pull-up de I2C1 SCL) ; avec les option bytes d'usine, BOOT0 est lu sur PB8 | régler une fois les option bytes avec STM32CubeProgrammer : `nSWBOOT0 = 0`, `nBOOT0 = 1` (RM0440, tableau 5) | à confirmer |
| 4 | Pull-down parasite sur PB4 et PB6 (PB6 = entrée encodeur TIM4) | résistances « dead battery » de l'UCPD actives au démarrage quand PA9/PA10 sont à 1 (DS12288 p.72, note 6) | `HAL_PWREx_DisableUCPDDeadBattery()` dans [`stm32g4xx_hal_msp.c:78`](../firmware/Src/stm32g4xx_hal_msp.c#L78) | corrigé |
| 5 | Pas de +5V sur batterie, réglages du chargeur perdus après 40 s | BQ25896 : boost désactivé au reset (`OTG_CONFIG = 0`) et watchdog I2C de 40 s | le firmware coupe le watchdog et active le boost (REG03, REG0A = `0x72`) : [`bq25896.c`](../firmware/BSP/bq25896/bq25896.c), option `PCB_ENABLE_5V_BOOST_ON_BATTERY` des tests | corrigé : +5V présent sur batterie (3.1, étape 6) |
| 6 | Erreurs de sérigraphie sur les cartes fabriquées | étiquettes de connecteurs | J5 (couleur) : broche notée `T2_INT` au lieu de `COLOR_INT` ; J9 : « BLUTOOTH » | à corriger à la prochaine révision (aucun effet électrique) |
| 7 | Réglage d'horloge du firmware incompatible avec le quartz | le firmware suppose un quartz de 8 MHz (`HSE_VALUE` = 8 MHz dans [`stm32g4xx_hal_conf.h:118`](../firmware/Inc/stm32g4xx_hal_conf.h#L118) et le `.ioc`, `PLLM = /2` dans [`main.c:185`](../firmware/Src/main.c#L185)) alors que Y1 fait 16 MHz : VCO = 16 / 2 × 85 = 680 MHz, au-delà des 344 MHz maximum (DS12288 tableau 46, p.123) | `HSE_VALUE` = 16 MHz dans le `.ioc` et `PLLM = /4` : VCO = 16 / 4 × 85 = 340 MHz, SYSCLK = 340 / 2 = 170 MHz | **ouvert** dans le code du dépôt ; la carte tourne à 170 MHz avec le firmware de test (`TEST_02`, 3.2) |

---

## 6. Reste à compléter

- [ ] Photo du PCB nu, reprises éventuelles (section 2)
- [x] Chemin USB-C → JP1 → +5V (vidéo du `TEST_02`, section 3.1)
- [ ] Charge de la batterie par l'USB-C (LED D4) et tension sur `TP4` (section 3.1)
- [x] `TEST_01` et `TEST_02` : vidéo et capture UART (section 3.2)
- [ ] Captures UART de `TEST_00` et de `TEST_03` à `TEST_13`, relevés à l'oscilloscope (section 3.2)
- [ ] Mesure du courant sur batterie, robot en mouvement (section 4.3)
- [ ] Correction de l'horloge dans le code du dépôt : `HSE_VALUE` = 16 MHz et `PLLM = /4`, comme le firmware de test (section 5, point 7)

---

<sub>Schéma PDF généré avec kicad-cli 10.0.4 à partir du projet `BMO/` (07/12/2026). Vues 3D capturées dans la visionneuse 3D de KiCad. GIF tirés des vidéos des tests. Conception de la carte : Najd BEN SAAD, Achraf AHAL, Yassin GARAFI.</sub>
