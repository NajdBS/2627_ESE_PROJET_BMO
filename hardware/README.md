# Hardware — Robot BMO (PCB STM32G474 & Mécanique)

> **Statut** : documentation en cours de rédaction (captures KiCad, photos de soudage et relevés oscilloscope à ajouter).  
> Pour la partie logicielle, voir [README Firmware](../firmware/README.md).

---

## 1. Conception électronique (KiCad)

Les fichiers sources KiCad sont disponibles dans le dossier `../BMO/`.

- **TODO** : ajouter captures des feuilles schématiques (`STM32G474RBT3`, `Power`, `Motors`, `Sensors`) et vue 3D du PCB.

---

## 2. Routage PCB & Soudage

- **TODO** : ajouter photos du PCB nu, du PCB soudé (CMS + traversants), et notes de reprise éventuelles (pull-ups I2C, cavaliers `XSHUT`, connectique moteurs).

---

## 3. Validation matérielle & Tests unitaires PCB

La suite de tests bare-metal permettant de valider chaque périphérique indépendamment avant le firmware FreeRTOS se trouve ici :
- [Documentation des tests matériels](hardware_tests/README.md) ([pcb_tests.c](hardware_tests/pcb_tests.c) / [pcb_tests.h](hardware_tests/pcb_tests.h))

- **TODO** : ajouter captures de logs UART (`TEST_00` à `TEST_14`) et résultats finaux :
  - Bus `I2C1` (`BQ25896` 0x6B, `BQ27220` 0x55), `I2C2` (`SSD1306` 0x3C), `I2C3` (3x `VL53L0X` `0x30/0x31/0x32` + `APDS-9960` `0x39`)
  - Calibration moteurs (`DRV8833` Slow Decay @ 20 kHz, trim gauche `0.96`, encodeurs `2800 ticks/tour`, entraxe `153 mm`)

---

## 4. Alimentation & Mécanique

- **Alimentation** : Batterie LiPo 1S, chargeur USB + Boost 5 V (`BQ25896`), jauge batterie (`BQ27220`).
- **Mécanique** : Châssis robot, positionnement LiDAR 360°, pince servomoteur et capteur couleur.
- **TODO** : ajouter photos du robot assemblé et schéma de câblage final.
