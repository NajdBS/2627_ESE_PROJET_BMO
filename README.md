# 2627_ESE_PROJET_BMO — Robot BMO (Tri Autonome de Canettes)

Projet d'Option **3A ESE (Électronique et Systèmes Embarqués)** — Promotion 2026–2027.

---

## Objectifs du projet

Concevoir et réaliser de A à Z un robot mobile **entièrement autonome** (électronique embarquée sur PCB sur mesure, mécanique, et firmware temps réel) capable de repérer, trier et déposer des canettes métalliques posées dans une arène.

<!-- Photo du robot / de l'arène à ajouter ici -->

---

## Navigation dans le dépôt

| Documentation | Contenu |
| :--- | :--- |
| [README Firmware](firmware/README.md) | Architecture FreeRTOS préemptive, diagrammes de séquence, machine à états, asservissement en cascade PI + odométrie 2D, drivers et compilation |
| [README Hardware](hardware/README.md) | Conception KiCad, PCB, soudage, tests matériels et validation banc *(en cours de rédaction)* |
| [Tests PCB unitaires](hardware/hardware_tests/README.md) | Suite de tests matériels `TEST_00` à `TEST_14` |
| `docs/` | Diagrammes d'architecture (`BMO.drawio`, `BMO_Firmware_RTOS_Diagrams.drawio`) et nomenclature (`Composants_BMO.xlsx`) |

---

## Vue d'ensemble du système

| Sous-système | Choix technique |
| :--- | :--- |
| **Microcontrôleur** | STM32G474RBT3 (Cortex-M4 @ 170 MHz, 128 Ko Flash, 128 Ko RAM) |
| **Système temps réel** | FreeRTOS préemptif (`1 kHz` tick), architecture Objet Actif (`BSP` → file `app.events` → `APP`) |
| **Perception longue portée** | LiDAR 360° YDLIDAR X2 (`USART1` DMA) — détection de clusters canettes (`15..95 mm`) et des murs de l'arène |
| **Perception proche & sécurité** | 3 capteurs ToF VL53L0X sur `I2C3` (1 centre pince + 2 détection bord de table) |
| **Identification couleur** | Capteur RGB/Proximité APDS-9960 (`I2C3`) + éclairage blanc par anneau NeoPixel (12 LEDs) |
| **Propulsion & asservissement** | Double pont en H DRV8833 (`Slow Decay @ 20 kHz`) + encodeurs quadratiques (`2800 ticks/tour`, `Ø 43 mm`) + boucle vitesse PI 100 Hz avec feedforward & rampe + odométrie 2D (`entraxe 153 mm`) |
| **Préhension & IHM** | Servomoteur de pince (`TIM8`), écran OLED SSD1306 (`I2C2` DMA), buzzer PWM (`TIM17`), Bluetooth BLE (`USART3`) |
| **Énergie** | Batterie LiPo 1S + chargeur/Boost 5 V BQ25896 (`I2C1`) + jauge batterie BQ27220 (`I2C1`) |

---

## Équipe

- **Najd BEN SAAD**
- **Yassin GARAFI**
- **Achraf AHAL**
