# Commande PWM d'un moteur à courant continu sur BeagleBone Black
### Module noyau Linux temps réel · mesure de vitesse par encodeur · correcteur PI · analyse de latence

> **In English:** a Linux kernel module for the BeagleBone Black (AM3358, Debian 13, `PREEMPT_RT` kernel) that controls a
> DC motor from a potentiometer, entirely in kernel space. A 1 kHz `SCHED_FIFO` thread reads the ADC, measures the speed
> from encoder interrupts, runs open loop or a fixed-point PI speed controller, and drives the motor by hardware PWM
> (EHRPWM1, 20 kHz). Every period it logs wake-up latency, jitter and execution time to `/proc/pwm_stats`; scripts
> collect the data and plot it. The documentation below is in French.

**Contexte :** projet de cours, 3e année génie électrique, ENIT, 2026/2027. Le module noyau (pilote plateforme + overlay
Device Tree, compilé avec le Makefile de l'enseignant) était une exigence du projet.
**Auteur :** Melek Chourabi, élève ingénieur en génie électrique, ENIT (École Nationale d'Ingénieurs de Tunis)
**Cible :** BeagleBone Black (AM3358, Cortex-A8), Debian 13, noyau Linux avec `PREEMPT_RT`

---

## Sommaire

1. [Présentation](#1-présentation)
2. [Matériel et câblage](#2-matériel-et-câblage)
3. [Architecture](#3-architecture)
4. [Organisation du dépôt](#4-organisation-du-dépôt)
5. [Installation et utilisation](#5-installation-et-utilisation)
6. [Référence : paramètres et interfaces](#6-référence--paramètres-et-interfaces)
7. [Protocole expérimental et état du projet](#7-protocole-expérimental-et-état-du-projet)
8. [Dépannage](#8-dépannage)
9. [Limites et améliorations possibles](#9-limites-et-améliorations-possibles)

Explications détaillées du code, du correcteur PI et du temps réel : [`docs/explications.md`](docs/explications.md).

---

## 1. Présentation

Le projet commande la vitesse d'un moteur à courant continu à partir d'un potentiomètre, **entièrement dans le noyau Linux** de la BeagleBone Black :

| Fonction | Réalisation |
|---|---|
| Lecture de la consigne | potentiomètre sur une entrée analogique (ADC 12 bits du AM3358) |
| Commande du moteur | signal **PWM matériel** (module EHRPWM1) envoyé à un driver de moteur |
| Mesure de la vitesse | impulsions d'un **encodeur** comptées par **interruption** sur un GPIO |
| Régulation | **boucle ouverte** ou **correcteur PI de vitesse** (boucle fermée) |
| Exécution | **thread noyau temps réel** (`SCHED_FIFO`) cadencé à 1 kHz |
| Analyse | latence, gigue, temps d'exécution et vitesse enregistrés à chaque période, puis tracés |

Deux modes de fonctionnement sont disponibles :

- **`mode=0` — boucle ouverte :** le potentiomètre fixe directement le rapport cyclique (0 à 100 %). Sert à caractériser le moteur (gain statique, constante de temps, zone morte).
- **`mode=1` — boucle fermée (PI) :** le potentiomètre fixe une **consigne de vitesse** ; le correcteur PI calcule le rapport cyclique à partir de l'erreur entre la consigne et la vitesse mesurée par l'encodeur.

**Pourquoi dans le noyau ?** Un programme utilisateur qui lit l'ADC et écrit le PWM via `/sys` subit les appels système, les changements de contexte et l'ordonnancement normal : sa période n'est pas garantie. Un module noyau accède directement aux pilotes ADC, PWM et GPIO, et un thread `SCHED_FIFO` sur un noyau `PREEMPT_RT` est réveillé avec une latence de quelques dizaines de microsecondes au pire. La boucle de commande garde donc une période stable, condition nécessaire pour que le correcteur discret se comporte comme prévu.

---

## 2. Matériel et câblage

### Matériel

- BeagleBone Black, alimentée de préférence par une alimentation 5 V / 2 A (prise jack)
- Potentiomètre linéaire (10 kΩ typique)
- Maquette moteur : moteur à courant continu + driver de puissance (pont en H, transistor…) + encodeur
- Câble USB (connexion au PC)

### Brochage (connecteur P9)

| Signal | Broche BBB | Fonction interne | Remarque |
|---|---|---|---|
| Potentiomètre — extrémité 1 | **P9_32** | VDD_ADC (1,8 V) | alimentation de référence de l'ADC |
| Potentiomètre — extrémité 2 | **P9_34** | GNDA_ADC | masse analogique |
| *(libre)* | P9_36 | — | broche laissée vide entre les fils |
| Potentiomètre — curseur | **P9_38** | AIN3 | entrée analogique, **1,8 V max** |
| Encodeur — voie A | **P9_11** | GPIO0_30 | entrée avec pull-up, **3,3 V max** |
| Commande PWM du moteur | **P9_14** | EHRPWM1A | vers l'entrée PWM du driver |
| Masse commune | **P9_1 / P9_2** | GND | masse driver + encodeur |

```
        Connecteur P9 (côté port Ethernet en haut)
        impair  pair
         1  ●  ●  2    ← GND (driver, encodeur)
            ...
        11  ●  ●  12   ← P9_11 : encodeur (voie A)
        13  ●  ●  14   ← P9_14 : PWM vers driver moteur
            ...
        31  ●  ●  32   ← P9_32 : potentiomètre, extrémité 1 (1,8 V)
        33  ●  ●  34   ← P9_34 : potentiomètre, extrémité 2 (GND ADC)
        35  ●  ○  36      vide
        37  ●  ●  38   ← P9_38 : potentiomètre, curseur (AIN3)
```

### Précautions électriques

- **Entrées analogiques : 1,8 V maximum.** Le potentiomètre est alimenté par VDD_ADC (P9_32), jamais par 3,3 V ou 5 V.
- **GPIO : 3,3 V maximum.** Si l'encodeur sort du 5 V, il faut un pont diviseur (10 kΩ en série + 20 kΩ vers la masse) ; au-delà, un optocoupleur. Un signal présent sur une broche pendant le démarrage peut aussi empêcher la carte de démarrer.
- **Le moteur n'est jamais branché directement sur la carte :** P9_14 ne fournit que quelques milliampères ; il commande l'entrée PWM d'un driver qui a sa propre alimentation.
- **Masse commune** obligatoire entre la carte, le driver et l'encodeur.
- Une seule voie de l'encodeur suffit ici : le moteur ne tourne que dans un sens (un seul PWM), le sens de rotation n'est donc pas nécessaire.

---

## 3. Architecture

```
                        ┌──────────────────────── NOYAU LINUX (PREEMPT_RT) ────────────────────────┐
                        │                                                                           │
 potentiomètre ─► AIN3 ─┼─► pilote ADC (IIO) ──┐                                                    │
                        │                      ▼                                                    │
                        │        ┌─────────────────────────────────┐        ┌──────────────────┐    │
                        │        │  thread « pwm_pot »  SCHED_FIFO │──────► │  /proc/pwm_stats │────┼─► collect.sh ─► CSV ─► plot_pwm.py
                        │        │  réveil toutes les 1 ms (hrtimer│ mesures│  tampon circulaire│   │                          (graphes)
                        │        │  à échéance absolue)            │        └──────────────────┘    │
                        │        │  1. lit l'ADC                   │                                │
                        │        │  2. calcule la vitesse          │        ┌──────────────────┐    │
                        │        │  3. boucle ouverte OU PI        │──────► │ /sys/.../pwm_pot │────┼─► run.sh watch
                        │        │  4. applique le PWM             │ valeurs│ adc, duty, speed │    │   (affichage direct)
                        │        └───────────▲──────────┬──────────┘        └──────────────────┘    │
                        │                    │          │                                           │
 encodeur ─► P9_11 ─────┼─► IRQ (front montant)         ▼                                           │
                        │   horodatage des impulsions   pilote PWM (EHRPWM1) ──────────────────────┼─► P9_14 ─► driver ─► moteur
                        │                                                                           │
                        └───────────────────────────────────────────────────────────────────────────┘
```

Le lien entre le matériel et le code se fait par le **Device Tree** : l'overlay déclare un périphérique `pwm_pot` qui indique quel canal ADC, quel PWM et quel GPIO utiliser. Au démarrage, le noyau trouve ce nœud ; quand on charge le module, son pilote se lie au nœud (fonction `probe`) et récupère ces ressources.

---

## 4. Organisation du dépôt

| Fichier | S'exécute sur | Rôle |
|---|---|---|
| `pwm-pot-overlay.dts` | (compilé en `.dtbo`, chargé au démarrage) | décrit le matériel : broches, ADC, PWM, GPIO, nœud du pilote |
| `Makefile` | BeagleBone | compile le module (`pwm_pot.ko`) et l'overlay (`pwm-pot.dtbo`) |
| `pwm_pot.c` | BeagleBone (noyau) | le pilote : thread temps réel, PWM, ADC, IRQ de vitesse, PI, sysfs |
| `pwm_stats.h` | BeagleBone (noyau) | enregistrement des mesures et export CSV dans `/proc/pwm_stats` |
| `run.sh` | BeagleBone | installe l'overlay, charge/décharge le module, affiche l'état |
| `collect.sh` | BeagleBone | enregistre les mesures dans un fichier CSV |
| `plot_pwm.py` | PC | trace les graphes et calcule les statistiques |

---

## Explications détaillées

Le fonctionnement du code fichier par fichier (overlay, Makefile, module, mesures, scripts), la conception du correcteur
PI (discrétisation, virgule fixe, anti-emballement, réglage de Kp et Ki) et la méthode de mesure du temps réel sont
dans [`docs/explications.md`](docs/explications.md).

---

## 5. Installation et utilisation

### 5.1 Récupérer le projet

Sur la carte (si elle a internet) :

```bash
git clone https://github.com/melek2232/beaglebone-pwm-motor-rt.git
cd beaglebone-pwm-motor-rt
```

Ou depuis le PC, puis copie par USB (adresse IPv6 locale de la carte, voir 8.5) :

```bash
git clone https://github.com/melek2232/beaglebone-pwm-motor-rt.git
scp -r beaglebone-pwm-motor-rt '<utilisateur>@[fe80::xxxx%enX]:~/'
```

### 5.2 Outils (une seule fois, la carte doit avoir internet)

```bash
sudo apt update
sudo apt install build-essential device-tree-compiler linux-headers-$(uname -r) rt-tests stress-ng
```

### 5.3 Compiler et installer l'overlay (une seule fois)

```bash
make                       # → pwm_pot.ko et pwm-pot.dtbo
chmod +x run.sh collect.sh
sudo ./run.sh install      # ajoute l'overlay dans /boot/uEnv.txt (sauvegarde faite)
sudo reboot
```

Après le redémarrage : `ls /proc/device-tree/pwm_pot` doit exister.

### 5.4 Utilisation

```bash
cd ~/beaglebone-pwm-motor-rt
sudo ./run.sh start ppr=1                       # boucle ouverte
sudo ./run.sh watch                             # affichage en direct (Ctrl+C pour quitter)

sudo ./run.sh start mode=1 ppr=1 max_speed_hz=800 kp_x1000=20000 ki_x1000=60000   # PI
sudo ./collect.sh 20 essai.csv                  # 20 s de mesures
sudo ./run.sh stop                              # arrêt (PWM à 0)
```

Sur le PC :

```bash
scp '<utilisateur>@[fe80::xxxx%enX]:~/beaglebone-pwm-motor-rt/essai.csv' .
pip3 install numpy matplotlib
python3 plot_pwm.py essai.csv --ppr 1
```

### 5.5 Se connecter à la carte en IPv6 par USB (Mac)

Si la carte ne donne pas d'adresse IPv4 au PC, l'adresse IPv6 locale fonctionne toujours :

```bash
ifconfig | grep -B2 "ether 38:d2:69"      # trouver l'interface USB de la carte (ex. en7)
ping6 -c 3 ff02::1%en7                    # la carte répond avec une adresse fe80::…
ssh <utilisateur>@fe80::xxxx%en7
```

---

## 6. Référence : paramètres et interfaces

### Paramètres du module

| Paramètre | Défaut | Modifiable en marche | Description |
|---|---|---|---|
| `period_us` | 1000 | non | période de la boucle de commande (µs) |
| `pwm_period_ns` | 50000 | non | période du PWM (ns) ; 50 000 = 20 kHz |
| `use_rt` | 1 | non | 1 = `SCHED_FIFO`, 0 = ordonnancement normal |
| `ppr` | 1 | non | impulsions par tour de l'encodeur |
| `min_pulse_us` | 20 | non | anti-rebond : écart minimal entre impulsions (µs) |
| `timeout_ms` | 500 | non | sans impulsion depuis ce délai → vitesse nulle |
| `mode` | 0 | **oui** | 0 = boucle ouverte, 1 = PI |
| `max_speed_hz` | 1000 | **oui** | consigne quand le potentiomètre est à fond (impulsions/s) |
| `kp_x1000` | 2000 | **oui** | $K_p$ × 1000, en (0,01 %)/Hz |
| `ki_x1000` | 20000 | **oui** | $K_i$ × 1000, en (0,01 %)/(Hz·s) |

Modification en marche : `echo VALEUR | sudo tee /sys/module/pwm_pot/parameters/NOM`

### Interfaces

| Chemin | Contenu |
|---|---|
| `/proc/pwm_stats` | mesures au format CSV (lecture = consommation ; écriture = remise à zéro) |
| `/sys/bus/platform/devices/pwm_pot/adc` | dernière valeur ADC (0 à 4095) |
| `/sys/bus/platform/devices/pwm_pot/duty` | rapport cyclique appliqué (%) |
| `/sys/bus/platform/devices/pwm_pot/speed_hz` | vitesse (impulsions/s) |
| `/sys/bus/platform/devices/pwm_pot/speed_rpm` | vitesse (tr/min) |
| `/sys/bus/platform/devices/pwm_pot/setpoint_hz` | consigne (mode PI) |
| `/sys/bus/platform/devices/pwm_pot/pulses` | nombre total d'impulsions reçues |

---

## 7. Protocole expérimental et état du projet

1. **Vérification du câblage** (`mode=0`) : `run.sh watch` ; l'ADC doit aller de 0 à 4095, le rapport cyclique de 0 à 100 %, et le compteur d'impulsions doit augmenter quand le moteur tourne.
2. **Caractéristique statique** (`mode=0`) : tourner le potentiomètre par paliers (0, 20, 40, 60, 80, 100 %, environ 2 s chacun) pendant `collect.sh` ; le graphe 8 donne la courbe vitesse = f(rapport cyclique), la zone morte et la vitesse maximale.
3. **Identification** (`mode=0`) : échelon de 0 à 50 % ; mesurer $K$ et $\tau$ ([explications, section 2.6](docs/explications.md#26-le-réglage-de-kp-et-ki)).
4. **Boucle fermée** (`mode=1`) : calculer $K_p$ et $K_i$, puis tester des échelons de consigne ; comparer temps de réponse, dépassement et erreur statique à la boucle ouverte.
5. **Robustesse** : freiner légèrement l'arbre du moteur (ou changer la tension d'alimentation du driver) ; en boucle ouverte la vitesse chute, en PI elle revient à la consigne.
6. **Temps réel** : mesurer latence et gigue avec `use_rt=1` puis `use_rt=0`, au repos puis sous charge (`stress-ng`) ; comparer avec `cyclictest`.

**État du projet :** le module, l'overlay et les scripts sont écrits. Les essais sur la maquette (étapes 1 à 6) sont la
prochaine étape ; leurs résultats (histogrammes de latence avec et sans `PREEMPT_RT`, caractéristique statique, réponses
indicielles en boucle ouverte et en PI) seront publiés dans le dossier `results/`.

---

## 8. Dépannage

| Symptôme | Cause probable / solution |
|---|---|
| `make` : `/lib/modules/.../build` introuvable | installer `linux-headers-$(uname -r)` |
| `/proc/device-tree/pwm_pot` absent après redémarrage | vérifier la ligne `uboot_overlay_addrN=/lib/firmware/pwm-pot.dtbo` dans `/boot/uEnv.txt` et les lignes `UBOOT: Loaded Overlay` de `sudo beagle-version` |
| `dmesg` : `PWM 'motor' introuvable ou déjà utilisé` | un autre overlay PWM (ex. `BB-EHRPWM1-P9_14-P9_16`) ou `/sys/class/pwm` utilise P9_14 : le retirer |
| `dmesg` : `canal ADC 'pot' introuvable` | vérifier que `disable_uboot_overlay_adc=1` est commenté dans `/boot/uEnv.txt` |
| `dmesg` : `GPIO vitesse (P9_11) indisponible` | P9_11 utilisé par un autre overlay (ex. UART4) : le retirer |
| le compteur `pulses` reste à 0 | tension et masse de l'encodeur ; état de la ligne dans `/sys/kernel/debug/gpio` |
| vitesse instable ou trop grande | parasites : augmenter `min_pulse_us` (ex. 200) |
| en PI, rapport cyclique bloqué à 100 % | consigne inatteignable : réduire `max_speed_hz` |
| en PI, la vitesse oscille | réduire `kp_x1000`, puis `ki_x1000` |
| revenir à la configuration d'origine | `sudo cp /boot/uEnv.txt.bak.<date> /boot/uEnv.txt && sudo reboot` |

---

## 9. Limites et améliorations possibles

- **Décodeur matériel eQEP** : le AM3358 possède des modules eQEP qui comptent les impulsions d'encodeur en matériel (sans interruption) et donnent aussi le sens de rotation avec les voies A et B. Ils sont sur d'autres broches (par exemple P8_35/P8_33), ce qui demanderait de modifier la maquette.
- **Sens de rotation** : avec la voie B de l'encodeur et un driver à deux sens (pont en H commandé en direction), on pourrait réguler une vitesse signée.
- **Anticipation (feedforward)** : ajouter au PI le rapport cyclique tiré de la caractéristique statique mesurée ; le PI ne corrigerait plus que l'écart, ce qui accélère la réponse et franchit directement la zone morte.
- **Anti-emballement par recalcul** (*back-calculation*) : plus fin que le simple bornage de l'intégrale.
- **Filtrage de la mesure** : adapter le nombre d'impulsions moyennées à la vitesse (plus à haute vitesse, moins à basse vitesse) pour un meilleur compromis bruit/retard.
- **Lecture de l'ADC en mode continu** (avec tampon matériel) pour réduire le temps d'exécution de la boucle.

---

## Licence

GPL-2.0 (fichier [`LICENSE`](LICENSE) et en-têtes `SPDX-License-Identifier` des fichiers source).

<sub>Une partie du code et de la documentation a été rédigée avec l'aide d'une IA (Claude).</sub>
