# Commande PWM d'un moteur par potentiomètre — module noyau temps réel (BeagleBone Black)

Projet de cours — ENIT, génie électrique. Auteur : Melek Chourabi.

Module noyau Linux (pilote plateforme + overlay Device Tree) pour BeagleBone Black avec noyau
temps réel (PREEMPT_RT) :

- un **thread temps réel** (SCHED_FIFO, période 1 ms, réveil à heure absolue par `hrtimer`) lit le
  potentiomètre sur l'ADC et commande le moteur par **PWM matériel** (EHRPWM1A, P9_14) ;
- une **interruption** sur P9_11 horodate les impulsions de l'encodeur pour mesurer la **vitesse** ;
- deux modes : **boucle ouverte** (potentiomètre → rapport cyclique) ou **correcteur PI de vitesse**
  (potentiomètre → consigne de vitesse), gains réglables en direct ;
- chaque tour de boucle est **mesuré** (latence de réveil, période/gigue, temps d'exécution, vitesse)
  et exporté en CSV dans `/proc/pwm_stats` ; un script Python trace les graphes.

## Architecture

```
 potentiomètre ──► ADC (AIN3, P9_38) ──┐
                                       ▼
                         thread SCHED_FIFO (1 kHz)          /proc/pwm_stats  ──► collect.sh ──► CSV ──► plot_pwm.py
                         • boucle ouverte ou PI      ──────►  (latence, période,
                         • calcul de la vitesse               exec, ADC, %, vitesse)
                                       │
 encodeur ──► GPIO P9_11 ──► IRQ ──────┘ (horodatage des impulsions)
                                       │
                                       ▼
                         PWM EHRPWM1A (P9_14) ──► driver moteur ──► moteur
```

## Contenu

| Fichier | Où | Rôle |
|---|---|---|
| `pwm_pot.c` | BeagleBone | module noyau (ADC → PWM, thread SCHED_FIFO, IRQ vitesse, correcteur PI) |
| `pwm_stats.h` | BeagleBone | mesures exposées dans `/proc/pwm_stats` (CSV) |
| `pwm-pot-overlay.dts` | BeagleBone | overlay : P9_14 en PWM, P9_11 en entrée, ADC activé, nœud du pilote |
| `Makefile` | BeagleBone | `make` → `pwm_pot.ko` + `pwm-pot.dtbo` |
| `run.sh` | BeagleBone | `install` / `start` / `status` / `watch` / `stop` |
| `collect.sh` | BeagleBone | enregistre les mesures dans un CSV |
| `plot_pwm.py` | PC | trace les graphes + statistiques |

## Câblage

| Élément | Broche |
|---|---|
| Potentiomètre, patte 1 | **P9_32** (VDD_ADC 1,8 V) — jamais 3,3 V ni 5 V |
| Potentiomètre, patte 3 | **P9_34** (GNDA_ADC) |
| *(vide)* | P9_36 |
| Potentiomètre, curseur (milieu) | **P9_38** (AIN3) |
| PWM → LED (via 330 Ω) ou entrée PWM du driver moteur | **P9_14** |
| GND LED / GND driver moteur | **P9_1** |
| Signal de vitesse du moteur (capteur / codeur de la maquette) | **P9_11** |
| GND du capteur de vitesse | **P9_2** |

⚠️ **P9_11 accepte 3,3 V maximum.** Mesure d'abord le signal de vitesse de la maquette
au multimètre ou à l'oscilloscope :
- **0–3,3 V** : branche-le directement.
- **5 V** : passe par un pont diviseur (10 kΩ en série, puis 20 kΩ vers GND : 5 V → 3,3 V).
- **12 V ou plus** : utilise un optocoupleur ou un transistor.
- **Sortie à collecteur ouvert** (capteur NPN) : marche avec le pull-up interne ; pour
  des impulsions rapides, ajoute une résistance de 4,7 kΩ entre P9_11 et P9_3 (3,3 V).

Un moteur ne se branche **jamais** directement sur P9_14 : passe par un driver
(L298N, TB6612, transistor + diode…), avec sa propre alimentation et la masse commune.

## 1. Récupérer le projet sur la BeagleBone

Directement sur la carte (si elle a internet) :

```bash
git clone https://github.com/melek2232/beaglebone-pwm-motor-rt.git
cd beaglebone-pwm-motor-rt
```

Ou depuis le PC, puis copie par USB :

```bash
git clone https://github.com/melek2232/beaglebone-pwm-motor-rt.git
scp -r beaglebone-pwm-motor-rt <utilisateur>@<adresse-de-la-carte>:~/
```

## 2. Installer les outils (une seule fois, la carte doit avoir internet)

```bash
sudo apt update
sudo apt install build-essential device-tree-compiler linux-headers-$(uname -r) rt-tests stress-ng
```

## 3. Compiler et installer l'overlay (une seule fois)

```bash
make
chmod +x run.sh collect.sh
sudo ./run.sh install        # ajoute pwm-pot.dtbo dans /boot/uEnv.txt (sauvegarde faite)
sudo reboot
```

Après le redémarrage, vérifier : `ls /proc/device-tree/pwm_pot` doit exister.

## 4. Lancer

```bash
cd ~/beaglebone-pwm-motor-rt
sudo ./run.sh start          # boucle 1 kHz, PWM 20 kHz, temps réel
sudo ./run.sh status         # état + valeur ADC + dernières mesures
```

Tourne le potentiomètre : la LED / le moteur varie de 0 à 100 %.

Affichage en continu (ADC, rapport cyclique, vitesse en Hz et tr/min, nombre d'impulsions) :

```bash
sudo ./run.sh watch
```

Pour vérifier que le signal de vitesse arrive : le compteur `impulsions` doit augmenter
quand le moteur tourne.

Options : `sudo ./run.sh start ppr=20 period_us=500 pwm_period_ns=1000000 use_rt=0`
- `ppr` : nombre d'impulsions par tour du capteur de vitesse (défaut 1) — sert au calcul des tr/min
- `period_us` : période de la boucle (défaut 1000 µs)
- `pwm_period_ns` : période du PWM (défaut 50000 ns = 20 kHz ; 1000000 = 1 kHz)
- `use_rt` : 1 = SCHED_FIFO, 0 = thread normal (pour comparer)
- `min_pulse_us` : impulsions plus rapprochées ignorées, anti-rebond (défaut 20 µs)
- `timeout_ms` : sans impulsion depuis ce délai, vitesse = 0 (défaut 500 ms)

Valeurs en direct aussi lisibles à la main : `cat /sys/bus/platform/devices/pwm_pot/speed_rpm`
(et `adc`, `duty`, `speed_hz`, `pulses`).

## 4 bis. Correcteur PI de vitesse (boucle fermée)

Par défaut (`mode=0`) le programme est en **boucle ouverte** : le potentiomètre fixe directement
le rapport cyclique. Avec `mode=1`, le potentiomètre donne une **consigne de vitesse** et un
**correcteur PI** calcule le rapport cyclique à partir de l'erreur consigne − vitesse mesurée
(encodeur sur P9_11) :

    u = Kp·e + Ki·∫e·dt        (u borné entre 0 et 100 %, intégrale bornée : anti-emballement)

```bash
sudo ./run.sh start mode=1 ppr=20 max_speed_hz=1000
sudo ./run.sh watch
```

- `max_speed_hz` : consigne quand le potentiomètre est à fond, en impulsions/s.
  Mets environ 90 % de la vitesse max mesurée en boucle ouverte à 100 %
  (sinon la consigne est inatteignable et le rapport cyclique reste bloqué à 100 %).
- `kp_x1000` : Kp × 1000, en 0,01 % de rapport cyclique par Hz d'erreur (défaut 2000)
- `ki_x1000` : Ki × 1000, en 0,01 % par Hz·s d'erreur (défaut 20000)

Réglage **en direct**, sans recharger le module :

```bash
echo 3000  | sudo tee /sys/module/pwm_pot/parameters/kp_x1000
echo 40000 | sudo tee /sys/module/pwm_pot/parameters/ki_x1000
echo 0     | sudo tee /sys/module/pwm_pot/parameters/mode      # retour boucle ouverte
```

Méthode de réglage simple : Ki = 0, augmente Kp jusqu'à une réponse rapide sans oscillation,
puis augmente Ki jusqu'à ce que l'erreur statique disparaisse en 1–2 s. Enregistre chaque essai
avec `collect.sh` : le graphe « Vitesse du moteur » affiche alors la consigne en pointillés.

## 5. Mesurer

```bash
sudo ./collect.sh 20 rt_repos.csv                 # 20 s, au repos
sudo ./collect.sh 20 rt_charge.csv &              # 20 s, sous charge :
stress-ng --cpu 1 --io 2 --vm 1 --timeout 25s
sudo ./collect.sh 20 rt_cyc.csv cyclictest        # + cyclictest en parallèle

sudo ./run.sh start use_rt=0                      # même chose sans temps réel
sudo ./collect.sh 20 nort_charge.csv &
stress-ng --cpu 1 --io 2 --vm 1 --timeout 25s
```

## 6. Tracer les graphes (sur le PC)

```bash
scp <utilisateur>@<adresse-de-la-carte>:~/beaglebone-pwm-motor-rt/*.csv <utilisateur>@<adresse-de-la-carte>:~/beaglebone-pwm-motor-rt/*_cyclictest.txt .
pip3 install numpy matplotlib
python3 plot_pwm.py rt_repos.csv --ppr 20                     # graphes + stats (vitesse en tr/min)
python3 plot_pwm.py rt_repos.csv rt_charge.csv nort_charge.csv  # comparaison
python3 plot_pwm.py rt_cyc.csv --cyclictest rt_cyc_cyclictest.txt
```

Images produites : `<nom>_graphes.png`, `comparaison_graphes.png`, `<nom>_cyclictest.png`.

Graphes de `<nom>_graphes.png` : latence dans le temps, histogramme de latence, période et
gigue, temps d'exécution, potentiomètre et rapport cyclique, transfert ADC → rapport cyclique,
**vitesse du moteur dans le temps** (réponse aux changements de consigne) et
**caractéristique statique vitesse = f(rapport cyclique)**. Les deux graphes de vitesse
n'apparaissent que si des impulsions ont été reçues sur P9_11.

Pour une belle caractéristique statique : tourne le potentiomètre **par paliers** (0 %, 20 %,
40 %… en restant environ 2 s sur chaque palier).

## 7. Arrêter

```bash
sudo ./run.sh stop
```

## En cas de problème

| Symptôme | Solution |
|---|---|
| `make` : `/lib/modules/.../build` introuvable | `sudo apt install linux-headers-$(uname -r)` |
| `/proc/device-tree/pwm_pot` absent après reboot | regarder le démarrage : `sudo beagle-version` (lignes `UBOOT: Loaded Overlay`) ; vérifier la ligne `uboot_overlay_addrN=/lib/firmware/pwm-pot.dtbo` dans `/boot/uEnv.txt` |
| dmesg : `PWM 'motor' introuvable ou déjà utilisé` | un autre overlay PWM (ex. `BB-EHRPWM1-P9_14-P9_16`) ou sysfs utilise P9_14 : retirer cet overlay de `uEnv.txt` |
| dmesg : `GPIO vitesse (P9_11) indisponible` | P9_11 est utilisé par un autre overlay (ex. UART4) : retire-le de `uEnv.txt` |
| `impulsions` reste à 0 alors que le moteur tourne | vérifier la tension et la masse commune du capteur ; regarder `cat /sys/kernel/debug/gpio` (ligne gpio-30) |
| vitesse instable / trop grande | parasites : augmente `min_pulse_us` (ex. `min_pulse_us=200`) |
| dmesg : `canal ADC 'pot' introuvable` | vérifier que `disable_uboot_overlay_adc=1` est bien commenté dans `uEnv.txt` |
| Revenir en arrière | `sudo cp /boot/uEnv.txt.bak.<date> /boot/uEnv.txt && sudo reboot` |
