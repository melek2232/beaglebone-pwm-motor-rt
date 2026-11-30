#!/bin/bash
# run.sh — pilotage du projet pwm_pot SUR la BeagleBone (toujours avec sudo)
#
#   sudo ./run.sh install                 installe l'overlay au démarrage (puis sudo reboot)
#   sudo ./run.sh start                   charge le module (boucle 1 kHz, PWM 20 kHz, temps réel)
#   sudo ./run.sh start use_rt=0          même chose sans priorité temps réel (pour comparer)
#   sudo ./run.sh start period_us=500 pwm_period_ns=1000000
#   sudo ./run.sh start ppr=20            ppr = impulsions par tour du capteur de vitesse
#   sudo ./run.sh start mode=1 ppr=20     correcteur PI de vitesse (potentiomètre = consigne)
#   sudo ./run.sh status                  état + valeurs en direct
#   sudo ./run.sh watch                   affichage en continu (ADC, %, vitesse)
#   sudo ./run.sh stop                    décharge le module (PWM à 0)

cd "$(dirname "$0")" || exit 1
MOD=pwm_pot
DTBO=pwm-pot.dtbo
UENV=/boot/uEnv.txt
SYSDEV=/sys/bus/platform/devices/pwm_pot

[ "$(id -u)" -eq 0 ] || { echo "Lance avec sudo : sudo $0 $*"; exit 1; }

install_overlay() {
    [ -f "$DTBO" ] || { echo "Compile d'abord : make"; exit 1; }
    [ -f "$UENV" ] || { echo "$UENV introuvable : ajoute l'overlay à la main (voir README.md)"; exit 1; }

    cp "$DTBO" /lib/firmware/"$DTBO"
    cp "$UENV" "$UENV.bak.$(date +%Y%m%d-%H%M%S)"           # sauvegarde

    if grep -q "^uboot_overlay_addr[0-9]=/lib/firmware/$DTBO" "$UENV"; then
        echo "Overlay déjà présent dans $UENV"
    else
        slot=""
        for n in 4 5 6 7; do
            grep -q "^uboot_overlay_addr$n=" "$UENV" || { slot=$n; break; }
        done
        [ -n "$slot" ] || { echo "uboot_overlay_addr4..7 tous utilisés : libère-en un dans $UENV"; exit 1; }
        echo "uboot_overlay_addr$slot=/lib/firmware/$DTBO" >> "$UENV"
        echo "Ajouté : uboot_overlay_addr$slot=/lib/firmware/$DTBO"
    fi

    grep -q "^enable_uboot_overlays=1" "$UENV" || echo "enable_uboot_overlays=1" >> "$UENV"
    sed -i 's/^disable_uboot_overlay_adc=1/#disable_uboot_overlay_adc=1/' "$UENV"

    echo "OK. Redémarre la carte : sudo reboot"
}

free_pwm_from_sysfs() {
    # si P9_14 a été exporté dans /sys/class/pwm, le module ne peut pas le prendre
    for chip in /sys/class/pwm/pwmchip*; do
        [ -e "$chip" ] || continue
        readlink -f "$chip" | grep -q 48302200 || continue
        for p in "$chip"/pwm0 "$chip"/pwm-*:0; do
            if [ -e "$p" ]; then
                echo 0 > "$p/enable" 2>/dev/null
                echo 0 > "$chip/unexport" 2>/dev/null && echo "PWM libéré de sysfs ($chip)"
            fi
        done
    done
}

start() {
    [ -f "$MOD.ko" ] || { echo "Compile d'abord : make"; exit 1; }
    if [ ! -e /proc/device-tree/pwm_pot ]; then
        echo "Overlay non chargé (/proc/device-tree/pwm_pot absent)."
        echo "Fais : sudo ./run.sh install  puis  sudo reboot"
        exit 1
    fi
    if command -v config-pin >/dev/null; then
        config-pin P9_14 pwm >/dev/null 2>&1
        config-pin P9_11 gpio_pu >/dev/null 2>&1
    fi
    free_pwm_from_sysfs
    lsmod | grep -q "^$MOD " && rmmod "$MOD"

    insmod "$MOD.ko" "$@" || { dmesg | tail -10; exit 1; }
    sleep 0.5
    dmesg | grep -i "pwm_pot\|pwm-pot" | tail -5
    if [ -e /proc/pwm_stats ]; then
        echo "OK : module actif, tourne le potentiomètre. Mesures : sudo ./collect.sh"
    else
        echo "Le module est chargé mais probe() a échoué : regarde dmesg ci-dessus."
    fi
}

stop() {
    if lsmod | grep -q "^$MOD "; then rmmod "$MOD" && echo "Module déchargé, PWM arrêté."
    else echo "Module non chargé."; fi
}

status() {
    echo "--- noyau : $(uname -r)  ($(uname -v | grep -o 'PREEMPT[_A-Z]*' | head -1))"
    echo -n "--- overlay : "; [ -e /proc/device-tree/pwm_pot ] && echo "chargé" || echo "ABSENT"
    echo -n "--- module  : "; lsmod | grep -q "^$MOD " && echo "chargé" || echo "non chargé"
    [ -e /sys/bus/iio/devices/iio:device0/in_voltage3_raw ] && \
        echo "--- ADC AIN3 (P9_38) : $(cat /sys/bus/iio/devices/iio:device0/in_voltage3_raw 2>/dev/null)"
    if [ -d "$SYSDEV" ]; then
        echo "--- en direct : ADC=$(cat $SYSDEV/adc)  rapport cyclique=$(cat $SYSDEV/duty) %  vitesse=$(cat $SYSDEV/speed_hz) Hz = $(cat $SYSDEV/speed_rpm) tr/min  impulsions=$(cat $SYSDEV/pulses)"
    fi
    echo "--- dmesg :"; dmesg | grep -i "pwm_pot\|pwm-pot" | tail -5
}

watch_live() {
    [ -d "$SYSDEV" ] || { echo "Module non chargé : sudo ./run.sh start"; exit 1; }
    echo "Ctrl+C pour quitter"
    while true; do
        printf "\r[mode %s] ADC %4s | consigne %9s Hz | vitesse %9s Hz = %8s tr/min | rapport cyclique %6s %% | impulsions %s   " \
            "$(cat /sys/module/pwm_pot/parameters/mode)" "$(cat $SYSDEV/adc)" "$(cat $SYSDEV/setpoint_hz)" \
            "$(cat $SYSDEV/speed_hz)" "$(cat $SYSDEV/speed_rpm)" "$(cat $SYSDEV/duty)" "$(cat $SYSDEV/pulses)"
        sleep 0.2
    done
}

case "$1" in
    install) install_overlay ;;
    start)   shift; start "$@" ;;
    stop)    stop ;;
    status)  status ;;
    watch)   watch_live ;;
    *) sed -n '2,12p' "$0"; exit 1 ;;
esac
