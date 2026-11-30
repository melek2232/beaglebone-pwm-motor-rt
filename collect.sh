#!/bin/bash
# collect.sh — à lancer SUR LA BEAGLEBONE, module chargé.
# Récupère les mesures de /proc/pwm_stats pendant N secondes dans un CSV.
#
#   sudo ./collect.sh               # 10 s -> mesures.csv
#   sudo ./collect.sh 30 charge.csv # 30 s -> charge.csv
#   sudo ./collect.sh 30 rt.csv cyclictest   # + test cyclictest en parallèle

DUR=${1:-10}
OUT=${2:-mesures.csv}
CYCLIC=${3:-}
PROC=/proc/pwm_stats

if [ ! -e "$PROC" ]; then
    echo "Erreur : $PROC n'existe pas. Le module est-il chargé ? (lsmod, dmesg | tail)"
    exit 1
fi

echo 1 > "$PROC"                                   # remise à zéro du tampon
echo "t_ns,lat_ns,period_ns,exec_ns,adc,duty,speed_mhz,setpoint_mhz" > "$OUT"

if [ "$CYCLIC" = "cyclictest" ]; then
    command -v cyclictest >/dev/null || { echo "Installe rt-tests : sudo apt install rt-tests"; exit 1; }
    LOOPS=$(( DUR * 1000 ))                        # 1 boucle par ms
    cyclictest -m -p 90 -i 1000 -l "$LOOPS" -h 400 -q > "${OUT%.csv}_cyclictest.txt" &
    CT_PID=$!
fi

echo "Mesure pendant $DUR s ... tourne le potentiomètre."
END=$(( SECONDS + DUR ))
while [ $SECONDS -lt $END ]; do
    sleep 0.5
    cat "$PROC" | tail -n +2 >> "$OUT"             # chaque lecture ne renvoie que les nouveaux points
done

[ -n "$CT_PID" ] && wait "$CT_PID" && echo "cyclictest -> ${OUT%.csv}_cyclictest.txt"

N=$(( $(wc -l < "$OUT") - 1 ))
echo "$N échantillons -> $OUT"
