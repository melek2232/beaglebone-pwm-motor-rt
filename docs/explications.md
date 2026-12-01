# Explications détaillées

Complément du [README](../README.md) : le fonctionnement du code fichier par fichier, le correcteur PI et la mesure
du temps réel.

## Sommaire

1. [Explication détaillée du code](#1-explication-détaillée-du-code)
2. [Le correcteur PI](#2-le-correcteur-pi)
3. [Le temps réel : pourquoi et comment on le mesure](#3-le-temps-réel--pourquoi-et-comment-on-le-mesure)

---

## 1. Explication détaillée du code

### 1.1 L'overlay Device Tree — `pwm-pot-overlay.dts`

Sur ARM, le noyau ne « découvre » pas le matériel : il est décrit dans un **Device Tree**. Un **overlay** est un morceau de Device Tree appliqué par-dessus celui de la carte au démarrage (par U-Boot, via `/boot/uEnv.txt`). Notre overlay contient six fragments :

| Fragment | Cible | Effet |
|---|---|---|
| `fragment@0` | `am33xx_pinmux` | configure le multiplexage des broches : P9_14 en mode 6 (EHRPWM1A), P9_11 en mode 7 (GPIO0_30) en entrée avec pull-up |
| `fragment@1` | `tscadc` | active le contrôleur ADC |
| `fragment@2` | `am335x_adc` | déclare les canaux AIN0 à AIN6 |
| `fragment@3` | `epwmss1` | active le sous-système PWM n°1 |
| `fragment@4` | `ehrpwm1` | active le générateur PWM EHRPWM1 |
| `fragment@5` | `/` (racine) | crée le nœud **`pwm_pot`** qui décrit notre périphérique |

**Le multiplexage des broches.** Chaque broche du AM3358 peut jouer jusqu'à 8 rôles (modes 0 à 7). Le registre de configuration de la broche se trouve à un décalage fixe dans le module de contrôle : `0x048` pour P9_14, `0x070` pour P9_11. La valeur écrite contient le mode et les options électriques :

```c
#define P9_14_PWM  0x048 0x08 0x06   /* décalage, pull désactivé, mode 6 = ehrpwm1A */
#define P9_11_IN   0x070 0x30 0x07   /* décalage, entrée + pull-up, mode 7 = gpio0_30 */
```

Selon la version du noyau, le pilote `pinctrl-single` attend ces valeurs en 2 cellules (`décalage, valeur`) ou en 3 cellules (`décalage, config, mode`). Le `Makefile` lit la propriété `#pinctrl-cells` dans le Device Tree de la carte et choisit automatiquement le bon format.

**Le nœud du périphérique :**

```dts
pwm_pot {
    compatible = "enit,pwm-pot";         /* clé qui lie ce nœud au pilote */
    pinctrl-names = "default";
    pinctrl-0 = <&pwm_pot_pins>;         /* applique le multiplexage du fragment@0 */
    io-channels = <&am335x_adc 3>;       /* canal ADC n°3 = AIN3 = P9_38 */
    io-channel-names = "pot";
    pwms = <&ehrpwm1 0 50000 0>;         /* EHRPWM1, voie A (P9_14), période 50 µs, polarité normale */
    pwm-names = "motor";
    speed-gpios = <&gpio0 30 0>;         /* GPIO0_30 = P9_11, actif à l'état haut */
};
```

- `compatible` : quand le module est chargé, le noyau compare cette chaîne avec la table `of_match_table` du pilote ; si elles correspondent, il appelle `probe()`.
- `io-channels`, `pwms`, `speed-gpios` : ce sont des **références** vers d'autres nœuds. Le pilote les récupère par leur nom (`"pot"`, `"motor"`, `"speed"`) sans jamais connaître d'adresse matérielle. Pour utiliser une autre entrée analogique, il suffit de changer le `3` de `io-channels`.

### 1.2 Le Makefile

Le Makefile a deux rôles :

1. **Compiler le module noyau.** Un module ne se compile pas avec un simple `gcc` : il faut le système de compilation du noyau (*kbuild*), présent dans `/lib/modules/$(uname -r)/build` (paquet `linux-headers`). `make` appelle donc `make -C $(KDIR) M=$(PWD) modules`. Kbuild relit ensuite **le même Makefile** : la variable `KERNELRELEASE` est alors définie, et seule la ligne `obj-m := pwm_pot.o` est utilisée. C'est la raison du bloc `ifneq ($(KERNELRELEASE),) … else … endif`.
2. **Compiler l'overlay.** Le `.dts` passe d'abord par le préprocesseur C (`cpp`) pour résoudre les `#if` et `#define`, puis par le compilateur de Device Tree (`dtc -@`). L'option `-@` conserve les symboles nécessaires pour que U-Boot puisse résoudre les références (`&ehrpwm1`, `&gpio0`…) vers le Device Tree de la carte.

Le Makefile détecte aussi si l'outil `config-pin` existe (anciennes images avec *cape-universal*) : dans ce cas, l'overlay ne touche pas au multiplexage, qui est fait par `config-pin`, pour éviter un conflit.

### 1.3 Le module noyau — `pwm_pot.c`

#### a) Les paramètres du module

Chaque réglage est un `module_param`, modifiable au chargement (`insmod pwm_pot.ko kp_x1000=3000`). Ceux qui ont les droits `0644` (`mode`, `max_speed_hz`, `kp_x1000`, `ki_x1000`) sont aussi modifiables **pendant le fonctionnement** via `/sys/module/pwm_pot/parameters/`, ce qui permet de régler le PI sans arrêter le moteur. Le thread les relit à chaque période avec `READ_ONCE()`, qui garantit une lecture unique et cohérente de la variable.

#### b) La structure d'état

```c
struct pwm_pot {
    struct iio_channel *adc;        /* canal ADC du potentiomètre   */
    struct pwm_device  *pwm;        /* sortie PWM du moteur          */
    struct task_struct *thread;     /* thread temps réel             */
    struct gpio_desc   *speed_gpio; /* entrée de l'encodeur          */
    raw_spinlock_t      edge_lock;  /* protège les horodatages       */
    s64  edge_ts[8];                /* instants des 8 dernières impulsions */
    s64  integ_q;                   /* terme intégral du PI          */
    ...                             /* dernières valeurs pour sysfs  */
};
```

Toutes les données du pilote sont regroupées dans cette structure, allouée dans `probe()`. Il n'y a pas de variables globales d'état, ce qui est la pratique normale d'un pilote Linux.

#### c) `probe()` : l'initialisation

`probe()` est appelée quand le pilote trouve le nœud `compatible = "enit,pwm-pot"`. Elle récupère les ressources dans cet ordre :

1. `devm_iio_channel_get(dev, "pot")` : le canal ADC ;
2. `devm_pwm_get(dev, "motor")` : la sortie PWM ;
3. `devm_gpiod_get_optional(dev, "speed", GPIOD_IN)` : l'entrée encodeur (optionnelle : sans elle, le module fonctionne en boucle ouverte) ;
4. `devm_request_irq(...)` : l'interruption sur front montant du GPIO ;
5. initialisation du PWM à 0 % et de `/proc/pwm_stats` ;
6. `kthread_run(...)` : création du thread de commande.

Les fonctions `devm_*` (*device-managed*) enregistrent chaque ressource auprès du périphérique : si une étape échoue, ou quand le module est retiré, le noyau les libère **automatiquement et dans l'ordre inverse**. Cela évite les fuites et les erreurs de libération. `dev_err_probe()` affiche un message clair dans `dmesg` et gère le cas `-EPROBE_DEFER` (ressource pas encore prête : le noyau réessaiera plus tard).

#### d) Le PWM

```c
pwm_init_state(pp->pwm, &st);   /* part de la config du Device Tree */
st.period     = pwm_period_ns;  /* 50 000 ns = 20 kHz */
st.duty_cycle = duty_ns;        /* durée à l'état haut */
st.enabled    = true;
pwm_apply_might_sleep(pp->pwm, &st);
```

Le rapport cyclique est `duty_cycle / period`. La fréquence de 20 kHz est au-dessus du domaine audible (pas de sifflement du moteur) et bien plus rapide que la constante de temps électrique du moteur : le moteur « voit » la valeur moyenne de la tension. Le PWM n'est réécrit que si la valeur change.

#### e) Le thread temps réel

```c
sched_set_fifo(current);                       /* priorité temps réel FIFO 50 */
next = ktime_get();
while (!kthread_should_stop()) {
    next = ktime_add_us(next, period_us);      /* prochaine échéance ABSOLUE */
    set_current_state(TASK_UNINTERRUPTIBLE);
    schedule_hrtimeout_range(&next, 0, HRTIMER_MODE_ABS);
    start = ktime_get();                       /* heure réelle du réveil */
    ... lecture ADC, vitesse, PI, PWM, mesures ...
}
```

Points importants :

- **`SCHED_FIFO`** : le thread passe devant toutes les tâches normales et n'est interrompu que par des tâches de priorité supérieure ou des interruptions.
- **Échéances absolues** (`HRTIMER_MODE_ABS`) : la boucle vise les instants `t0 + T`, `t0 + 2T`, `t0 + 3T`… Avec un délai relatif (`msleep(1)`), chaque retard s'ajouterait au suivant et la période dériverait. Ici, un retard ponctuel n'a aucun effet sur les périodes suivantes.
- **`hrtimer` avec marge 0** : le réveil utilise les timers haute résolution sans regroupement (*slack* nul), donc à la microseconde près.
- **Recalage** : si une itération prend plus d'une période de retard, `next` est remis à l'heure actuelle pour éviter d'enchaîner des itérations en rafale.

#### f) La mesure de vitesse par interruption

À chaque front montant sur P9_11, le gestionnaire d'interruption enregistre l'instant de l'impulsion :

```c
static irqreturn_t pwm_pot_speed_irq(int irq, void *data)
{
    s64 now = ktime_get_ns();
    /* anti-rebond : on ignore une impulsion trop proche de la précédente */
    if (now - dernier_instant >= min_pulse_us * 1000) {
        edge_ts[idx] = now;  idx = (idx + 1) % 8;  pulses++;
    }
    return IRQ_HANDLED;
}
```

Le thread calcule ensuite la fréquence des impulsions à partir des **8 derniers instants** :

$$f = \frac{n - 1}{t_{\text{dernier}} - t_{\text{premier}}} \qquad (n \le 8)$$

Puis la vitesse de rotation : $N\,[\text{tr/min}] = \dfrac{60\,f}{\text{ppr}}$, où *ppr* est le nombre d'impulsions par tour de l'encodeur.

Choix de conception :

- **Mesure de période plutôt que comptage** : compter les impulsions pendant 1 ms ne donnerait rien à basse vitesse (0 ou 1 impulsion). Mesurer le temps entre impulsions donne une vitesse précise même avec peu d'impulsions.
- **Moyenne sur 8 impulsions** : lisse les irrégularités de l'encodeur (fentes inégales, parasites).
- **Timeout** : si aucune impulsion n'arrive pendant `timeout_ms` (500 ms), la vitesse est considérée nulle (moteur arrêté).
- **Anti-rebond** (`min_pulse_us`) : rejette les impulsions parasites trop rapprochées.
- **`IRQF_NO_THREAD`** : avec `PREEMPT_RT`, les gestionnaires d'interruption sont normalement exécutés dans des threads. L'horodatage serait alors retardé par l'ordonnancement de ce thread. Ce drapeau garde notre gestionnaire (très court) en contexte d'interruption matérielle : l'instant enregistré est celui du front.
- **`raw_spinlock_t`** : avec `PREEMPT_RT`, un `spinlock_t` normal devient un verrou qui peut dormir, interdit en contexte d'interruption matérielle. Le `raw_spinlock_t` reste un vrai verrou actif, utilisable dans le gestionnaire. Il protège le tableau des horodatages, partagé entre l'interruption et le thread.

#### g) Boucle ouverte ou PI

```c
if (mode == 1 && encodeur présent) {
    consigne  = adc × max_speed_hz / 4095;      /* potentiomètre → consigne de vitesse */
    duty_x100 = pwm_pot_pi(pp, consigne, vitesse);
} else {
    duty_x100 = adc × 10000 / 4095;             /* potentiomètre → rapport cyclique   */
}
duty_ns = duty_x100 × pwm_period_ns / 10000;
```

Le rapport cyclique est manipulé en **centièmes de pourcent** (0 à 10 000 = 0,00 à 100,00 %). Quand on change de mode, le terme intégral est remis à zéro pour éviter un à-coup. Le correcteur PI est détaillé en [section 2](#2-le-correcteur-pi).

#### h) Les valeurs en direct (sysfs)

Le pilote expose des fichiers dans `/sys/bus/platform/devices/pwm_pot/` : `adc`, `duty`, `speed_hz`, `speed_rpm`, `setpoint_hz`, `pulses`. Ils sont déclarés avec `DEVICE_ATTR_RO` et enregistrés via `.dev_groups` du pilote, ce qui les crée et les supprime automatiquement avec le périphérique. `run.sh watch` les lit en boucle.

#### i) `remove()` : l'arrêt

Au déchargement (`rmmod`), le thread est arrêté (`kthread_stop`), **le PWM est mis à 0 et désactivé** (le moteur s'arrête), puis `/proc/pwm_stats` est supprimé. L'interruption et la mémoire sont libérées automatiquement grâce à `devm_*`.

#### j) Compatibilité et arithmétique

- **Versions du noyau** : `pwm_apply_state()` a été renommée `pwm_apply_might_sleep()` en 6.8, et `remove()` retourne `void` depuis 6.11. Des tests `LINUX_VERSION_CODE` choisissent la bonne variante.
- **Pas de virgule flottante dans le noyau** : tout le calcul (vitesse, PI) est fait en **entiers à virgule fixe** (milli-hertz, centièmes de pourcent, intégrale multipliée par 10¹²).
- **Divisions 64 bits sur ARM 32 bits** : le Cortex-A8 n'a pas d'instruction de division 64 bits, et le noyau ne fournit pas la fonction de remplacement que `gcc` appellerait pour un simple `/`. Toutes les divisions 64 bits passent donc par `div_u64()`, `div_s64()`, `div64_u64()`, `div64_s64()` ou `div_u64_rem()`.

### 1.4 La mesure des performances — `pwm_stats.h`

À la fin de chaque itération, le thread appelle :

```c
pwm_stats_record(échéance_prévue, réveil_réel, adc, duty, vitesse, consigne);
```

qui enregistre dans un **tampon circulaire** de 8 192 échantillons :

| Colonne CSV | Définition |
|---|---|
| `t_ns` | instant du réveil (horloge monotone, ns) |
| `lat_ns` | **latence de réveil** = réveil réel − échéance prévue |
| `period_ns` | **période réelle** = temps écoulé depuis l'itération précédente |
| `exec_ns` | **temps d'exécution** = durée du traitement (ADC + calcul + PWM) |
| `adc` | valeur brute du potentiomètre (0 à 4095) |
| `duty` | rapport cyclique appliqué, en 0,01 % |
| `speed_mhz` | vitesse mesurée, en milli-hertz d'impulsions |
| `setpoint_mhz` | consigne de vitesse en mode PI (0 en boucle ouverte) |

Points de conception :

- **Lecture dans `/proc/pwm_stats`** (interface `seq_file`) : chaque lecture renvoie les nouveaux échantillons au format CSV, puis les retire du tampon. `collect.sh` peut donc lire toutes les 0,5 s sans doublon ni perte (8 192 échantillons = 8 s de marge à 1 kHz).
- **Écriture dans `/proc/pwm_stats`** : remet le tampon à zéro.
- **Copie par blocs de 64 échantillons** sous verrou : copier les 8 192 échantillons d'un coup bloquerait les interruptions trop longtemps, ce qui fausserait justement les latences mesurées.
- **`raw_spinlock_t`** pour la même raison qu'en 1.3 f.

### 1.5 Les scripts

**`run.sh`** (sur la carte, avec `sudo`) :

| Commande | Action |
|---|---|
| `install` | copie `pwm-pot.dtbo` dans `/lib/firmware`, ajoute `uboot_overlay_addrN=…` dans `/boot/uEnv.txt` (après sauvegarde), réactive l'ADC si besoin |
| `start [param=valeur…]` | vérifie que l'overlay est chargé, libère P9_14 s'il était exporté dans `/sys/class/pwm`, charge le module avec les paramètres donnés |
| `status` | version du noyau, overlay, module, valeurs en direct, messages `dmesg` |
| `watch` | affichage continu : mode, ADC, consigne, vitesse (Hz et tr/min), rapport cyclique, impulsions |
| `stop` | décharge le module (le moteur s'arrête) |

**`collect.sh`** (sur la carte) : remet le tampon à zéro, lit `/proc/pwm_stats` toutes les 0,5 s pendant la durée demandée et écrit un fichier CSV. Avec l'option `cyclictest`, il lance en parallèle l'outil de référence `cyclictest` (paquet `rt-tests`) pour comparer.

**`plot_pwm.py`** (sur le PC, Python + numpy + matplotlib) : produit pour chaque CSV une figure de 6 à 8 graphes et affiche les statistiques (min, moyenne, max, écart-type, 99ᵉ centile) :

1. latence de réveil au cours du temps ;
2. histogramme de la latence (échelle logarithmique, pour voir les pires cas) ;
3. période réelle et gigue ;
4. histogramme du temps d'exécution ;
5. potentiomètre et rapport cyclique au cours du temps ;
6. caractéristique de transfert ADC → rapport cyclique ;
7. vitesse mesurée (et consigne en mode PI) au cours du temps ;
8. **caractéristique statique vitesse = f(rapport cyclique)**, calculée uniquement sur les points en **régime établi** (rapport cyclique stable depuis au moins 0,7 s), avec la moyenne par tranches de 5 %.

Avec plusieurs CSV, il trace aussi une comparaison des latences (par exemple avec et sans temps réel, au repos et sous charge).

---

## 2. Le correcteur PI

### 2.1 Pourquoi une boucle fermée ?

En boucle ouverte, un rapport cyclique donné ne produit pas toujours la même vitesse : elle dépend de la charge mécanique, de la tension d'alimentation, de la température, des frottements. Le moteur a aussi souvent une **zone morte** (il ne démarre qu'au-delà de 10 à 20 %). La boucle fermée mesure la vitesse réelle et corrige le rapport cyclique jusqu'à ce que la vitesse soit égale à la consigne, quelles que soient ces perturbations.

```
 consigne ──►(+)── e ──► [ correcteur PI ] ── u (rapport cyclique) ──► [ driver + moteur ] ──┬──► vitesse
              ▲ −                                                                             │
              └──────────────────────── [ encodeur + mesure de période ] ◄────────────────────┘
```

### 2.2 La loi de commande

En continu, le correcteur PI s'écrit :

$$u(t) = K_p\, e(t) + K_i \int_0^t e(\tau)\, d\tau \qquad\Longleftrightarrow\qquad C(s) = K_p + \frac{K_i}{s} = K_p\left(1 + \frac{1}{T_i\, s}\right),\quad T_i = \frac{K_p}{K_i}$$

- **Terme proportionnel** $K_p\,e$ : réagit immédiatement à l'erreur. Plus $K_p$ est grand, plus la réponse est rapide, mais un $K_p$ trop grand fait osciller.
- **Terme intégral** $K_i \int e$ : accumule l'erreur au cours du temps. Tant qu'il reste une erreur, même petite, l'intégrale augmente et le rapport cyclique aussi. C'est lui qui **annule l'erreur statique** (un correcteur P seul laisse toujours une erreur, car il faut une erreur non nulle pour produire un rapport cyclique non nul).

Il n'y a pas de terme dérivé (D) : la mesure de vitesse par encodeur est bruitée, et la dériver amplifierait ce bruit. Pour un moteur, le PI suffit généralement.

### 2.3 Discrétisation

Le correcteur est calculé toutes les $T_e = 1$ ms. L'intégrale est approchée par la méthode d'Euler (somme des rectangles) :

$$I_k = I_{k-1} + K_i\, e_k\, T_e \qquad\qquad u_k = K_p\, e_k + I_k$$

La période d'échantillonnage (1 ms) est très petite devant la constante de temps mécanique du moteur (typiquement 100 à 500 ms) : le correcteur discret se comporte pratiquement comme le correcteur continu. C'est là que le temps réel est important : la formule suppose que $T_e$ est constant. Si la boucle était réveillée irrégulièrement, l'intégrale serait fausse.

### 2.4 Implémentation en virgule fixe

```c
/* pseudo-code simplifié de la fonction réelle */
static u32 pwm_pot_pi(struct pwm_pot *pp, u32 sp, u32 meas)   /* sp, meas en mHz */
{
    s64 e = (s64)sp - (s64)meas;                    /* erreur en mHz */

    if (sp == 0) { pp->integ_q = 0; return 0; }     /* consigne nulle : arrêt */

    pp->integ_q += ki * e * period_us;              /* I += Ki·e·Te   (×10¹²) */
    pp->integ_q  = clamp(pp->integ_q, 0, 10000 × 10¹²);   /* anti-emballement */

    p = kp * e / 10⁶;                               /* P = Kp·e */
    u = p + pp->integ_q / 10¹²;
    return clamp(u, 0, 10000);                      /* 0 à 100,00 % */
}
```

Le noyau n'utilise pas les nombres à virgule. Les grandeurs sont donc mises à l'échelle :

| Grandeur | Unité interne | Exemple |
|---|---|---|
| erreur $e$ | milli-hertz d'impulsions | 100 Hz → 100 000 |
| commande $u$ | 0,01 % de rapport cyclique | 37,5 % → 3 750 |
| $K_p$ | `kp_x1000` / 1000, en (0,01 %)/Hz | `kp_x1000 = 2000` → $K_p = 2$ |
| $K_i$ | `ki_x1000` / 1000, en (0,01 %)/(Hz·s) | `ki_x1000 = 20000` → $K_i = 20$ |
| intégrale | (0,01 %) × 10¹² | garde la précision des petits incréments |

Vérification des unités pour le terme intégral :

$$\Delta I = \frac{k_{i,\times1000}}{1000} \cdot \frac{e_{\text{mHz}}}{1000} \cdot \frac{T_{e,\mu s}}{10^6} \quad\Rightarrow\quad \Delta I \times 10^{12} = k_{i,\times1000} \cdot e_{\text{mHz}} \cdot T_{e,\mu s}$$

L'intégrale est stockée multipliée par 10¹² : sans cela, à chaque milliseconde, l'incrément ($K_i \cdot e \cdot 0{,}001$) serait souvent inférieur à 1 et arrondi à zéro, et l'intégrale ne bougerait jamais.

**Exemple** avec les valeurs par défaut ($K_p = 2$, $K_i = 20$) et une erreur de 100 Hz :
- terme P = 2 × 100 = 200, soit 2 % ;
- terme I : augmente de 20 × 100 = 2 000 par seconde, soit 20 % par seconde.

### 2.5 L'anti-emballement de l'intégrale (*anti-windup*)

Le rapport cyclique est physiquement limité entre 0 et 100 %. Si la consigne est inatteignable (moteur bloqué, consigne trop haute), l'erreur reste positive et l'intégrale grandirait sans fin. Quand la consigne redevient atteignable, il faudrait ensuite très longtemps pour « vider » cette intégrale : le moteur resterait à fond bien au-delà de la consigne. C'est l'**emballement de l'intégrale**.

Le code borne donc l'intégrale entre 0 et 100 % (`clamp`), en plus de la sortie. De plus, quand la consigne est nulle, l'intégrale est remise à zéro et la sortie forcée à 0 : le moteur s'arrête franchement au lieu de « ramper ».

### 2.6 Le réglage de Kp et Ki

#### Méthode 1 : à partir d'un modèle du moteur (compensation de pôle)

Le moteur avec son driver se modélise, autour d'un point de fonctionnement, comme un système du premier ordre :

$$G(s) = \frac{V(s)}{U(s)} = \frac{K}{1 + \tau s}$$

**Identification en boucle ouverte** (`mode=0`) : on applique un échelon de rapport cyclique (potentiomètre de 0 à environ 50 %), on enregistre avec `collect.sh`, et on lit sur le graphe « Vitesse du moteur » :
- le **gain statique** $K = \dfrac{\Delta v}{\Delta u}$ (vitesse finale en Hz divisée par le rapport cyclique en 0,01 %) ;
- la **constante de temps** $\tau$ : le temps pour atteindre 63 % de la vitesse finale.

**Calcul du correcteur.** On choisit $T_i = \tau$ : le zéro du correcteur compense le pôle du moteur. La boucle ouverte devient un intégrateur pur :

$$C(s)\,G(s) = K_p \frac{1 + \tau s}{\tau s} \cdot \frac{K}{1 + \tau s} = \frac{K_p K}{\tau s}$$

et la boucle fermée un premier ordre de constante de temps $T_{bf} = \dfrac{\tau}{K_p K}$, **sans erreur statique et sans dépassement**. On choisit $T_{bf}$ (par exemple $\tau / 2$ pour une réponse deux fois plus rapide que le moteur seul), puis :

$$K_p = \frac{\tau}{K\, T_{bf}} \qquad\qquad K_i = \frac{K_p}{\tau}$$

**Exemple :** 500 Hz obtenus à 50 % (5 000), $\tau = 0{,}3$ s, objectif $T_{bf} = 0{,}15$ s :
$K = 500 / 5000 = 0{,}1$ ; $K_p = 0{,}3 / (0{,}1 \times 0{,}15) = 20$ ; $K_i = 20 / 0{,}3 \approx 66{,}7$
→ `kp_x1000=20000`, `ki_x1000=66700`.

On ne peut pas choisir $T_{bf}$ arbitrairement petit : un correcteur trop agressif sature le rapport cyclique (0 ou 100 %), amplifie le bruit de mesure et peut faire osciller à cause du retard de la mesure de vitesse (voir 6.7).

#### Méthode 2 : réglage manuel, en direct

Les gains se modifient pendant que le moteur tourne :

```bash
P=/sys/module/pwm_pot/parameters
echo 0     | sudo tee $P/ki_x1000     # 1. commencer avec Ki = 0
echo 2000  | sudo tee $P/kp_x1000     # 2. Kp faible
sudo ./run.sh watch                   #    observer consigne et vitesse
```

1. **Ki = 0**, augmenter **Kp** progressivement (×1,5 à chaque fois) en faisant varier la consigne : la réponse devient plus rapide. Dès que la vitesse **oscille**, revenir à environ la **moitié** de cette valeur. Il reste une erreur statique : c'est normal en P seul.
2. Augmenter **Ki** (en partant de $K_p/\tau$) jusqu'à ce que l'erreur disparaisse en 1 à 2 s. Trop de Ki provoque un dépassement puis une oscillation lente : le réduire.
3. Enregistrer chaque essai avec `collect.sh` : le graphe « Vitesse du moteur » superpose la consigne (pointillés) et la vitesse mesurée.

### 2.7 Limites du correcteur sur ce système

- **Retard de mesure** : la vitesse est une moyenne sur 8 impulsions, donc elle a un retard d'environ $7/f$. À 70 impulsions/s, cela fait 100 ms, ce qui limite la rapidité atteignable. Un encodeur avec plus d'impulsions par tour réduit ce retard.
- **Zone morte du moteur** : en dessous d'un certain rapport cyclique, le moteur ne tourne pas. L'intégrale finit par la franchir, mais le démarrage est plus lent.
- **Saturation** : si `max_speed_hz` dépasse la vitesse maximale du moteur, le rapport cyclique reste bloqué à 100 % et le correcteur ne peut plus rien faire. Il faut régler `max_speed_hz` à environ 90 % de la vitesse maximale mesurée en boucle ouverte.
- **Non-linéarité** : le modèle du premier ordre n'est valable qu'autour d'un point de fonctionnement ; des gains réglés à mi-vitesse peuvent être un peu trop forts ou trop faibles aux extrêmes.

---

## 3. Le temps réel : pourquoi et comment on le mesure

### Pourquoi `PREEMPT_RT` ?

Dans un noyau Linux standard, de longues portions de code noyau ne peuvent pas être interrompues : une tâche prioritaire peut attendre plusieurs millisecondes avant d'être exécutée. Le patch `PREEMPT_RT` (progressivement intégré au noyau principal à partir de la version 6.12) rend presque tout le noyau préemptible : les gestionnaires d'interruption deviennent des threads, les verrous deviennent préemptibles. Une tâche `SCHED_FIFO` de haute priorité est alors réveillée avec une latence bornée, de l'ordre de quelques dizaines de microsecondes sur une BeagleBone Black.

Pour une boucle de commande, ce n'est pas la latence moyenne qui compte mais la **latence maximale** : une seule période ratée perturbe l'intégrale du PI et le rapport cyclique.

### Ce qu'on mesure

| Grandeur | Définition | Ce qu'elle montre |
|---|---|---|
| Latence de réveil | réveil réel − échéance prévue | qualité de l'ordonnanceur et du noyau |
| Gigue de période | période réelle − période nominale | régularité de l'échantillonnage du correcteur |
| Temps d'exécution | durée d'une itération | coût de l'ADC, du calcul et du PWM ; doit rester très inférieur à la période |

L'histogramme en échelle logarithmique est le graphe le plus important : il montre les rares cas les plus défavorables, invisibles sur une moyenne.

### Expériences de comparaison

- **`use_rt=1` / `use_rt=0`** : le même thread en `SCHED_FIFO` ou en ordonnancement normal ;
- **au repos / sous charge** : charge processeur, mémoire et entrées-sorties avec `stress-ng` pendant la mesure ;
- **`cyclictest`** : l'outil de référence de la communauté temps réel, lancé en parallèle, pour comparer notre latence avec celle du système.
