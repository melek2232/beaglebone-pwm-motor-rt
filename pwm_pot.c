// SPDX-License-Identifier: GPL-2.0
/*
 * pwm_pot.c — Commande PWM d'un moteur par potentiomètre + mesure de vitesse,
 *             dans le noyau, avec mesure de latence.
 *
 * BeagleBone Black :
 *   - potentiomètre : curseur sur P9_38 (AIN3), extrémités sur P9_32 (1,8 V) et P9_34 (GND ADC)
 *   - sortie PWM    : P9_14 (EHRPWM1A)  -> entrée PWM du driver moteur
 *   - vitesse       : P9_11 (GPIO0_30)  <- impulsions du capteur de vitesse (3,3 V max !)
 *
 * Pilote plateforme lié au nœud "enit,pwm-pot" de l'overlay pwm-pot.dtbo.
 *  - une interruption sur front montant de P9_11 horodate chaque impulsion ;
 *  - un thread temps réel (SCHED_FIFO) lit l'ADC toutes les period_us µs,
 *    calcule la vitesse et règle le rapport cyclique :
 *      mode=0 : boucle ouverte, potentiomètre -> rapport cyclique (0..100 %)
 *      mode=1 : correcteur PI de vitesse, potentiomètre -> consigne de vitesse
 *               (0..max_speed_hz), le PI calcule le rapport cyclique
 *
 * Mesures en CSV : /proc/pwm_stats (voir pwm_stats.h)
 * Valeurs en direct : /sys/bus/platform/devices/pwm_pot/{adc,duty,speed_hz,speed_rpm,setpoint_hz,pulses}
 *
 * Paramètres (insmod pwm_pot.ko nom=valeur ...) :
 *   period_us     : période de la boucle de commande en µs        (défaut 1000)
 *   pwm_period_ns : période du PWM en ns                         (défaut 50000 = 20 kHz)
 *   use_rt        : 1 = thread SCHED_FIFO, 0 = thread normal      (défaut 1)
 *   ppr           : impulsions par tour du capteur de vitesse     (défaut 1)
 *   min_pulse_us  : impulsions plus rapprochées ignorées (anti-rebond, défaut 20)
 *   timeout_ms    : sans impulsion depuis ce délai -> vitesse = 0 (défaut 500)
 *   mode          : 0 = boucle ouverte, 1 = correcteur PI de vitesse (défaut 0)
 *   max_speed_hz  : consigne max (potentiomètre à fond), en impulsions/s (défaut 1000)
 *   kp_x1000      : Kp x 1000, en (0,01 % de rapport cyclique) par Hz d'erreur (défaut 2000)
 *   ki_x1000      : Ki x 1000, en (0,01 %) par (Hz.s) d'erreur (défaut 20000)
 * mode, max_speed_hz, kp_x1000 et ki_x1000 se changent pendant que ça tourne :
 *   echo 3000 | sudo tee /sys/module/pwm_pot/parameters/kp_x1000
 */
#include <linux/module.h>
#include <linux/platform_device.h>
#include <linux/of.h>
#include <linux/pwm.h>
#include <linux/iio/consumer.h>
#include <linux/gpio/consumer.h>
#include <linux/interrupt.h>
#include <linux/kthread.h>
#include <linux/sched.h>
#include <linux/hrtimer.h>
#include <linux/math64.h>
#include <linux/spinlock.h>
#include <linux/sysfs.h>
#include <linux/device.h>
#include <linux/version.h>

#include "pwm_stats.h"

#define ADC_MAX      4095
#define EDGE_HIST    8          /* vitesse = moyenne sur les 8 dernières impulsions */

static unsigned int period_us = 1000;
module_param(period_us, uint, 0444);
MODULE_PARM_DESC(period_us, "Periode de la boucle de commande en us (defaut 1000)");

static unsigned int pwm_period_ns = 50000;
module_param(pwm_period_ns, uint, 0444);
MODULE_PARM_DESC(pwm_period_ns, "Periode du PWM en ns (defaut 50000 = 20 kHz)");

static bool use_rt = true;
module_param(use_rt, bool, 0444);
MODULE_PARM_DESC(use_rt, "1 = thread SCHED_FIFO, 0 = thread normal");

static unsigned int ppr = 1;
module_param(ppr, uint, 0444);
MODULE_PARM_DESC(ppr, "Impulsions par tour du capteur de vitesse (defaut 1)");

static unsigned int min_pulse_us = 20;
module_param(min_pulse_us, uint, 0444);
MODULE_PARM_DESC(min_pulse_us, "Ecart minimal entre impulsions en us, anti-rebond (defaut 20)");

static unsigned int timeout_ms = 500;
module_param(timeout_ms, uint, 0444);
MODULE_PARM_DESC(timeout_ms, "Sans impulsion depuis ce delai, vitesse = 0 (defaut 500)");

static unsigned int mode;
module_param(mode, uint, 0644);
MODULE_PARM_DESC(mode, "0 = boucle ouverte, 1 = correcteur PI de vitesse");

static unsigned int max_speed_hz = 1000;
module_param(max_speed_hz, uint, 0644);
MODULE_PARM_DESC(max_speed_hz, "Consigne max en impulsions/s, potentiometre a fond (defaut 1000)");

static unsigned int kp_x1000 = 2000;
module_param(kp_x1000, uint, 0644);
MODULE_PARM_DESC(kp_x1000, "Kp x1000 en (0.01 %% de rapport cyclique)/Hz (defaut 2000)");

static unsigned int ki_x1000 = 20000;
module_param(ki_x1000, uint, 0644);
MODULE_PARM_DESC(ki_x1000, "Ki x1000 en (0.01 %%)/(Hz.s) (defaut 20000)");

#define PI_Q 1000000000000LL   /* l'intégrale est stockée x 1e12 pour garder la précision */

struct pwm_pot {
	struct device *dev;
	struct iio_channel *adc;
	struct pwm_device *pwm;
	struct task_struct *thread;
	u32 duty_ns;

	/* capteur de vitesse (optionnel) */
	struct gpio_desc *speed_gpio;
	raw_spinlock_t edge_lock;
	s64 edge_ts[EDGE_HIST];     /* horodatage des dernières impulsions (ns) */
	unsigned int edge_idx;      /* prochaine case */
	unsigned int edge_n;        /* nb de cases valides */
	u64 pulses;                 /* compteur total */

	/* correcteur PI */
	s64 integ_q;                /* terme intégral, en (0,01 %) x 1e12 */
	unsigned int last_mode;

	/* dernières valeurs, pour sysfs */
	int last_adc;
	u32 last_duty_x100;
	u32 last_speed_mhz;
	u32 last_setpoint_mhz;
};

/* ---------------- PWM ---------------- */

static int pwm_pot_set(struct pwm_pot *pp, u32 duty_ns, bool enabled)
{
	struct pwm_state st;

	pwm_init_state(pp->pwm, &st);
	st.period = pwm_period_ns;
	st.duty_cycle = duty_ns;
	st.enabled = enabled;
#if LINUX_VERSION_CODE >= KERNEL_VERSION(6, 8, 0)
	return pwm_apply_might_sleep(pp->pwm, &st);
#else
	return pwm_apply_state(pp->pwm, &st);
#endif
}

/* ---------------- capteur de vitesse ---------------- */

/* interruption sur front montant de P9_11 : on horodate l'impulsion */
static irqreturn_t pwm_pot_speed_irq(int irq, void *data)
{
	struct pwm_pot *pp = data;
	s64 now = ktime_get_ns();
	unsigned long flags;
	unsigned int prev;

	raw_spin_lock_irqsave(&pp->edge_lock, flags);
	prev = (pp->edge_idx + EDGE_HIST - 1) % EDGE_HIST;
	if (pp->edge_n == 0 || now - pp->edge_ts[prev] >= (s64)min_pulse_us * 1000) {
		pp->edge_ts[pp->edge_idx] = now;
		pp->edge_idx = (pp->edge_idx + 1) % EDGE_HIST;
		if (pp->edge_n < EDGE_HIST)
			pp->edge_n++;
		pp->pulses++;
	}
	raw_spin_unlock_irqrestore(&pp->edge_lock, flags);
	return IRQ_HANDLED;
}

/* fréquence des impulsions en milli-Hz (0 si arrêté) */
static u32 pwm_pot_speed_mhz(struct pwm_pot *pp, s64 now)
{
	s64 first, last;
	unsigned int n, idx;
	unsigned long flags;

	if (!pp->speed_gpio)
		return 0;

	raw_spin_lock_irqsave(&pp->edge_lock, flags);
	n = pp->edge_n;
	idx = pp->edge_idx;
	last = pp->edge_ts[(idx + EDGE_HIST - 1) % EDGE_HIST];
	first = pp->edge_ts[(idx + EDGE_HIST - n) % EDGE_HIST];
	raw_spin_unlock_irqrestore(&pp->edge_lock, flags);

	if (n < 2 || last <= first)
		return 0;
	if (now - last > (s64)timeout_ms * NSEC_PER_MSEC)
		return 0;                              /* moteur arrêté */

	/* (n-1) intervalles sur (last - first) ns  ->  mHz */
	return (u32)min_t(u64, div64_u64((u64)(n - 1) * 1000000000000ULL, (u64)(last - first)),
			  U32_MAX);
}

/* ---------------- correcteur PI ---------------- */

/*
 * sp, meas : consigne et mesure en mHz
 * retour   : rapport cyclique en 0,01 % (0..10000)
 *   u = Kp.e + Ki.somme(e.dt)   avec anti-emballement (intégrale bornée à 0..100 %)
 */
static u32 pwm_pot_pi(struct pwm_pot *pp, u32 sp, u32 meas)
{
	s64 e = (s64)sp - (s64)meas;
	s64 kp = READ_ONCE(kp_x1000);
	s64 ki = READ_ONCE(ki_x1000);
	s64 p, u;

	if (sp == 0) {                  /* consigne nulle : moteur arrêté */
		pp->integ_q = 0;
		return 0;
	}

	/* I += Ki.e.dt   (ki/1000) * (e/1000 Hz) * (period_us/1e6 s), stocké x1e12 */
	pp->integ_q += ki * e * (s64)period_us;
	pp->integ_q = clamp_t(s64, pp->integ_q, 0, 10000 * PI_Q);

	/* P = Kp.e       (kp/1000) * (e/1000 Hz) */
	p = div_s64(kp * e, 1000000);

	u = p + div64_s64(pp->integ_q, PI_Q);
	return (u32)clamp_t(s64, u, 0, 10000);
}

/* ---------------- boucle de commande ---------------- */

static int pwm_pot_thread(void *data)
{
	struct pwm_pot *pp = data;
	ktime_t next = ktime_get();

	if (use_rt)
		sched_set_fifo(current);   /* priorité temps réel (FIFO 50) */

	while (!kthread_should_stop()) {
		ktime_t start;
		int raw, ret;
		unsigned int m;
		u32 duty_ns, duty_x100, speed, setpoint;

		/* réveil à heure fixe : next, next + T, next + 2T, ... */
		next = ktime_add_us(next, period_us);
		set_current_state(TASK_UNINTERRUPTIBLE);
		schedule_hrtimeout_range(&next, 0, HRTIMER_MODE_ABS);
		if (kthread_should_stop())
			break;

		start = ktime_get();

		ret = iio_read_channel_raw(pp->adc, &raw);
		if (ret < 0) {
			dev_warn_ratelimited(pp->dev, "lecture ADC impossible (%d)\n", ret);
			continue;
		}
		raw = clamp(raw, 0, ADC_MAX);

		speed = pwm_pot_speed_mhz(pp, ktime_to_ns(start));

		m = READ_ONCE(mode);
		if (m != pp->last_mode) {          /* changement de mode : on repart de zéro */
			pp->integ_q = 0;
			pp->last_mode = m;
		}

		if (m == 1 && pp->speed_gpio) {
			/* PI : potentiomètre -> consigne de vitesse (mHz) */
			setpoint = (u32)div_u64((u64)raw * READ_ONCE(max_speed_hz) * 1000, ADC_MAX);
			duty_x100 = pwm_pot_pi(pp, setpoint, speed);
		} else {
			/* boucle ouverte : potentiomètre -> rapport cyclique */
			setpoint = 0;
			duty_x100 = (u32)raw * 10000 / ADC_MAX;   /* 0..10000 = 0,00..100,00 % */
		}

		duty_ns = (u32)div_u64((u64)duty_x100 * pwm_period_ns, 10000);
		if (duty_ns != pp->duty_ns) {
			ret = pwm_pot_set(pp, duty_ns, true);
			if (ret)
				dev_warn_ratelimited(pp->dev, "pwm_apply a échoué (%d)\n", ret);
			else
				pp->duty_ns = duty_ns;
		}

		WRITE_ONCE(pp->last_adc, raw);
		WRITE_ONCE(pp->last_duty_x100, duty_x100);
		WRITE_ONCE(pp->last_speed_mhz, speed);
		WRITE_ONCE(pp->last_setpoint_mhz, setpoint);

		pwm_stats_record(next, start, raw, duty_x100, speed, setpoint);

		/* si on a pris plus d'une période de retard, on se recale */
		if (ktime_after(ktime_get(), ktime_add_us(next, period_us)))
			next = ktime_get();
	}
	return 0;
}

/* ---------------- sysfs : valeurs en direct ---------------- */

static ssize_t adc_show(struct device *dev, struct device_attribute *a, char *buf)
{
	struct pwm_pot *pp = dev_get_drvdata(dev);

	return pp ? sysfs_emit(buf, "%d\n", READ_ONCE(pp->last_adc)) : -ENODEV;
}
static DEVICE_ATTR_RO(adc);

static ssize_t duty_show(struct device *dev, struct device_attribute *a, char *buf)
{
	struct pwm_pot *pp = dev_get_drvdata(dev);
	u32 d;

	if (!pp)
		return -ENODEV;
	d = READ_ONCE(pp->last_duty_x100);
	return sysfs_emit(buf, "%u.%02u\n", d / 100, d % 100);
}
static DEVICE_ATTR_RO(duty);

static ssize_t speed_hz_show(struct device *dev, struct device_attribute *a, char *buf)
{
	struct pwm_pot *pp = dev_get_drvdata(dev);
	u32 s;

	if (!pp)
		return -ENODEV;
	s = READ_ONCE(pp->last_speed_mhz);
	return sysfs_emit(buf, "%u.%03u\n", s / 1000, s % 1000);
}
static DEVICE_ATTR_RO(speed_hz);

static ssize_t speed_rpm_show(struct device *dev, struct device_attribute *a, char *buf)
{
	struct pwm_pot *pp = dev_get_drvdata(dev);
	u64 rpm_x10, ent;
	u32 dec;

	if (!pp)
		return -ENODEV;
	/* tr/min = f(Hz) * 60 / ppr  ;  f en mHz -> x10 pour une décimale */
	rpm_x10 = div_u64((u64)READ_ONCE(pp->last_speed_mhz) * 60 * 10, 1000 * max(ppr, 1U));
	ent = div_u64_rem(rpm_x10, 10, &dec);       /* pas de division 64 bits directe sur ARM 32 bits */
	return sysfs_emit(buf, "%llu.%u\n", ent, dec);
}
static DEVICE_ATTR_RO(speed_rpm);

static ssize_t setpoint_hz_show(struct device *dev, struct device_attribute *a, char *buf)
{
	struct pwm_pot *pp = dev_get_drvdata(dev);
	u32 s;

	if (!pp)
		return -ENODEV;
	s = READ_ONCE(pp->last_setpoint_mhz);
	return sysfs_emit(buf, "%u.%03u\n", s / 1000, s % 1000);
}
static DEVICE_ATTR_RO(setpoint_hz);

static ssize_t pulses_show(struct device *dev, struct device_attribute *a, char *buf)
{
	struct pwm_pot *pp = dev_get_drvdata(dev);
	unsigned long flags;
	u64 p;

	if (!pp)
		return -ENODEV;
	raw_spin_lock_irqsave(&pp->edge_lock, flags);
	p = pp->pulses;
	raw_spin_unlock_irqrestore(&pp->edge_lock, flags);
	return sysfs_emit(buf, "%llu\n", p);
}
static DEVICE_ATTR_RO(pulses);

static struct attribute *pwm_pot_attrs[] = {
	&dev_attr_adc.attr,
	&dev_attr_duty.attr,
	&dev_attr_speed_hz.attr,
	&dev_attr_speed_rpm.attr,
	&dev_attr_pulses.attr,
	&dev_attr_setpoint_hz.attr,
	NULL,
};
ATTRIBUTE_GROUPS(pwm_pot);

/* ---------------- probe / remove ---------------- */

static int pwm_pot_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct pwm_pot *pp;
	int ret, irq;

	if (period_us < 100 || pwm_period_ns < 1000)
		return dev_err_probe(dev, -EINVAL, "period_us >= 100 et pwm_period_ns >= 1000 requis\n");

	pp = devm_kzalloc(dev, sizeof(*pp), GFP_KERNEL);
	if (!pp)
		return -ENOMEM;
	pp->dev = dev;
	raw_spin_lock_init(&pp->edge_lock);

	pp->adc = devm_iio_channel_get(dev, "pot");
	if (IS_ERR(pp->adc))
		return dev_err_probe(dev, PTR_ERR(pp->adc),
				     "canal ADC 'pot' introuvable (overlay / ADC activé ?)\n");

	pp->pwm = devm_pwm_get(dev, "motor");
	if (IS_ERR(pp->pwm))
		return dev_err_probe(dev, PTR_ERR(pp->pwm),
				     "PWM 'motor' introuvable ou déjà utilisé (autre overlay / sysfs ?)\n");

	/* capteur de vitesse sur P9_11 : optionnel */
	pp->speed_gpio = devm_gpiod_get_optional(dev, "speed", GPIOD_IN);
	if (IS_ERR(pp->speed_gpio))
		return dev_err_probe(dev, PTR_ERR(pp->speed_gpio),
				     "GPIO vitesse (P9_11) indisponible\n");
	if (pp->speed_gpio) {
		irq = gpiod_to_irq(pp->speed_gpio);
		if (irq < 0)
			return dev_err_probe(dev, irq, "pas d'interruption sur le GPIO vitesse\n");
		/* IRQF_NO_THREAD : horodatage direct, même sous PREEMPT_RT */
		ret = devm_request_irq(dev, irq, pwm_pot_speed_irq,
				       IRQF_TRIGGER_RISING | IRQF_NO_THREAD,
				       "pwm_pot_speed", pp);
		if (ret)
			return dev_err_probe(dev, ret, "request_irq vitesse\n");
	}

	ret = pwm_pot_set(pp, 0, true);
	if (ret)
		return dev_err_probe(dev, ret, "impossible de démarrer le PWM\n");

	ret = pwm_stats_init();
	if (ret) {
		pwm_pot_set(pp, 0, false);
		return ret;
	}

	pp->last_mode = mode;
	if (mode == 1 && !pp->speed_gpio)
		dev_warn(dev, "mode=1 (PI) impossible sans capteur de vitesse : boucle ouverte\n");

	platform_set_drvdata(pdev, pp);

	pp->thread = kthread_run(pwm_pot_thread, pp, "pwm_pot");
	if (IS_ERR(pp->thread)) {
		ret = PTR_ERR(pp->thread);
		pwm_stats_exit();
		pwm_pot_set(pp, 0, false);
		return ret;
	}

	dev_info(dev, "démarré : boucle %u us, PWM %u ns, %s, vitesse %s (ppr=%u), %s -> /proc/%s\n",
		 period_us, pwm_period_ns, use_rt ? "SCHED_FIFO" : "SCHED_OTHER",
		 pp->speed_gpio ? "sur P9_11" : "non câblée", ppr,
		 mode == 1 ? "correcteur PI" : "boucle ouverte", PWM_STATS_NAME);
	return 0;
}

static void pwm_pot_teardown(struct platform_device *pdev)
{
	struct pwm_pot *pp = platform_get_drvdata(pdev);

	kthread_stop(pp->thread);
	pwm_pot_set(pp, 0, false);    /* moteur arrêté */
	pwm_stats_exit();
	dev_info(&pdev->dev, "arrêté\n");
}

#if LINUX_VERSION_CODE >= KERNEL_VERSION(6, 11, 0)
static void pwm_pot_remove(struct platform_device *pdev)
{
	pwm_pot_teardown(pdev);
}
#else
static int pwm_pot_remove(struct platform_device *pdev)
{
	pwm_pot_teardown(pdev);
	return 0;
}
#endif

static const struct of_device_id pwm_pot_of_match[] = {
	{ .compatible = "enit,pwm-pot" },
	{ }
};
MODULE_DEVICE_TABLE(of, pwm_pot_of_match);

static struct platform_driver pwm_pot_driver = {
	.probe  = pwm_pot_probe,
	.remove = pwm_pot_remove,
	.driver = {
		.name = "pwm_pot",
		.of_match_table = pwm_pot_of_match,
		.dev_groups = pwm_pot_groups,
	},
};
module_platform_driver(pwm_pot_driver);

MODULE_LICENSE("GPL");
MODULE_AUTHOR("Melek Chourabi");
MODULE_DESCRIPTION("Commande PWM moteur par potentiometre + mesure de vitesse et de latence (BeagleBone Black)");
