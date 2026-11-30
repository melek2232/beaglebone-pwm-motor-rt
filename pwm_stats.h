/* SPDX-License-Identifier: GPL-2.0 */
/*
 * pwm_stats.h — mesure de latence / période / temps d'exécution
 * pour un module noyau (boucle hrtimer ou kthread).
 *
 * Expose les mesures dans /proc/pwm_stats au format CSV :
 *   t_ns,lat_ns,period_ns,exec_ns,adc,duty,speed_mhz,setpoint_mhz
 *
 *   t_ns      : instant du réveil (ktime_get, ns)
 *   lat_ns    : latence de réveil = réveil réel - réveil prévu
 *   period_ns : temps écoulé depuis l'échantillon précédent
 *   exec_ns   : durée du traitement (lecture ADC + mise à jour PWM)
 *   adc       : valeur brute du potentiomètre (0..4095)
 *   duty      : rapport cyclique ×100 (0..10000 = 0,00..100,00 %)
 *   speed_mhz : fréquence des impulsions de vitesse sur P9_11, en milli-Hz
 *   setpoint_mhz : consigne de vitesse en milli-Hz (mode PI ; 0 en boucle ouverte)
 *
 * Lecture de /proc/pwm_stats : renvoie les nouveaux échantillons puis
 * les retire du tampon (chaque lecture ne donne que du neuf).
 * Écriture (echo 1 > /proc/pwm_stats) : remet le tampon à zéro.
 *
 * Utilisé par pwm_pot.c : pwm_stats_init() dans probe, pwm_stats_record()
 * à chaque tour de boucle, pwm_stats_exit() dans remove.
 */
#ifndef PWM_STATS_H
#define PWM_STATS_H

#include <linux/kernel.h>
#include <linux/ktime.h>
#include <linux/proc_fs.h>
#include <linux/seq_file.h>
#include <linux/spinlock.h>
#include <linux/vmalloc.h>

#define PWM_STATS_N      8192          /* taille du tampon circulaire */
#define PWM_STATS_NAME   "pwm_stats"   /* -> /proc/pwm_stats */
#define PWM_STATS_CHUNK  64            /* copie par blocs pour ne pas bloquer les IRQ longtemps */

struct pwm_sample {
	s64 t_ns;
	s64 lat_ns;
	s64 period_ns;
	s64 exec_ns;
	u32 adc;
	u32 duty;
	u32 speed_mhz;
	u32 setpoint_mhz;
};

static struct pwm_sample *pwm_stats_buf;
static unsigned int pwm_stats_head;    /* prochaine case à écrire */
static unsigned int pwm_stats_count;   /* nb d'échantillons non lus */
static s64 pwm_stats_prev_ns;
static DEFINE_RAW_SPINLOCK(pwm_stats_lock); /* raw : reste un vrai spinlock sous PREEMPT_RT */
static struct proc_dir_entry *pwm_stats_proc;

/*
 * À appeler à la fin de chaque itération de la boucle.
 *   expected : instant où le réveil était prévu
 *   start    : ktime_get() pris tout au début de l'itération
 */
static inline void pwm_stats_record(ktime_t expected, ktime_t start,
				    u32 adc, u32 duty, u32 speed_mhz, u32 setpoint_mhz)
{
	ktime_t end = ktime_get();
	struct pwm_sample *s;
	unsigned long flags;

	if (!pwm_stats_buf)
		return;

	raw_spin_lock_irqsave(&pwm_stats_lock, flags);
	s = &pwm_stats_buf[pwm_stats_head];
	s->t_ns      = ktime_to_ns(start);
	s->lat_ns    = ktime_to_ns(ktime_sub(start, expected));
	s->period_ns = pwm_stats_prev_ns ? s->t_ns - pwm_stats_prev_ns : 0;
	s->exec_ns   = ktime_to_ns(ktime_sub(end, start));
	s->adc       = adc;
	s->duty      = duty;
	s->speed_mhz = speed_mhz;
	s->setpoint_mhz = setpoint_mhz;
	pwm_stats_prev_ns = s->t_ns;

	pwm_stats_head = (pwm_stats_head + 1) % PWM_STATS_N;
	if (pwm_stats_count < PWM_STATS_N)
		pwm_stats_count++;
	raw_spin_unlock_irqrestore(&pwm_stats_lock, flags);
}

static int pwm_stats_show(struct seq_file *m, void *v)
{
	struct pwm_sample *snap;
	unsigned int n, start, i, j, end;
	unsigned long flags;

	snap = vmalloc(sizeof(*snap) * PWM_STATS_N);
	if (!snap)
		return -ENOMEM;

	raw_spin_lock_irqsave(&pwm_stats_lock, flags);
	n = pwm_stats_count;
	start = (pwm_stats_head + PWM_STATS_N - n) % PWM_STATS_N;
	raw_spin_unlock_irqrestore(&pwm_stats_lock, flags);

	/* copie par petits blocs : les IRQ ne sont coupées que quelques µs */
	for (i = 0; i < n; i += PWM_STATS_CHUNK) {
		end = min(n, i + PWM_STATS_CHUNK);
		raw_spin_lock_irqsave(&pwm_stats_lock, flags);
		for (j = i; j < end; j++)
			snap[j] = pwm_stats_buf[(start + j) % PWM_STATS_N];
		raw_spin_unlock_irqrestore(&pwm_stats_lock, flags);
	}

	/* on « consomme » ce qui vient d'être lu */
	raw_spin_lock_irqsave(&pwm_stats_lock, flags);
	pwm_stats_count = (pwm_stats_count >= n) ? pwm_stats_count - n : 0;
	raw_spin_unlock_irqrestore(&pwm_stats_lock, flags);

	seq_puts(m, "t_ns,lat_ns,period_ns,exec_ns,adc,duty,speed_mhz,setpoint_mhz\n");
	for (i = 0; i < n; i++)
		seq_printf(m, "%lld,%lld,%lld,%lld,%u,%u,%u,%u\n",
			   (long long)snap[i].t_ns, (long long)snap[i].lat_ns,
			   (long long)snap[i].period_ns, (long long)snap[i].exec_ns,
			   snap[i].adc, snap[i].duty, snap[i].speed_mhz,
			   snap[i].setpoint_mhz);

	vfree(snap);
	return 0;
}

static int pwm_stats_open(struct inode *inode, struct file *file)
{
	/* tampon seq_file assez grand pour tout sortir en une fois */
	return single_open_size(file, pwm_stats_show, NULL, 96 * (PWM_STATS_N + 1));
}

static ssize_t pwm_stats_write(struct file *file, const char __user *buf,
			       size_t len, loff_t *off)
{
	unsigned long flags;

	raw_spin_lock_irqsave(&pwm_stats_lock, flags);
	pwm_stats_head = 0;
	pwm_stats_count = 0;
	pwm_stats_prev_ns = 0;
	raw_spin_unlock_irqrestore(&pwm_stats_lock, flags);
	return len;
}

static const struct proc_ops pwm_stats_proc_ops = {
	.proc_open    = pwm_stats_open,
	.proc_read    = seq_read,
	.proc_lseek   = seq_lseek,
	.proc_release = single_release,
	.proc_write   = pwm_stats_write,
};

static inline int pwm_stats_init(void)
{
	pwm_stats_buf = vzalloc(sizeof(*pwm_stats_buf) * PWM_STATS_N);
	if (!pwm_stats_buf)
		return -ENOMEM;

	pwm_stats_proc = proc_create(PWM_STATS_NAME, 0644, NULL, &pwm_stats_proc_ops);
	if (!pwm_stats_proc) {
		vfree(pwm_stats_buf);
		pwm_stats_buf = NULL;
		return -ENOMEM;
	}
	return 0;
}

static inline void pwm_stats_exit(void)
{
	proc_remove(pwm_stats_proc);
	vfree(pwm_stats_buf);
	pwm_stats_buf = NULL;
}

#endif /* PWM_STATS_H */
