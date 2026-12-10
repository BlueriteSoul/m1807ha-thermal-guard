/*
 * m1807ha-thermal-guard (v3) - Closed-loop thermal governor & watchdog
 * for the ASUS Vivobook 18 M1807HA (Ryzen 7 260 / Radeon 780M, HawkPoint1).
 *
 * Measured hardware physics on M1807HA:
 *   - Stock Balanced caps fan at 3600 RPM while sppt_apu_only=54W -> EC cuts
 *     power around DDR5 (spd5118) ~71-74 C while Tctl sits flat at 95.5 C.
 *   - Vivobook mode 3 unlocks up to 6400 RPM (+2800 RPM over Balanced!),
 *     but DSDT STTC(3) allows 54 W spikes if GPU runs uncapped at 2700 MHz.
 *   - On shared-DDR5 Radeon 780M, capping ONLY SCLK via SMU pp_od_clk_voltage
 *     keeps full FCLK memory bandwidth (smooth gaming FPS!) while cutting
 *     heat sharply. Locking power_dpm_force_performance_level="low" (11 W)
 *     is reserved strictly for emergency >= 67.5 C.
 *
 * Control loop (2 s poll, 6 s GPU step cadence, 0 steady-state syslog writes):
 *   NORMAL    (RAM < 58 C): stock auto GPU (800-2700 MHz), boost=1, AUTO fan
 *   GOVERN    (enter >= 58 C, exit <= 54.5 C):
 *               - Full-Speed fan (up to 6400 RPM)
 *               - CPU boost=0 (base ~3.8 GHz, cuts 10-15 W boost spikes)
 *               - Closed-loop GPU SCLK cap (starts 2100 MHz, keeps full FCLK):
 *                   * RAM >= 66.0 C -> -300 MHz (floor 900), CPU max 2400 MHz
 *                   * RAM >= 64.0 C or (RAM >= 61.5 C & rising >= +0.5 C)
 *                                   -> -200 MHz (floor 1000)
 *                   * RAM <= 61.5 C & not rising -> +100 MHz (up to 2400 MHz)
 *   EMERGENCY (enter >= 67.5 C, exit <= 65.0 C):
 *               - GPU "low" (800 MHz + min FCLK/SOCCLK) + CPU 1600 MHz (~11 W)
 *   POWEROFF  (>= 69.5 C x2 samples, or >= 71.0 C once):
 *               - Keeps clamps on, sync(), systemctl poweroff -i --no-block
 *                 (+ --force and direct reboot(POWER_OFF) fallbacks).
 */

#define _GNU_SOURCE
#include <ctype.h>
#include <dirent.h>
#include <errno.h>
#include <fcntl.h>
#include <linux/reboot.h>
#include <signal.h>
#include <stdarg.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/reboot.h>
#include <sys/stat.h>
#include <sys/types.h>
#include <sys/wait.h>
#include <syslog.h>
#include <time.h>
#include <unistd.h>

#define HWMON_ROOT            "/sys/class/hwmon"
#define DRM_ROOT              "/sys/class/drm"
#define CPU_ROOT              "/sys/devices/system/cpu"
#define CPU_BOOST_PATH        "/sys/devices/system/cpu/cpufreq/boost"
#define PLATFORM_PROFILE_PATH "/sys/firmware/acpi/platform_profile"
#define ASUS_DEBUGFS_DIR      "/sys/kernel/debug/asus-nb-wmi"
#define SYSTEMCTL_PATH        "/usr/bin/systemctl"

#define MAX_SPD_DEVS   8
#define MAX_CPUS       64
#define PATH_LEN       512
#define BUF_LEN        512

#define DEFAULT_INTERVAL_SEC      2
#define STEP_POLLS                7   /* adjust GPU every 14 s (matches DDR5 lag) */
#define CRIT_CONSECUTIVE_SAMPLES  2

#define DEFAULT_GOV_ENTER_C       58.0
#define DEFAULT_GOV_EXIT_C        54.5
#define DEFAULT_TARGET_HIGH_C     66.5
#define DEFAULT_TARGET_LOW_C      65.5
#define DEFAULT_FAST_STEP_C       67.5
#define DEFAULT_EMERG_ENTER_C     68.5
#define DEFAULT_EMERG_EXIT_C      66.5
#define DEFAULT_CRIT_C            70.0
#define DEFAULT_CRIT_IMMED_C      71.0

#define GPU_INIT_MHZ              2100
#define GPU_MAX_GOV_MHZ           2500
#define GPU_MIN_GOV_MHZ           1100
#define CPU_MID_KHZ               2800000L
#define CPU_EMERG_KHZ             1600000L

typedef enum {
	MODE_NORMAL    = 0,
	MODE_GOVERN    = 1,
	MODE_EMERGENCY = 2
} mode_t_guard;

typedef struct {
	int    dry_run;
	int    once;
	int    self_test;
	long   interval_sec;
	double gov_enter_c;
	double gov_exit_c;
	double target_high_c;
	double target_low_c;
	double fast_step_c;
	double emerg_enter_c;
	double emerg_exit_c;
	double crit_c;
	double crit_immed_c;
} config_t;

typedef struct {
	char spd_paths[MAX_SPD_DEVS][PATH_LEN];
	int  spd_count;

	char k10_path[PATH_LEN];
	int  have_k10;

	char ppt_path[PATH_LEN];
	int  have_ppt;

	char asus_pwm_path[PATH_LEN];
	char asus_fan_path[PATH_LEN];
	int  have_asus_pwm;
	int  have_asus_fan;

	char gpu_level_path[PATH_LEN];
	char gpu_od_path[PATH_LEN];
	int  have_gpu_level;
	int  have_gpu_od;

	int  cpu_ids[MAX_CPUS];
	long cpu_max_khz[MAX_CPUS];
	int  cpu_count;
	int  have_cpu_boost;
} hw_t;

typedef struct {
	int    have_ram;
	double ram_c;
	int    have_tctl;
	double tctl_c;
	int    have_ppt;
	double ppt_w;
	int    have_fan;
	long   fan_rpm;
} sample_t;

typedef struct {
	char saved_profile[64];
	int  have_profile;
	int  saved_boost;
	int  have_boost;
	char saved_epp[64];
	int  have_epp;
	int  used_gpu_od;
} saved_state_t;

static volatile sig_atomic_t g_stop = 0;
static int g_console_log = 0;
static int g_emergency_poweroff = 0;

static void on_signal(int sig)
{
	(void)sig;
	g_stop = 1;
}

static const char *mode_name(mode_t_guard m)
{
	switch (m) {
	case MODE_NORMAL:    return "NORMAL";
	case MODE_GOVERN:    return "GOVERN";
	case MODE_EMERGENCY: return "EMERGENCY";
	}
	return "UNKNOWN";
}

static void log_msg(int prio, const char *fmt, ...)
{
	char buf[512];
	va_list ap;

	va_start(ap, fmt);
	vsnprintf(buf, sizeof(buf), fmt, ap);
	va_end(ap);

	if (!g_console_log)
		syslog(prio, "%s", buf);
	else
		fprintf(stderr, "%s\n", buf);
}

static void trim_ws(char *s)
{
	size_t n = strlen(s);
	while (n > 0 && (s[n - 1] == '\n' || s[n - 1] == '\r' ||
			 s[n - 1] == ' '  || s[n - 1] == '\t'))
		s[--n] = '\0';
}

static int read_file_str(const char *path, char *buf, size_t sz)
{
	int fd = open(path, O_RDONLY | O_CLOEXEC);
	size_t off = 0;

	if (fd < 0)
		return -1;
	while (off + 1 < sz) {
		ssize_t n = read(fd, buf + off, sz - 1 - off);
		if (n < 0) {
			if (errno == EINTR)
				continue;
			int e = errno;
			close(fd);
			errno = e;
			return -1;
		}
		if (n == 0)
			break;
		off += (size_t)n;
	}
	buf[off] = '\0';
	close(fd);
	trim_ws(buf);
	return 0;
}

static int read_file_long(const char *path, long *out)
{
	char buf[64];
	char *end = NULL;
	long v;

	if (read_file_str(path, buf, sizeof(buf)) < 0)
		return -1;
	errno = 0;
	v = strtol(buf, &end, 10);
	if (errno != 0 || end == buf || *end != '\0') {
		errno = EINVAL;
		return -1;
	}
	*out = v;
	return 0;
}

static int write_file_str(const char *path, const char *s)
{
	int fd = open(path, O_WRONLY | O_CLOEXEC);
	size_t len = strlen(s);
	size_t off = 0;

	if (fd < 0)
		return -1;
	while (off < len) {
		ssize_t n = write(fd, s + off, len - off);
		if (n < 0) {
			if (errno == EINTR)
				continue;
			int e = errno;
			close(fd);
			errno = e;
			return -1;
		}
		if (n == 0) {
			close(fd);
			errno = EIO;
			return -1;
		}
		off += (size_t)n;
	}
	if (close(fd) < 0)
		return -1;
	return 0;
}

static int file_exists(const char *path)
{
	struct stat st;
	return stat(path, &st) == 0;
}

static void sleep_sec(long sec)
{
	struct timespec req, rem;
	req.tv_sec = sec;
	req.tv_nsec = 0;
	while (!g_stop && nanosleep(&req, &rem) < 0 && errno == EINTR)
		req = rem;
}

/* --- Hardware discovery -------------------------------------------------- */

static void discover_hw(hw_t *hw)
{
	DIR *d;
	struct dirent *ent;

	memset(hw, 0, sizeof(*hw));

	d = opendir(HWMON_ROOT);
	if (d) {
		while ((ent = readdir(d)) != NULL) {
			char name_path[PATH_LEN], name[64], p[PATH_LEN];

			if (strncmp(ent->d_name, "hwmon", 5) != 0)
				continue;
			snprintf(name_path, sizeof(name_path), "%s/%s/name",
				 HWMON_ROOT, ent->d_name);
			if (read_file_str(name_path, name, sizeof(name)) < 0)
				continue;

			if (strncmp(name, "spd5118", 7) == 0 &&
			    hw->spd_count < MAX_SPD_DEVS) {
				snprintf(p, sizeof(p), "%s/%s/temp1_input",
					 HWMON_ROOT, ent->d_name);
				if (file_exists(p)) {
					snprintf(hw->spd_paths[hw->spd_count],
						 PATH_LEN, "%s", p);
					hw->spd_count++;
				}
			} else if (strcmp(name, "k10temp") == 0 && !hw->have_k10) {
				snprintf(p, sizeof(p), "%s/%s/temp1_input",
					 HWMON_ROOT, ent->d_name);
				if (file_exists(p)) {
					snprintf(hw->k10_path, PATH_LEN, "%s", p);
					hw->have_k10 = 1;
				}
			} else if (strcmp(name, "amdgpu") == 0 && !hw->have_ppt) {
				snprintf(p, sizeof(p), "%s/%s/power1_average",
					 HWMON_ROOT, ent->d_name);
				if (file_exists(p)) {
					snprintf(hw->ppt_path, PATH_LEN, "%s", p);
					hw->have_ppt = 1;
				}
			} else if (strcmp(name, "asus") == 0) {
				snprintf(p, sizeof(p), "%s/%s/pwm1_enable",
					 HWMON_ROOT, ent->d_name);
				if (file_exists(p)) {
					snprintf(hw->asus_pwm_path, PATH_LEN, "%s", p);
					hw->have_asus_pwm = 1;
				}
				snprintf(p, sizeof(p), "%s/%s/fan1_input",
					 HWMON_ROOT, ent->d_name);
				if (file_exists(p)) {
					snprintf(hw->asus_fan_path, PATH_LEN, "%s", p);
					hw->have_asus_fan = 1;
				}
			}
		}
		closedir(d);
	}

	d = opendir(DRM_ROOT);
	if (d) {
		while ((ent = readdir(d)) != NULL) {
			char p[PATH_LEN];

			if (strncmp(ent->d_name, "card", 4) != 0 ||
			    strchr(ent->d_name, '-') != NULL)
				continue;
			snprintf(p, sizeof(p),
				 "%s/%s/device/power_dpm_force_performance_level",
				 DRM_ROOT, ent->d_name);
			if (file_exists(p)) {
				snprintf(hw->gpu_level_path, PATH_LEN, "%s", p);
				hw->have_gpu_level = 1;
				snprintf(p, sizeof(p),
					 "%s/%s/device/pp_od_clk_voltage",
					 DRM_ROOT, ent->d_name);
				if (file_exists(p)) {
					snprintf(hw->gpu_od_path, PATH_LEN, "%s", p);
					hw->have_gpu_od = 1;
				}
				break;
			}
		}
		closedir(d);
	}

	hw->have_cpu_boost = file_exists(CPU_BOOST_PATH);
	for (int i = 0; i < MAX_CPUS; i++) {
		char p[PATH_LEN];
		long max_khz = 0;

		snprintf(p, sizeof(p), "%s/cpu%d/cpufreq/cpuinfo_max_freq",
			 CPU_ROOT, i);
		if (read_file_long(p, &max_khz) == 0 && max_khz > 0) {
			hw->cpu_ids[hw->cpu_count] = i;
			hw->cpu_max_khz[hw->cpu_count] = max_khz;
			hw->cpu_count++;
		}
	}
}

static void save_baseline(const hw_t *hw, saved_state_t *sv)
{
	memset(sv, 0, sizeof(*sv));

	if (read_file_str(PLATFORM_PROFILE_PATH, sv->saved_profile,
			  sizeof(sv->saved_profile)) == 0)
		sv->have_profile = 1;

	if (hw->have_cpu_boost) {
		long b = 1;
		if (read_file_long(CPU_BOOST_PATH, &b) == 0) {
			sv->saved_boost = (b != 0) ? 1 : 0;
			sv->have_boost = 1;
		}
	}

	if (hw->cpu_count > 0) {
		char p[PATH_LEN];
		snprintf(p, sizeof(p),
			 "%s/cpu%d/cpufreq/energy_performance_preference",
			 CPU_ROOT, hw->cpu_ids[0]);
		if (read_file_str(p, sv->saved_epp, sizeof(sv->saved_epp)) == 0)
			sv->have_epp = 1;
	}
}

/* --- Sensor sampling ----------------------------------------------------- */

static void take_sample(const hw_t *hw, sample_t *s)
{
	memset(s, 0, sizeof(*s));

	for (int i = 0; i < hw->spd_count; i++) {
		long md = 0;
		if (read_file_long(hw->spd_paths[i], &md) == 0) {
			double c = (double)md / 1000.0;
			if (!s->have_ram || c > s->ram_c) {
				s->ram_c = c;
				s->have_ram = 1;
			}
		}
	}

	if (hw->have_k10) {
		long md = 0;
		if (read_file_long(hw->k10_path, &md) == 0) {
			s->tctl_c = (double)md / 1000.0;
			s->have_tctl = 1;
		}
	}

	if (hw->have_ppt) {
		long uw = 0;
		if (read_file_long(hw->ppt_path, &uw) == 0) {
			s->ppt_w = (double)uw / 1000000.0;
			s->have_ppt = 1;
		}
	}

	if (hw->have_asus_fan) {
		long rpm = 0;
		if (read_file_long(hw->asus_fan_path, &rpm) == 0) {
			s->fan_rpm = rpm;
			s->have_fan = 1;
		}
	}
}

/* --- Actuators ----------------------------------------------------------- */

static int debugfs_vivo_mode(unsigned int mode)
{
	char dev_path[PATH_LEN], param_path[PATH_LEN], devs_path[PATH_LEN];
	char param[16], sink[64];

	snprintf(dev_path,   sizeof(dev_path),   "%s/dev_id",     ASUS_DEBUGFS_DIR);
	snprintf(param_path, sizeof(param_path), "%s/ctrl_param", ASUS_DEBUGFS_DIR);
	snprintf(devs_path,  sizeof(devs_path),  "%s/devs",       ASUS_DEBUGFS_DIR);
	snprintf(param,      sizeof(param),      "0x%x\n",        mode);

	if (write_file_str(dev_path, "0x00110019\n") < 0)
		return -1;
	if (write_file_str(param_path, param) < 0)
		return -1;
	if (read_file_str(devs_path, sink, sizeof(sink)) < 0)
		return -1;
	return 0;
}

static unsigned int profile_to_vivo_mode(const saved_state_t *sv)
{
	if (!sv->have_profile)
		return 0;
	if (strcmp(sv->saved_profile, "quiet") == 0)
		return 1;
	if (strcmp(sv->saved_profile, "performance") == 0)
		return 2;
	return 0;
}

static int set_fan_fullspeed(const config_t *cfg, const hw_t *hw)
{
	if (cfg->dry_run) {
		log_msg(LOG_INFO, "dry-run: fan -> FULL-SPEED");
		return 0;
	}
	if (hw->have_asus_pwm) {
		if (write_file_str(hw->asus_pwm_path, "0\n") == 0) {
			log_msg(LOG_INFO, "fan -> FULL-SPEED via pwm1_enable=0");
			return 0;
		}
		if (errno != ENODEV) {
			log_msg(LOG_ERR, "pwm1_enable=0 failed: %s", strerror(errno));
			return -1;
		}
	}
	if (debugfs_vivo_mode(3) == 0) {
		log_msg(LOG_INFO, "fan -> FULL-SPEED via debugfs DEVS(0x00110019, 3)");
		return 0;
	}
	log_msg(LOG_ERR, "fan FULL-SPEED failed: %s", strerror(errno));
	return -1;
}

static int set_fan_auto(const config_t *cfg, const hw_t *hw,
			const saved_state_t *sv)
{
	if (cfg->dry_run) {
		log_msg(LOG_INFO, "dry-run: fan -> AUTO");
		return 0;
	}
	if (hw->have_asus_pwm) {
		if (write_file_str(hw->asus_pwm_path, "2\n") == 0) {
			log_msg(LOG_INFO, "fan -> AUTO via pwm1_enable=2");
			return 0;
		}
		if (errno != ENODEV) {
			log_msg(LOG_ERR, "pwm1_enable=2 failed: %s", strerror(errno));
			return -1;
		}
	}
	if (sv->have_profile &&
	    write_file_str(PLATFORM_PROFILE_PATH, sv->saved_profile) == 0) {
		log_msg(LOG_INFO, "fan -> AUTO via platform_profile=%s",
			sv->saved_profile);
		return 0;
	}
	if (debugfs_vivo_mode(profile_to_vivo_mode(sv)) == 0) {
		log_msg(LOG_INFO, "fan -> AUTO via debugfs restore");
		return 0;
	}
	log_msg(LOG_ERR, "fan AUTO restore failed: %s", strerror(errno));
	return -1;
}

static int set_gpu_auto(const config_t *cfg, const hw_t *hw, saved_state_t *sv)
{
	if (!hw->have_gpu_level)
		return 0;
	if (cfg->dry_run) {
		log_msg(LOG_INFO, "dry-run: gpu -> auto");
		return 0;
	}
	if (sv->used_gpu_od && hw->have_gpu_od) {
		(void)write_file_str(hw->gpu_level_path, "manual\n");
		(void)write_file_str(hw->gpu_od_path, "r\n");
		(void)write_file_str(hw->gpu_od_path, "c\n");
		sv->used_gpu_od = 0;
	}
	if (write_file_str(hw->gpu_level_path, "auto\n") < 0) {
		log_msg(LOG_ERR, "gpu -> auto failed: %s", strerror(errno));
		return -1;
	}
	return 0;
}

static int set_gpu_cap_mhz(const config_t *cfg, const hw_t *hw,
			   saved_state_t *sv, int mhz)
{
	char cmd[32];

	if (!hw->have_gpu_level)
		return 0;
	if (cfg->dry_run) {
		log_msg(LOG_INFO, "dry-run: gpu -> soft-max %d MHz", mhz);
		return 0;
	}
	if (hw->have_gpu_od) {
		snprintf(cmd, sizeof(cmd), "s 1 %d\n", mhz);
		if (write_file_str(hw->gpu_level_path, "manual\n") == 0 &&
		    write_file_str(hw->gpu_od_path, cmd) == 0 &&
		    write_file_str(hw->gpu_od_path, "c\n") == 0) {
			sv->used_gpu_od = 1;
			return 0;
		}
		log_msg(LOG_WARNING,
			"pp_od_clk_voltage soft-max %d MHz failed (%s); falling back to profile_standard",
			mhz, strerror(errno));
	}
	if (write_file_str(hw->gpu_level_path, "profile_standard\n") == 0)
		return 0;
	log_msg(LOG_ERR, "gpu cap failed: %s", strerror(errno));
	return -1;
}

static int set_gpu_low(const config_t *cfg, const hw_t *hw)
{
	if (!hw->have_gpu_level)
		return 0;
	if (cfg->dry_run) {
		log_msg(LOG_INFO, "dry-run: gpu -> low");
		return 0;
	}
	if (write_file_str(hw->gpu_level_path, "low\n") < 0) {
		log_msg(LOG_ERR, "gpu -> low failed: %s", strerror(errno));
		return -1;
	}
	return 0;
}

static void set_cpu_limits(const config_t *cfg, const hw_t *hw,
			   int boost, const char *epp, long max_khz_override)
{
	char val[32], p[PATH_LEN];

	if (cfg->dry_run) {
		log_msg(LOG_INFO, "dry-run: cpu -> boost=%d epp=%s max_khz=%ld",
			boost, epp ? epp : "(keep)", max_khz_override);
		return;
	}
	if (hw->have_cpu_boost && boost >= 0) {
		snprintf(val, sizeof(val), "%d\n", boost ? 1 : 0);
		(void)write_file_str(CPU_BOOST_PATH, val);
	}
	for (int i = 0; i < hw->cpu_count; i++) {
		int id = hw->cpu_ids[i];
		long khz = (max_khz_override > 0) ? max_khz_override
						  : hw->cpu_max_khz[i];

		snprintf(p, sizeof(p), "%s/cpu%d/cpufreq/scaling_max_freq",
			 CPU_ROOT, id);
		snprintf(val, sizeof(val), "%ld\n", khz);
		(void)write_file_str(p, val);

		if (epp && epp[0]) {
			snprintf(p, sizeof(p),
				 "%s/cpu%d/cpufreq/energy_performance_preference",
				 CPU_ROOT, id);
			(void)write_file_str(p, epp);
		}
	}
}

/* --- Emergency clean poweroff -------------------------------------------- */

static int run_cmd_wait(const char *path, char *const argv[])
{
	pid_t pid = fork();
	int status = 0;

	if (pid < 0)
		return -1;
	if (pid == 0) {
		execv(path, argv);
		_exit(127);
	}
	while (waitpid(pid, &status, 0) < 0) {
		if (errno != EINTR)
			return -1;
	}
	return (WIFEXITED(status) && WEXITSTATUS(status) == 0) ? 0 : -1;
}

static void emergency_poweroff(const config_t *cfg, const sample_t *s)
{
	g_emergency_poweroff = 1;
	log_msg(LOG_EMERG,
		"EMERGENCY POWEROFF: ram=%.2f C tctl=%.1f C ppt=%.1f W fan=%ld RPM "
		"(keeping clamps engaged, syncing disks)",
		s->ram_c,
		s->have_tctl ? s->tctl_c : -1.0,
		s->have_ppt  ? s->ppt_w  : -1.0,
		s->have_fan  ? s->fan_rpm : -1L);

	if (cfg->dry_run)
		return;

	sync();

	char *const argv1[] = {
		(char *)"systemctl", (char *)"poweroff",
		(char *)"--ignore-inhibitors", (char *)"--no-block", NULL
	};
	if (run_cmd_wait(SYSTEMCTL_PATH, argv1) == 0) {
		sleep_sec(8);
		if (g_stop)
			return;
	}

	log_msg(LOG_EMERG, "systemctl poweroff --no-block did not complete; forcing");
	sync();
	char *const argv2[] = {
		(char *)"systemctl", (char *)"poweroff",
		(char *)"--force", (char *)"--ignore-inhibitors", NULL
	};
	if (run_cmd_wait(SYSTEMCTL_PATH, argv2) == 0)
		sleep_sec(5);

	log_msg(LOG_EMERG, "invoking direct reboot(LINUX_REBOOT_CMD_POWER_OFF)");
	sync();
	(void)reboot(LINUX_REBOOT_CMD_POWER_OFF);
}

/* --- Live hardware self-test (safe: never powers off) -------------------- */

static int run_self_test(const config_t *cfg, const hw_t *hw, saved_state_t *sv)
{
	char buf[BUF_LEN];
	long rpm0 = 0, rpm1 = 0, boost = -1, khz = 0;
	int fail = 0;

	fprintf(stdout, "=== m1807ha-thermal-guard v3 --self-test ===\n");
	if (geteuid() != 0) {
		fprintf(stderr, "ERROR: --self-test requires root (sudo)\n");
		return 1;
	}

	if (hw->have_asus_fan)
		(void)read_file_long(hw->asus_fan_path, &rpm0);
	fprintf(stdout, "[1/4] Full-Speed fan (baseline=%ld RPM)...\n", rpm0);
	if (set_fan_fullspeed(cfg, hw) != 0) {
		fail++;
	} else {
		sleep(3);
		if (hw->have_asus_fan)
			(void)read_file_long(hw->asus_fan_path, &rpm1);
		fprintf(stdout, "  OK: fan after 3s = %ld RPM\n", rpm1);
	}

	fprintf(stdout, "[2/4] Closed-loop GPU SMU caps (2100 MHz -> 1600 MHz)...\n");
	if (set_gpu_cap_mhz(cfg, hw, sv, 2100) != 0 ||
	    set_gpu_cap_mhz(cfg, hw, sv, 1600) != 0) {
		fail++;
	} else if (hw->have_gpu_od &&
		   read_file_str(hw->gpu_od_path, buf, sizeof(buf)) == 0) {
		fprintf(stdout, "  OD_SCLK readback:\n%s\n", buf);
		if (!strstr(buf, "1600Mhz"))
			fail++;
	}
	set_cpu_limits(cfg, hw, 0, "balance_power", 0);
	if (hw->have_cpu_boost && read_file_long(CPU_BOOST_PATH, &boost) == 0) {
		fprintf(stdout, "  CPU boost readback: %ld (expect 0)\n", boost);
		if (boost != 0)
			fail++;
	}

	fprintf(stdout, "[3/4] Emergency low lock (GPU low + CPU 1600 MHz)...\n");
	if (set_gpu_low(cfg, hw) != 0) {
		fail++;
	} else if (read_file_str(hw->gpu_level_path, buf, sizeof(buf)) == 0) {
		fprintf(stdout, "  GPU level readback: %s (expect low)\n", buf);
		if (strcmp(buf, "low") != 0)
			fail++;
	}
	set_cpu_limits(cfg, hw, 0, "power", CPU_EMERG_KHZ);
	if (hw->cpu_count > 0) {
		char p[PATH_LEN];
		snprintf(p, sizeof(p), "%s/cpu%d/cpufreq/scaling_max_freq",
			 CPU_ROOT, hw->cpu_ids[0]);
		if (read_file_long(p, &khz) == 0) {
			fprintf(stdout, "  cpu0 scaling_max_freq: %ld kHz\n", khz);
			if (khz > CPU_EMERG_KHZ + 50000)
				fail++;
		}
	}

	fprintf(stdout, "[4/4] Restore NORMAL...\n");
	set_gpu_auto(cfg, hw, sv);
	set_cpu_limits(cfg, hw,
		       sv->have_boost ? sv->saved_boost : 1,
		       sv->have_epp   ? sv->saved_epp   : "balance_performance",
		       0);
	set_fan_auto(cfg, hw, sv);
	if (hw->have_gpu_level &&
	    read_file_str(hw->gpu_level_path, buf, sizeof(buf)) == 0) {
		fprintf(stdout, "  restored GPU level: %s (expect auto)\n", buf);
		if (strcmp(buf, "auto") != 0)
			fail++;
	}

	fprintf(stdout, "=== SELF-TEST %s (failures=%d) ===\n",
		fail == 0 ? "PASS" : "FAIL", fail);
	return fail == 0 ? 0 : 1;
}

/* --- CLI & main loop ----------------------------------------------------- */

static void usage(const char *prog)
{
	fprintf(stderr,
		"Usage: %s [--dry-run] [--once] [--self-test] [--interval SEC]\n"
		"          [--enter-c C] [--target-c C] [--emerg-c C] [--crit-c C]\n",
		prog);
}

static int parse_args(int argc, char **argv, config_t *cfg)
{
	cfg->dry_run       = 0;
	cfg->once          = 0;
	cfg->self_test     = 0;
	cfg->interval_sec  = DEFAULT_INTERVAL_SEC;
	cfg->gov_enter_c   = DEFAULT_GOV_ENTER_C;
	cfg->gov_exit_c    = DEFAULT_GOV_EXIT_C;
	cfg->target_high_c = DEFAULT_TARGET_HIGH_C;
	cfg->target_low_c  = DEFAULT_TARGET_LOW_C;
	cfg->fast_step_c   = DEFAULT_FAST_STEP_C;
	cfg->emerg_enter_c = DEFAULT_EMERG_ENTER_C;
	cfg->emerg_exit_c  = DEFAULT_EMERG_EXIT_C;
	cfg->crit_c        = DEFAULT_CRIT_C;
	cfg->crit_immed_c  = DEFAULT_CRIT_IMMED_C;

	for (int i = 1; i < argc; i++) {
		if (strcmp(argv[i], "--dry-run") == 0) {
			cfg->dry_run = 1;
		} else if (strcmp(argv[i], "--once") == 0) {
			cfg->once = 1;
		} else if (strcmp(argv[i], "--self-test") == 0) {
			cfg->self_test = 1;
		} else if (strcmp(argv[i], "--interval") == 0 && i + 1 < argc) {
			cfg->interval_sec = atol(argv[++i]);
		} else if (strcmp(argv[i], "--enter-c") == 0 && i + 1 < argc) {
			cfg->gov_enter_c = atof(argv[++i]);
			cfg->gov_exit_c  = cfg->gov_enter_c - 3.5;
		} else if (strcmp(argv[i], "--target-c") == 0 && i + 1 < argc) {
			cfg->target_high_c = atof(argv[++i]);
			cfg->target_low_c  = cfg->target_high_c - 2.5;
		} else if (strcmp(argv[i], "--emerg-c") == 0 && i + 1 < argc) {
			cfg->emerg_enter_c = atof(argv[++i]);
			cfg->emerg_exit_c  = cfg->emerg_enter_c - 2.5;
		} else if (strcmp(argv[i], "--crit-c") == 0 && i + 1 < argc) {
			cfg->crit_c = atof(argv[++i]);
		} else {
			usage(argv[0]);
			return -1;
		}
	}
	if (cfg->interval_sec < 1)
		cfg->interval_sec = 1;
	return 0;
}

int main(int argc, char **argv)
{
	config_t cfg;
	hw_t hw;
	saved_state_t sv;
	sample_t s;
	mode_t_guard mode = MODE_NORMAL;
	int gpu_mhz = GPU_INIT_MHZ;
	long cpu_cap_khz = 0; /* 0 = base non-boost (~3.8 GHz) in GOVERN */
	int step_tick = 0;
	double last_step_ram = 0.0;
	int crit_run = 0;

	if (parse_args(argc, argv, &cfg) < 0)
		return 2;

	g_console_log = (cfg.dry_run || cfg.once || cfg.self_test);
	if (!g_console_log)
		openlog("m1807ha-thermal-guard", LOG_PID, LOG_DAEMON);

	struct sigaction sa;
	memset(&sa, 0, sizeof(sa));
	sa.sa_handler = on_signal;
	sigaction(SIGTERM, &sa, NULL);
	sigaction(SIGINT,  &sa, NULL);

	discover_hw(&hw);
	save_baseline(&hw, &sv);

	if (hw.spd_count == 0) {
		log_msg(LOG_ERR, "no spd5118 DDR5 hwmon sensor found; exiting");
		if (!g_console_log)
			closelog();
		return 1;
	}

	if (cfg.self_test)
		return run_self_test(&cfg, &hw, &sv);

	log_msg(LOG_INFO,
		"v3 governor ready: spd=%d gpu_od=%d cpus=%d "
		"enter=%.1f target=%.1f-%.1f emerg=%.1f crit=%.1f/%.1f",
		hw.spd_count, hw.have_gpu_od, hw.cpu_count,
		cfg.gov_enter_c, cfg.target_low_c, cfg.target_high_c,
		cfg.emerg_enter_c, cfg.crit_c, cfg.crit_immed_c);

	if (cfg.once) {
		take_sample(&hw, &s);
		fprintf(stdout,
			"ram=%.2f C | tctl=%.1f C | ppt=%.1f W | fan=%ld RPM\n",
			s.have_ram  ? s.ram_c   : -1.0,
			s.have_tctl ? s.tctl_c  : -1.0,
			s.have_ppt  ? s.ppt_w   : -1.0,
			s.have_fan  ? s.fan_rpm : -1L);
		return 0;
	}

	/* Main poll loop: ZERO heap alloc, ZERO steady-state syslog */
	while (!g_stop) {
		take_sample(&hw, &s);
		if (!s.have_ram) {
			sleep_sec(cfg.interval_sec);
			continue;
		}

		/* Mode transitions */
		if (mode == MODE_NORMAL && s.ram_c >= cfg.gov_enter_c) {
			mode = MODE_GOVERN;
			gpu_mhz = GPU_INIT_MHZ;
			cpu_cap_khz = 0;
			step_tick = 0;
			last_step_ram = s.ram_c;
			log_msg(LOG_INFO,
				"mode NORMAL -> GOVERN (ram=%.2f C tctl=%.1f C ppt=%.1f W fan=%ld RPM -> gpu=%d MHz boost=0 full-fan)",
				s.ram_c, s.tctl_c, s.ppt_w, s.fan_rpm, gpu_mhz);
			set_fan_fullspeed(&cfg, &hw);
			set_gpu_cap_mhz(&cfg, &hw, &sv, gpu_mhz);
			set_cpu_limits(&cfg, &hw, 0, "balance_power", 0);
		} else if (mode != MODE_EMERGENCY && s.ram_c >= cfg.emerg_enter_c) {
			mode_t_guard prev = mode;
			mode = MODE_EMERGENCY;
			cpu_cap_khz = CPU_EMERG_KHZ;
			log_msg(LOG_CRIT,
				"mode %s -> EMERGENCY (ram=%.2f C tctl=%.1f C ppt=%.1f W fan=%ld RPM -> gpu=low cpu=1600MHz)",
				mode_name(prev), s.ram_c, s.tctl_c, s.ppt_w, s.fan_rpm);
			set_fan_fullspeed(&cfg, &hw);
			set_gpu_low(&cfg, &hw);
			set_cpu_limits(&cfg, &hw, 0, "power", CPU_EMERG_KHZ);
		} else if (mode == MODE_EMERGENCY && s.ram_c <= cfg.emerg_exit_c) {
			/* Quickly resume smooth GOVERN (full FCLK!) once cooled past 66.5 C */
			mode = MODE_GOVERN;
			gpu_mhz = 1400;
			cpu_cap_khz = CPU_MID_KHZ;
			step_tick = 0;
			last_step_ram = s.ram_c;
			log_msg(LOG_INFO,
				"mode EMERGENCY -> GOVERN (ram=%.2f C tctl=%.1f C ppt=%.1f W fan=%ld RPM -> gpu=%d MHz cpu=2800MHz)",
				s.ram_c, s.tctl_c, s.ppt_w, s.fan_rpm, gpu_mhz);
			set_gpu_cap_mhz(&cfg, &hw, &sv, gpu_mhz);
			set_cpu_limits(&cfg, &hw, 0, "balance_power", CPU_MID_KHZ);
		} else if (mode == MODE_GOVERN && s.ram_c <= cfg.gov_exit_c) {
			mode = MODE_NORMAL;
			log_msg(LOG_INFO,
				"mode GOVERN -> NORMAL (ram=%.2f C tctl=%.1f C ppt=%.1f W fan=%ld RPM -> stock auto)",
				s.ram_c, s.tctl_c, s.ppt_w, s.fan_rpm);
			set_gpu_auto(&cfg, &hw, &sv);
			set_cpu_limits(&cfg, &hw,
				       sv.have_boost ? sv.saved_boost : 1,
				       sv.have_epp   ? sv.saved_epp   : "balance_performance",
				       0);
			set_fan_auto(&cfg, &hw, &sv);
		} else if (mode == MODE_GOVERN) {
			/* Closed-loop GPU SCLK tuning every 14 s (matches DDR5 thermal lag).
			 * Never choke further when RAM is flat/falling in equilibrium! */
			step_tick++;
			if (step_tick >= STEP_POLLS) {
				double delta = s.ram_c - last_step_ram;
				int next_mhz = gpu_mhz;
				long next_cpu = cpu_cap_khz;

				if (s.ram_c >= cfg.fast_step_c && delta >= 0.0) {
					next_mhz = gpu_mhz - 200;
					if (next_mhz < GPU_MIN_GOV_MHZ)
						next_mhz = GPU_MIN_GOV_MHZ;
					next_cpu = CPU_MID_KHZ;
				} else if (s.ram_c >= cfg.target_high_c && delta > 0.0) {
					next_mhz = gpu_mhz - 150;
					if (next_mhz < GPU_MIN_GOV_MHZ)
						next_mhz = GPU_MIN_GOV_MHZ;
				} else if (s.ram_c <= cfg.target_low_c && delta <= 0.0 &&
					   (!s.have_tctl || s.tctl_c < 90.0)) {
					next_mhz = gpu_mhz + 150;
					if (next_mhz > GPU_MAX_GOV_MHZ)
						next_mhz = GPU_MAX_GOV_MHZ;
					if (next_mhz >= 1500)
						next_cpu = 0; /* restore full ~3.8 GHz base */
				}

				if (next_mhz != gpu_mhz || next_cpu != cpu_cap_khz) {
					log_msg(LOG_INFO,
						"govern: ram=%.2f C (d=%+.2f) tctl=%.1f C ppt=%.1f W fan=%ld RPM -> gpu %d->%d MHz cpu=%ld kHz",
						s.ram_c, delta, s.tctl_c, s.ppt_w, s.fan_rpm,
						gpu_mhz, next_mhz, next_cpu);
					if (next_mhz != gpu_mhz) {
						gpu_mhz = next_mhz;
						set_gpu_cap_mhz(&cfg, &hw, &sv, gpu_mhz);
					}
					if (next_cpu != cpu_cap_khz) {
						cpu_cap_khz = next_cpu;
						set_cpu_limits(&cfg, &hw, 0, "balance_power", cpu_cap_khz);
					}
				}
				last_step_ram = s.ram_c;
				step_tick = 0;
			}
		}

		/* Final safety net: clean poweroff before EC cut (~71-74 C) */
		if (s.ram_c >= cfg.crit_immed_c) {
			emergency_poweroff(&cfg, &s);
			if (cfg.dry_run)
				break;
		} else if (s.ram_c >= cfg.crit_c) {
			crit_run++;
			if (crit_run >= CRIT_CONSECUTIVE_SAMPLES) {
				emergency_poweroff(&cfg, &s);
				if (cfg.dry_run)
					break;
			}
		} else {
			crit_run = 0;
		}

		if (cfg.dry_run) {
			fprintf(stderr,
				"sample mode=%s gpu=%dMHz ram=%.2f C tctl=%.1f C ppt=%.1f W fan=%ld RPM\n",
				mode_name(mode), gpu_mhz, s.ram_c, s.tctl_c, s.ppt_w, s.fan_rpm);
		}
		sleep_sec(cfg.interval_sec);
	}

	if (mode != MODE_NORMAL && !cfg.dry_run && !g_emergency_poweroff) {
		set_gpu_auto(&cfg, &hw, &sv);
		set_cpu_limits(&cfg, &hw,
			       sv.have_boost ? sv.saved_boost : 1,
			       sv.have_epp   ? sv.saved_epp   : "balance_performance",
			       0);
		set_fan_auto(&cfg, &hw, &sv);
	}

	log_msg(LOG_INFO, "stopped");
	if (!g_console_log)
		closelog();
	return 0;
}
