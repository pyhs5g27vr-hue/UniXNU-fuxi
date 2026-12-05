// SPDX-License-Identifier: MIT
// Explicit temporary bring-up policy for an unavailable watchdog backend and
// heavy first-boot daemons (watchdogd, fairplayd.A2, adid, etc.).
// Runs after writable scratch Data mounts, before the unchanged launchd exec.
#include <sys/param.h>
#include <sys/systm.h>
#include <sys/proc.h>
#include <sys/sysproto.h>
#include <sys/fcntl.h>
#include <sys/stat.h>
#include <pexpert/pexpert.h>

static const char policy_head[] =
 "<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n"
 "<!DOCTYPE plist PUBLIC \"-//Apple//DTD PLIST 1.0//EN\" \"http://www.apple.com/DTDs/PropertyList-1.0.dtd\">\n"
 "<plist version=\"1.0\"><dict>";
static const char policy_watchdogd[] = "<key>com.apple.watchdogd</key><true/>";
static const char policy_tail[] = "</dict></plist>\n";
static const char lite_jobs[] =
 "com.apple.identityservicesd,com.apple.locationd,com.apple.CommCenter,"
 "com.apple.photoanalysisd,com.apple.mediaanalysisd,com.apple.mediastream.mstreamd,com.apple.icloud.searchpartyd,"
 "com.apple.findmy.findmybeaconingd,com.apple.familycircled,com.apple.financed,com.apple.softwareupdateservicesd,"
 "com.apple.ndoagent,com.apple.biomesyncd,com.apple.email.maild,com.apple.amsengagementd,com.apple.adid,com.apple.eyereliefd,"
 "com.apple.fairplayd.A2,com.apple.passd,com.apple.mobile.obliteration,com.apple.coreduetd,"
 "com.apple.PerfPowerServices,com.apple.PerfPowerServicesExtended,com.apple.perfpowermetricd,com.apple.siriinferenced,"
 "com.apple.siriknowledged,com.apple.siriactionsd,com.apple.duetexpertd,com.apple.modelcatalogd,"
 "com.apple.coresymbolicationd,com.apple.cameracaptured,com.apple.fairplayd.H2,com.apple.aonsensed,"
 "com.apple.fskitd,com.apple.fskit.fskitd,com.apple.FSKit.fskitd,com.apple.pfd,com.apple.nearbyd,com.apple.mobile.backupd,com.apple.seputil";

static char policy[4096], jobs[200], enable_jobs[200];
volatile int sheng_watchdog_policy_status = -1;
static volatile int fuxi_hwdt_launchd;
static void fuxi_hwdt_start(void);

static int sheng_boot_setup_reset(proc_t p, uint64_t scratch) {
 static const char *const files[] = {
  "/private/var/mobile/Library/Preferences/com.apple.purplebuddy.plist",
  "/private/var/mobile/Library/Preferences/com.apple.purplebuddy.notbackedup.plist"};
 for (unsigned i = 0; i < sizeof(files) / sizeof(files[0]); ++i) {
  int32_t result = 0;
  int error = copyout(files[i], scratch, strlen(files[i]) + 1);
  if (error) return error;
  struct unlink_args rm = {.path = scratch};
  error = unlink(p, &rm, &result);
  if (error && error != ENOENT) return error;
 }
 return 0;
}

static int append_job_state(const char **cursor, int disabled) {
 const char *c = *cursor, *e = c;
 while (*e && *e != ',') ++e;
 if (e > c) {
  if (strlcat(policy, "<key>", sizeof(policy)) >= sizeof(policy)) return EINVAL;
  size_t at = strlen(policy);
  if (at + (size_t)(e - c) + 1 >= sizeof(policy)) return EINVAL;
  memcpy(policy + at, c, (size_t)(e - c));
  policy[at + (size_t)(e - c)] = 0;
  if (strlcat(policy, disabled ? "</key><true/>" : "</key><false/>", sizeof(policy)) >= sizeof(policy)) return EINVAL;
 }
 *cursor = *e ? e + 1 : e;
 return 0;
}

static int append_job(const char **cursor) { return append_job_state(cursor, 1); }

static const char fuxi_dictation_off_body[] =
 "<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n"
 "<!DOCTYPE plist PUBLIC \"-//Apple//DTD PLIST 1.0//EN\" \"http://www.apple.com/DTDs/PropertyList-1.0.dtd\">\n"
 "<plist version=\"1.0\"><dict>"
 "<key>Dictation Enabled</key><false/>"
 "<key>Assistant Enabled</key><false/>"
 "<key>Siri Data Sharing Opt-In Status</key><integer>2</integer>"
 "</dict></plist>\n";

static const char fuxi_dictation_langs_body[] =
 "<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n"
 "<!DOCTYPE plist PUBLIC \"-//Apple//DTD PLIST 1.0//EN\" \"http://www.apple.com/DTDs/PropertyList-1.0.dtd\">\n"
 "<plist version=\"1.0\"><dict><key>DictationLanguagesEnabled</key><dict>"
 "<key>ar-AE</key><false/><key>ar_AE</key><false/><key>ar-SA</key><false/><key>ar_SA</key><false/>"
 "<key>ca-ES</key><false/><key>ca_ES</key><false/><key>cs-CZ</key><false/><key>cs_CZ</key><false/>"
 "<key>da-DK</key><false/><key>da_DK</key><false/><key>de-AT</key><false/><key>de_AT</key><false/>"
 "<key>de-CH</key><false/><key>de_CH</key><false/><key>de-DE</key><false/><key>de_DE</key><false/>"
 "<key>el-GR</key><false/><key>el_GR</key><false/><key>en-AE</key><false/><key>en_AE</key><false/>"
 "<key>en-AU</key><false/><key>en_AU</key><false/><key>en-CA</key><false/><key>en_CA</key><false/>"
 "<key>en-CN</key><false/><key>en_CN</key><false/><key>en-GB</key><false/><key>en_GB</key><false/>"
 "<key>en-ID</key><false/><key>en_ID</key><false/><key>en-IE</key><false/><key>en_IE</key><false/>"
 "<key>en-IN</key><false/><key>en_IN</key><false/><key>en-NZ</key><false/><key>en_NZ</key><false/>"
 "<key>en-PH</key><false/><key>en_PH</key><false/><key>en-SA</key><false/><key>en_SA</key><false/>"
 "<key>en-SG</key><false/><key>en_SG</key><false/><key>en-US</key><false/><key>en_US</key><false/>"
 "<key>en-ZA</key><false/><key>en_ZA</key><false/><key>es-CL</key><false/><key>es_CL</key><false/>"
 "<key>es-CO</key><false/><key>es_CO</key><false/><key>es-ES</key><false/><key>es_ES</key><false/>"
 "<key>es-MX</key><false/><key>es_MX</key><false/><key>es-US</key><false/><key>es_US</key><false/>"
 "<key>fi-FI</key><false/><key>fi_FI</key><false/><key>fr-BE</key><false/><key>fr_BE</key><false/>"
 "<key>fr-CA</key><false/><key>fr_CA</key><false/><key>fr-CH</key><false/><key>fr_CH</key><false/>"
 "<key>fr-FR</key><false/><key>fr_FR</key><false/><key>he-IL</key><false/><key>he_IL</key><false/>"
 "<key>hi-IN</key><false/><key>hi_IN</key><false/><key>hr-HR</key><false/><key>hr_HR</key><false/>"
 "<key>hu-HU</key><false/><key>hu_HU</key><false/><key>id-ID</key><false/><key>id_ID</key><false/>"
 "<key>it-CH</key><false/><key>it_CH</key><false/><key>it-IT</key><false/><key>it_IT</key><false/>"
 "<key>ja-JP</key><false/><key>ja_JP</key><false/><key>ko-KR</key><false/><key>ko_KR</key><false/>"
 "<key>ms-MY</key><false/><key>ms_MY</key><false/><key>nb-NO</key><false/><key>nb_NO</key><false/>"
 "<key>nl-BE</key><false/><key>nl_BE</key><false/><key>nl-NL</key><false/><key>nl_NL</key><false/>"
 "<key>pl-PL</key><false/><key>pl_PL</key><false/><key>pt-BR</key><false/><key>pt_BR</key><false/>"
 "<key>pt-PT</key><false/><key>pt_PT</key><false/><key>ro-RO</key><false/><key>ro_RO</key><false/>"
 "<key>ru-RU</key><false/><key>ru_RU</key><false/><key>sk-SK</key><false/><key>sk_SK</key><false/>"
 "<key>sv-SE</key><false/><key>sv_SE</key><false/><key>th-TH</key><false/><key>th_TH</key><false/>"
 "<key>tr-TR</key><false/><key>tr_TR</key><false/><key>uk-UA</key><false/><key>uk_UA</key><false/>"
 "<key>vi-VN</key><false/><key>vi_VN</key><false/><key>wuu-CN</key><false/><key>wuu_CN</key><false/>"
 "<key>yue-CN</key><false/><key>yue_CN</key><false/><key>zh-CN</key><false/><key>zh_CN</key><false/>"
 "<key>zh-HK</key><false/><key>zh_HK</key><false/><key>zh-TW</key><false/><key>zh_TW</key><false/>"
 "<key>en</key><false/><key>zh</key><false/><key>zh-Hans</key><false/><key>zh_Hans</key><false/>"
 "<key>zh-Hant</key><false/><key>zh_Hant</key><false/><key>zh-Hans-CN</key><false/><key>zh-Hans_CN</key><false/>"
 "<key>zh_Hans_CN</key><false/><key>zh_Hans-CN</key><false/><key>zh-Hant-TW</key><false/><key>zh-Hant_TW</key><false/>"
 "<key>zh-Hant-HK</key><false/><key>zh-Hant_HK</key><false/><key>yue-Hant-CN</key><false/><key>yue-Hant_CN</key><false/>"
 "<key>yue_Hant_CN</key><false/><key>ja</key><false/><key>ko</key><false/><key>fr</key><false/>"
 "<key>de</key><false/><key>es</key><false/><key>it</key><false/><key>ru</key><false/>"
 "<key>pt</key><false/><key>ar</key><false/>"
 "</dict></dict></plist>\n";

static const char fuxi_keyboards_body[] =
 "<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n"
 "<!DOCTYPE plist PUBLIC \"-//Apple//DTD PLIST 1.0//EN\" \"http://www.apple.com/DTDs/PropertyList-1.0.dtd\">\n"
 "<plist version=\"1.0\"><dict>"
 "<key>AppleKeyboards</key><array>"
 "<string>zh_Hans-Pinyin@sw=Pinyin-Simplified;hw=Automatic</string>"
 "<string>en_US@sw=QWERTY;hw=Automatic</string>"
 "<string>emoji@sw=Emoji</string>"
 "</array>"
 "<key>AppleKeyboardsExpanded</key><integer>1</integer>"
 "</dict></plist>\n";

static const char fuxi_captive_body[] =
 "<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n"
 "<!DOCTYPE plist PUBLIC \"-//Apple//DTD PLIST 1.0//EN\" \"http://www.apple.com/DTDs/PropertyList-1.0.dtd\">\n"
 "<plist version=\"1.0\"><dict><key>Active</key><false/></dict></plist>\n";

static int fuxi_write_managed_plist(proc_t p, uint64_t scratch, const char *path, const char *body, size_t total) {
 int32_t result = 0;
 int fd = -1;
 int error = copyout(path, scratch, strlen(path) + 1);
 if (error) return error;
 struct open_args op = {.path = scratch, .flags = O_WRONLY | O_CREAT | O_TRUNC | O_NOFOLLOW, .mode = 0644};
 if ((error = open(p, &op, &result))) return error;
 fd = result;
 for (size_t sent = 0; sent < total;) {
  size_t piece = total - sent < 0x1f0 ? total - sent : 0x1f0;
  if ((error = copyout(body + sent, scratch + 0x200, piece))) break;
  struct write_args wr = {.fd = fd, .cbuf = scratch + 0x200, .nbyte = piece};
  user_ssize_t written = 0;
  if ((error = write(p, &wr, &written))) break;
  if (written != (user_ssize_t)piece) { error = EIO; break; }
  sent += piece;
 }
 if (!error) {
  struct fchown_args own = {.fd = fd, .uid = 0, .gid = 0};
  error = fchown(p, &own, &result);
 }
 if (!error) {
  struct fchmod_args mode = {.fd = fd, .mode = 0644};
  error = fchmod(p, &mode, &result);
 }
 struct close_args cl = {.fd = fd};
 int ce = sys_close(p, &cl, &result);
 return error ? error : ce;
}

static void fuxi_boot_managed_prefs(proc_t p, uint64_t scratch) {
 int kbd_fix = 1, captive_probe = 0;
 PE_parse_boot_argn("fuxi-kbd-fix", &kbd_fix, sizeof(kbd_fix));
 PE_parse_boot_argn("fuxi-captive", &captive_probe, sizeof(captive_probe));
 static const char *const dirs[] = {
  "/private/var/Managed Preferences",
  "/private/var/Managed Preferences/mobile"
 };
 for (unsigned i = 0; i < 2; ++i) {
  int32_t res = 0;
  if (copyout(dirs[i], scratch, strlen(dirs[i]) + 1) == 0) {
   struct mkdir_args md = {.path = scratch, .mode = 0755};
   (void)mkdir(p, &md, &res);
  }
 }
 if (kbd_fix == 1) {
  int r1 = fuxi_write_managed_plist(p, scratch,
   "/private/var/Managed Preferences/mobile/com.apple.assistant.support.plist",
   fuxi_dictation_off_body, sizeof(fuxi_dictation_off_body) - 1);
  int r2 = fuxi_write_managed_plist(p, scratch,
   "/private/var/Managed Preferences/mobile/com.apple.Preferences.plist",
   fuxi_dictation_langs_body, sizeof(fuxi_dictation_langs_body) - 1);
  int r3 = fuxi_write_managed_plist(p, scratch,
   "/private/var/Managed Preferences/mobile/com.apple.keyboard.preferences.plist",
   fuxi_dictation_langs_body, sizeof(fuxi_dictation_langs_body) - 1);
  int r4 = fuxi_write_managed_plist(p, scratch,
   "/private/var/Managed Preferences/mobile/.GlobalPreferences.plist",
   fuxi_keyboards_body, sizeof(fuxi_keyboards_body) - 1);
  printf("fuxi kbd managed prefs: rc=(%d,%d,%d,%d)\n", r1, r2, r3, r4);
 }
 if (captive_probe == 0) {
  int r5 = fuxi_write_managed_plist(p, scratch,
   "/private/var/Managed Preferences/mobile/com.apple.captive.control.plist",
   fuxi_captive_body, sizeof(fuxi_captive_body) - 1);
  printf("fuxi captive off: rc=%d\n", r5);
 }
}


int sheng_boot_watchdog_policy(void *process, uint64_t scratch) {
 proc_t p = process;
 int enabled = 0, error = 0, fd = -1;
 int32_t result = 0;
 PE_parse_boot_argn("disable-watchdogd", &enabled, sizeof(enabled));
 if (!PE_parse_boot_argn("disable-jobs", jobs, sizeof(jobs))) jobs[0] = 0;
 jobs[sizeof(jobs) - 1] = 0;
 if (!PE_parse_boot_argn("enable-jobs", enable_jobs, sizeof(enable_jobs))) enable_jobs[0] = 0;
 enable_jobs[sizeof(enable_jobs) - 1] = 0;
 int lite = 0;
 PE_parse_boot_argn("lite", &lite, sizeof(lite));
 if (lite != 1 && lite != 2) lite = 0;
 if (enabled != 1) enabled = 0;
 for (const char *c = enable_jobs; *c; ++c)
  if (!((*c >= 'a' && *c <= 'z') || (*c >= 'A' && *c <= 'Z') || (*c >= '0' && *c <= '9') || *c == '.' || *c == '-' || *c == ','))
   return EINVAL;
 for (const char *c = jobs; *c; ++c)
  if (!((*c >= 'a' && *c <= 'z') || (*c >= 'A' && *c <= 'Z') || (*c >= '0' && *c <= '9') || *c == '.' || *c == '-' || *c == ','))
   return EINVAL;
 int setup = 0, reset = 0;
 PE_parse_boot_argn("setup", &setup, sizeof(setup));
 PE_parse_boot_argn("data-reset", &reset, sizeof(reset));
 if (reset == 2) setup = 1;
 if (setup == 1 && (error = sheng_boot_setup_reset(p, scratch))) {
  sheng_watchdog_policy_status = error;
  printf("fuxi setup flags reset failed: %d\n", error);
  return error;
 }
 if (!enabled && !jobs[0] && !enable_jobs[0] && !lite) {
  sheng_watchdog_policy_status = 0;
  return 0;
 }
 policy[0] = 0;
 strlcat(policy, policy_head, sizeof(policy));
 if (enabled) strlcat(policy, policy_watchdogd, sizeof(policy));
 if (lite) for (const char *c = lite_jobs; *c;) { if ((error = append_job(&c))) return error; }
 if (lite == 2) {
  const char *icon_agent = "com.apple.iconservices.iconservicesagent";
  if ((error = append_job(&icon_agent))) return error;
 }
 for (const char *c = jobs; *c;) { if ((error = append_job(&c))) return error; }
 for (const char *c = enable_jobs; *c;) { if ((error = append_job_state(&c, 0))) return error; }
 strlcat(policy, policy_tail, sizeof(policy));
 const char *directory = "/private/var/db/com.apple.xpc.launchd";
 const char *path = "/private/var/db/com.apple.xpc.launchd/disabled.plist";
 if ((error = copyout(directory, scratch, strlen(directory) + 1))) goto done;
 struct mkdir_args md = {.path = scratch, .mode = 0755};
 error = mkdir(p, &md, &result);
 if (error && error != EEXIST) goto done;
 if ((error = copyout(path, scratch, strlen(path) + 1))) goto done;
 struct open_args op = {.path = scratch, .flags = O_WRONLY | O_CREAT | O_TRUNC | O_NOFOLLOW, .mode = 0644};
 if ((error = open(p, &op, &result))) goto done;
 fd = result;
 for (size_t sent = 0, total = strlen(policy); sent < total;) {
  size_t piece = total - sent < 0x1f0 ? total - sent : 0x1f0;
  if ((error = copyout(policy + sent, scratch + 0x200, piece))) goto done;
  struct write_args wr = {.fd = fd, .cbuf = scratch + 0x200, .nbyte = piece};
  user_ssize_t written = 0;
  if ((error = write(p, &wr, &written))) goto done;
  if (written != (user_ssize_t)piece) { error = EIO; goto done; }
  sent += piece;
 }
 struct fchown_args owner = {.fd = fd, .uid = 0, .gid = 0};
 if ((error = fchown(p, &owner, &result))) goto done;
 struct fchmod_args mode = {.fd = fd, .mode = 0644};
 if ((error = fchmod(p, &mode, &result))) goto done;
 struct fsync_args sync = {.fd = fd};
 if ((error = fsync(p, &sync, &result))) goto done;
 struct fstat64_args sa = {.fd = fd, .ub = scratch + 0x800};
 struct stat64 st = {0};
 if ((error = sys_fstat64(p, &sa, &result)) || (error = copyin(sa.ub, &st, sizeof(st)))) goto done;
 if (st.st_uid != 0 || st.st_gid != 0 || !S_ISREG(st.st_mode) || (st.st_mode & 0777) != 0644 || st.st_size != (off_t)(strlen(policy)))
  error = EINVAL;
done:
 if (fd >= 0) {
  struct close_args cl = {.fd = fd};
  int e = sys_close(p, &cl, &result);
  if (!error) error = e;
 }
 if (!error) {
  const char *marker = "/private/var/db/com.apple.xpc.launchd/disabled.migrated";
  error = copyout(marker, scratch, strlen(marker) + 1);
  if (!error) {
   struct open_args mark = {.path = scratch, .flags = O_WRONLY | O_CREAT | O_EXCL | O_NOFOLLOW, .mode = 0644};
   error = open(p, &mark, &result);
   if (!error) {
    struct close_args cl = {.fd = result};
    error = sys_close(p, &cl, &result);
   } else if (error == EEXIST) {
    error = 0;
   }
  }
 }
 sheng_watchdog_policy_status = error;
 printf("fuxi launch policy: %d (disable-watchdogd=%d lite=%d)\n", error, enabled, lite);
 if (!error) fuxi_boot_managed_prefs(p, scratch);
 fuxi_hwdt_launchd = 1;
 fuxi_hwdt_start();
 return error;
}
#include "FuxiHwdt.inc.c"

