/* ===========================================================================
 *  BACKROOMS MONSTER TAG 3DS  -  Gorilla-Tag-style movement + monster rounds
 *  New 3DS (.3dsx).  C + devkitARM + libctru + citro3d.  Everything is made in
 *  code (no asset files).  Fixed 1/60 s physics, stereoscopic 3D (3D slider).
 *
 *  THE GAME
 *    A three-storey backrooms: yellow maze, a tall atrium, a two-storey hall,
 *    ramps up to a mezzanine and a tower, and small crawl holes through walls.
 *    You + 5 bots.  Every round one random player is the MONSTER.
 *    Monster: grab a runner and HOLD them (that is safe).  To RIP them apart
 *             you must hold with BOTH hands and pull your arms apart: the body stretches out
 *             like taffy between your hands, then tears in two (head + chest / belly).
 *             Or swing your arms and LET GO to THROW them like a ball.
 *    Runner:  survive until the timer runs out.
 *    Bots use the same arms / grabbing / ripping as you (a virtual controller), but
 *             their body simply walks: runners always flee, the monster always chases.
 *    Everybody wears the same gorilla model: barrel chest + belly, head with brow, ears and a
 *             painted face, thick jointed arms, round fists.  The monster is bigger with an angry face.
 *             Detail drops with distance (and when the game struggles) so a crowd stays cheap.
 *
 *  ONLINE  (start menu: ONLINE / OFFLINE)
 *    Online = a free Cloudflare server (see server/worker.js), up to 6 real players, no bots.
 *    The server runs the round clock and picks the monster; every 3DS runs its own body.
 *    Type your server name once in the game (ONLINE > SET SERVER NAME) or in DEFAULT_SERVER_HOST below.
 *    Does its own TLS with the mbedtls library (devkitPro package 3ds-mbedtls; see the Makefile and build.yml).
 *
 *  CONTROLS
 *    Gyro ................ look.   SELECT = recenter,  hold SELECT 1.5 s = calibrate gyro
 *    D-Pad Left/Right .... turn            D-Pad Up/Down .... look up / down
 *    Hold X (0.5 s) ...... cycle control scheme        Y = toggle AUTO-RESET arms
 *    Scheme 1 DUAL-STICK  : Circle Pad = left hand X/Z, C-Stick = right hand X/Z
 *    Scheme 2 PAD+TOUCH   : Circle Pad = left hand, touch screen = right hand
 *    Scheme 3 ALT-TOUCH   : touch LEFT half = left hand, RIGHT half = right hand
 *    L / ZL = left hand up / down     R / ZR = right hand up / down
 *    L + ZL together ..... left hand GRABS  (R + ZR together = right hand grabs)
 *    A (hold) ............ both hands grab.  Grab = hang on a surface, or (monster) hold a runner
 *    B ................... respawn      START ... exit
 *    Touch screen ........ settings menu (in touch schemes tap SETTINGS / CLOSE)
 *
 *  OLD 3DS (O3DS) MODE   (auto-detected, or force it: menu > INPUT > CONSOLE)
 *    An old 3DS has no C-Stick and no ZL / ZR, so in this mode:
 *    Circle Pad / touch screen aim the hands, L = left hand DOWN, R = right hand DOWN,
 *    arm AUTO-RESET is always on (hands rest at the ready height), A = both hands grab.
 *    The menu only shows the settings an old 3DS can actually use.
 *
 *  WORLD UNITS: 1.0 = 1 metre.  +Y is up.  Yaw 0 looks toward -Z.
 *
 *  If the on-screen text ever looks upside-down on the top screen, change
 *  TEXT_FLIP_V below from 0 to 1 (and back if that makes it worse).
 * =========================================================================== */

#include <3ds.h>
#include <citro3d.h>

#include <math.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

/* The New 3DS C-Stick / ZL / ZR come from the "irrst" service on most libctru
 * versions.  Use it when the header exists, otherwise fall back to HID. */
#if defined(__has_include)
#  if __has_include(<3ds/services/irrst.h>)
#    include <3ds/services/irrst.h>
#    define HAVE_IRRST 1
#  endif
#endif
#ifndef HAVE_IRRST
extern void hidCstickRead(circlePosition *pos) __attribute__((weak));
#endif

/* ---- Online play talks to the Cloudflare server over TLS done by the game itself, with the "mbedtls" library
 * (devkitPro package 3ds-mbedtls; the build setup installs it).  If the library is missing, everything still
 * works but ONLINE shows a message (OFFLINE is never affected). ---- */
#if defined(__has_include)
#  if __has_include(<mbedtls/ssl.h>) && __has_include(<mbedtls/ctr_drbg.h>)
#    include <mbedtls/version.h>
#    if MBEDTLS_VERSION_MAJOR < 4
#      define HAVE_MBEDTLS 1
#    endif
#  endif
#endif
#ifdef HAVE_MBEDTLS
#  include <mbedtls/ssl.h>
#  include <mbedtls/ctr_drbg.h>
#  if MBEDTLS_VERSION_MAJOR >= 3
#    include <psa/crypto.h>
#  endif
#endif
#include <ctype.h>
#include <errno.h>
#include <fcntl.h>
#include <malloc.h>
#include <netdb.h>
#include <poll.h>
#include <sys/socket.h>
#include <unistd.h>

/* Compiled vertex shader (Makefile: picasso + bin2s from source/vshader.v.pica) */
extern const u8  vshader_shbin[];
extern const u32 vshader_shbin_size;

#ifndef SAVE_PATH
#define SAVE_PATH "sdmc:/gt3ds_save.bin"
#endif

#define TEXT_FLIP_V 0

/* ---- ONLINE PLAY ------------------------------------------------------------------------
 * Put the name of your Cloudflare server here (no https://), for example
 *     #define DEFAULT_SERVER_HOST "gilla3ds-server.yourname.workers.dev"
 * or leave it "" and type it inside the game instead (ONLINE > SET SERVER).  The name you type
 * in the game is remembered on the SD card in sdmc:/gt3ds_server.txt and wins over this line. */
#define DEFAULT_SERVER_HOST "gilla3ds-server.ammogus123456.workers.dev"
#ifndef SERVER_PATH
#define SERVER_PATH "sdmc:/gt3ds_server.txt"
#endif

/* ---------------------------------------------------------------------------
 *  TUNING CONSTANTS  (safe to play with)
 * ------------------------------------------------------------------------- */
#define DT                 (1.0f / 60.0f)
#define PI_F               3.14159265f
#define DEG2RAD            (PI_F / 180.0f)
#define GRAVITY            9.8f

#define BODY_R             0.36f    /* body collision sphere                 */
#define EYE_UP             0.12f    /* camera height above body centre       */
#define SHOULDER_X         0.24f    /* shoulder sideways offset              */
#define SHOULDER_Y        (-0.12f)  /* shoulder height relative to body      */
#define ARM_REACH          0.85f    /* base radius of the reach sphere       */
#define HAND_R             0.11f    /* hand collision radius                 */
#define HAND_MAX_SPEED     8.0f     /* m/s an arm can physically move        */
#define ARM_SMOOTH_T       0.07f    /* arm smoothing time (s): higher = floatier */
#define ARM_GATE           0.012f   /* stick changes smaller than this are ignored */
#define Y_RATE             8.0f     /* shoulder-trigger rate (axis units/s)  */
#define READY_Y            0.15f    /* AUTO-RESET: "ready" hand height       */
#define MAX_BODY_SPEED     14.0f    /* hard speed cap                        */
#define PUSH_MAX_SPEED     4.8f     /* most speed ONE arm push can give you (m/s, soft cap).
                                       lower = calmer movement, higher = more launchy.   */
#define PUSH_TOLERANCE     0.15f    /* hand counts as pushing if v.n <= this */
#define LAUNCH_SMOOTH      0.5f     /* take-off velocity smoothing (0..1)    */
#define BODY_FLOOR_FRICTION 2.0f    /* 1/s, body resting on a surface        */
#define PLANTED_FRICTION   1.5f     /* 1/s, hand dragging a surface (free)   */
#define SUPPORT_NY         0.5f     /* surfaces this flat can hold you up    */
#define WALL_DRAG          0.35f    /* per-frame drag from one wall contact  */
#define WALL_BOUNCE        0.25f    /* how hard a wall slap pushes you away  */
#define ELBOW_R            0.055f   /* drawn elbow joint radius              */
#define BOT_ACCEL_T        0.10f    /* bots: time (s) to reach their walking speed */

#define GYRO_RAW_PER_DPS   14.375f
#define GYRO_DEADZONE_DPS  1.0f
#define DPAD_TURN_DPS      100.0f
#define DPAD_PITCH_DPS     70.0f

#define CPAD_FULL          150.0f   /* Circle Pad raw full scale             */
#define CPAD_BOOST         0.15f    /* quadratic boost strength (pad)        */
#define CSTICK_FULL        95.0f    /* C-Stick is stiff: reach 1.0 sooner    */

#define STEREO_IOD_MAX     0.06f    /* eye separation at full 3D slider      */
#define STEREO_FOCAL       1.2f     /* zero-parallax distance (metres)       */

#define SKY_COLOR          0x2A2410FF   /* only visible if something goes wrong */
#define UI_BG_COLOR        0x0E0C08FF
#define DISPLAY_TRANSFER_FLAGS \
	(GX_TRANSFER_FLIP_VERT(0) | GX_TRANSFER_OUT_TILED(0) | GX_TRANSFER_RAW_COPY(0) | \
	GX_TRANSFER_IN_FORMAT(GX_TRANSFER_FMT_RGBA8) | GX_TRANSFER_OUT_FORMAT(GX_TRANSFER_FMT_RGB8) | \
	GX_TRANSFER_SCALING(GX_TRANSFER_SCALE_NO))

/* ---------------------------------------------------------------------------
 *  Small math library (plain floats, no dependencies)
 * ------------------------------------------------------------------------- */
typedef struct { float x, y, z; } V3;
typedef struct { float m[4][4]; } M4;           /* row-major, column vectors */

static inline V3 v3(float x, float y, float z) { V3 r = { x, y, z }; return r; }
static inline V3 v3add(V3 a, V3 b)  { return v3(a.x + b.x, a.y + b.y, a.z + b.z); }
static inline V3 v3sub(V3 a, V3 b)  { return v3(a.x - b.x, a.y - b.y, a.z - b.z); }
static inline V3 v3mul(V3 a, float s) { return v3(a.x * s, a.y * s, a.z * s); }
static inline float v3dot(V3 a, V3 b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
static inline V3 v3cross(V3 a, V3 b)
{
	return v3(a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x);
}
static inline float v3len(V3 a) { return sqrtf(v3dot(a, a)); }
static inline V3 v3norm(V3 a)
{
	float l = v3len(a);
	return (l > 1e-6f) ? v3mul(a, 1.0f / l) : v3(0, 0, 0);
}
static inline V3 v3clamp(V3 a, float maxLen)
{
	float l = v3len(a);
	return (l > maxLen && l > 1e-6f) ? v3mul(a, maxLen / l) : a;
}
/* Soft speed limit: slow movements pass through 1:1, fast ones flatten out toward
 * maxLen and never go past it (so a hard swing can not fling you across the map). */
static inline V3 v3soft(V3 a, float maxLen)
{
	float l = v3len(a);
	return (l > 1e-4f) ? v3mul(a, (maxLen * tanhf(l / maxLen)) / l) : a;
}
static inline float clampf(float v, float lo, float hi) { return v < lo ? lo : (v > hi ? hi : v); }
static inline float signf(float v) { return v < 0.0f ? -1.0f : 1.0f; }
static inline int clampi(int v, int lo, int hi) { return v < lo ? lo : (v > hi ? hi : v); }
static inline float wrap_pi(float a)
{
	while (a > PI_F) a -= 2.0f * PI_F;
	while (a < -PI_F) a += 2.0f * PI_F;
	return a;
}

static M4 m4_mul(const M4 *a, const M4 *b)
{
	M4 r;
	for (int i = 0; i < 4; i++)
		for (int j = 0; j < 4; j++) {
			float s = 0.0f;
			for (int k = 0; k < 4; k++) s += a->m[i][k] * b->m[k][j];
			r.m[i][j] = s;
		}
	return r;
}

static M4 m4_identity(void)
{
	M4 r;
	memset(&r, 0, sizeof(r));
	for (int i = 0; i < 4; i++) r.m[i][i] = 1.0f;
	return r;
}

/* Model matrix from three basis vectors (already scaled) and a translation */
static M4 m4_basis(V3 ax, V3 ay, V3 az, V3 t)
{
	M4 r = m4_identity();
	r.m[0][0] = ax.x; r.m[1][0] = ax.y; r.m[2][0] = ax.z;
	r.m[0][1] = ay.x; r.m[1][1] = ay.y; r.m[2][1] = ay.z;
	r.m[0][2] = az.x; r.m[1][2] = az.y; r.m[2][2] = az.z;
	r.m[0][3] = t.x;  r.m[1][3] = t.y;  r.m[2][3] = t.z;
	return r;
}

static void m4_to_c3d(const M4 *in, C3D_Mtx *out)
{
	for (int i = 0; i < 4; i++) {
		out->r[i].x = in->m[i][0];
		out->r[i].y = in->m[i][1];
		out->r[i].z = in->m[i][2];
		out->r[i].w = in->m[i][3];
	}
}

static M4 m4_from_c3d(const C3D_Mtx *in)
{
	M4 r;
	for (int i = 0; i < 4; i++) {
		r.m[i][0] = in->r[i].x;
		r.m[i][1] = in->r[i].y;
		r.m[i][2] = in->r[i].z;
		r.m[i][3] = in->r[i].w;
	}
	return r;
}

/* Camera: yaw 0 looks toward -Z, positive yaw turns left, positive pitch looks up */
static M4 make_view(V3 eye, float yaw, float pitch)
{
	float cy = cosf(yaw), sy = sinf(yaw), cp = cosf(pitch), sp = sinf(pitch);
	V3 f = v3(-sy * cp, sp, -cy * cp);
	V3 r = v3(cy, 0.0f, -sy);
	V3 u = v3cross(r, f);
	M4 m = m4_identity();
	m.m[0][0] = r.x;  m.m[0][1] = r.y;  m.m[0][2] = r.z;  m.m[0][3] = -v3dot(r, eye);
	m.m[1][0] = u.x;  m.m[1][1] = u.y;  m.m[1][2] = u.z;  m.m[1][3] = -v3dot(u, eye);
	m.m[2][0] = -f.x; m.m[2][1] = -f.y; m.m[2][2] = -f.z; m.m[2][3] = v3dot(f, eye);
	return m;
}

/* Rotate a vector from a yaw-only frame (x right, y up, z forward) into world axes. */
static V3 yaw_rot(V3 l, float yaw)
{
	float c = cosf(yaw), s = sinf(yaw);
	return v3(l.x * c - l.z * s, l.y, -l.x * s - l.z * c);
}

/* the opposite: world vector -> yaw frame (this rotation is its own inverse) */
static V3 yaw_unrot(V3 w, float yaw) { return yaw_rot(w, yaw); }

/* ---------------------------------------------------------------------------
 *  Settings (edited from the bottom-screen menu, saved to the SD card)
 * ------------------------------------------------------------------------- */
enum { SCHEME_DUAL, SCHEME_PADTOUCH, SCHEME_ALTTOUCH, NUM_SCHEMES };
enum { DPAD_SMOOTH, DPAD_SNAP45, DPAD_SNAP90 };
enum { FOV_NORMAL, FOV_WIDE, FOV_DYNAMIC };
enum { CONSOLE_AUTO, CONSOLE_NEW, CONSOLE_OLD };

typedef struct {
	int armSpeed;    /* 0..6  -> 0.50x .. 2.00x (0.25 steps) */
	int armReach;    /* 0..6  -> 0.8x .. 1.4x   (0.1 steps)  */
	int csBoost;     /* 0..6  -> 1.00x .. 2.50x (0.25 steps) */
	int deadzone;    /* 0..5  -> 0.05 .. 0.30   (0.05 steps) */
	int gyro;        /* 0..8  -> 0.0x (OFF) .. 2.0x          */
	int scheme;      /* SCHEME_*                              */
	int autoReset;   /* 0 MANUAL, 1 AUTO-RESET                */
	int stickSwap;   /* 0 NORMAL, 1 SWAPPED                   */
	int dpadMode;    /* DPAD_*                                */
	int fovMode;     /* FOV_*                                 */
	int furSkin;     /* 0..5                                  */
	int console;     /* CONSOLE_*  (AUTO / NEW 3DS / OLD 3DS)  */
} Settings;

static Settings g_set = { 2, 2, 3, 1, 4, SCHEME_DUAL, 0, 0, DPAD_SMOOTH, FOV_NORMAL, 0, CONSOLE_AUTO };
static bool g_saveDirty = false;
static int  g_saveDelay = 0;
static char g_saveStatus[32] = "SAVE: --";

static float st_armSpeed(void)  { return 0.50f + 0.25f * (float)g_set.armSpeed; }
static float st_reach(void)     { return 0.80f + 0.10f * (float)g_set.armReach; }
static float st_csBoost(void)   { return 1.00f + 0.25f * (float)g_set.csBoost; }
static float st_deadzone(void)  { return 0.05f + 0.05f * (float)g_set.deadzone; }
static float st_gyro(void)      { return 0.25f * (float)g_set.gyro; }

static void mark_dirty(void) { g_saveDirty = true; g_saveDelay = 24; }

/* ---- Old 3DS (O3DS) mode ----------------------------------------------------
 * g_hwOld   : this really is an old 3DS (found out at start-up)
 * g_o3ds    : O3DS mode is active - the hardware is old, or CONSOLE was set to OLD 3DS
 * g_irrstOn : the New 3DS input service (C-Stick, ZL, ZR) is running
 * The saved settings are never rewritten by this mode, so switching back keeps them. */
static bool g_hwOld = false;
static bool g_o3ds = false;
static bool g_irrstOn = false;

static void apply_console_mode(void)
{
	g_o3ds = (g_set.console == CONSOLE_OLD) || (g_set.console == CONSOLE_AUTO && g_hwOld);
}
static int  eff_scheme(void)    { return (g_o3ds && g_set.scheme == SCHEME_DUAL) ? SCHEME_PADTOUCH : g_set.scheme; }
static bool eff_autoReset(void) { return g_o3ds || g_set.autoReset != 0; }

#define SAVE_MAGIC   0x33445447u      /* "GTD3" */
#define SAVE_VERSION 3u
#define SAVE_FIELDS  12
#define SAVE_FIELDS_V2 11             /* version 2 saves (before CONSOLE existed) still load */
#define SAVE_WORDS   (2 + SAVE_FIELDS + 1)

static const int k_setMax[SAVE_FIELDS] = { 6, 6, 6, 5, 8, 2, 1, 1, 2, 2, 5, 2 };

static int *setting_slot(int i)
{
	switch (i) {
	case 0: return &g_set.armSpeed;  case 1: return &g_set.armReach;
	case 2: return &g_set.csBoost;   case 3: return &g_set.deadzone;
	case 4: return &g_set.gyro;      case 5: return &g_set.scheme;
	case 6: return &g_set.autoReset; case 7: return &g_set.stickSwap;
	case 8: return &g_set.dpadMode;  case 9: return &g_set.fovMode;
	case 10: return &g_set.furSkin;
	default: return &g_set.console;
	}
}

static u32 save_check(const u32 *p, size_t words)
{
	u32 c = 0x9E3779B9u;
	for (size_t i = 0; i < words; i++) c = (c * 31u) ^ p[i];
	return c;
}

static void save_game(void)
{
	u32 s[SAVE_WORDS];
	memset(s, 0, sizeof(s));
	s[0] = SAVE_MAGIC;
	s[1] = SAVE_VERSION;
	for (int i = 0; i < SAVE_FIELDS; i++) s[2 + i] = (u32)*setting_slot(i);
	s[2 + SAVE_FIELDS] = save_check(s, 2 + SAVE_FIELDS);
	FILE *f = fopen(SAVE_PATH, "wb");
	if (!f) { snprintf(g_saveStatus, sizeof(g_saveStatus), "NO SD CARD"); return; }
	size_t n = fwrite(s, sizeof(s), 1, f);
	fclose(f);
	snprintf(g_saveStatus, sizeof(g_saveStatus), n == 1 ? "SAVED" : "SAVE FAILED");
	g_saveDirty = false;
}

static void load_game(void)
{
	FILE *f = fopen(SAVE_PATH, "rb");
	if (!f) { snprintf(g_saveStatus, sizeof(g_saveStatus), "NEW SAVE"); return; }
	u32 s[SAVE_WORDS];
	memset(s, 0, sizeof(s));
	size_t bytes = fread(s, 1, sizeof(s), f);
	fclose(f);
	int nf = -1;                                   /* how many settings this file holds */
	if (bytes == sizeof(s) && s[1] == SAVE_VERSION) nf = SAVE_FIELDS;
	else if (bytes == (size_t)(2 + SAVE_FIELDS_V2 + 1) * 4u && s[1] == 2u) nf = SAVE_FIELDS_V2;
	if (s[0] != SAVE_MAGIC || nf < 0 || s[2 + nf] != save_check(s, (size_t)(2 + nf))) {
		snprintf(g_saveStatus, sizeof(g_saveStatus), "BAD SAVE IGNORED");
		return;
	}
	for (int i = 0; i < nf; i++)
		if (s[2 + i] <= (u32)k_setMax[i]) *setting_slot(i) = (int)s[2 + i];
	snprintf(g_saveStatus, sizeof(g_saveStatus), "SETTINGS LOADED");
}

/* which screen the game is on: the start menu, the "connecting" screen, or the game itself */
enum { SC_MENU, SC_CONNECT, SC_GAME };
static int  g_scene = SC_MENU;
static char g_menuNote[80] = "";             /* a message shown on the start menu */

/* ---------------------------------------------------------------------------
 *  ONLINE, part 1: the connection.
 *  A background thread opens a TLS connection to the Cloudflare server, upgrades it to a
 *  WebSocket and then just shuffles small binary messages in and out through two queues.
 *  The game never waits on the network: it only reads / writes those queues.
 * ------------------------------------------------------------------------- */
enum { NETS_OFF, NETS_CONNECTING, NETS_ONLINE, NETS_ERROR };
#define NT_IN_N     48
#define NT_OUT_N    24
#define NT_MSG_MAX  480        /* biggest message we accept from the server */
#define NT_OUT_MAX  80         /* biggest message we send                   */

typedef struct { int len; u8 d[NT_MSG_MAX]; } NetMsg;
typedef struct { int len; u8 d[NT_OUT_MAX]; } NetOutMsg;

static struct {
	volatile int state;        /* NETS_*                                        */
	volatile int stop;         /* ask the thread to quit                        */
	volatile int gen;          /* connection number: a thread of an older number quits on its own */
	volatile int threads;      /* network threads that are still running (normally 0 or 1)         */
	volatile u32 lastRx;       /* when the server last sent us something (ms, wraps)               */
	volatile u32 startMs;      /* when this connection attempt began (ms, wraps)                   */
	char      host[96];
	char      status[80];      /* what to show the player                       */
	LightLock lock;
	bool      lockInit;
	NetMsg    inq[NT_IN_N];  int inHead, inTail;
	NetOutMsg outq[NT_OUT_N]; int outHead, outTail;
	u8        pose[NT_OUT_MAX]; int poseLen; bool poseFresh;   /* only the newest pose is ever sent */
	bool      socUp, psUp;
	u32      *socBuf;
} g_nt;

static bool g_online = false;      /* playing an online game (no bots)  */

static void nt_set(int state, const char *fmt, ...)
{
	va_list ap;
	LightLock_Lock(&g_nt.lock);
	va_start(ap, fmt);
	vsnprintf(g_nt.status, sizeof(g_nt.status), fmt, ap);
	va_end(ap);
	g_nt.state = state;
	LightLock_Unlock(&g_nt.lock);
}

static int nt_get_status(char *dst, size_t n)
{
	int s;
	if (!g_nt.lockInit) { snprintf(dst, n, "%s", ""); return NETS_OFF; }
	LightLock_Lock(&g_nt.lock);
	snprintf(dst, n, "%s", g_nt.status);
	s = g_nt.state;
	LightLock_Unlock(&g_nt.lock);
	return s;
}

static void nt_push_in(const u8 *d, int len)             /* network thread -> game */
{
	if (len <= 0 || len > NT_MSG_MAX) return;
	LightLock_Lock(&g_nt.lock);
	int next = (g_nt.inHead + 1) % NT_IN_N;
	if (next != g_nt.inTail) {
		NetMsg *m = &g_nt.inq[g_nt.inHead];
		m->len = len;
		memcpy(m->d, d, (size_t)len);
		g_nt.inHead = next;
	}
	LightLock_Unlock(&g_nt.lock);
}

static bool nt_pop(NetMsg *out)                           /* game: next message from the server */
{
	bool got = false;
	if (!g_nt.lockInit) return false;
	LightLock_Lock(&g_nt.lock);
	if (g_nt.inTail != g_nt.inHead) {
		*out = g_nt.inq[g_nt.inTail];
		g_nt.inTail = (g_nt.inTail + 1) % NT_IN_N;
		got = true;
	}
	LightLock_Unlock(&g_nt.lock);
	return got;
}

static void nt_send_event(const u8 *d, int len)           /* game -> server, reliable one-shot */
{
	if (!g_nt.lockInit || g_nt.state != NETS_ONLINE || len <= 0 || len > NT_OUT_MAX) return;
	LightLock_Lock(&g_nt.lock);
	int next = (g_nt.outHead + 1) % NT_OUT_N;
	if (next != g_nt.outTail) {
		NetOutMsg *m = &g_nt.outq[g_nt.outHead];
		m->len = len;
		memcpy(m->d, d, (size_t)len);
		g_nt.outHead = next;
	}
	LightLock_Unlock(&g_nt.lock);
}

static void nt_send_pose(const u8 *d, int len)            /* game -> server, newest wins */
{
	if (!g_nt.lockInit || g_nt.state != NETS_ONLINE || len <= 0 || len > NT_OUT_MAX) return;
	LightLock_Lock(&g_nt.lock);
	memcpy(g_nt.pose, d, (size_t)len);
	g_nt.poseLen = len;
	g_nt.poseFresh = true;
	LightLock_Unlock(&g_nt.lock);
}

static u32 nt_rand(void)
{
	static u32 s = 0;
	if (!s) s = (u32)svcGetSystemTick() | 1u;
	s = s * 1664525u + 1013904223u;
	return s ^ (u32)svcGetSystemTick();
}


/* WebSocket frame (client frames must be masked) */
static int ws_make_frame(u8 *out, const u8 *pl, int n, int op)
{
	int o = 0;
	out[o++] = (u8)(0x80 | op);
	if (n < 126) out[o++] = (u8)(0x80 | n);
	else { out[o++] = (u8)(0x80 | 126); out[o++] = (u8)(n >> 8); out[o++] = (u8)n; }
	u32 r = nt_rand();
	u8 mk[4] = { (u8)r, (u8)(r >> 8), (u8)(r >> 16), (u8)(r >> 24) };
	memcpy(out + o, mk, 4);
	o += 4;
	for (int i = 0; i < n; i++) out[o + i] = (u8)(pl[i] ^ mk[i & 3]);
	return o + n;
}

/* Look at the start of the receive buffer.  1 = a whole frame is there (header length *hl, payload length *pl),
 * 0 = wait for more bytes, -1 = not something we understand. */
static int ws_peek_frame(const u8 *rx, int rxn, int cap, int *op, int *hl, int *pl)
{
	if (rxn < 2) return 0;
	*op = rx[0] & 0x0F;
	int ml = rx[1] & 0x7F;
	if (rx[1] & 0x80) return -1;                 /* servers never mask */
	*hl = 2;
	if (ml == 126) { if (rxn < 4) return 0; *pl = (rx[2] << 8) | rx[3]; *hl = 4; }
	else if (ml == 127) return -1;
	else *pl = ml;
	if (*hl + *pl > cap) return -1;
	return (rxn >= *hl + *pl) ? 1 : 0;
}



#ifdef HAVE_MBEDTLS
/* Everything below runs in the network thread.  `gen` is the number of THIS connection: when the
 * game cancels (or starts again) the number changes, and a thread of an older number quits on its own
 * (it never waits for the server for more than a fraction of a second, so that is quick). */
#define NT_LIVE()      (g_nt.gen == gen && !g_nt.stop)
#define NT_SET(...)    do { if (g_nt.gen == gen) nt_set(__VA_ARGS__); } while (0)
#define NT_FAIL(...)   do { NT_SET(NETS_ERROR, __VA_ARGS__); goto done; } while (0)

/* The 3DS has a hardware random generator behind its "ps" service.  It is looked up by its link name and marked
 * weak, so the build can not fail on it: without it we fall back to a time based mix (fine here: the link is not
 * certificate-checked and the game has no secrets). */
extern int nt_ps_random(void *out, size_t len) __asm__("PS_GenerateRandomBytes") __attribute__((weak));

static int nt_entropy(void *p, unsigned char *out, size_t len)
{
	(void)p;
	if (g_nt.psUp && nt_ps_random && R_SUCCEEDED(nt_ps_random(out, len))) return 0;
	for (size_t i = 0; i < len; i++) out[i] = (u8)(nt_rand() >> 13);
	return 0;
}

static int nt_bio_send(void *ctx, const unsigned char *buf, size_t len)
{
	int fd = *(int *)ctx;
	int r = (int)send(fd, buf, len, 0);
	if (r < 0) {
		if (errno == EAGAIN || errno == EWOULDBLOCK) return MBEDTLS_ERR_SSL_WANT_WRITE;
		return -0x004E;                                   /* MBEDTLS_ERR_NET_SEND_FAILED */
	}
	return r;
}

static int nt_bio_recv(void *ctx, unsigned char *buf, size_t len)
{
	int fd = *(int *)ctx;
	int r = (int)recv(fd, buf, len, 0);
	if (r < 0) {
		if (errno == EAGAIN || errno == EWOULDBLOCK) return MBEDTLS_ERR_SSL_WANT_READ;
		return -0x004C;                                   /* MBEDTLS_ERR_NET_RECV_FAILED */
	}
	if (r == 0) return -0x0050;                           /* connection closed (MBEDTLS_ERR_NET_CONN_RESET) */
	return r;
}

static void nt_wait(int fd, short events, int ms)
{
	struct pollfd p;
	p.fd = fd; p.events = events; p.revents = 0;
	poll(&p, 1, ms);
}

/* write everything (the library may need several tries on a non-blocking socket) */
static int nt_write_all(mbedtls_ssl_context *ssl, int fd, const u8 *buf, int len, int gen)
{
	int off = 0;
	u64 t0 = osGetTime();
	while (off < len) {
		int r = mbedtls_ssl_write(ssl, buf + off, (size_t)(len - off));
		if (r > 0) { off += r; continue; }
		if (r == MBEDTLS_ERR_SSL_WANT_WRITE) nt_wait(fd, POLLOUT, 20);
		else if (r == MBEDTLS_ERR_SSL_WANT_READ) nt_wait(fd, POLLIN, 20);
		else return r ? r : -1;
		if (!NT_LIVE() || osGetTime() - t0 > 8000) return -2;
	}
	return 0;
}

static void nt_thread(void *arg)
{
	const int gen = (int)(intptr_t)arg;
	int fd = -1, ret = 0, rxn = 0;
	struct addrinfo hints, *res = NULL;
	mbedtls_ssl_context ssl;
	mbedtls_ssl_config conf;
	mbedtls_ctr_drbg_context drbg;
	u8 rx[2048];
	u8 txb[200];
	char req[320];
	char host[96];
	u64 t0;
	bool wasOnline = false;

	snprintf(host, sizeof(host), "%s", g_nt.host);
	mbedtls_ssl_init(&ssl);
	mbedtls_ssl_config_init(&conf);
	mbedtls_ctr_drbg_init(&drbg);

	/* 1) find the server */
	NT_SET(NETS_CONNECTING, "FINDING SERVER...");
	memset(&hints, 0, sizeof(hints));
	hints.ai_family = AF_INET;
	hints.ai_socktype = SOCK_STREAM;
	ret = getaddrinfo(host, "443", &hints, &res);
	if (ret != 0 || !res) NT_FAIL("SERVER NAME NOT FOUND (%d) - CHECK WI-FI AND THE NAME", ret);
	if (!NT_LIVE()) goto done;

	/* 2) connect */
	NT_SET(NETS_CONNECTING, "CONNECTING...");
	fd = socket(res->ai_family, res->ai_socktype, res->ai_protocol);
	if (fd < 0) NT_FAIL("COULD NOT OPEN A SOCKET (%d)", errno);
	if (connect(fd, res->ai_addr, res->ai_addrlen) < 0) NT_FAIL("COULD NOT REACH THE SERVER (%d)", errno);
	freeaddrinfo(res);
	res = NULL;
	fcntl(fd, F_SETFL, fcntl(fd, F_GETFL, 0) | O_NONBLOCK);
	if (!NT_LIVE()) goto done;

	/* 3) secure link (TLS).  The certificate is not checked: the server has no secrets and a 3DS has no
	 *    up-to-date list of trusted companies. */
	NT_SET(NETS_CONNECTING, "SECURE HANDSHAKE...");
#if MBEDTLS_VERSION_MAJOR >= 3 && defined(MBEDTLS_PSA_CRYPTO_C)
	psa_crypto_init();
#endif
	ret = mbedtls_ctr_drbg_seed(&drbg, nt_entropy, NULL, (const unsigned char *)"gt3ds", 5);
	if (ret) NT_FAIL("TLS: RANDOM SETUP FAILED (-0X%04X)", (unsigned)-ret);
	ret = mbedtls_ssl_config_defaults(&conf, MBEDTLS_SSL_IS_CLIENT, MBEDTLS_SSL_TRANSPORT_STREAM, MBEDTLS_SSL_PRESET_DEFAULT);
	if (ret) NT_FAIL("TLS: CONFIG FAILED (-0X%04X)", (unsigned)-ret);
	mbedtls_ssl_conf_authmode(&conf, MBEDTLS_SSL_VERIFY_NONE);
	mbedtls_ssl_conf_rng(&conf, mbedtls_ctr_drbg_random, &drbg);
#if MBEDTLS_VERSION_MAJOR > 3 || (MBEDTLS_VERSION_MAJOR == 3 && MBEDTLS_VERSION_MINOR >= 2)
	mbedtls_ssl_conf_max_tls_version(&conf, MBEDTLS_SSL_VERSION_TLS1_2);
#endif
	ret = mbedtls_ssl_setup(&ssl, &conf);
	if (ret) NT_FAIL("TLS: SETUP FAILED (-0X%04X)", (unsigned)-ret);
	mbedtls_ssl_set_hostname(&ssl, host);                  /* SNI: Cloudflare needs the name */
	mbedtls_ssl_set_bio(&ssl, &fd, nt_bio_send, nt_bio_recv, NULL);
	t0 = osGetTime();
	for (;;) {
		ret = mbedtls_ssl_handshake(&ssl);
		if (ret == 0) break;
		if (ret != MBEDTLS_ERR_SSL_WANT_READ && ret != MBEDTLS_ERR_SSL_WANT_WRITE)
			NT_FAIL("TLS HANDSHAKE FAILED (-0X%04X)", (unsigned)-ret);
		if (!NT_LIVE()) goto done;
		if (osGetTime() - t0 > 25000) NT_FAIL("TLS HANDSHAKE TIMED OUT");
		nt_wait(fd, ret == MBEDTLS_ERR_SSL_WANT_WRITE ? POLLOUT : POLLIN, 50);
	}

	/* 4) WebSocket upgrade */
	NT_SET(NETS_CONNECTING, "JOINING GAME...");
	ret = snprintf(req, sizeof(req),
	               "GET /ws HTTP/1.1\r\nHost: %s\r\nUpgrade: websocket\r\nConnection: Upgrade\r\n"
	               "Sec-WebSocket-Key: dGhlIHNhbXBsZSBub25jZQ==\r\nSec-WebSocket-Version: 13\r\nUser-Agent: gt3ds\r\n\r\n",
	               host);
	if (nt_write_all(&ssl, fd, (const u8 *)req, ret, gen) < 0) NT_FAIL("COULD NOT SEND TO THE SERVER");
	{
		int hend = -1;
		memset(rx, 0, sizeof(rx));
		t0 = osGetTime();
		while (hend < 0) {
			if (!NT_LIVE()) goto done;
			if (osGetTime() - t0 > 12000) NT_FAIL("SERVER DID NOT ANSWER");
			if (rxn >= (int)sizeof(rx) - 1) {
				/* DIAGNOSTIC: show what really came back = how many bytes, the first 8 as hex, then the first 16 as text */
				char hx[40], tx[20];
				int hl = 0;
				for (int i = 0; i < 8; i++) hl += snprintf(hx + hl, sizeof(hx) - (size_t)hl, "%02X ", (unsigned)rx[i]);
				for (int i = 0; i < 16; i++) tx[i] = (rx[i] >= 32 && rx[i] < 127) ? (char)rx[i] : '.';
				tx[16] = 0;
				NT_FAIL("BAD REPLY %dB %s%s", rxn, hx, tx);
			}
			ret = mbedtls_ssl_read(&ssl, rx + rxn, sizeof(rx) - 1 - (size_t)rxn);
			if (ret > 0) {
				rxn += ret;
				rx[rxn] = 0;
				/* look for the end of the headers byte by byte (strstr would stop at a stray zero byte) */
				for (int i = 0; i + 3 < rxn; i++)
					if (rx[i] == '\r' && rx[i + 1] == '\n' && rx[i + 2] == '\r' && rx[i + 3] == '\n') { hend = i + 4; break; }
			} else if (ret == MBEDTLS_ERR_SSL_WANT_READ || ret == MBEDTLS_ERR_SSL_WANT_WRITE) {
				nt_wait(fd, POLLIN, 50);
			} else {
				NT_FAIL("CONNECTION DROPPED (-0X%04X)", (unsigned)(ret < 0 ? -ret : ret));
			}
		}
		if (strncmp((char *)rx, "HTTP/1.1 101", 12) != 0)
			NT_FAIL("SERVER SAID %d - CHECK THE SERVER NAME", atoi((char *)rx + 9));
		memmove(rx, rx + hend, (size_t)(rxn - hend));
		rxn -= hend;
	}

	/* 5) connected.  The server sends a snapshot ~15 times a second.  Every round of this loop we send the
	 *    newest pose (plus any rip / throw), then take everything the library has and cut it into messages
	 *    for the game.  (One thread does all the TLS calls, so reading and writing never get in each other's way.) */
	NT_SET(NETS_ONLINE, "CONNECTED");
	wasOnline = true;
	g_nt.lastRx = (u32)osGetTime();
	for (;;) {
		if (!NT_LIVE()) break;

		/* send: one-shot events first, then the newest pose */
		for (int guard = 0; guard < 8; guard++) {
			u8 msg[NT_OUT_MAX];
			int n = 0;
			LightLock_Lock(&g_nt.lock);
			if (g_nt.outHead != g_nt.outTail) {
				NetOutMsg *m = &g_nt.outq[g_nt.outTail];
				n = m->len;
				memcpy(msg, m->d, (size_t)n);
				g_nt.outTail = (g_nt.outTail + 1) % NT_OUT_N;
			} else if (g_nt.poseFresh) {
				n = g_nt.poseLen;
				memcpy(msg, g_nt.pose, (size_t)n);
				g_nt.poseFresh = false;
			}
			LightLock_Unlock(&g_nt.lock);
			if (n <= 0) break;
			int fl = ws_make_frame(txb, msg, n, 2);
			if (nt_write_all(&ssl, fd, txb, fl, gen) < 0) NT_FAIL("CONNECTION LOST (SENDING)");
		}

		/* receive: take everything the library has, then cut it into WebSocket frames */
		for (;;) {
			if (rxn >= (int)sizeof(rx)) NT_FAIL("SERVER SENT TOO MUCH");
			ret = mbedtls_ssl_read(&ssl, rx + rxn, sizeof(rx) - (size_t)rxn);
			if (ret > 0) { rxn += ret; g_nt.lastRx = (u32)osGetTime(); }
			else if (ret == MBEDTLS_ERR_SSL_WANT_READ || ret == MBEDTLS_ERR_SSL_WANT_WRITE) break;
			else NT_FAIL("CONNECTION LOST (-0X%04X)", (unsigned)(ret < 0 ? -ret : ret));

			for (;;) {
				int op = 0, hl = 0, pl = 0;
				int fr = ws_peek_frame(rx, rxn, (int)sizeof(rx), &op, &hl, &pl);
				if (fr < 0) NT_FAIL("BAD FRAME FROM SERVER");
				if (fr == 0) break;
				if (op == 2 || op == 1) {
					if (g_nt.gen == gen) nt_push_in(rx + hl, pl);
				} else if (op == 8) {
					NT_FAIL("SERVER CLOSED THE CONNECTION");
				} else if (op == 9) {                           /* ping -> pong */
					int n = pl > 120 ? 120 : pl;
					int fl = ws_make_frame(txb, rx + hl, n, 10);
					if (nt_write_all(&ssl, fd, txb, fl, gen) < 0) NT_FAIL("CONNECTION LOST (SENDING)");
				}
				memmove(rx, rx + hl + pl, (size_t)(rxn - hl - pl));
				rxn -= hl + pl;
			}
		}
		nt_wait(fd, POLLIN, 5);
	}

done:
	if (wasOnline && fd >= 0 && !NT_LIVE()) {          /* polite goodbye when the player leaves (best effort) */
		static const u8 bye[2] = { 0x03, 0xE8 };
		int fl = ws_make_frame(txb, bye, 2, 8);
		mbedtls_ssl_write(&ssl, txb, (size_t)fl);
	}
	mbedtls_ssl_free(&ssl);
	mbedtls_ssl_config_free(&conf);
	mbedtls_ctr_drbg_free(&drbg);
	if (res) freeaddrinfo(res);
	if (fd >= 0) close(fd);
	if (g_nt.gen == gen) {
		if (g_nt.stop) g_nt.state = NETS_OFF;
		else if (g_nt.state != NETS_ERROR) nt_set(NETS_ERROR, "DISCONNECTED");
	}
	g_nt.threads--;
}
#endif /* HAVE_MBEDTLS */

static bool nt_start(const char *host, char *why, size_t whyN)
{
#ifndef HAVE_MBEDTLS
	(void)host;
	snprintf(why, whyN, "THIS BUILD HAS NO ONLINE SUPPORT (SEE SETUP)");
	return false;
#else
	if (!g_nt.lockInit) { LightLock_Init(&g_nt.lock); g_nt.lockInit = true; }
	if (!g_nt.socUp) {
		g_nt.socBuf = (u32 *)memalign(0x1000, 0x30000);
		if (!g_nt.socBuf || R_FAILED(socInit(g_nt.socBuf, 0x30000))) {
			free(g_nt.socBuf);
			g_nt.socBuf = NULL;
			snprintf(why, whyN, "NETWORK SERVICE FAILED TO START");
			return false;
		}
		g_nt.socUp = true;
	}
	if (!g_nt.psUp && R_SUCCEEDED(psInit())) g_nt.psUp = true;       /* the 3DS's random number generator */
	LightLock_Lock(&g_nt.lock);
	g_nt.gen++;                                   /* an older thread (if any) is ignored from now on and quits by itself */
	g_nt.inHead = g_nt.inTail = g_nt.outHead = g_nt.outTail = 0;
	g_nt.poseFresh = false;
	snprintf(g_nt.host, sizeof(g_nt.host), "%s", host);
	snprintf(g_nt.status, sizeof(g_nt.status), "STARTING...");
	g_nt.state = NETS_CONNECTING;
	g_nt.stop = 0;
	g_nt.lastRx = (u32)osGetTime();
	g_nt.startMs = g_nt.lastRx;
	g_nt.threads++;
	int gen = g_nt.gen;
	LightLock_Unlock(&g_nt.lock);
	s32 prio = 0x30;
	svcGetThreadPriority(&prio, CUR_THREAD_HANDLE);
	prio = (prio > 0x19) ? prio - 1 : prio;
	Thread t = threadCreate(nt_thread, (void *)(intptr_t)gen, 192 * 1024, prio, -2, true);
	if (!t) {
		g_nt.threads--;
		g_nt.state = NETS_OFF;
		snprintf(why, whyN, "COULD NOT START THE NETWORK THREAD");
		return false;
	}
	return true;
#endif
}

static void nt_stop(void)
{
	g_nt.gen++;                                   /* the thread (it may be waiting for the server) lets go by itself */
	if (g_nt.state != NETS_ERROR) g_nt.state = NETS_OFF;
}

/* called every frame while playing online: has the server gone quiet? */
static void nt_watchdog(void)
{
	if (!g_nt.lockInit) return;
	u32 now = (u32)osGetTime();
	if (g_nt.state == NETS_ONLINE && now - g_nt.lastRx > 10000u) {
		g_nt.gen++;                               /* the stuck thread is ignored from now on */
		nt_set(NETS_ERROR, "SERVER STOPPED ANSWERING");
	} else if (g_nt.state == NETS_CONNECTING && now - g_nt.startMs > 25000u) {
		g_nt.gen++;
		nt_set(NETS_ERROR, "TIMED OUT - NO ANSWER FROM THE SERVER");
	}
}

static void nt_shutdown(void)                  /* at exit */
{
	g_nt.stop = 1;
	g_nt.gen++;
	for (int i = 0; i < 150 && g_nt.threads > 0; i++) svcSleepThread(10000000LL);   /* wait up to 1.5 s */
	if (g_nt.threads <= 0) {
		if (g_nt.socUp) { socExit(); free(g_nt.socBuf); g_nt.socUp = false; }
		if (g_nt.psUp) { psExit(); g_nt.psUp = false; }
	}
}

static void net_send_rip(int slot);            /* defined with the game sync code below */
static void net_send_throw(int slot, V3 v);

/* ---------------------------------------------------------------------------
 *  Procedural textures (RGBA8, Morton-swizzled).  Sizes are 64x64 or smaller.
 * ------------------------------------------------------------------------- */
enum {
	T_CARPET, T_WALL, T_WALL2, T_CONC, T_CEIL, T_WHITE, T_SHADOW, T_FONT,
	T_FUR0,                      /* 6 fur skins   */
	T_FACE = T_FUR0 + 6,         /* painted face (transparent around it)   */
	T_FACE_M,                    /* the monster's face                     */
	NUM_TEX
};

static C3D_Tex g_tex[NUM_TEX];
static u32 g_lin[64 * 64];     /* linear texel scratch (row 0 = V 0)    */
static u32 g_swz[64 * 64];     /* swizzled (8x8 tiles, Morton) scratch  */
static u32 g_rng = 0x1234567u;

static u32 rnd(void) { g_rng = g_rng * 1664525u + 1013904223u; return g_rng >> 8; }
static int noise_i(int amp) { return (int)(rnd() % (u32)(2 * amp + 1)) - amp; }

/* GPU_RGBA8 texel = 0xRRGGBBAA */
static u32 rgba_a(int r, int g, int b, int a)
{
	r = clampi(r, 0, 255); g = clampi(g, 0, 255); b = clampi(b, 0, 255); a = clampi(a, 0, 255);
	return ((u32)r << 24) | ((u32)g << 16) | ((u32)b << 8) | (u32)a;
}
static u32 rgba(int r, int g, int b) { return rgba_a(r, g, b, 255); }

static void gen_carpet(void)         /* damp yellow-brown carpet */
{
	for (int y = 0; y < 64; y++)
		for (int x = 0; x < 64; x++) {
			int n = noise_i(9);
			int r = 146 + n, g = 124 + n, b = 62 + n / 2;
			if (((x / 16) + (y / 16)) & 1) { r -= 7; g -= 7; b -= 4; }
			if ((rnd() % 17u) == 0) { r -= 24; g -= 24; b -= 14; }
			g_lin[y * 64 + x] = rgba(r, g, b);
		}
}

static void gen_wallpaper(void)      /* yellow striped backrooms wallpaper */
{
	for (int y = 0; y < 64; y++)
		for (int x = 0; x < 64; x++) {
			int stripe = (x / 8) & 1;
			int r = stripe ? 216 : 204, g = stripe ? 194 : 183, b = stripe ? 94 : 84;
			int n = noise_i(5);
			if ((x % 8) == 0) { r -= 26; g -= 26; b -= 18; }
			if (((x * 7 + y * 13) % 97) < 2) { r -= 30; g -= 30; b -= 24; }   /* stains */
			g_lin[y * 64 + x] = rgba(r + n, g + n, b + n);
		}
}

static void gen_wallpaper2(void)     /* upstairs: older, greener paper with a dark band */
{
	for (int y = 0; y < 64; y++)
		for (int x = 0; x < 64; x++) {
			int n = noise_i(5);
			int r = 186, g = 184, b = 112;
			if (((x + y) / 8) & 1) { r -= 10; g -= 10; b -= 8; }
			if (y >= 44) { r = 112; g = 98; b = 62; }
			if (y == 43) { r = 70; g = 62; b = 40; }
			if (((x * 5 + y * 11) % 89) < 2) { r -= 34; g -= 34; b -= 26; }
			g_lin[y * 64 + x] = rgba(r + n, g + n, b + n);
		}
}

static void gen_concrete(void)       /* stairs, slabs and blocks */
{
	for (int y = 0; y < 64; y++)
		for (int x = 0; x < 64; x++) {
			int n = noise_i(8);
			int r = 152 + n, g = 150 + n, b = 142 + n;
			if ((x % 32) == 0 || (y % 32) == 0) { r -= 36; g -= 36; b -= 34; }
			if ((rnd() % 23u) == 0) { r -= 20; g -= 20; b -= 20; }
			g_lin[y * 64 + x] = rgba(r, g, b);
		}
}

static void gen_ceiling(void)        /* ceiling tiles, every other tile has a light panel */
{
	for (int y = 0; y < 64; y++)
		for (int x = 0; x < 64; x++) {
			int tx = x % 32, ty = y % 32, n = noise_i(3);
			int r = 226 + n, g = 224 + n, b = 208 + n;
			if (tx < 1 || ty < 1) { r = 150; g = 148; b = 136; }
			else if ((((x / 32) + (y / 32)) & 1) == 0 && tx >= 6 && tx < 26 && ty >= 8 && ty < 24) { r = 255; g = 255; b = 246; }
			g_lin[y * 64 + x] = rgba(r, g, b);
		}
}

static void gen_white(void)          /* 8x8 plain white (used for tint overlays) */
{
	for (int i = 0; i < 64; i++) g_lin[i] = rgba(255, 255, 255);
}

static void gen_shadow(void)         /* 32x32: soft black blob, alpha falls off */
{
	for (int y = 0; y < 32; y++)
		for (int x = 0; x < 32; x++) {
			float dx = ((float)x + 0.5f - 16.0f) / 16.0f, dy = ((float)y + 0.5f - 16.0f) / 16.0f;
			float d = sqrtf(dx * dx + dy * dy);
			float a = clampf(1.0f - d, 0.0f, 1.0f);
			a = a * (2.0f - a);
			g_lin[y * 32 + x] = rgba_a(0, 0, 0, (int)(a * 200.0f));
		}
}

static const char *k_furNames[6] = { "MONKE BROWN", "LAVA ORANGE", "ICE BLUE", "GOLD", "NEON GREEN", "GHOST WHITE" };
static const int k_furColors[6][3] = {
	{ 122, 78, 44 }, { 235, 92, 24 }, { 120, 200, 240 }, { 232, 184, 48 }, { 60, 235, 80 }, { 236, 240, 246 }
};

static void gen_fur(int skin)        /* 32x32: fur strands in the chosen colour */
{
	const int *c = k_furColors[skin];
	for (int y = 0; y < 32; y++)
		for (int x = 0; x < 32; x++) {
			int d = noise_i(9);
			if (((x * 2 + y * 3) % 9) < 2) d -= 38;
			if (((x + y * 5) % 13) == 0)   d += 30;
			if (y < 3) d -= 28;
			g_lin[y * 32 + x] = rgba(c[0] + d, c[1] + d, c[2] + d);
		}
}

/* ---- face texture (64x64).  Painted with soft-edged ellipses on a see-through background.
 *      (x, y) are 0..1 across the texture, y counted from the top.  The face patch (see
 *      build_geometry) wraps this around the front of the head, so eyes / nose / mouth cost
 *      one draw call instead of a pile of little spheres. ---- */
static void tx_px(int x, int y, float r, float g, float b, float a)      /* blend one colour over a texel */
{
	if (x < 0 || y < 0 || x >= 64 || y >= 64 || a <= 0.0f) return;
	u32 t = g_lin[y * 64 + x];
	float r0 = (float)((t >> 24) & 255u), g0 = (float)((t >> 16) & 255u), b0 = (float)((t >> 8) & 255u);
	float a0 = (float)(t & 255u) / 255.0f;
	float w0 = a0 * (1.0f - a), oa = a + w0;
	g_lin[y * 64 + x] = rgba_a((int)((r * a + r0 * w0) / oa + 0.5f), (int)((g * a + g0 * w0) / oa + 0.5f),
	                           (int)((b * a + b0 * w0) / oa + 0.5f), (int)(oa * 255.0f + 0.5f));
}

static void tx_ell(float cx, float cy, float rx, float ry, int r, int g, int b, float soft)
{
	int x0 = (int)((cx - rx) * 64.0f) - 1, x1 = (int)((cx + rx) * 64.0f) + 1;
	int y0 = (int)((cy - ry) * 64.0f) - 1, y1 = (int)((cy + ry) * 64.0f) + 1;
	for (int y = y0; y <= y1; y++)
		for (int x = x0; x <= x1; x++) {
			float nx = (((float)x + 0.5f) / 64.0f - cx) / rx, ny = (((float)y + 0.5f) / 64.0f - cy) / ry;
			float d = sqrtf(nx * nx + ny * ny);
			if (d >= 1.0f) continue;
			tx_px(x, y, (float)r, (float)g, (float)b, clampf((1.0f - d) / soft, 0.0f, 1.0f));
		}
}

static void tx_line(float x0, float y0, float x1, float y1, float rad, int r, int g, int b)
{
	for (int i = 0; i <= 24; i++) {
		float t = (float)i / 24.0f;
		tx_ell(x0 + (x1 - x0) * t, y0 + (y1 - y0) * t, rad, rad, r, g, b, 0.45f);
	}
}

static void gen_face(bool mon)
{
	for (int i = 0; i < 64 * 64; i++) g_lin[i] = rgba_a(70, 54, 44, 0);     /* see-through, but skin coloured so soft edges never go dark */
	tx_ell(0.50f, 0.40f, 0.47f, 0.27f, 52, 40, 34, 0.30f);                  /* dark mask round the eyes */
	if (mon) tx_ell(0.50f, 0.64f, 0.30f, 0.30f, 96, 62, 52, 0.28f);         /* muzzle */
	else     tx_ell(0.50f, 0.64f, 0.30f, 0.30f, 178, 140, 106, 0.28f);
	if (!mon) {                                                              /* heavy brow */
		tx_line(0.18f, 0.255f, 0.44f, 0.245f, 0.028f, 24, 18, 15);
		tx_line(0.56f, 0.245f, 0.82f, 0.255f, 0.028f, 24, 18, 15);
	} else {                                                                 /* angry brow */
		tx_line(0.16f, 0.21f, 0.44f, 0.31f, 0.034f, 20, 8, 6);
		tx_line(0.56f, 0.31f, 0.84f, 0.21f, 0.034f, 20, 8, 6);
	}
	for (int s = 0; s < 2; s++) {                                            /* eyes */
		float ex = s ? 0.684f : 0.316f, ey = 0.35f, dir = s ? -1.0f : 1.0f;
		if (!mon) {
			tx_ell(ex, ey, 0.092f, 0.082f, 246, 242, 228, 0.14f);            /* white */
			tx_ell(ex + dir * 0.012f, ey + 0.004f, 0.046f, 0.056f, 20, 14, 12, 0.16f);   /* pupil, looking a little inward */
			tx_ell(ex + dir * 0.012f - 0.012f, ey - 0.020f, 0.014f, 0.014f, 255, 255, 255, 0.40f);   /* glint */
		} else {
			tx_ell(ex, ey, 0.092f, 0.070f, 255, 232, 40, 0.14f);             /* glowing yellow */
			tx_ell(ex, ey + 0.002f, 0.014f, 0.062f, 20, 6, 4, 0.20f);        /* slit pupil */
		}
	}
	tx_ell(0.455f, 0.545f, 0.024f, 0.016f, 22, 16, 14, 0.30f);               /* nostrils */
	tx_ell(0.545f, 0.545f, 0.024f, 0.016f, 22, 16, 14, 0.30f);
	if (!mon) {                                                              /* small smile */
		tx_line(0.34f, 0.715f, 0.43f, 0.745f, 0.014f, 40, 24, 20);
		tx_line(0.43f, 0.745f, 0.57f, 0.745f, 0.014f, 40, 24, 20);
		tx_line(0.57f, 0.745f, 0.66f, 0.715f, 0.014f, 40, 24, 20);
	} else {                                                                 /* open mouth with fangs */
		tx_ell(0.50f, 0.745f, 0.20f, 0.085f, 70, 8, 12, 0.18f);
		static const float tx[5] = { 0.36f, 0.43f, 0.50f, 0.57f, 0.64f };
		for (int i = 0; i < 5; i++) {
			tx_ell(tx[i], 0.708f, 0.018f, 0.034f, 245, 240, 225, 0.25f);
			if (i != 2) tx_ell(tx[i], 0.783f, 0.016f, 0.030f, 245, 240, 225, 0.25f);
		}
	}
}

/* ---- 5x7 pixel font.  Cell 0 = solid block, cell 1 = blank, then k_fontChars. ---- */
static const char k_fontChars[] = "ABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789!?.,:-+/%'()<>=*#[]";
static const u8 k_font[][7] = {
	{ 0x0E, 0x11, 0x11, 0x1F, 0x11, 0x11, 0x11 }, /* A */
	{ 0x1E, 0x11, 0x11, 0x1E, 0x11, 0x11, 0x1E }, /* B */
	{ 0x0E, 0x11, 0x10, 0x10, 0x10, 0x11, 0x0E }, /* C */
	{ 0x1E, 0x11, 0x11, 0x11, 0x11, 0x11, 0x1E }, /* D */
	{ 0x1F, 0x10, 0x10, 0x1E, 0x10, 0x10, 0x1F }, /* E */
	{ 0x1F, 0x10, 0x10, 0x1E, 0x10, 0x10, 0x10 }, /* F */
	{ 0x0E, 0x11, 0x10, 0x17, 0x11, 0x11, 0x0E }, /* G */
	{ 0x11, 0x11, 0x11, 0x1F, 0x11, 0x11, 0x11 }, /* H */
	{ 0x0E, 0x04, 0x04, 0x04, 0x04, 0x04, 0x0E }, /* I */
	{ 0x07, 0x02, 0x02, 0x02, 0x02, 0x12, 0x0C }, /* J */
	{ 0x11, 0x12, 0x14, 0x18, 0x14, 0x12, 0x11 }, /* K */
	{ 0x10, 0x10, 0x10, 0x10, 0x10, 0x10, 0x1F }, /* L */
	{ 0x11, 0x1B, 0x15, 0x15, 0x11, 0x11, 0x11 }, /* M */
	{ 0x11, 0x19, 0x15, 0x13, 0x11, 0x11, 0x11 }, /* N */
	{ 0x0E, 0x11, 0x11, 0x11, 0x11, 0x11, 0x0E }, /* O */
	{ 0x1E, 0x11, 0x11, 0x1E, 0x10, 0x10, 0x10 }, /* P */
	{ 0x0E, 0x11, 0x11, 0x11, 0x15, 0x12, 0x0D }, /* Q */
	{ 0x1E, 0x11, 0x11, 0x1E, 0x14, 0x12, 0x11 }, /* R */
	{ 0x0F, 0x10, 0x10, 0x0E, 0x01, 0x01, 0x1E }, /* S */
	{ 0x1F, 0x04, 0x04, 0x04, 0x04, 0x04, 0x04 }, /* T */
	{ 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x0E }, /* U */
	{ 0x11, 0x11, 0x11, 0x11, 0x11, 0x0A, 0x04 }, /* V */
	{ 0x11, 0x11, 0x11, 0x15, 0x15, 0x1B, 0x11 }, /* W */
	{ 0x11, 0x11, 0x0A, 0x04, 0x0A, 0x11, 0x11 }, /* X */
	{ 0x11, 0x11, 0x0A, 0x04, 0x04, 0x04, 0x04 }, /* Y */
	{ 0x1F, 0x01, 0x02, 0x04, 0x08, 0x10, 0x1F }, /* Z */
	{ 0x0E, 0x11, 0x13, 0x15, 0x19, 0x11, 0x0E }, /* 0 */
	{ 0x04, 0x0C, 0x04, 0x04, 0x04, 0x04, 0x0E }, /* 1 */
	{ 0x0E, 0x11, 0x01, 0x02, 0x04, 0x08, 0x1F }, /* 2 */
	{ 0x1E, 0x01, 0x01, 0x0E, 0x01, 0x01, 0x1E }, /* 3 */
	{ 0x02, 0x06, 0x0A, 0x12, 0x1F, 0x02, 0x02 }, /* 4 */
	{ 0x1F, 0x10, 0x1E, 0x01, 0x01, 0x11, 0x0E }, /* 5 */
	{ 0x0E, 0x10, 0x10, 0x1E, 0x11, 0x11, 0x0E }, /* 6 */
	{ 0x1F, 0x01, 0x02, 0x04, 0x08, 0x08, 0x08 }, /* 7 */
	{ 0x0E, 0x11, 0x11, 0x0E, 0x11, 0x11, 0x0E }, /* 8 */
	{ 0x0E, 0x11, 0x11, 0x0F, 0x01, 0x01, 0x0E }, /* 9 */
	{ 0x04, 0x04, 0x04, 0x04, 0x04, 0x00, 0x04 }, /* ! */
	{ 0x0E, 0x11, 0x01, 0x02, 0x04, 0x00, 0x04 }, /* ? */
	{ 0x00, 0x00, 0x00, 0x00, 0x00, 0x0C, 0x0C }, /* . */
	{ 0x00, 0x00, 0x00, 0x00, 0x0C, 0x04, 0x08 }, /* , */
	{ 0x00, 0x0C, 0x0C, 0x00, 0x0C, 0x0C, 0x00 }, /* : */
	{ 0x00, 0x00, 0x00, 0x1F, 0x00, 0x00, 0x00 }, /* - */
	{ 0x00, 0x04, 0x04, 0x1F, 0x04, 0x04, 0x00 }, /* + */
	{ 0x01, 0x01, 0x02, 0x04, 0x08, 0x10, 0x10 }, /* / */
	{ 0x19, 0x19, 0x02, 0x04, 0x08, 0x13, 0x13 }, /* % */
	{ 0x04, 0x04, 0x08, 0x00, 0x00, 0x00, 0x00 }, /* ' */
	{ 0x02, 0x04, 0x08, 0x08, 0x08, 0x04, 0x02 }, /* ( */
	{ 0x08, 0x04, 0x02, 0x02, 0x02, 0x04, 0x08 }, /* ) */
	{ 0x02, 0x04, 0x08, 0x10, 0x08, 0x04, 0x02 }, /* < */
	{ 0x08, 0x04, 0x02, 0x01, 0x02, 0x04, 0x08 }, /* > */
	{ 0x00, 0x00, 0x1F, 0x00, 0x1F, 0x00, 0x00 }, /* = */
	{ 0x00, 0x15, 0x0E, 0x1F, 0x0E, 0x15, 0x00 }, /* * */
	{ 0x0A, 0x1F, 0x0A, 0x0A, 0x1F, 0x0A, 0x00 }, /* # */
	{ 0x0E, 0x08, 0x08, 0x08, 0x08, 0x08, 0x0E }, /* [ */
	{ 0x0E, 0x02, 0x02, 0x02, 0x02, 0x02, 0x0E }, /* ] */
};

static int font_cell(char c)
{
	if (c == ' ') return 1;
	if (c >= 'a' && c <= 'z') c = (char)(c - 'a' + 'A');
	const char *p = strchr(k_fontChars, c);
	if (!p || c == 0) p = strchr(k_fontChars, '?');
	return (int)(p - k_fontChars) + 2;
}

static void gen_font(void)           /* 64x64 atlas: 8x8 cells, 8 per row */
{
	for (int i = 0; i < 64 * 64; i++) g_lin[i] = rgba_a(255, 255, 255, 0);
	for (int y = 0; y < 8; y++) for (int x = 0; x < 8; x++) g_lin[y * 64 + x] = rgba(255, 255, 255);   /* cell 0 */
	int n = (int)strlen(k_fontChars);
	for (int i = 0; i < n; i++) {
		int cell = i + 2, ox = (cell % 8) * 8, oy = (cell / 8) * 8;
		for (int y = 0; y < 7; y++)
			for (int x = 0; x < 5; x++)
				if (k_font[i][y] & (1u << (4 - x))) g_lin[(oy + y) * 64 + ox + x] = rgba(255, 255, 255);
	}
}

/* Morton (Z-order) index inside one 8x8 tile */
static u32 morton8(u32 x, u32 y)
{
	return (x & 1u) | ((y & 1u) << 1) | ((x & 2u) << 1) |
	       ((y & 2u) << 2) | ((x & 4u) << 2) | ((y & 4u) << 3);
}

/* linear (row-major) RGBA8 -> PICA200 tiled layout */
static void swizzle_rgba8(u32 *dst, const u32 *src, int w, int h)
{
	int tilesX = w / 8, tilesY = h / 8;
	for (int ty = 0; ty < tilesY; ty++)
		for (int tx = 0; tx < tilesX; tx++) {
			u32 *tile = dst + (u32)(ty * tilesX + tx) * 64u;
			for (int y = 0; y < 8; y++)
				for (int x = 0; x < 8; x++)
					tile[morton8((u32)x, (u32)y)] = src[(ty * 8 + y) * w + (tx * 8 + x)];
		}
}

static bool upload_texture(int idx, int w, int h, bool smooth)
{
	swizzle_rgba8(g_swz, g_lin, w, h);
	C3D_Tex *t = &g_tex[idx];
	if (!C3D_TexInit(t, (u16)w, (u16)h, GPU_RGBA8)) return false;
	C3D_TexUpload(t, g_swz);
	if (smooth) {
		C3D_TexSetFilter(t, GPU_LINEAR, GPU_LINEAR);
		C3D_TexSetWrap(t, GPU_CLAMP_TO_EDGE, GPU_CLAMP_TO_EDGE);
	} else {
		C3D_TexSetFilter(t, GPU_NEAREST, idx == T_FONT ? GPU_NEAREST : GPU_LINEAR);
		C3D_TexSetWrap(t, GPU_REPEAT, GPU_REPEAT);
	}
	return true;
}

static bool build_textures(void)
{
	bool ok = true;
	gen_carpet();     ok &= upload_texture(T_CARPET, 64, 64, false);
	gen_wallpaper();  ok &= upload_texture(T_WALL, 64, 64, false);
	gen_wallpaper2(); ok &= upload_texture(T_WALL2, 64, 64, false);
	gen_concrete();   ok &= upload_texture(T_CONC, 64, 64, false);
	gen_ceiling();    ok &= upload_texture(T_CEIL, 64, 64, false);
	gen_white();      ok &= upload_texture(T_WHITE, 8, 8, false);
	gen_shadow();     ok &= upload_texture(T_SHADOW, 32, 32, true);
	gen_font();       ok &= upload_texture(T_FONT, 64, 64, false);
	for (int i = 0; i < 6; i++) { gen_fur(i); ok &= upload_texture(T_FUR0 + i, 32, 32, false); }
	gen_face(false);  ok &= upload_texture(T_FACE, 64, 64, true);
	gen_face(true);   ok &= upload_texture(T_FACE_M, 64, 64, true);
	return ok;
}

/* ---------------------------------------------------------------------------
 *  Level.  Three storeys of 12 x 12 cells (3 m each), described by ASCII maps:
 *     '#' wall   '.' floor   ' ' void (no floor: open to the level below)
 *     'p' pillar 'b' block   'n' crawl hole through a wall (1.1 m tall tunnel)
 *  Ramps (two of them) connect the storeys.  Everything becomes solid boxes
 *  (the ramps are boxes tilted about the X axis).
 * ------------------------------------------------------------------------- */
#define NUM_LVL   3
#define LVL_H     3.6f                 /* floor to floor                    */
#define SLAB      0.3f                 /* floor slab thickness              */
#define AIR_H     (LVL_H - SLAB)       /* free height inside a storey       */
#define MAP_W     12
#define MAP_H     12
#define NCELL     (MAP_W * MAP_H)
#define NNODE     (NUM_LVL * NCELL)
#define CELL      3.0f
#define HOLE_H    1.15f                /* crawl hole height                 */
#define HOLE_W    1.2f                 /* crawl hole width                  */

static const char *k_lvl[NUM_LVL][MAP_H] = {
	{ /* ground floor */
		"############",
		"#....#.....#",
		"#.##.#.b...#",
		"#.#.....##.#",
		"#.#.....#..#",
		"#.n.....#.##",
		"#.#.....n..#",
		"#.#.....#.##",
		"#.#...p.#..#",
		"#...nn..#.##",
		"#.#.p.#...##",
		"############",
	},
	{ /* first floor: balcony ring, bridge, east room */
		"############",
		"######     #",
		"######     #",
		"############",
		"####....####",
		"####   ....#",
		"####   .#..#",
		"####....#..#",
		"#########..#",
		"############",
		"############",
		"############",
	},
	{ /* second floor: the tower */
		"############",
		"############",
		"############",
		"#########..#",
		"####    #..#",
		"####    ## #",
		"####    ## #",
		"####    ####",
		"############",
		"############",
		"############",
		"############",
	}
};

/* a ramp climbs 3 cells along Z: cells A,B,C on level lvl, exit cell D on lvl+1.
 * dz = -1 climbs toward -Z (north), +1 toward +Z. */
typedef struct { int lvl, cx, czA, dz; } RampDef;
#define NUM_RAMPS 2
static const RampDef k_ramps[NUM_RAMPS] = { { 0, 4, 7, -1 }, { 1, 10, 7, -1 } };

static char map_ch(int L, int cx, int cz)
{
	if (L < 0 || L >= NUM_LVL || cx < 0 || cz < 0 || cx >= MAP_W || cz >= MAP_H) return '#';
	return k_lvl[L][cz][cx];
}
static float lvl_y(int L)     { return (float)L * LVL_H; }
static float cell_x(float cx) { return (cx - (float)MAP_W * 0.5f + 0.5f) * CELL; }
static float cell_z(float cz) { return (cz - (float)MAP_H * 0.5f + 0.5f) * CELL; }

typedef struct {
	V3    c;          /* centre                                   */
	V3    h;          /* half extents (local)                     */
	float cs, sn;     /* cos / sin of the X-axis tilt             */
	int   tex, tTop, tBot;   /* side / top / bottom texture (-1 = side texture) */
	float tile;       /* metres per texture repeat                */
	float br;         /* bounding-sphere radius (quick reject)    */
} Solid;

#define MAX_SOLIDS 200
static Solid g_solids[MAX_SOLIDS];
static int   g_nSolids;

static void add_solid(int tex, int tTop, int tBot, float cx, float cy, float cz,
                      float hx, float hy, float hz, float angle, float tile)
{
	if (g_nSolids >= MAX_SOLIDS) return;
	Solid *s = &g_solids[g_nSolids++];
	s->c = v3(cx, cy, cz);
	s->h = v3(hx, hy, hz);
	s->cs = cosf(angle);
	s->sn = sinf(angle);
	s->tex = tex; s->tTop = tTop; s->tBot = tBot;
	s->tile = tile;
	s->br = sqrtf(hx * hx + hy * hy + hz * hz);
}

/* ---------------------------------------------------------------------------
 *  Collision broad-phase.  For every 3 m cell of the map this keeps the list of solids that
 *  can touch a ball (up to GRID_PAD in size) whose centre is in that cell.  A collision test
 *  then looks at a handful of solids instead of all of them.  The answers are exactly the
 *  same as testing everything - the lists only leave out solids that are too far to matter.
 * ------------------------------------------------------------------------- */
#define GRID_PAD   0.8f
#define GRID_POOL  12000
static short g_gridPool[GRID_POOL];
static short g_gridStart[MAP_H][MAP_W], g_gridCnt[MAP_H][MAP_W];
static short g_allSolids[MAX_SOLIDS];
static bool  g_gridOK = false;

static void build_grid(void)
{
	int total = 0;
	g_gridOK = true;
	for (int i = 0; i < MAX_SOLIDS; i++) g_allSolids[i] = (short)i;
	for (int cz = 0; cz < MAP_H; cz++)
		for (int cx = 0; cx < MAP_W; cx++) {
			/* the outermost cells reach out to infinity, so a ball outside the map is still covered */
			float x0 = (cx == 0) ? -1e9f : ((float)cx - (float)MAP_W * 0.5f) * CELL;
			float x1 = (cx == MAP_W - 1) ? 1e9f : ((float)cx + 1.0f - (float)MAP_W * 0.5f) * CELL;
			float z0 = (cz == 0) ? -1e9f : ((float)cz - (float)MAP_H * 0.5f) * CELL;
			float z1 = (cz == MAP_H - 1) ? 1e9f : ((float)cz + 1.0f - (float)MAP_H * 0.5f) * CELL;
			g_gridStart[cz][cx] = (short)total;
			int n = 0;
			for (int i = 0; i < g_nSolids; i++) {
				const Solid *so = &g_solids[i];
				float ex = so->h.x;                                              /* footprint of the (tilted) box */
				float ez = fabsf(so->sn) * so->h.y + fabsf(so->cs) * so->h.z;
				if (so->c.x + ex + GRID_PAD < x0 || so->c.x - ex - GRID_PAD > x1) continue;
				if (so->c.z + ez + GRID_PAD < z0 || so->c.z - ez - GRID_PAD > z1) continue;
				if (total >= GRID_POOL) { g_gridOK = false; return; }           /* never happens; falls back to testing everything */
				g_gridPool[total++] = (short)i;
				n++;
			}
			g_gridCnt[cz][cx] = (short)n;
		}
}

/* the solids worth testing for a ball centred at p */
static inline int grid_list(V3 p, const short **out)
{
	if (!g_gridOK) { *out = g_allSolids; return g_nSolids; }
	int cx = clampi((int)floorf(p.x / CELL + (float)MAP_W * 0.5f), 0, MAP_W - 1);
	int cz = clampi((int)floorf(p.z / CELL + (float)MAP_H * 0.5f), 0, MAP_H - 1);
	*out = &g_gridPool[g_gridStart[cz][cx]];
	return g_gridCnt[cz][cx];
}

/* greedy rectangle merge of a cell mask -> few big boxes */
static void merge_rects(bool m[MAP_H][MAP_W], int L, int kind)
{
	static bool done[MAP_H][MAP_W];
	memset(done, 0, sizeof(done));
	for (int cz = 0; cz < MAP_H; cz++)
		for (int cx = 0; cx < MAP_W; cx++) {
			if (!m[cz][cx] || done[cz][cx]) continue;
			int w = 1, h = 1;
			while (cx + w < MAP_W && m[cz][cx + w] && !done[cz][cx + w]) w++;
			for (;;) {
				if (cz + h >= MAP_H) break;
				bool ok = true;
				for (int i = 0; i < w; i++) if (!m[cz + h][cx + i] || done[cz + h][cx + i]) ok = false;
				if (!ok) break;
				h++;
			}
			for (int j = 0; j < h; j++) for (int i = 0; i < w; i++) done[cz + j][cx + i] = true;
			float px = cell_x((float)cx + (float)(w - 1) * 0.5f), pz = cell_z((float)cz + (float)(h - 1) * 0.5f);
			float hx = (float)w * CELL * 0.5f, hz = (float)h * CELL * 0.5f;
			float yL = lvl_y(L);
			if (kind == 0) {                                   /* wall block */
				float yb = (L == 0) ? 0.0f : yL - SLAB, yt = yL + AIR_H;
				add_solid(L == 0 ? T_WALL : T_WALL2, T_CEIL, T_CEIL, px, (yb + yt) * 0.5f, pz, hx, (yt - yb) * 0.5f, hz, 0.0f, 2.0f);
			} else {                                           /* floor slab */
				add_solid(T_CONC, T_CARPET, T_CEIL, px, yL - SLAB * 0.5f, pz, hx, SLAB * 0.5f, hz, 0.0f, 2.0f);
			}
		}
}

static void build_level(void)
{
	static bool mask[MAP_H][MAP_W];
	g_nSolids = 0;
	float W = (float)MAP_W * CELL, Hh = (float)MAP_H * CELL;
	add_solid(T_CONC, T_CARPET, T_CONC, 0.0f, -0.5f, 0.0f, W * 0.5f + 1.0f, 0.5f, Hh * 0.5f + 1.0f, 0.0f, 2.0f);   /* floor */
	float topY = lvl_y(NUM_LVL - 1) + AIR_H;
	add_solid(T_CONC, T_CONC, T_CEIL, 0.0f, topY + 0.3f, 0.0f, W * 0.5f + 1.0f, 0.3f, Hh * 0.5f + 1.0f, 0.0f, 2.0f); /* top cap */

	for (int L = 0; L < NUM_LVL; L++) {
		for (int cz = 0; cz < MAP_H; cz++) for (int cx = 0; cx < MAP_W; cx++) mask[cz][cx] = (map_ch(L, cx, cz) == '#');
		merge_rects(mask, L, 0);
		if (L > 0) {
			for (int cz = 0; cz < MAP_H; cz++)
				for (int cx = 0; cx < MAP_W; cx++) {
					char ch = map_ch(L, cx, cz);
					mask[cz][cx] = (ch != '#' && ch != ' ');
				}
			merge_rects(mask, L, 1);
		}
		float yL = lvl_y(L);
		int wallTex = (L == 0) ? T_WALL : T_WALL2;
		for (int cz = 0; cz < MAP_H; cz++)
			for (int cx = 0; cx < MAP_W; cx++) {
				char ch = map_ch(L, cx, cz);
				float px = cell_x((float)cx), pz = cell_z((float)cz);
				if (ch == 'p') {
					add_solid(wallTex, T_CEIL, T_CEIL, px + 0.9f, yL + AIR_H * 0.5f, pz + 0.9f, 0.35f, AIR_H * 0.5f, 0.35f, 0.0f, 1.5f);
				} else if (ch == 'b') {
					add_solid(T_CONC, -1, -1, px, yL + 0.6f, pz, 0.8f, 0.6f, 0.8f, 0.0f, 1.5f);
				} else if (ch == 'n') {                        /* wall with a small tunnel through it */
					bool alongX = (map_ch(L, cx - 1, cz) != '#' && map_ch(L, cx + 1, cz) != '#');
					float hh = CELL * 0.5f, hw = HOLE_W * 0.5f, sideW = (hh - hw) * 0.5f;
					float topH = (AIR_H - HOLE_H) * 0.5f;
					add_solid(wallTex, T_CEIL, T_CEIL, px, yL + HOLE_H + topH, pz, hh, topH, hh, 0.0f, 2.0f);
					if (alongX) {
						add_solid(wallTex, T_CEIL, T_CEIL, px, yL + HOLE_H * 0.5f, pz - hw - sideW, hh, HOLE_H * 0.5f, sideW, 0.0f, 2.0f);
						add_solid(wallTex, T_CEIL, T_CEIL, px, yL + HOLE_H * 0.5f, pz + hw + sideW, hh, HOLE_H * 0.5f, sideW, 0.0f, 2.0f);
					} else {
						add_solid(wallTex, T_CEIL, T_CEIL, px - hw - sideW, yL + HOLE_H * 0.5f, pz, sideW, HOLE_H * 0.5f, hh, 0.0f, 2.0f);
						add_solid(wallTex, T_CEIL, T_CEIL, px + hw + sideW, yL + HOLE_H * 0.5f, pz, sideW, HOLE_H * 0.5f, hh, 0.0f, 2.0f);
					}
				}
			}
	}

	for (int r = 0; r < NUM_RAMPS; r++) {                      /* ramps: tilted planks */
		const RampDef *rp = &k_ramps[r];
		float run = 3.0f * CELL, rise = LVL_H;
		float ang = atanf(rise / run) * (rp->dz < 0 ? 1.0f : -1.0f);
		float cs = cosf(ang), sn = sinf(ang);
		float hy = 0.25f, hz = 0.5f * sqrtf(run * run + rise * rise);
		float z0 = cell_z((float)rp->czA) - (float)rp->dz * CELL * 0.5f;
		float zm = z0 + (float)rp->dz * run * 0.5f;
		V3 n = v3(0.0f, cs, sn);
		V3 mid = v3(cell_x((float)rp->cx), lvl_y(rp->lvl) + rise * 0.5f, zm);
		V3 c = v3sub(mid, v3mul(n, hy));
		add_solid(T_CONC, -1, -1, c.x, c.y, c.z, CELL * 0.5f, hy, hz, ang, 2.0f);
	}
	build_grid();
}

/* local -> world rotation about X (and its inverse), used by solids */
static inline V3 rotx(V3 p, float cs, float sn) { return v3(p.x, p.y * cs - p.z * sn, p.y * sn + p.z * cs); }
static inline V3 rotx_inv(V3 p, float cs, float sn) { return v3(p.x, p.y * cs + p.z * sn, -p.y * sn + p.z * cs); }

/* Sphere vs (possibly tilted) box. Returns true on overlap with the outward
 * push direction n and penetration depth pen. */
static bool sphere_vs_solid(const Solid *s, V3 p, float r, V3 *outN, float *outPen)
{
	V3 dc = v3sub(p, s->c);
	float rr = s->br + r;
	if (v3dot(dc, dc) > rr * rr) return false;           /* quick reject */
	V3 q = rotx_inv(dc, s->cs, s->sn);
	V3 cl = v3(clampf(q.x, -s->h.x, s->h.x), clampf(q.y, -s->h.y, s->h.y), clampf(q.z, -s->h.z, s->h.z));
	V3 d = v3sub(q, cl);
	float d2 = v3dot(d, d);
	V3 nl;
	float pen;
	if (d2 > r * r) return false;
	if (d2 > 1e-10f) {
		float dist = sqrtf(d2);
		nl = v3mul(d, 1.0f / dist);
		pen = r - dist;
	} else {                                   /* centre inside the box */
		float px = s->h.x - fabsf(q.x), py = s->h.y - fabsf(q.y), pz = s->h.z - fabsf(q.z);
		if (px <= py && px <= pz)  { nl = v3(signf(q.x), 0, 0); pen = px + r; }
		else if (py <= pz)         { nl = v3(0, signf(q.y), 0); pen = py + r; }
		else                       { nl = v3(0, 0, signf(q.z)); pen = pz + r; }
	}
	*outN = rotx(nl, s->cs, s->sn);
	*outPen = pen;
	return true;
}

/* Push a sphere out of all solids. Returns true if it touched anything. */
static bool resolve_sphere(V3 *p, float r, V3 *nOut)
{
	bool hit = false;
	float bestPen = 0.0f;
	V3 bestN = v3(0, 1, 0);
	for (int it = 0; it < 4; it++) {
		bool any = false;
		const short *lst; int ln = grid_list(*p, &lst);
		for (int li = 0; li < ln; li++) {
			V3 n; float pen;
			if (sphere_vs_solid(&g_solids[lst[li]], *p, r, &n, &pen)) {
				*p = v3add(*p, v3mul(n, pen));
				any = hit = true;
				if (pen > bestPen) { bestPen = pen; bestN = n; }
			}
		}
		if (!any) break;
	}
	if (hit && nOut) *nOut = bestN;
	return hit;
}

/* Is there clear air all along the straight line a -> b?  (3D, solid based) */
static bool los(V3 a, V3 b)
{
	V3 d = v3sub(b, a);
	int n = (int)(v3len(d) / 0.25f) + 1;
	for (int i = 1; i < n; i++) {
		V3 p = v3add(a, v3mul(d, (float)i / (float)n)), nn;
		float pen;
		const short *lst; int ln = grid_list(p, &lst);
		for (int k = 0; k < ln; k++)
			if (sphere_vs_solid(&g_solids[lst[k]], p, 0.04f, &nn, &pen)) return false;
	}
	return true;
}

/* Highest top surface directly below p (used for drop shadows). */
static bool ground_below(V3 p, float *outY, V3 *outN)
{
	bool found = false;
	float bestY = -1e9f;
	V3 bestN = v3(0, 1, 0);
	const short *lst; int ln = grid_list(p, &lst);
	for (int li = 0; li < ln; li++) {
		const Solid *s = &g_solids[lst[li]];
		if (s->cs < 0.3f) continue;
		V3 q0 = rotx_inv(v3sub(p, s->c), s->cs, s->sn);
		float t = (q0.y - s->h.y) / s->cs;            /* distance down to the top plane */
		if (t < -0.05f) continue;                      /* plane is above us */
		float qz = q0.z + t * s->sn;
		if (fabsf(q0.x) > s->h.x || fabsf(qz) > s->h.z) continue;
		float y = p.y - t;
		if (y > bestY) { bestY = y; bestN = rotx(v3(0, 1, 0), s->cs, s->sn); found = true; }
	}
	if (found) { *outY = bestY; *outN = bestN; }
	return found;
}

/* ---------------------------------------------------------------------------
 *  Navigation graph for the bots: one node per walkable cell per storey.
 *  Ramp cells only connect along the ramp, the ramp top links to the next storey.
 * ------------------------------------------------------------------------- */
static short g_adj[NNODE][5];
static unsigned char g_nadj[NNODE];
static float g_nodeY[NNODE];
static bool  g_nodeOK[NNODE], g_nodeRamp[NNODE], g_nodeReach[NNODE];

static int  node_id(int L, int cx, int cz) { return L * NCELL + cz * MAP_W + cx; }
static V3   node_pos(int n)
{
	int c = n % NCELL;
	return v3(cell_x((float)(c % MAP_W)), g_nodeY[n], cell_z((float)(c / MAP_W)));
}

static void add_edge(int a, int b)
{
	if (a < 0 || b < 0 || a >= NNODE || b >= NNODE || !g_nodeOK[a] || !g_nodeOK[b]) return;
	for (int i = 0; i < g_nadj[a]; i++) if (g_adj[a][i] == b) return;
	if (g_nadj[a] < 5 && g_nadj[b] < 5) {
		g_adj[a][g_nadj[a]++] = (short)b;
		g_adj[b][g_nadj[b]++] = (short)a;
	}
}

static void bfs(int from, int *dist)
{
	static int q[NNODE];
	for (int i = 0; i < NNODE; i++) dist[i] = 9999;
	int qh = 0, qt = 0;
	dist[from] = 0; q[qt++] = from;
	while (qh < qt) {
		int c = q[qh++];
		for (int k = 0; k < g_nadj[c]; k++) {
			int n = g_adj[c][k];
			if (dist[n] > dist[c] + 1) { dist[n] = dist[c] + 1; q[qt++] = n; }
		}
	}
}

static int step_down(int from, const int *dist)
{
	int best = from;
	for (int k = 0; k < g_nadj[from]; k++) {
		int n = g_adj[from][k];
		if (dist[n] < dist[best]) best = n;
	}
	return best;
}

static void build_nav(void)
{
	memset(g_nadj, 0, sizeof(g_nadj));
	memset(g_nodeRamp, 0, sizeof(g_nodeRamp));
	for (int L = 0; L < NUM_LVL; L++)
		for (int cz = 0; cz < MAP_H; cz++)
			for (int cx = 0; cx < MAP_W; cx++) {
				int n = node_id(L, cx, cz);
				char ch = map_ch(L, cx, cz);
				g_nodeOK[n] = (ch == '.' || ch == 'p');
				g_nodeY[n] = lvl_y(L);
			}
	for (int r = 0; r < NUM_RAMPS; r++)
		for (int i = 0; i < 3; i++) {
			const RampDef *rp = &k_ramps[r];
			int n = node_id(rp->lvl, rp->cx, rp->czA + i * rp->dz);
			g_nodeRamp[n] = true;
			g_nodeY[n] = lvl_y(rp->lvl) + ((float)i + 0.5f) / 3.0f * LVL_H;
		}
	for (int L = 0; L < NUM_LVL; L++)
		for (int cz = 0; cz < MAP_H; cz++)
			for (int cx = 0; cx < MAP_W; cx++) {
				int a = node_id(L, cx, cz);
				if (!g_nodeOK[a] || g_nodeRamp[a]) continue;
				if (cx + 1 < MAP_W) { int b = node_id(L, cx + 1, cz); if (!g_nodeRamp[b]) add_edge(a, b); }
				if (cz + 1 < MAP_H) { int b = node_id(L, cx, cz + 1); if (!g_nodeRamp[b]) add_edge(a, b); }
			}
	for (int r = 0; r < NUM_RAMPS; r++) {
		const RampDef *rp = &k_ramps[r];
		int cell[3];
		for (int i = 0; i < 3; i++) cell[i] = node_id(rp->lvl, rp->cx, rp->czA + i * rp->dz);
		add_edge(node_id(rp->lvl, rp->cx, rp->czA - rp->dz), cell[0]);
		add_edge(cell[0], cell[1]);
		add_edge(cell[1], cell[2]);
		add_edge(cell[2], node_id(rp->lvl + 1, rp->cx, rp->czA + 3 * rp->dz));
	}
	static int dist[NNODE];
	int start = node_id(0, 5, 5);
	bfs(start, dist);
	for (int n = 0; n < NNODE; n++) g_nodeReach[n] = g_nodeOK[n] && dist[n] < 9999;
}

/* the walkable node a position belongs to (nearest by floor height in its cell) */
static int node_of(V3 p)
{
	int cx = clampi((int)floorf(p.x / CELL + (float)MAP_W * 0.5f), 0, MAP_W - 1);
	int cz = clampi((int)floorf(p.z / CELL + (float)MAP_H * 0.5f), 0, MAP_H - 1);
	float feet = p.y - 0.65f;
	for (int ring = 0; ring < 3; ring++) {
		int best = -1;
		float bd = 1e9f;
		for (int dz = -ring; dz <= ring; dz++)
			for (int dx = -ring; dx <= ring; dx++) {
				if (ring > 0 && abs(dx) != ring && abs(dz) != ring) continue;
				int x = cx + dx, z = cz + dz;
				if (x < 0 || z < 0 || x >= MAP_W || z >= MAP_H) continue;
				for (int L = 0; L < NUM_LVL; L++) {
					int n = node_id(L, x, z);
					if (!g_nodeReach[n]) continue;
					float dy = feet - g_nodeY[n];
					float d = (float)(dx * dx + dz * dz) * 9.0f + dy * dy;
					if (d < bd) { bd = d; best = n; }
				}
			}
		if (best >= 0) return best;
	}
	return node_id(0, 5, 5);
}

static int random_node(void)       /* walkable, reachable, not on a ramp */
{
	for (int t = 0; t < 600; t++) {
		int n = rand() % NNODE;
		if (g_nodeReach[n] && !g_nodeRamp[n]) return n;
	}
	return node_id(0, 5, 5);
}

/* ---------------------------------------------------------------------------
 *  Geometry -> one vertex buffer in linear memory (static part + two dynamic
 *  parts that are rewritten every frame: top-screen HUD and bottom-screen UI)
 * ------------------------------------------------------------------------- */
typedef struct { float x, y, z, u, v, r, g, b, a; } Vertex;

#define MAX_STATIC_VERTS 7600
#define HUD_VERTS        3600
#define UI_VERTS         4600
static Vertex g_cpuVerts[MAX_STATIC_VERTS];
static int    g_nVerts;
static Vertex *g_vbo;
static int    g_texStart[NUM_TEX], g_texCount[NUM_TEX];
static int    g_cubeStart, g_quadStart, g_ringStart;
static int    g_faceStart, g_faceCount;               /* the face patch drawn on the front of every head */
static int    g_sphereStart[3], g_sphereCount[3];     /* 3 levels of detail: smooth, medium, rough */
static int    g_hudStart, g_uiStart;

static float shade_for_normal(V3 n)
{
	V3 l = v3norm(v3(0.35f, 0.85f, 0.40f));
	float d = v3dot(n, l);
	return 0.80f + 0.20f * (d > 0.0f ? d : 0.0f);      /* flat, office-style lighting */
}

static void push_quad(const Vertex q[4])
{
	static const int idx[6] = { 0, 1, 2, 0, 2, 3 };
	if (g_nVerts + 6 > MAX_STATIC_VERTS) return;
	for (int i = 0; i < 6; i++) g_cpuVerts[g_nVerts++] = q[idx[i]];
}

static int face_tex(const Solid *s, int a, int sg)
{
	if (a == 1) {
		int t = (sg > 0) ? s->tTop : s->tBot;
		if (t >= 0) return t;
	}
	return s->tex;
}

/* One box.  UVs follow world metres so patterns stay a constant size.  When a
 * solid is given only the faces that use texture onlyTex are written. */
static void emit_box(V3 c, V3 hv, float cs, float sn, float tile, bool worldUV, const Solid *sol, int onlyTex)
{
	float h[3] = { hv.x, hv.y, hv.z };
	float cen[3] = { c.x, c.y, c.z };
	for (int a = 0; a < 3; a++) {
		for (int sg = -1; sg <= 1; sg += 2) {
			if (sol && face_tex(sol, a, sg) != onlyTex) continue;
			int t1 = (a + 1) % 3, t2 = (a + 2) % 3;
			float nl[3] = { 0, 0, 0 };
			nl[a] = (float)sg;
			float shade = shade_for_normal(rotx(v3(nl[0], nl[1], nl[2]), cs, sn));
			int ua, va;
			if (a == 0) { ua = 2; va = 1; } else if (a == 1) { ua = 0; va = 2; } else { ua = 0; va = 1; }
			Vertex q[4];
			for (int k = 0; k < 4; k++) {
				float lc[3];
				float s1 = (k == 1 || k == 2) ? 1.0f : -1.0f;
				float s2 = (k >= 2) ? 1.0f : -1.0f;
				lc[a] = (float)sg * h[a]; lc[t1] = s1 * h[t1]; lc[t2] = s2 * h[t2];
				V3 w = v3add(c, rotx(v3(lc[0], lc[1], lc[2]), cs, sn));
				q[k].x = w.x; q[k].y = w.y; q[k].z = w.z;
				if (worldUV) {
					q[k].u = (lc[ua] + cen[ua]) / tile;
					q[k].v = (lc[va] + cen[va]) / tile;
				} else {
					q[k].u = (s1 > 0) ? 1.0f : 0.0f;
					q[k].v = (s2 > 0) ? 1.0f : 0.0f;
				}
				q[k].r = q[k].g = q[k].b = shade;
				q[k].a = 1.0f;
			}
			push_quad(q);
		}
	}
}

static Vertex mkv(float x, float y, float z, float u, float v, float a)
{
	Vertex r = { x, y, z, u, v, 1.0f, 1.0f, 1.0f, a };
	return r;
}

/* Unit sphere (diameter 1, centred): round hands, joints, bodies */
static void emit_sphere(int SEG, int RINGS)
{
	for (int i = 0; i < RINGS; i++) {
		float t0 = PI_F * (float)i / (float)RINGS, t1 = PI_F * (float)(i + 1) / (float)RINGS;
		for (int j = 0; j < SEG; j++) {
			float p0 = 2.0f * PI_F * (float)j / (float)SEG, p1 = 2.0f * PI_F * (float)(j + 1) / (float)SEG;
			float th[4] = { t0, t0, t1, t1 }, ph[4] = { p0, p1, p1, p0 };
			Vertex q[4];
			for (int k = 0; k < 4; k++) {
				V3 n = v3(sinf(th[k]) * cosf(ph[k]), cosf(th[k]), sinf(th[k]) * sinf(ph[k]));
				float sh = shade_for_normal(n);
				q[k].x = 0.5f * n.x; q[k].y = 0.5f * n.y; q[k].z = 0.5f * n.z;
				q[k].u = 2.0f * ph[k] / (2.0f * PI_F);
				q[k].v = th[k] / PI_F;
				q[k].r = q[k].g = q[k].b = sh;
				q[k].a = 1.0f;
			}
			push_quad(q);
		}
	}
}

/* One corner of the face patch.  tj = 0..1 across (as the viewer sees it), ti = 0..1 from the top.
 * The patch hugs the front (+Z) of the unit sphere, and a smooth hill in the lower middle makes the muzzle stick out. */
#define FACE_AZ   0.87f      /* half width of the patch (radians)            */
#define FACE_EL0  (-0.95f)   /* bottom edge (radians, below the equator)     */
#define FACE_EL1  0.66f      /* top edge                                     */
static Vertex face_vertex(float tj, float ti)
{
	float az = FACE_AZ * (1.0f - 2.0f * tj);                 /* +az = the actor's right */
	float el = FACE_EL1 - ti * (FACE_EL1 - FACE_EL0);
	V3 d = v3(sinf(az) * cosf(el), sinf(el), cosf(az) * cosf(el));
	float hx = az / 0.42f, hy = (el + 0.30f) / 0.30f;
	float s = 1.025f + 0.26f * expf(-(hx * hx + hy * hy));   /* head surface + muzzle bump */
	float sh = shade_for_normal(d);
	Vertex v = { 0.5f * s * d.x, 0.5f * s * d.y, 0.5f * s * d.z, tj, 1.0f - ti, sh, sh, sh, 1.0f };
	return v;
}

static bool build_geometry(void)
{
	g_nVerts = 0;
	for (int t = 0; t < NUM_TEX; t++) {
		g_texStart[t] = g_nVerts;
		for (int i = 0; i < g_nSolids; i++) {
			const Solid *s = &g_solids[i];
			emit_box(s->c, s->h, s->cs, s->sn, s->tile, true, s, t);
		}
		g_texCount[t] = g_nVerts - g_texStart[t];
	}
	/* unit cube (side 1, centred) used for the arm segments */
	g_cubeStart = g_nVerts;
	emit_box(v3(0, 0, 0), v3(0.5f, 0.5f, 0.5f), 1.0f, 0.0f, 1.0f, false, NULL, 0);

	{
		static const int segs[3] = { 12, 8, 6 }, rings[3] = { 8, 6, 4 };   /* 576 / 288 / 144 vertices */
		for (int l = 0; l < 3; l++) {
			g_sphereStart[l] = g_nVerts;
			emit_sphere(segs[l], rings[l]);
			g_sphereCount[l] = g_nVerts - g_sphereStart[l];
		}
	}

	/* unit quad lying in the XZ plane (drop shadows) */
	g_quadStart = g_nVerts;
	{
		Vertex q[4] = { mkv(-0.5f, 0, -0.5f, 0, 0, 1), mkv(0.5f, 0, -0.5f, 1, 0, 1),
		                mkv(0.5f, 0, 0.5f, 1, 1, 1),   mkv(-0.5f, 0, 0.5f, 0, 1, 1) };
		push_quad(q);
	}

	/* face patch: 8 x 6 little quads curved over the front of the head */
	g_faceStart = g_nVerts;
	for (int i = 0; i < 6; i++)
		for (int j = 0; j < 8; j++) {
			float j0 = (float)j / 8.0f, j1 = (float)(j + 1) / 8.0f, i0 = (float)i / 6.0f, i1 = (float)(i + 1) / 6.0f;
			Vertex q[4] = { face_vertex(j0, i0), face_vertex(j1, i0), face_vertex(j1, i1), face_vertex(j0, i1) };
			push_quad(q);
		}
	g_faceCount = g_nVerts - g_faceStart;

	/* screen-edge ring for the vignette: alpha 1 at the outer edge, 0 inside */
	g_ringStart = g_nVerts;
	{
		const float ox = 1.02f, oy = 1.02f, ix = 0.86f, iy = 0.80f;
		float O[4][2] = { { -ox, -oy }, { ox, -oy }, { ox, oy }, { -ox, oy } };
		float I[4][2] = { { -ix, -iy }, { ix, -iy }, { ix, iy }, { -ix, iy } };
		for (int i = 0; i < 4; i++) {
			int j = (i + 1) & 3;
			Vertex q[4] = { mkv(O[i][0], O[i][1], 0, 0, 0, 1), mkv(O[j][0], O[j][1], 0, 1, 0, 1),
			                mkv(I[j][0], I[j][1], 0, 1, 1, 0), mkv(I[i][0], I[i][1], 0, 0, 1, 0) };
			push_quad(q);
		}
	}
	if (g_nVerts >= MAX_STATIC_VERTS) return false;

	g_hudStart = g_nVerts;
	g_uiStart  = g_hudStart + HUD_VERTS;
	size_t total = (size_t)(g_uiStart + UI_VERTS);
	g_vbo = (Vertex *)linearAlloc(sizeof(Vertex) * total);
	if (!g_vbo) return false;
	memset(g_vbo, 0, sizeof(Vertex) * total);
	memcpy(g_vbo, g_cpuVerts, sizeof(Vertex) * (size_t)g_nVerts);
	GSPGPU_FlushDataCache(g_vbo, (u32)(sizeof(Vertex) * total));
	return true;
}

/* ---------------------------------------------------------------------------
 *  Actors: the player (index 0) and the bots (1..5) share one body.  Each has
 *  two arms driven by a GameInput - for you it comes from the controls, for a
 *  bot from a small virtual controller (see bot_think).  Same physics for all.
 * ------------------------------------------------------------------------- */
typedef struct {
	V3    L;            /* arm "controller" position, relative to shoulder, yaw frame */
	V3    vrel;         /* arm velocity relative to the body, world axes              */
	V3    H;            /* real hand position (world), stopped by geometry             */
	V3    anchor;       /* world position locked while grabbing a surface              */
	V3    launch;       /* smoothed push/pull velocity, used for take-off              */
	V3    n;            /* last contact normal                                         */
	V3    Lv;           /* arm smoothing velocity (local)                              */
	V3    cmdHeld;      /* last accepted stick target (noise gate)                     */
	V3    perp;         /* smoothed elbow bend direction                               */
	V3    elbow;        /* elbow position (computed once per frame)                    */
	int   held;         /* monster: actor held by this hand (-1 none)                  */
	float y;            /* vertical axis -1..1                                         */
	bool  contact;      /* hand overlaps a surface                                     */
	bool  wasContact;
	bool  pushing;      /* ... and is moving into / along it                           */
	bool  grabbed;      /* locked onto a surface                                       */
	bool  engaged, wasEngaged;   /* pushing || grabbed                                 */
} Hand;

typedef struct {
	float sx[2], sz[2]; /* per hand: X (right +) and Z (forward +), -1..1 */
	int   ydir[2];      /* per hand: +1 raise, -1 lower, 0 neutral        */
	float yset[2];      /* bots: absolute vertical target (when useY)     */
	bool  useY;
	bool  grabA;        /* both hands grab                                 */
	bool  grabH[2];     /* that hand grabs                                 */
	bool  kin;          /* bots: body walks at (mx,mz) instead of pushing off hands */
	float mx, mz;       /* bots: wanted horizontal body velocity (m/s, world axes)  */
} GameInput;

#define NUM_BOTS    5
#define NUM_ACTORS  (NUM_BOTS + 1)

typedef struct {
	V3    pos, vel;               /* body centre                                 */
	float yaw, pitch;             /* radians                                     */
	Hand  hand[2];
	float reach, aspeed;          /* arm length / arm speed multipliers          */
	bool  alive, monster, injured;
	int   skin;
	int   holder;                 /* monster actor holding me, or -1             */
	float tear, tearBase;         /* rip progress 0..1, closest hand spacing seen */
	float stretch;                /* body stretch while it is pulled apart between two hands (1 = normal) */
	V3    throwVel;               /* smoothed velocity while being held = what a throw launches with */
	float heldFor;                /* seconds I have been held                    */
	float fly;                    /* >0: I was thrown and fly like a ball (seconds left) */
	/* bot brain */
	float stun, think, phase, holdT, stuckT, goalAge, nudge, cool;
	int   stuckN, sightT, lastGoal;
	bool  sees, selfPick;
	V3    stuckPos;
	int   goal, target;
	float climb;                  /* smoothed slope under the bot (rise per metre) */
	int   dist[NNODE];            /* BFS distance field toward its goal          */
} Actor;

static Actor g_act[NUM_ACTORS];
static M4    g_proj;

/* effects / messages */
static float g_time = 0.0f;
static float g_slap = 0.0f;                /* 1 -> 0, hard-slap vignette    */
static float g_hurt = 0.0f;                /* 1 -> 0, being torn apart      */
static float g_shake = 0.0f;               /* camera shake                  */
static float g_fovCur = 75.0f;
static int   g_quality = 0;                /* 0 = full detail .. 2 = lightest.  Drops by itself when the frame rate is low. */
static int   g_slowFrames = 0;             /* counts missed 60 Hz frames (drives g_quality)  */
static float g_fps = 60.0f;                /* smoothed frame rate shown on the HUD           */
static char  g_msg[40] = "";
static int   g_msgTimer = 0;

static void set_msg(const char *s, int frames)
{
	snprintf(g_msg, sizeof(g_msg), "%s", s);
	g_msgTimer = frames;
}

static V3 shoulder_pos(const Actor *a, int h)
{
	V3 local = v3(h == 0 ? -SHOULDER_X : SHOULDER_X, SHOULDER_Y, 0.0f);
	return v3add(a->pos, yaw_rot(local, a->yaw));
}

/* ---- rounds, monsters, torn-apart pieces ---- */
#define MONSTER_GRAB_R    1.25f     /* monster reach: hand to victim centre   */
#define RIP_PULL          1.00f     /* hands must spread this much to rip     */
#define RIP_MAX_SEP       1.85f     /* ... but never more than this spacing    */
#define INTERMISSION_T    8.0f
#define ROUND_T           75.0f
#define ROUND_END_T       5.0f
#define MAX_GIBS          40

/* throwing: let go of somebody you hold while swinging your arms and they fly off */
#define THROW_BOOST       1.45f     /* thrown speed = how fast they were moving x this */
#define THROW_MAX_SPEED   13.0f     /* fastest possible throw (m/s)                */
#define THROW_MIN_SPEED   2.0f      /* slower than this = they are just dropped    */
#define THROW_SMOOTH      0.5f      /* velocity smoothing per frame (0..1)         */
#define THROW_SETTLE_T    0.20f     /* ignore the grab "snap" for this long          */
#define THROW_FLY_T       2.5f      /* longest flight before they get control back */
#define THROW_BOUNCE      0.45f     /* how bouncy walls / floors are in flight     */
#define THROW_DAZE_T      0.6f      /* bot runners are dazed this long after landing */

typedef struct { V3 p, v; float r, life, ang, spin; int skin, shape; bool on; } Gib;

enum { PH_INTERMISSION, PH_RUNNING, PH_END, PH_WAIT };   /* PH_WAIT: online lobby, waiting for 2+ players */
static Gib   g_gib[MAX_GIBS];

/* The two halves of a body that was torn apart: they stay in the monster's hands for a moment, then drop and tumble. */
#define MAX_HALVES   8
#define HALF_HOLD_T  0.9f
typedef struct {
	V3    p, v, up, hint, axis;     /* up = from the belly end toward the head end; hint = which way the face looks */
	float ang, spin, life, hold, r;
	int   skin, kind, holder, hand; /* kind 0 = head + chest, 1 = belly   */
	bool  on;
} Half;
static Half  g_half[MAX_HALVES];
static int   g_phase = PH_INTERMISSION, g_round = 0, g_monster = 0;    /* monster: 0 = you, 1..5 = bots */
static float g_phaseT = 0.0f, g_deadT = 0.0f;
static int   g_wins = 0, g_losses = 0, g_spawnNode = 0;
static int   g_catcher = -1;               /* who tore the player apart */
static int   g_dbgUnstick = 0;
static bool  g_partRound = true;           /* online: were you alive when this round began? */

static float frand01(void) { return (float)(rand() & 0x7fff) / 32767.0f; }

static int count_runners(void)
{
	int n = 0;
	for (int i = 0; i < NUM_ACTORS; i++) if (g_act[i].alive && !g_act[i].monster) n++;
	return n;
}

static void spawn_gib(V3 p, V3 v, float r, int skin, int shape)
{
	for (int i = 0; i < MAX_GIBS; i++) {
		Gib *g = &g_gib[i];
		if (g->on) continue;
		g->on = true; g->p = p; g->v = v; g->r = r; g->life = 9.0f;
		g->ang = frand01() * 6.28f; g->spin = (frand01() - 0.5f) * 12.0f;
		g->skin = skin; g->shape = shape;
		return;
	}
}

/* rotate v around the unit axis k */
static V3 rot_axis(V3 v, V3 k, float ang)
{
	float c = cosf(ang), s = sinf(ang);
	return v3add(v3add(v3mul(v, c), v3mul(v3cross(k, v), s)), v3mul(k, v3dot(k, v) * (1.0f - c)));
}

static void spawn_half(V3 p, V3 up, V3 hint, int skin, int kind, int holder, int hand)
{
	int slot = 0;
	for (int i = 0; i < MAX_HALVES; i++) {
		if (!g_half[i].on) { slot = i; break; }
		if (g_half[i].life < g_half[slot].life) slot = i;
	}
	Half *h = &g_half[slot];
	memset(h, 0, sizeof(*h));
	V3 ax = v3(frand01() - 0.5f, 0.0f, frand01() - 0.5f);
	h->axis = (v3len(ax) > 0.05f) ? v3norm(ax) : v3(1, 0, 0);
	h->p = p; h->up = up; h->hint = hint;
	h->spin = (frand01() - 0.5f) * 5.0f;
	h->life = 14.0f; h->hold = HALF_HOLD_T;
	h->r = (kind == 0) ? 0.30f : 0.22f;
	h->skin = skin; h->kind = kind; h->holder = holder; h->hand = hand;
	h->on = true;
}

static void halves_update(void)
{
	for (int i = 0; i < MAX_HALVES; i++) {
		Half *h = &g_half[i];
		if (!h->on) continue;
		h->life -= DT;
		if (h->life <= 0.0f) { h->on = false; continue; }
		if (h->hold > 0.0f) {                                   /* still held up in the monster's hand */
			h->hold -= DT;
			V3 target = v3add(g_act[h->holder].hand[h->hand].H, v3mul(h->up, h->kind == 0 ? -0.18f : 0.12f));
			V3 np = v3add(h->p, v3mul(v3sub(target, h->p), 0.5f));
			h->v = v3clamp(v3mul(v3sub(np, h->p), 1.0f / DT), 12.0f);
			h->p = np;
			h->ang += h->spin * 0.3f * DT;
			continue;
		}
		h->v.y -= GRAVITY * DT;
		h->p = v3add(h->p, v3mul(h->v, DT));
		h->ang += h->spin * DT;
		for (int it = 0; it < 2; it++) {
			const short *lst; int ln = grid_list(h->p, &lst);
			for (int k = 0; k < ln; k++) {
				V3 n; float pen;
				if (!sphere_vs_solid(&g_solids[lst[k]], h->p, h->r, &n, &pen)) continue;
				h->p = v3add(h->p, v3mul(n, pen));
				float vn = v3dot(h->v, n);
				if (vn < 0.0f) h->v = v3sub(h->v, v3mul(n, 1.30f * vn));
				if (n.y > 0.6f) { h->v.x *= 0.95f; h->v.z *= 0.95f; h->spin *= 0.94f; }
			}
		}
	}
}

/* a cartoon "torn apart": the cut spills red chunks and the arms fly off (the two halves are separate, see spawn_half) */
static void rip_apart(V3 c, V3 away, int skin)
{
	for (int i = 0; i < 9; i++) {
		V3 v = v3((frand01() - 0.5f) * 4.0f + away.x * 1.5f, 1.5f + frand01() * 3.0f, (frand01() - 0.5f) * 4.0f + away.z * 1.5f);
		int shape = (i < 2) ? 1 : 2;                              /* 2 arms, 7 red chunks */
		V3 o = v3((frand01() - 0.5f) * 0.3f, (frand01() - 0.5f) * 0.3f, (frand01() - 0.5f) * 0.3f);
		spawn_gib(v3add(c, o), v, shape == 1 ? 0.10f : 0.06f + 0.03f * frand01(), skin, shape);
	}
}

static void gibs_update(void)
{
	for (int i = 0; i < MAX_GIBS; i++) {
		Gib *g = &g_gib[i];
		if (!g->on) continue;
		g->life -= DT;
		if (g->life <= 0.0f) { g->on = false; continue; }
		g->v.y -= GRAVITY * DT;
		g->p = v3add(g->p, v3mul(g->v, DT));
		g->ang += g->spin * DT;
		for (int it = 0; it < 2; it++) {
			const short *lst; int ln = grid_list(g->p, &lst);
			for (int k = 0; k < ln; k++) {
				V3 n; float pen;
				if (!sphere_vs_solid(&g_solids[lst[k]], g->p, g->r, &n, &pen)) continue;
				g->p = v3add(g->p, v3mul(n, pen));
				float vn = v3dot(g->v, n);
				if (vn < 0.0f) g->v = v3sub(g->v, v3mul(n, 1.35f * vn));
				if (n.y > 0.6f) { g->v.x *= 0.96f; g->v.z *= 0.96f; g->spin *= 0.95f; }
			}
		}
	}
}

/* ---- holding and ripping ---- */
static void release_hand(Actor *m, int h)
{
	Hand *hd = &m->hand[h];
	int vi = hd->held;
	if (vi < 0) return;
	hd->held = -1;
	Actor *v = &g_act[vi];
	if (m->hand[0].held != vi && m->hand[1].held != vi) {     /* nobody holds them any more */
		v->holder = -1;
		v->tear = 0.0f;
		v->tearBase = 1e9f;
		V3 tv = v3clamp(v3mul(v->throwVel, THROW_BOOST), THROW_MAX_SPEED);
		v->throwVel = v3(0, 0, 0);
		v->heldFor = 0.0f;
		if (v->alive && v3len(tv) >= THROW_MIN_SPEED) {       /* let go while swinging = THROW */
			v->vel = tv;
			v->fly = THROW_FLY_T;
			v->stun = 0.0f;
			g_shake = fmaxf(g_shake, 0.35f);
			if (m == &g_act[0]) { set_msg("THROW!", 45); if (g_online) net_send_throw(vi, tv); }
		} else {
			v->stun = 0.5f;
		}
	}
}

static void rip_actor(int vi, int by, V3 away)
{
	Actor *v = &g_act[vi];
	if (!v->alive) return;
	{                                       /* the body tears in two: each half stays in one of the monster's hands for a moment */
		const Actor *m = &g_act[by];
		V3 ha = m->hand[0].H, hb = m->hand[1].H;
		V3 u = v3sub(ha, hb);
		u = (v3len(u) > 0.2f) ? v3norm(u) : yaw_rot(v3(-1, 0, 0), m->yaw);
		V3 hint = v3sub(m->pos, v->pos);
		hint.y = 0.0f;
		hint = (v3len(hint) > 0.05f) ? v3norm(hint) : yaw_rot(v3(0, 0, -1), v->yaw);
		spawn_half(v3sub(ha, v3mul(u, 0.18f)), u, hint, v->skin, 0, by, 0);
		spawn_half(v3add(hb, v3mul(u, 0.12f)), u, hint, v->skin, 1, by, 1);
		rip_apart(v3mul(v3add(ha, hb), 0.5f), away, v->skin);
	}
	v->alive = false;
	v->holder = -1;
	for (int e = 0; e < NUM_ACTORS; e++)
		for (int h = 0; h < 2; h++) {
			if (g_act[e].hand[h].held == vi) g_act[e].hand[h].held = -1;
			if (e == vi) g_act[e].hand[h].grabbed = false;
		}
	g_shake = fmaxf(g_shake, 0.7f);
	if (vi == 0) {
		g_hurt = 1.0f;
		g_shake = 0.9f;
		g_deadT = 0.0f;
		g_catcher = by;
	}
}

/* ---- arm helpers ---- */
/* critically-damped smoothing (acceleration limited, no overshoot) */
static V3 smooth_damp(V3 cur, V3 target, V3 *vel, float smoothTime, float maxSpeed, float dt)
{
	float omega = 2.0f / smoothTime, x = omega * dt;
	float ex = 1.0f / (1.0f + x + 0.48f * x * x + 0.235f * x * x * x);
	V3 orig = target;
	V3 change = v3clamp(v3sub(cur, target), maxSpeed * smoothTime);
	target = v3sub(cur, change);
	V3 temp = v3mul(v3add(*vel, v3mul(change, omega)), dt);
	*vel = v3mul(v3sub(*vel, v3mul(temp, omega)), ex);
	V3 out = v3add(target, v3mul(v3add(change, temp), ex));
	if (v3dot(v3sub(orig, cur), v3sub(out, orig)) > 0.0f) { out = orig; *vel = v3(0, 0, 0); }
	return out;
}

/* Two-bone arm: where the elbow sits for a shoulder S and a hand H.  The bend
 * direction is smoothed so the elbow never flicks. */
static V3 arm_elbow(Actor *a, int h, V3 S, V3 H)
{
	float seg = a->reach * 0.5f;                      /* upper arm = forearm length */
	V3 d = v3sub(H, S);
	float dist = v3len(d);
	if (dist >= 1.998f * seg) return v3mul(v3add(S, H), 0.5f);          /* fully straight */
	V3 fwd = yaw_rot(v3(0, 0, -1), a->yaw);
	V3 axis = (dist > 1e-4f) ? v3mul(d, 1.0f / dist) : fwd;
	float side = (h == 0) ? -1.0f : 1.0f;
	V3 out = yaw_rot(v3(side, 0, 0), a->yaw);
	V3 pole = v3add(v3add(v3mul(out, 0.55f), v3(0, -1.0f, 0)), yaw_rot(v3(0, 0, -0.35f), a->yaw));
	float k = clampf(dist / 0.12f, 0.0f, 1.0f);
	V3 planeAxis = v3norm(v3add(v3mul(axis, k), v3mul(fwd, 1.0f - k)));
	V3 perp = v3sub(pole, v3mul(planeAxis, v3dot(pole, planeAxis)));
	perp = v3sub(perp, v3mul(axis, v3dot(perp, axis)));
	if (v3len(perp) < 0.05f) perp = v3sub(out, v3mul(axis, v3dot(out, axis)));
	perp = v3norm(perp);
	Hand *hd = &a->hand[h];
	if (v3dot(hd->perp, hd->perp) < 0.25f) {
		hd->perp = perp;
	} else {
		V3 pm = v3add(v3mul(hd->perp, 0.7f), v3mul(perp, 0.3f));
		pm = v3sub(pm, v3mul(axis, v3dot(pm, axis)));
		if (v3len(pm) > 0.05f) perp = v3norm(pm);
		hd->perp = perp;
	}
	float half = 0.5f * dist;
	float hgt = sqrtf(fmaxf(seg * seg - half * half, 0.0f));
	return v3add(v3add(S, v3mul(axis, half)), v3mul(perp, hgt));
}

/* Move a hand toward its target in small steps so it can never tunnel
 * through geometry.  Returns true if it touched something. */
static bool move_hand(V3 *H, V3 target, V3 *nOut)
{
	V3 delta = v3sub(target, *H);
	float len = v3len(delta);
	int steps = (int)ceilf(len / 0.05f);
	if (steps < 1) steps = 1;
	if (steps > 24) steps = 24;
	V3 stepv = v3mul(delta, 1.0f / (float)steps);
	bool contact = false;
	for (int i = 0; i < steps; i++) {
		*H = v3add(*H, stepv);
		V3 n;
		if (resolve_sphere(H, HAND_R, &n)) { contact = true; *nOut = n; }
	}
	{
		V3 n;
		if (resolve_sphere(H, HAND_R, &n)) { contact = true; *nOut = n; }
	}
	return contact;
}

/* a thrown actor has landed (or run out of flight time): bot runners are briefly dazed */
static void end_flight(Actor *a)
{
	a->fly = 0.0f;
	a->stun = fmaxf(a->stun, THROW_DAZE_T);
}

static void body_collide(Actor *a, bool friction)
{
	bool onSurface = false;
	const float bounce = (a->fly > 0.0f) ? 1.0f + THROW_BOUNCE : 1.0f;   /* thrown = bouncy ball */
	for (int it = 0; it < 4; it++) {
		bool any = false;
		const short *lst; int ln = grid_list(a->pos, &lst);
		for (int li = 0; li < ln; li++) {
			V3 n; float pen;
			if (sphere_vs_solid(&g_solids[lst[li]], a->pos, BODY_R, &n, &pen)) {
				a->pos = v3add(a->pos, v3mul(n, pen));
				float vn = v3dot(a->vel, n);
				if (vn < 0.0f) a->vel = v3sub(a->vel, v3mul(n, vn * bounce));
				if (n.y > 0.6f) onSurface = true;    /* standing / lying on something */
				any = true;
			}
		}
		if (!any) break;
	}
	if (a->fly > 0.0f && onSurface && a->fly < THROW_FLY_T - 0.25f && v3len(a->vel) < 2.0f)
		end_flight(a);                              /* came to rest on the floor */
	if (onSurface && friction) {                    /* ground friction: once per frame */
		float f = clampf(1.0f - BODY_FLOOR_FRICTION * DT, 0.0f, 1.0f);
		a->vel.x *= f; a->vel.z *= f;
	}
}

static void place_actor(int e, int node)
{
	Actor *a = &g_act[e];
	V3 p = node_pos(node);
	a->pos = v3(p.x, p.y + 0.9f, p.z);
	a->vel = v3(0, 0, 0);
	a->holder = -1; a->tear = 0.0f; a->tearBase = 1e9f; a->injured = false; a->stun = 0.0f;
	a->fly = 0.0f; a->heldFor = 0.0f; a->throwVel = v3(0, 0, 0); a->stretch = 1.0f;
	a->stuckT = 0.0f; a->stuckPos = a->pos;
	float reach = (e == 0) ? ARM_REACH * st_reach() : ARM_REACH;
	for (int h = 0; h < 2; h++) {
		Hand *hd = &a->hand[h];
		memset(hd, 0, sizeof(*hd));
		hd->n = v3(0, 1, 0);
		hd->held = -1;
		if (e == 0) {
			hd->y = eff_autoReset() ? READY_Y : 0.0f;
		} else {
			hd->y = -0.55f;
			hd->L = v3((h == 0 ? -0.2f : 0.2f) * reach, -0.4f * reach, 0.1f * reach);
			hd->cmdHeld = hd->L;
		}
		hd->H = shoulder_pos(a, h);
		hd->anchor = hd->H;
	}
	for (int i = 0; i < NUM_ACTORS; i++)
		for (int h = 0; h < 2; h++)
			if (g_act[i].hand[h].held == e) g_act[i].hand[h].held = -1;
}

/* One fixed 1/60 s simulation step for one actor.  dyaw/dpitch = look change (radians). */
static void actor_step(int e, const GameInput *in, float dyaw, float dpitch)
{
	Actor *a = &g_act[e];
	const float dt = DT;
	a->reach = (e == 0) ? ARM_REACH * st_reach() : ARM_REACH;
	a->aspeed = (e == 0) ? st_armSpeed() : 1.0f;
	const float reach = a->reach;
	const float vmax = HAND_MAX_SPEED * a->aspeed;
	const float yrate = Y_RATE * a->aspeed;
	const bool autoReset = (e == 0) && eff_autoReset();

	a->yaw = wrap_pi(a->yaw + dyaw);
	a->pitch = clampf(a->pitch + dpitch, -1.50f, 1.50f);
	if (a->stun > 0.0f) a->stun -= dt;
	if (a->holder < 0 && a->stretch != 1.0f) a->stretch += (1.0f - a->stretch) * 0.25f;   /* a body springs back once it is let go */
	if (a->fly > 0.0f) {                                    /* thrown: flight timer */
		a->fly -= dt;
		if (a->fly <= 0.0f) end_flight(a);
	}

	/* 1) Arms: the stick/touch position is a TARGET inside the reach sphere.  Tiny
	 *    changes are ignored and the arm glides to the target (smoothed). */
	for (int h = 0; h < 2; h++) {
		Hand *hd = &a->hand[h];
		if (!in->grabH[h]) {
			if (in->useY) {
				hd->y += clampf(in->yset[h] - hd->y, -yrate * dt, yrate * dt);
			} else if (autoReset) {
				float yt = (in->ydir[h] != 0) ? (float)in->ydir[h] : READY_Y;
				hd->y += clampf(yt - hd->y, -yrate * dt, yrate * dt);
			} else {
				hd->y = clampf(hd->y + (float)in->ydir[h] * yrate * dt, -1.0f, 1.0f);
			}
		}
		V3 cmd = v3clamp(v3(in->sx[h] * reach, hd->y * reach, in->sz[h] * reach), reach);
		if (v3len(v3sub(cmd, hd->cmdHeld)) < ARM_GATE * reach) cmd = hd->cmdHeld; else hd->cmdHeld = cmd;
		V3 newL = smooth_damp(hd->L, cmd, &hd->Lv, ARM_SMOOTH_T, vmax, dt);
		hd->vrel = yaw_rot(v3mul(v3sub(newL, hd->L), 1.0f / dt), a->yaw);   /* velocity relative to the body */
		hd->L = newL;
	}

	/* 2) Hands move to where the arms want them but cannot enter solid geometry.
	 *    A hand that is gripping a surface stays locked on its anchor. */
	for (int h = 0; h < 2; h++) {
		Hand *hd = &a->hand[h];
		hd->wasContact = hd->contact;
		if (hd->grabbed) {
			hd->H = hd->anchor;
			hd->contact = true;
		} else {
			V3 target = v3add(shoulder_pos(a, h), yaw_rot(hd->L, a->yaw));
			V3 n = hd->n;
			hd->contact = move_hand(&hd->H, target, &n);
			hd->n = n;
			V3 sh = shoulder_pos(a, h);                          /* a hand left stranded behind a corner: bring it home */
			if (v3len(v3sub(hd->H, sh)) > reach * 1.3f) {
				hd->H = v3add(sh, v3mul(v3norm(v3sub(target, sh)), 0.15f));
				resolve_sphere(&hd->H, HAND_R, NULL);
				hd->contact = false;
			}
			if (e == 0 && hd->contact && !hd->wasContact) {        /* hard-slap vignette */
				float vin = -v3dot(hd->vrel, n);
				if (vin > 3.5f) g_slap = fmaxf(g_slap, clampf(0.25f + (vin - 3.5f) / 9.0f, 0.25f, 1.0f));
			}
		}
	}

	/* 3) Grabbing.  Monster: grab a runner within reach of the hand and keep holding
	 *    (holding is harmless).  Everyone: hang on a touched surface. */
	for (int h = 0; h < 2; h++) {
		Hand *hd = &a->hand[h];
		bool wants = in->grabA || in->grabH[h];
		if (hd->held >= 0) {
			if (!g_act[hd->held].alive || !wants || !a->monster) release_hand(a, h);
		} else if (wants && a->monster && g_phase == PH_RUNNING && a->stun <= 0.0f) {
			int best = -1;
			float bd = MONSTER_GRAB_R;
			for (int i = 0; i < NUM_ACTORS; i++) {
				Actor *v = &g_act[i];
				if (i == e || !v->alive || v->monster) continue;
				if (v->holder >= 0 && v->holder != e) continue;
				if (in->kin && a->hand[1 - h].held >= 0 && a->hand[1 - h].held != i) continue;   /* bots: both hands on ONE victim */
				float dd = v3len(v3sub(v->pos, hd->H));
				if (dd < bd && los(hd->H, v->pos)) { bd = dd; best = i; }
			}
			if (best >= 0) {
				Actor *vv = &g_act[best];
				if (vv->holder != e) { vv->fly = 0.0f; vv->heldFor = 0.0f; vv->throwVel = v3(0, 0, 0); }   /* a new catch (a 2nd hand on the same runner keeps its hold) */
				hd->held = best;
				vv->holder = e;
			}
		}
		if (!wants || hd->held >= 0) hd->grabbed = false;
		else if (!hd->grabbed && hd->contact && !in->kin) { hd->grabbed = true; hd->anchor = hd->H; }   /* bots never hang on walls */
	}

	/* 3b) Drag what we hold along with the hands.  Holding with BOTH hands and then
	 *     pulling them apart tears the victim in two - that is the only way to rip. */
	for (int h = 0; h < 2; h++) {
		Hand *hd = &a->hand[h];
		int vi = hd->held;
		if (vi < 0) continue;
		Actor *v = &g_act[vi];
		bool both = (a->hand[1 - h].held == vi);
		if (both && h == 1) continue;                       /* handled once, by hand 0 */
		V3 target = both ? v3mul(v3add(a->hand[0].H, a->hand[1].H), 0.5f) : hd->H;
		target = v3add(target, yaw_rot(v3(0, 0, -0.30f), a->yaw));   /* hold them 30 cm back toward the chest (fixed to the facing, so a big swing past the body can never flip it) */
		V3 oldPos = v->pos;
		v->pos = v3add(v->pos, v3mul(v3sub(target, v->pos), 0.5f));
		resolve_sphere(&v->pos, BODY_R, NULL);
		v->vel = v3(0, 0, 0);
		v->heldFor += dt;
		if (v->heldFor > THROW_SETTLE_T) {                         /* how fast are they being swung around? */
			V3 dv = v3mul(v3sub(v->pos, oldPos), 1.0f / dt);
			v->throwVel = v3add(v->throwVel, v3mul(v3sub(dv, v->throwVel), THROW_SMOOTH));
		} else {
			v->throwVel = v3(0, 0, 0);                             /* ignore the snap to the hand */
		}
		g_shake = fmaxf(g_shake, 0.08f);
		if (both) {
			float sep = v3len(v3sub(a->hand[0].H, a->hand[1].H));
			if (v->tearBase > 1e8f) v->tearBase = sep; else v->tearBase = fminf(v->tearBase, sep);
			v->stretch += (clampf(1.0f + 1.55f * (sep - v->tearBase), 1.0f, 3.4f) - v->stretch) * 0.35f;   /* holding is normal; pulling the hands apart stretches the body out between them */
			float need = fminf(v->tearBase + RIP_PULL, RIP_MAX_SEP) - v->tearBase;   /* spread needed from the closest spacing */
			float prog = clampf((sep - v->tearBase - 0.2f) / fmaxf(need - 0.2f, 0.3f), 0.0f, 1.0f);
			v->tear += (prog - v->tear) * 0.35f;
			if (prog > 0.0f) g_shake = fmaxf(g_shake, 0.12f + 0.4f * prog);
			if (!v->injured && prog >= 0.5f) {
				v->injured = true;
				spawn_gib(v3add(v->pos, v3(0, 0.3f, 0)), v3(frand01() * 3.0f - 1.5f, 3.0f, frand01() * 3.0f - 1.5f), 0.07f, v->skin, 2);
			}
			if (prog >= 1.0f) {
				V3 away = v3norm(v3sub(v->pos, a->pos));
				rip_actor(vi, e, away);
				if (g_online && e == 0) net_send_rip(vi);
				a->stun = 0.8f;
			}
		} else {
			v->tearBase = 1e9f;
			v->tear *= 0.9f;
			v->stretch += (1.0f - v->stretch) * 0.2f;
		}
	}

	/* 4) Which hands are acting on the body */
	for (int h = 0; h < 2; h++) {
		Hand *hd = &a->hand[h];
		hd->pushing = hd->contact && !hd->grabbed && (v3dot(hd->vrel, hd->n) <= PUSH_TOLERANCE);
		hd->wasEngaged = hd->engaged;
		hd->engaged = hd->pushing || hd->grabbed;
	}

	if (a->holder >= 0) {                                   /* being held: the holder moves us */
		a->vel = v3(0, 0, 0);
		for (int h = 0; h < 2; h++) a->hand[h].launch = v3(0, 0, 0);
	} else if (in->kin) {
		/* 5-bot) Bots walk: the body is steered at the wanted ground speed (the arm gait is
		 *    just for show) so a bot can never get flung, stuck on a hand or stall mid-stride.
		 *    Gravity, walls, floors and ramps still work exactly like they do for you. */
		V3 v = a->vel;
		v.y -= GRAVITY * dt;
		if (a->fly <= 0.0f) {                              /* thrown bots are balls in the air: no walking */
			float k = 1.0f - expf(-dt / BOT_ACCEL_T);
			v.x += (in->mx - v.x) * k;
			v.z += (in->mz - v.z) * k;
		}
		a->vel = v3clamp(v, MAX_BODY_SPEED);
		for (int h = 0; h < 2; h++) a->hand[h].launch = v3(0, 0, 0);
		a->pos = v3add(a->pos, v3mul(a->vel, dt));
		body_collide(a, a->fly > 0.0f);
	} else {
		/* 5) Body velocity.  Gravity always acts.  A hand hanging from a surface, pushing
		 *    on a floor-like surface, or pinched between two walls replaces the velocity with
		 *    the exact inverse of its own velocity.  One wall contact is a little sticky. */
		V3 v = a->vel;
		v.y -= GRAVITY * dt;
		int nEng = 0, nPush = 0;
		bool support = false;
		V3 acc = v3(0, 0, 0), nrm[2];
		for (int h = 0; h < 2; h++) {
			Hand *hd = &a->hand[h];
			if (!hd->engaged) continue;
			V3 inv = v3soft(v3mul(hd->vrel, -1.0f), PUSH_MAX_SPEED);   /* a swing is soft-capped */
			acc = v3add(acc, inv);
			nEng++;
			V3 linv = inv;                                   /* take-off speed: walls give little push-off */
			if (!hd->grabbed && hd->n.y < SUPPORT_NY)
				linv = v3sub(inv, v3mul(hd->n, v3dot(inv, hd->n) * (1.0f - WALL_BOUNCE)));
			hd->launch = v3add(v3mul(hd->launch, LAUNCH_SMOOTH), v3mul(linv, 1.0f - LAUNCH_SMOOTH));
			if (hd->grabbed) {
				support = true;
			} else {
				if (hd->n.y >= SUPPORT_NY) support = true;
				nrm[nPush++] = hd->n;
			}
		}
		if (!support && nPush == 2 && v3dot(nrm[0], nrm[1]) < -0.5f) support = true;   /* pinch */
		if (nEng > 0) {
			if (support) {
				v = v3mul(acc, 1.0f / (float)nEng);
			} else {
				for (int h = 0; h < 2; h++) {
					Hand *hd = &a->hand[h];
					if (!hd->engaged) continue;
					V3 inv = v3soft(v3mul(hd->vrel, -1.0f), PUSH_MAX_SPEED), n = hd->n;
					float vnI = v3dot(inv, n), vnF = v3dot(v, n);
					v = v3add(v, v3mul(n, (vnI * WALL_BOUNCE - vnF) * WALL_DRAG));      /* soft push-off */
					V3 vt = v3sub(v, v3mul(n, v3dot(v, n)));
					V3 it = v3sub(inv, v3mul(n, v3dot(inv, n)));
					v = v3add(v, v3mul(v3sub(it, vt), WALL_DRAG));                      /* drag along it */
				}
			}
		} else {
			V3 best = v3(0, 0, 0);
			bool released = false;
			for (int h = 0; h < 2; h++) {
				Hand *hd = &a->hand[h];
				if (hd->wasEngaged && !hd->engaged) {        /* let go: keep the speed it gave us */
					if (!released || v3len(hd->launch) > v3len(best)) best = hd->launch;
					released = true;
				}
			}
			if (released) {
				if (v3len(best) > v3len(v)) v = best;
			} else if (a->hand[0].contact || a->hand[1].contact) {   /* planted hand dragging: friction */
				float f = clampf(1.0f - PLANTED_FRICTION * dt, 0.0f, 1.0f);
				v.x *= f; v.z *= f;
			}
		}
		for (int h = 0; h < 2; h++)
			if (!a->hand[h].engaged) a->hand[h].launch = v3(0, 0, 0);
		a->vel = v3clamp(v, MAX_BODY_SPEED);

		/* 6) Integrate the body, keep it within arm's length of anchored hands,
		 *    then keep it out of solid objects */
		a->pos = v3add(a->pos, v3mul(a->vel, dt));
		for (int h = 0; h < 2; h++) {
			Hand *hd = &a->hand[h];
			if (!hd->grabbed) continue;
			V3 d = v3sub(hd->anchor, shoulder_pos(a, h));
			float dist = v3len(d), maxD = reach * 1.03f;
			if (dist > maxD) a->pos = v3add(a->pos, v3mul(d, 1.0f - maxD / dist));
		}
		body_collide(a, true);
	}

	/* 7) elbows + out-of-bounds safety */
	for (int h = 0; h < 2; h++) a->hand[h].elbow = arm_elbow(a, h, shoulder_pos(a, h), a->hand[h].H);
	if (a->pos.y < -12.0f || fabsf(a->pos.x) > 60.0f || fabsf(a->pos.z) > 60.0f) {
		for (int h = 0; h < 2; h++) release_hand(a, h);
		place_actor(e, e == 0 ? g_spawnNode : random_node());
	}
}

/* ---------------------------------------------------------------------------
 *  Bots.  A bot is driven by a virtual controller: it fills in a GameInput (hand
 *  X/Z, hand height, grab) and runs through actor_step() like a player does, so
 *  its arms, hands, grabbing, holding and ripping work like yours.  The body
 *  itself WALKS (the "kin" branch in actor_step) with a gorilla-style arm gait
 *  drawn on top, so a bot can never get flung, stuck on a hand or stall mid-stride.
 *
 *    RUNNERS  never stand around.  They always run for a cell the monster can not
 *             reach before them, and pick a new one as soon as it gets unsafe.
 *    MONSTER  always chases the closest runner (by path), lunges, holds, rips.
 * ------------------------------------------------------------------------- */
#define BOT_FLEE_SPEED    3.5f
#define BOT_MONSTER_SPEED 3.9f
#define BOT_STANCE_Y      (-0.55f)  /* hand height while planted on the floor   */
#define BOT_LIFT_Y        (-0.36f)  /* hand height while swinging forward       */
#define BOT_SPREAD        0.22f     /* hands this far out from the shoulders    */
#define BOT_STROKE        0.42f     /* half length of one stroke (metres)       */
#define BOT_STROKE_FRAC   0.56f     /* share of the cycle a hand is planted     */
#define BOT_TURN_RATE     7.0f      /* rad/s                                    */
#define BOT_LUNGE_R       1.8f
#define BOT_SIGHT_R       8.0f      /* monster runs straight at a runner it sees */
#define BOT_HOLD_T        0.7f      /* hold a catch this long, then pull apart  */
#define BOT_HOLD_MAX      4.0f      /* ... and give up and let go after this long */

static int g_dmField[NNODE];        /* steps from the monster to every cell     */
static int g_dmNode = -1;

static void refresh_monster_field(void)
{
	int n = node_of(g_act[g_monster].pos);
	if (n != g_dmNode) { bfs(n, g_dmField); g_dmNode = n; }
}

static void bot_stance(GameInput *in, float z)
{
	for (int h = 0; h < 2; h++) {
		in->sx[h] = (h == 0 ? -BOT_SPREAD : BOT_SPREAD);
		in->sz[h] = z;
		in->yset[h] = BOT_STANCE_Y;
	}
}

/* Turns the bot toward `wish`, draws the arm gait for the speed it really walks at, and
 * returns how well it is lined up (1 = facing the way it wants to go, 0 = facing away). */
static float bot_gait(Actor *b, V3 wish, float speed, GameInput *in, float *dyaw)
{
	if (v3len(wish) < 0.01f || speed < 0.01f) { bot_stance(in, 0.1f); b->climb *= 0.9f; return 0.0f; }
	float want = atan2f(-wish.x, -wish.z);
	float diff = wrap_pi(want - b->yaw);
	float mt = BOT_TURN_RATE * DT;
	*dyaw = clampf(diff, -mt, mt);
	float rem = fabsf(wrap_pi(want - (b->yaw + *dyaw)));
	float align = clampf(1.0f - rem / 2.0f, 0.0f, 1.0f);
	float eff = speed * align;
	if (eff < 0.15f) { bot_stance(in, 0.1f); return align; }
	V3 dl = yaw_unrot(wish, b->yaw + *dyaw);                 /* wish in the body frame */
	float amp = BOT_STROKE / ARM_REACH;

	/* slope ahead (rise per metre along the wish direction): sweep the hands along it */
	float gy; V3 gn;
	float climbT = 0.0f;
	if (ground_below(v3add(b->pos, v3mul(wish, 0.5f)), &gy, &gn) && gn.y > 0.3f)
		climbT = clampf(-(gn.x * wish.x + gn.z * wish.z) / gn.y, -0.6f, 0.6f);
	b->climb += (climbT - b->climb) * 0.08f;
	float climb = b->climb;
	float liftD = (BOT_LIFT_Y - BOT_STANCE_Y) + 0.25f * fabsf(climb);

	float freq = eff * BOT_STROKE_FRAC / (2.0f * BOT_STROKE);
	b->phase += freq * DT;
	b->phase -= floorf(b->phase);
	for (int h = 0; h < 2; h++) {
		float ph = b->phase + 0.5f * (float)h;
		ph -= floorf(ph);
		float u, lift = 0.0f;
		if (ph < BOT_STROKE_FRAC) {                          /* planted: sweep back */
			u = 1.0f - 2.0f * ph / BOT_STROKE_FRAC;
		} else {                                             /* in the air: swing forward */
			float al = (ph - BOT_STROKE_FRAC) / (1.0f - BOT_STROKE_FRAC);
			u = -1.0f + 2.0f * al;
			if (al > 0.08f && al < 0.80f) lift = liftD;
		}
		in->sx[h] = (h == 0 ? -BOT_SPREAD : BOT_SPREAD) + dl.x * u * amp;
		in->sz[h] = dl.z * u * amp;
		in->yset[h] = BOT_STANCE_Y + climb * u * amp + lift;
	}
	return align;
}

/* where to walk next along the BFS field b->dist: aim down the corridor, not at corners */
static bool bot_path_wish(Actor *b, V3 *wish)
{
	int me = node_of(b->pos);
	if (b->dist[me] <= 0 || b->dist[me] >= 9999) return false;
	int nx = step_down(me, b->dist);
	if (nx == me) return false;
	V3 c = node_pos(me), n = node_pos(nx);
	V3 seg = v3sub(n, c); seg.y = 0.0f;
	float len = v3len(seg);
	V3 dir = (len > 1e-4f) ? v3mul(seg, 1.0f / len) : v3(0, 0, -1);
	V3 rel = v3sub(b->pos, c); rel.y = 0.0f;
	float t = clampf(v3dot(rel, dir) + 1.2f, 0.0f, len);
	V3 target = v3add(c, v3mul(dir, t));
	V3 w = v3sub(target, b->pos); w.y = 0.0f;
	if (v3len(w) < 0.05f) w = dir;
	*wish = v3norm(w);
	return true;
}

/* Runner: choose the cell to run to.  A cell is "safe" when the runner gets there well
 * before the monster (the monster is a bit faster, hence the 1.25).  Among safe cells it
 * prefers ones far from the monster, keeps its old pick unless something is clearly
 * better (no dithering), and never picks the cell it is already standing on. */
static void bot_pick_escape(Actor *b, int myNode)
{
	static int ds[NNODE];
	refresh_monster_field();
	bfs(myNode, ds);
	int best = myNode;
	float bs = -1e9f;
	for (int c = 0; c < NNODE; c++) {
		if (!g_nodeReach[c] || g_nodeRamp[c] || g_dmField[c] >= 9999 || ds[c] >= 9999) continue;
		float lead = (float)g_dmField[c] - 1.25f * (float)ds[c];
		float score = 2.0f * fminf(lead, 6.0f) + 0.5f * (float)g_dmField[c] + frand01() * 3.0f;
		if (lead < 1.0f) score -= 30.0f;                  /* the monster would get there first */
		if (ds[c] == 0)  score -= 40.0f;                  /* never just stand where I am (even when cornered: dodge) */
		if (c == b->goal) score += 4.0f;                  /* ...but keep the old pick unless another is clearly better */
		if (c == b->lastGoal) score -= 5.0f;              /* and don't ping-pong back to the last one */
		if (score > bs) { bs = score; best = c; }
	}
	if (best != b->goal) b->lastGoal = b->goal;
	b->selfPick = (best == myNode);
	b->goal = best;
	b->goalAge = 0.0f;
	bfs(best, b->dist);
}

/* Is the straight line a -> b (storey L) all over real floor?  Used so the monster only
 * cuts corners where there is ground, never across a gap in the atrium. */
static bool floor_clear(V3 a, V3 b, int L)
{
	float dx = b.x - a.x, dz = b.z - a.z;
	int n = (int)(sqrtf(dx * dx + dz * dz) / 0.6f) + 1;
	for (int i = 0; i <= n; i++) {
		float t = (float)i / (float)n;
		int cx = (int)floorf((a.x + dx * t) / CELL + (float)MAP_W * 0.5f);
		int cz = (int)floorf((a.z + dz * t) / CELL + (float)MAP_H * 0.5f);
		char ch = map_ch(L, cx, cz);
		if ((ch != '.' && ch != 'p') || g_nodeRamp[node_id(L, cx, cz)]) return false;
	}
	return true;
}

static void bot_think(int e, GameInput *in, float *dyaw)
{
	Actor *b = &g_act[e];
	memset(in, 0, sizeof(*in));
	*dyaw = 0.0f;
	in->useY = true;
	in->kin = true;
	bot_stance(in, 0.1f);
	if (!b->alive) return;

	if (b->holder >= 0 || b->fly > 0.0f) {                    /* caught or thrown: flail */
		for (int h = 0; h < 2; h++) {
			in->sx[h] = sinf(g_time * 9.0f + (float)h * 2.4f) * 0.9f;
			in->sz[h] = cosf(g_time * 7.0f + (float)h) * 0.8f;
			in->yset[h] = 0.3f * sinf(g_time * 8.0f + (float)h);
		}
		b->stuckT = 0.0f; b->stuckN = 0; b->stuckPos = b->pos;
		return;
	}

	b->think -= DT;
	b->goalAge += DT;
	if (b->cool > 0.0f) b->cool -= DT;
	bool running = (g_phase == PH_RUNNING);
	if (g_phase == PH_END || (b->monster && !running) || b->stun > 0.0f) {
		b->stuckT = 0.0f; b->stuckN = 0; b->stuckPos = b->pos;
		return;
	}

	int myNode = node_of(b->pos);
	V3 wish = v3(0, 0, 0);
	float speed = BOT_FLEE_SPEED;
	bool lunge = false;
	V3 lungeD = v3(0, 0, 0);

	if (b->monster) {
		speed = BOT_MONSTER_SPEED;
		bool h0 = b->hand[0].held >= 0, h1 = b->hand[1].held >= 0;
		if (h0 || h1) {                                       /* hold, then pull the arms apart */
			int vi = h0 ? b->hand[0].held : b->hand[1].held;
			bool both = (b->hand[0].held == vi && b->hand[1].held == vi);
			b->holdT += DT;
			if (b->holdT > BOT_HOLD_MAX) {                        /* can't rip from here: let go, then go again */
				b->holdT = 0.0f;
				b->cool = 1.2f;
				return;
			}
			in->grabA = true;
			V3 d = v3sub(g_act[vi].pos, b->pos);
			*dyaw = clampf(wrap_pi(atan2f(-d.x, -d.z) - b->yaw), -BOT_TURN_RATE * DT, BOT_TURN_RATE * DT);
			for (int h = 0; h < 2; h++) {
				in->sx[h] = (h == 0 ? -0.22f : 0.22f);
				in->sz[h] = 0.8f;
				in->yset[h] = 0.4f;
			}
			if (both && b->holdT > BOT_HOLD_T) {
				in->sx[0] = -1.0f; in->sx[1] = 1.0f;
				in->sz[0] = in->sz[1] = 0.3f;
			}
			b->stuckT = 0.0f; b->stuckN = 0; b->stuckPos = b->pos;
			return;
		}
		b->holdT = 0.0f;

		/* pick the runner that is closest by PATH (not through walls), stick with it unless
		 * another one is clearly closer */
		bool tOK = b->target >= 0 && g_act[b->target].alive && !g_act[b->target].monster;
		if (b->think <= 0.0f || !tOK) {
			static int ds[NNODE];
			bfs(myNode, ds);
			int best = -1;
			float bd = 1e9f;
			for (int i = 0; i < NUM_ACTORS; i++) {
				if (i == e || !g_act[i].alive || g_act[i].monster) continue;
				float d = (float)ds[node_of(g_act[i].pos)];
				if (i == b->target) d -= 2.0f;
				if (d < bd) { bd = d; best = i; }
			}
			b->target = best;
			bfs(best >= 0 ? node_of(g_act[best].pos) : myNode, b->dist);
			b->think = 0.25f;
		}
		if (b->target < 0) return;                            /* nobody left to chase */

		Actor *t = &g_act[b->target];
		V3 d = v3sub(t->pos, b->pos);
		V3 flat = v3(d.x, 0.0f, d.z);
		float dist = v3len(d);
		if (dist < BOT_SIGHT_R && fabsf(d.y) < 1.6f && b->dist[myNode] <= 2) {   /* close by path (not across a gap) and on my level: do I see them? */
			if (--b->sightT <= 0) {
				b->sightT = 3;
				b->sees = floor_clear(b->pos, t->pos, myNode / NCELL) && los(v3add(b->pos, v3(0, 0.1f, 0)), t->pos);
			}
		} else {
			b->sees = false;
		}
		if (b->sees && v3len(flat) > 0.3f) wish = v3norm(flat);                  /* run straight at them */
		else if (!bot_path_wish(b, &wish) && v3len(flat) > 0.3f && fabsf(d.y) < 1.6f) wish = v3norm(flat);
		lunge = b->sees && dist < BOT_LUNGE_R && b->cool <= 0.0f;
		lungeD = d;
	} else {
		/* runner: always heading somewhere the monster can not get to first */
		refresh_monster_field();
		int dg = b->dist[myNode];                             /* steps left to my current goal */
		bool atGoal = (dg <= 0 || dg >= 9999);
		bool stale = (b->think <= 0.0f) || (atGoal && (!b->selfPick || b->goalAge > 0.3f));
		if (!stale && b->goalAge > 0.3f && (float)g_dmField[b->goal] < 1.25f * (float)dg + 1.0f)
			stale = true;                                     /* the monster could beat me there now */
		if (stale) {
			bot_pick_escape(b, myNode);
			b->think = ((g_dmField[myNode] < 10) ? 0.35f : 1.0f) * (0.75f + 0.5f * frand01());   /* a little random so bots never plan together */
		}
		bot_path_wish(b, &wish);
	}

	if (b->nudge > 0.0f) {                                    /* wedged: shuffle back toward the cell centre */
		b->nudge -= DT;
		V3 w = v3sub(node_pos(myNode), b->pos); w.y = 0.0f;
		if (v3len(w) > 0.1f) wish = v3norm(w);
	}

	if (v3len(wish) > 0.01f) {
		float align = bot_gait(b, wish, speed, in, dyaw);
		in->mx = wish.x * speed * align;
		in->mz = wish.z * speed * align;
		if (v3len(v3sub(b->pos, b->stuckPos)) > 0.8f) { b->stuckPos = b->pos; b->stuckT = 0.0f; b->stuckN = 0; }
		else if ((b->stuckT += DT) > 1.5f) {                  /* not getting anywhere */
			b->stuckT = 0.0f; b->stuckPos = b->pos;
			if (++b->stuckN >= 3) {                           /* last resort: hop to the next cell */
				int nx = step_down(myNode, b->dist);
				place_actor(e, nx != myNode ? nx : myNode);
				g_dbgUnstick++;
				b->stuckN = 0;
			} else {
				b->nudge = 0.6f;
			}
		}
	} else {
		bot_stance(in, 0.1f);
		b->stuckT = 0.0f; b->stuckN = 0; b->stuckPos = b->pos;
	}

	if (lunge) {                                              /* arms out, grab */
		in->grabA = true;
		if (v3len(wish) < 0.01f)
			*dyaw = clampf(wrap_pi(atan2f(-lungeD.x, -lungeD.z) - b->yaw), -BOT_TURN_RATE * DT, BOT_TURN_RATE * DT);
		float ry = clampf(lungeD.y / ARM_REACH, -0.8f, 0.9f);
		for (int h = 0; h < 2; h++) {
			in->sx[h] = (h == 0 ? -0.2f : 0.2f);
			in->sz[h] = 1.0f;
			in->yset[h] = ry;
		}
	}
}

/* ---------------------------------------------------------------------------
 *  Round flow
 * ------------------------------------------------------------------------- */
static void start_round(void)
{
	g_round++;
	g_partRound = true;
	g_quality = 0; g_slowFrames = 0;               /* start every round at full detail; it drops again if the game struggles */
	g_monster = rand() % NUM_ACTORS;
	memset(g_gib, 0, sizeof(g_gib));
	memset(g_half, 0, sizeof(g_half));
	g_deadT = 0.0f; g_hurt = 0.0f; g_catcher = -1;

	int centerNode = node_id(0, 5, 5);
	static int dm[NNODE];
	bfs(centerNode, dm);
	int nodeOf[NUM_ACTORS];
	for (int e = 0; e < NUM_ACTORS; e++) {
		int n = centerNode;
		if (e != g_monster) {
			for (int t = 0; t < 300; t++) {
				n = random_node();
				bool clash = false;
				for (int k = 0; k < e; k++) if (nodeOf[k] == n) clash = true;
				if (dm[n] >= 6 && !clash) break;
			}
		}
		nodeOf[e] = n;
	}
	for (int e = 0; e < NUM_ACTORS; e++) {
		Actor *a = &g_act[e];
		float keepYaw = a->yaw, keepPitch = a->pitch;
		memset(a, 0, sizeof(*a));
		a->alive = true;
		a->monster = (e == g_monster);
		a->skin = (e == 0) ? g_set.furSkin : (g_set.furSkin + e) % 6;
		a->yaw = (e == 0) ? keepYaw : frand01() * 6.28f;
		a->pitch = (e == 0) ? keepPitch : 0.0f;
		a->goal = nodeOf[e];
		a->target = -1;
		a->think = frand01() * 0.6f;               /* so the bots do not all plan their routes in the same frame */
		place_actor(e, nodeOf[e]);
	}
	g_spawnNode = nodeOf[0];
	g_phase = PH_INTERMISSION;
	g_phaseT = INTERMISSION_T;
	g_msgTimer = 0;
}

static void end_round(bool monsterWon)
{
	g_phase = PH_END;
	g_phaseT = ROUND_END_T;
	if (g_online && !g_partRound) { set_msg("ROUND OVER", 300); return; }     /* you only watched this one */
	bool youWin = g_act[0].monster ? monsterWon : (g_act[0].alive && !monsterWon);
	if (youWin) g_wins++; else g_losses++;
	set_msg(youWin ? "YOU WIN THE ROUND!" : "YOU LOSE THE ROUND", 300);
}

static void round_update(void)
{
	if (g_phase == PH_INTERMISSION) {
		g_phaseT -= DT;
		if (g_phaseT <= 0.0f) {
			g_phase = PH_RUNNING; g_phaseT = ROUND_T;
			set_msg(g_act[0].monster ? "GO! CATCH THEM ALL" : "GO! RUN!", 120);
		}
	} else if (g_phase == PH_RUNNING) {
		g_phaseT -= DT;
		if (count_runners() == 0) end_round(true);
		else if (g_phaseT <= 0.0f) end_round(false);
		else if (!g_act[0].alive) {                    /* spectating: skip ahead a little later */
			g_deadT += DT;
			if (g_deadT > 4.0f) end_round(true);
		}
	} else {
		g_phaseT -= DT;
		if (g_phaseT <= 0.0f) start_round();
	}
}

/* ---------------------------------------------------------------------------
 *  ONLINE, part 2: keeping the game in step with the server.
 *
 *  Everybody simulates THEIR OWN body (so your movement feels exactly like offline) and sends
 *  its pose 15 times a second.  The server relays the poses, runs the round clock and picks the
 *  monster.  The monster is the referee for holding: it says who it holds (inside its pose),
 *  announces throws and rips as small events, and the victim's game follows the monster's hands.
 *
 *  Messages are tiny binary packets (see server/worker.js for the same layout).
 *    me -> server : 'P' + pose(36) | 'R' victim | 'H' victim vx vy vz | 'p' seq
 *    server -> me : 'W' id | 'T' snapshot | 'R' victim by | 'H' victim vx vy vz | 'p' seq | 'F' (full)
 * ------------------------------------------------------------------------- */
#define POSE_LEN 36

typedef struct {
	bool  used;                 /* a real player sits in this slot                */
	int   id;                   /* its id on the server                           */
	bool  have, fresh;          /* got a pose yet / next pose must snap           */
	V3    pos, vel, off[2];     /* latest received (off = hand offset from body)  */
	V3    curOff[2];            /* smoothed hand offsets                          */
	float yaw, pitch, tRecv;
	int   holdsMe;              /* bit0 / bit1: its left / right hand holds ME    */
} NetRemote;

static NetRemote g_nr[NUM_ACTORS];          /* index = local actor slot (0 = you, unused) */
static struct {
	int   myId;                 /* -1 until the server says hello                 */
	bool  welcomed, gotSnap, full;
	int   round;
	float holdGrace;            /* ignore "you are held" for a moment after a throw */
	float sendT, pingT;
	int   ping;                 /* ms                                             */
	u64   pingSentAt;
	u16   pingSeq;
	int   nPlayers;
} g_net;

static void put_i16(u8 *p, float v, float scale)
{
	int i = (int)lrintf(clampf(v * scale, -32767.0f, 32767.0f));
	p[0] = (u8)(i & 255);
	p[1] = (u8)((i >> 8) & 255);
}
static float get_i16(const u8 *p, float scale)
{
	return (float)(s16)(u16)(p[0] | (p[1] << 8)) / scale;
}

static void net_reset(void)
{
	memset(g_nr, 0, sizeof(g_nr));
	memset(&g_net, 0, sizeof(g_net));
	g_net.myId = -1;
	g_net.round = -1;
}

static int net_slot_of(int id)            /* server id -> local actor slot, or -1 */
{
	if (id < 0 || id >= NUM_ACTORS || g_net.myId < 0) return -1;
	if (id == g_net.myId) return 0;
	for (int s = 1; s < NUM_ACTORS; s++)
		if (g_nr[s].used && g_nr[s].id == id) return s;
	return -1;
}
static int net_id_of_slot(int s)          /* local actor slot -> server id, or 255 */
{
	if (s == 0) return g_net.myId >= 0 ? g_net.myId : 255;
	if (s > 0 && s < NUM_ACTORS && g_nr[s].used) return g_nr[s].id;
	return 255;
}

/* "BOT 3" offline, "PLAYER 3" online */
static void who_name(int slot, char *out, size_t n)
{
	if (g_online) snprintf(out, n, "PLAYER %d", net_id_of_slot(slot) + 1);
	else          snprintf(out, n, "BOT %d", slot);
}

static void net_add_remote(int id)
{
	for (int s = 1; s < NUM_ACTORS; s++) {
		if (g_nr[s].used) continue;
		memset(&g_nr[s], 0, sizeof(g_nr[s]));
		g_nr[s].used = true;
		g_nr[s].id = id;
		g_nr[s].fresh = true;
		Actor *a = &g_act[s];
		memset(a, 0, sizeof(*a));
		a->alive = true;
		a->skin = (g_set.furSkin + s) % 6;
		a->target = -1;
		place_actor(s, node_id(0, 5, 5));
		a->reach = ARM_REACH;
		a->aspeed = 1.0f;
		return;
	}
}

static void net_drop_remote(int s)
{
	g_nr[s].used = false;
	g_act[s].alive = false;
	for (int e = 0; e < NUM_ACTORS; e++) {
		if (g_act[e].holder == s) { g_act[e].holder = -1; g_act[e].tear = 0.0f; }
		for (int h = 0; h < 2; h++)
			if (g_act[e].hand[h].held == s) g_act[e].hand[h].held = -1;
	}
}

/* every runner starts somewhere different (same answer on every 3DS, so nobody needs to agree) */
static int net_spawn_node(int seed, int id)
{
	static int dm[NNODE];
	int center = node_id(0, 5, 5);
	bfs(center, dm);
	u32 s = (u32)seed * 2654435761u + (u32)(id + 1) * 40503u + 12345u;
	for (int t = 0; t < 400; t++) {
		s = s * 1664525u + 1013904223u;
		int c = (int)((s >> 8) % (u32)NNODE);
		if (g_nodeReach[c] && !g_nodeRamp[c] && dm[c] >= 6) return c;
	}
	return center;
}

/* a new round (or first look at the lobby): reset everybody */
static void net_begin_round(int round, int monId, int seed, int aliveM)
{
	g_round = round;
	g_quality = 0; g_slowFrames = 0;
	memset(g_gib, 0, sizeof(g_gib));
	memset(g_half, 0, sizeof(g_half));
	g_deadT = 0.0f; g_hurt = 0.0f; g_catcher = -1;
	g_monster = (monId == 255) ? -1 : net_slot_of(monId);
	int center = node_id(0, 5, 5);
	for (int e = 0; e < NUM_ACTORS; e++) {
		bool here = (e == 0) || g_nr[e].used;
		Actor *a = &g_act[e];
		float ky = a->yaw, kp = a->pitch;
		int keepSkin = a->skin;
		memset(a, 0, sizeof(*a));
		if (!here) continue;
		int id = net_id_of_slot(e);
		a->alive = (id < 8) && (((aliveM >> id) & 1) != 0);
		a->monster = (monId != 255 && id == monId);
		a->skin = (e == 0) ? g_set.furSkin : keepSkin % 6;
		a->yaw = (e == 0) ? ky : 0.0f;
		a->pitch = (e == 0) ? kp : 0.0f;
		a->target = -1;
		int node = center;
		if (e == 0 && !a->monster) node = net_spawn_node(seed, id);
		place_actor(e, node);
		a->reach = ARM_REACH;
		a->aspeed = 1.0f;
		if (e == 0) g_spawnNode = node;
		else { g_nr[e].fresh = true; g_nr[e].have = false; g_nr[e].holdsMe = 0; }
	}
	g_partRound = g_act[0].alive;
}

/* a pose from another player */
static void net_apply_pose(int s, const u8 *p)
{
	Actor *a = &g_act[s];
	NetRemote *r = &g_nr[s];
	a->skin = p[1] % 6;
	a->reach = fmaxf(0.5f, (float)p[2] * 0.01f);
	a->hand[0].grabbed = (p[0] & 1) != 0;
	a->hand[1].grabbed = (p[0] & 2) != 0;
	int hl = p[3], hr = p[4];
	float tear = (float)p[5] / 255.0f, stretch = fmaxf(1.0f, (float)p[6] / 50.0f);
	r->pos = v3(get_i16(p + 8, 100.0f), get_i16(p + 10, 100.0f), get_i16(p + 12, 100.0f));
	r->vel = v3(get_i16(p + 14, 100.0f), get_i16(p + 16, 100.0f), get_i16(p + 18, 100.0f));
	r->yaw = get_i16(p + 20, 10000.0f);
	r->pitch = get_i16(p + 22, 10000.0f);
	for (int h = 0; h < 2; h++)
		r->off[h] = v3(get_i16(p + 24 + h * 6, 100.0f), get_i16(p + 26 + h * 6, 100.0f), get_i16(p + 28 + h * 6, 100.0f));
	r->tRecv = g_time;
	r->have = true;

	/* who is this player holding?  (only a monster ever holds anybody) */
	a->hand[0].held = (hl != 255) ? net_slot_of(hl) : -1;
	a->hand[1].held = (hr != 255) ? net_slot_of(hr) : -1;
	for (int v = 0; v < NUM_ACTORS; v++) {
		if (v == s || (v != 0 && !g_nr[v].used)) continue;
		Actor *va = &g_act[v];
		int vid = net_id_of_slot(v);
		bool l = (hl == vid), rr = (hr == vid);
		if (l || rr) {
			if (v == 0 && g_net.holdGrace > 0.0f) continue;       /* just thrown: ignore the old "held" state */
			va->holder = s;
			if (l && rr) { va->tear = tear; va->stretch = stretch; } else va->tear = 0.0f;
			if (v == 0) r->holdsMe = (l ? 1 : 0) | (rr ? 2 : 0);
		} else if (va->holder == s) {
			va->holder = -1;
			va->tear = 0.0f;
			if (v == 0) r->holdsMe = 0;
		}
	}
}

/* every 1/60 s: glide a remote player toward what the network last told us */
static void net_remote_step(int e)
{
	Actor *a = &g_act[e];
	NetRemote *r = &g_nr[e];
	if (!r->used || !a->alive || !r->have) return;
	if (a->holder < 0 && a->stretch != 1.0f) a->stretch += (1.0f - a->stretch) * 0.25f;
	float age = clampf(g_time - r->tRecv, 0.0f, 0.15f);
	V3 tgt = v3add(r->pos, v3mul(r->vel, age));
	if (r->fresh || v3len(v3sub(tgt, a->pos)) > 3.0f) {
		a->pos = tgt;
		a->yaw = r->yaw; a->pitch = r->pitch;
		for (int h = 0; h < 2; h++) r->curOff[h] = r->off[h];
		r->fresh = false;
	} else {
		if (a->holder != 0) a->pos = v3add(a->pos, v3mul(v3sub(tgt, a->pos), 0.30f));   /* held by YOU: your own game moves them */
		a->yaw = wrap_pi(a->yaw + wrap_pi(r->yaw - a->yaw) * 0.35f);
		a->pitch += (r->pitch - a->pitch) * 0.35f;
		for (int h = 0; h < 2; h++) r->curOff[h] = v3add(r->curOff[h], v3mul(v3sub(r->off[h], r->curOff[h]), 0.40f));
	}
	a->vel = r->vel;
	for (int h = 0; h < 2; h++) a->hand[h].H = v3add(a->pos, r->curOff[h]);
	for (int h = 0; h < 2; h++) a->hand[h].elbow = arm_elbow(a, h, shoulder_pos(a, h), a->hand[h].H);
}

/* you are held by another player's monster: follow its hands (what the monster's own game does to its victims) */
static void net_follow_holder(void)
{
	Actor *me = &g_act[0];
	if (!me->alive || me->holder <= 0) return;
	const Actor *m = &g_act[me->holder];
	int mask = g_nr[me->holder].holdsMe;
	if (!mask) return;
	V3 target = (mask == 3) ? v3mul(v3add(m->hand[0].H, m->hand[1].H), 0.5f) : m->hand[mask == 1 ? 0 : 1].H;
	target = v3add(target, yaw_rot(v3(0, 0, -0.30f), m->yaw));
	me->pos = v3add(me->pos, v3mul(v3sub(target, me->pos), 0.5f));
	resolve_sphere(&me->pos, BODY_R, NULL);
	me->vel = v3(0, 0, 0);
}

static void net_send_rip(int slot)
{
	u8 m[2] = { 'R', (u8)net_id_of_slot(slot) };
	nt_send_event(m, 2);
}

static void net_send_throw(int slot, V3 v)
{
	u8 m[8];
	m[0] = 'H';
	m[1] = (u8)net_id_of_slot(slot);
	put_i16(m + 2, v.x, 100.0f);
	put_i16(m + 4, v.y, 100.0f);
	put_i16(m + 6, v.z, 100.0f);
	nt_send_event(m, 8);
}

static void net_send_my_pose(void)
{
	u8 m[1 + POSE_LEN];
	memset(m, 0, sizeof(m));
	m[0] = 'P';
	u8 *p = m + 1;
	const Actor *a = &g_act[0];
	p[0] = (u8)((a->hand[0].grabbed ? 1 : 0) | (a->hand[1].grabbed ? 2 : 0));
	p[1] = (u8)(a->skin % 6);
	p[2] = (u8)clampf(ARM_REACH * st_reach() * 100.0f + 0.5f, 0.0f, 255.0f);
	int hid[2] = { 255, 255 };
	for (int h = 0; h < 2; h++)
		if (a->hand[h].held >= 0) hid[h] = net_id_of_slot(a->hand[h].held);
	p[3] = (u8)hid[0];
	p[4] = (u8)hid[1];
	p[5] = 0; p[6] = 50;
	if (hid[0] != 255 && hid[0] == hid[1]) {                  /* both hands on one victim: share the stretch + tear */
		const Actor *v = &g_act[a->hand[0].held];
		p[5] = (u8)clampf(v->tear * 255.0f + 0.5f, 0.0f, 255.0f);
		p[6] = (u8)clampf(v->stretch * 50.0f + 0.5f, 50.0f, 255.0f);
	}
	put_i16(p + 8, a->pos.x, 100.0f);  put_i16(p + 10, a->pos.y, 100.0f); put_i16(p + 12, a->pos.z, 100.0f);
	put_i16(p + 14, a->vel.x, 100.0f); put_i16(p + 16, a->vel.y, 100.0f); put_i16(p + 18, a->vel.z, 100.0f);
	put_i16(p + 20, a->yaw, 10000.0f);
	put_i16(p + 22, a->pitch, 10000.0f);
	for (int h = 0; h < 2; h++) {
		V3 o = v3sub(a->hand[h].H, a->pos);
		put_i16(p + 24 + h * 6, o.x, 100.0f); put_i16(p + 26 + h * 6, o.y, 100.0f); put_i16(p + 28 + h * 6, o.z, 100.0f);
	}
	nt_send_pose(m, (int)sizeof(m));
}

/* the server's world snapshot: players present, round clock, who is the monster, who is alive, poses */
static void net_on_snapshot(const u8 *m, int len)
{
	if (len < 12 || g_net.myId < 0 || g_net.myId >= NUM_ACTORS) return;
	int phase = m[1] & 3;
	int round = m[2] | (m[3] << 8);
	int monId = m[4];
	bool monWon = (m[5] & 1) != 0;
	float left = (float)(m[6] | (m[7] << 8)) * 0.1f;
	int presentM = m[8], aliveM = m[9], seed = m[10], cnt = m[11];
	bool first = !g_net.gotSnap;

	/* who is here */
	g_net.nPlayers = 0;
	for (int id = 0; id < NUM_ACTORS; id++) {
		bool here = ((presentM >> id) & 1) != 0;
		if (here) g_net.nPlayers++;
		if (id == g_net.myId) continue;
		int slot = net_slot_of(id);
		if (here && slot < 0) net_add_remote(id);
		else if (!here && slot >= 0) net_drop_remote(slot);
	}

	/* new round, or the round was called off and we are back in the lobby */
	if (first || round != g_net.round || (phase == 0 && g_phase != PH_WAIT)) {
		g_net.round = round;
		net_begin_round(round, monId, seed, aliveM);
	}
	g_net.gotSnap = true;

	/* the round clock */
	static const int k_phaseMap[4] = { PH_WAIT, PH_INTERMISSION, PH_RUNNING, PH_END };
	int np = k_phaseMap[phase];
	if (np != g_phase) {
		if (np == PH_END) end_round(monWon);
		else {
			g_phase = np;
			if (np == PH_RUNNING && g_act[0].alive) set_msg(g_act[0].monster ? "GO! CATCH THEM ALL" : "GO! RUN!", 120);
		}
	}
	if (g_phase == np) g_phaseT = left;

	/* the dead stay dead until the next round */
	for (int e = 0; e < NUM_ACTORS; e++) {
		int id = net_id_of_slot(e);
		if (id >= 8 || (e > 0 && !g_nr[e].used)) continue;
		if (!((aliveM >> id) & 1) && g_act[e].alive) g_act[e].alive = false;
	}

	/* everybody's pose */
	int off = 12;
	for (int i = 0; i < cnt; i++) {
		if (off + 1 + POSE_LEN > len) break;
		int slot = net_slot_of(m[off]);
		if (slot > 0) net_apply_pose(slot, m + off + 1);
		off += 1 + POSE_LEN;
	}

	if (g_scene == SC_CONNECT) { g_scene = SC_GAME; g_menuNote[0] = 0; }
}

/* one message from the server */
static void net_handle(const u8 *m, int len)
{
	if (len < 1) return;
	switch (m[0]) {
	case 'W':                                          /* welcome: here is your id */
		if (len >= 3 && m[1] < NUM_ACTORS) { g_net.myId = m[1]; g_net.welcomed = true; g_online = true; }
		break;
	case 'F':
		g_net.full = true;
		break;
	case 'T':
		if (g_net.welcomed) net_on_snapshot(m, len);
		break;
	case 'R':                                          /* somebody was torn apart */
		if (len >= 3 && g_net.gotSnap) {
			int vs = net_slot_of(m[1]), bs = net_slot_of(m[2]);
			if (vs >= 0 && bs >= 0 && g_act[vs].alive) {
				V3 away = v3norm(v3sub(g_act[vs].pos, g_act[bs].pos));
				rip_actor(vs, bs, away);
			}
		}
		break;
	case 'H':                                          /* the monster threw somebody */
		if (len >= 8 && g_net.gotSnap && m[1] == g_net.myId && g_act[0].alive) {
			Actor *me = &g_act[0];
			me->holder = -1;
			me->tear = 0.0f;
			me->vel = v3(get_i16(m + 2, 100.0f), get_i16(m + 4, 100.0f), get_i16(m + 6, 100.0f));
			me->fly = THROW_FLY_T;
			me->stun = 0.0f;
			g_net.holdGrace = 0.5f;
			for (int s = 1; s < NUM_ACTORS; s++) g_nr[s].holdsMe = 0;
			g_shake = fmaxf(g_shake, 0.35f);
			set_msg("YOU WERE THROWN!", 45);
		}
		break;
	case 'p':
		if (len >= 3 && (u16)(m[1] | (m[2] << 8)) == g_net.pingSeq) {
			g_net.ping = (int)(osGetTime() - g_net.pingSentAt);
			if (g_net.ping < 0) g_net.ping = 0;
		}
		break;
	default: break;
	}
}

static void net_pump(void)
{
	NetMsg m;
	for (int guard = 0; guard < 60 && nt_pop(&m); guard++) net_handle(m.d, m.len);
}

/* once per rendered frame while online: send our pose 15x/s and a ping every second */
static void net_frame(float dt)
{
	if (g_nt.state != NETS_ONLINE || g_net.myId < 0 || !g_net.gotSnap) return;
	if (g_net.holdGrace > 0.0f) g_net.holdGrace -= dt;
	g_net.sendT -= dt;
	if (g_net.sendT <= 0.0f) { g_net.sendT = 1.0f / 15.0f; net_send_my_pose(); }
	g_net.pingT -= dt;
	if (g_net.pingT <= 0.0f) {
		g_net.pingT = 1.0f;
		g_net.pingSeq++;
		g_net.pingSentAt = osGetTime();
		u8 m[3] = { 'p', (u8)(g_net.pingSeq & 255), (u8)(g_net.pingSeq >> 8) };
		nt_send_event(m, 3);
	}
}

/* the round clock while online: the server decides, we only count down between snapshots */
static void net_round_tick(void)
{
	if (g_phase != PH_WAIT && g_phaseT > 0.0f) g_phaseT -= DT;
	if (g_phase == PH_RUNNING && !g_act[0].alive) g_deadT += DT;
}

/* One fixed 1/60 s world step: player input in, everything else follows. */
static void update_game(const GameInput *in, float dyaw, float dpitch)
{
	g_time += DT;
	for (int e = 0; e < NUM_ACTORS; e++) {
		Actor *a = &g_act[e];
		if (!a->alive) continue;
		GameInput gi;
		float dy = 0.0f, dp = 0.0f;
		if (e == 0) { gi = *in; dy = dyaw; dp = dpitch; }
		else if (g_online) { net_remote_step(e); continue; }          /* other players: follow the network */
		else        { bot_think(e, &gi, &dy); }
		actor_step(e, &gi, dy, dp);
	}
	if (g_online) net_follow_holder();                                  /* held by another player's monster */
	gibs_update();
	halves_update();
	if (g_online) net_round_tick(); else round_update();
	if (g_act[0].alive && g_act[0].holder >= 0) {        /* you are being held */
		g_hurt = fmaxf(g_hurt, g_act[0].tear);
		g_shake = fmaxf(g_shake, 0.1f + 0.4f * g_act[0].tear);
	}
	g_slap = fmaxf(0.0f, g_slap - 3.0f * DT);
	if (!(g_act[0].alive && g_act[0].holder >= 0) && g_act[0].alive) g_hurt = fmaxf(0.0f, g_hurt - 0.9f * DT);
	g_shake = fmaxf(0.0f, g_shake - 2.5f * DT);
	if (g_msgTimer > 0) g_msgTimer--;
}

static void reset_player(void)       /* B button */
{
	Actor *a = &g_act[0];
	if (!a->alive || a->holder >= 0) return;
	for (int h = 0; h < 2; h++) release_hand(a, h);          /* never leave somebody stuck in a hand that is gone */
	place_actor(0, g_spawnNode);
}

/* ---------------------------------------------------------------------------
 *  Gyroscope handling + calibration wizard
 * ------------------------------------------------------------------------- */
static int   g_yawAxis = 2, g_pitchAxis = 1;     /* 0=x 1=y 2=z of angularRate */
static float g_yawSign = 1.0f, g_pitchSign = 1.0f;
static int   g_calStage = 0;                     /* 0 idle, 1 yaw, 2 pitch */
static bool  g_calPending = false;               /* wizard starts once the sensor is re-zeroed */
static float g_calTimer = 0.0f;
static float g_calSum[3];
static char  g_calMsg[48] = "";
static float g_gyroBias[3];                      /* resting offset of the sensor */
static float g_gyroC[3];                         /* bias-corrected raw rates (shown on the HUD) */

/* The sensor can output junk for a moment after it is switched on and every
 * unit has a small resting offset.  If that offset is not removed the camera
 * slowly turns by itself, so: ignore the first second, then average a still
 * second to learn the offset, and keep re-learning it whenever the 3DS rests. */
#define GYRO_WARMUP    60        /* frames ignored right after enabling the sensor   */
#define GYRO_COLLECT   60        /* frames averaged to find the resting offset       */
#define GYRO_STILL     40.0f     /* max raw spread allowed while zeroing             */
#define GYRO_TRACK_N   30        /* frames in the "is it resting?" window            */
#define GYRO_TRACK_SPREAD 14.0f  /* raw spread that still counts as resting          */
#define GYRO_TRACK_MAX 60.0f     /* never track away from the offset by more than this */
static int   g_gyroState = 0;                    /* 0 warm-up, 1 zeroing, 2 running */
static int   g_gyroCount = 0, g_gyroTries = 0, g_gNonZero = 0;
static float g_gSum[3], g_gMin[3], g_gMax[3];
static float g_ring[GYRO_TRACK_N][3];
static int   g_ringPos = 0, g_ringFill = 0;

static int best_axis(const float s[3], int exclude, float *val)
{
	int best = -1;
	float bv = 0.0f;
	for (int i = 0; i < 3; i++) {
		if (i == exclude) continue;
		if (best < 0 || fabsf(s[i]) > fabsf(bv)) { best = i; bv = s[i]; }
	}
	*val = bv;
	return best;
}

static void gyro_collect_reset(void)
{
	g_gyroCount = 0; g_gNonZero = 0;
	for (int i = 0; i < 3; i++) { g_gSum[i] = 0.0f; g_gMin[i] = 1e9f; g_gMax[i] = -1e9f; }
}

static void gyro_begin_zero(void)
{
	g_gyroState = 0; g_gyroCount = 0; g_gyroTries = 0;
	g_ringPos = 0; g_ringFill = 0;
}

/* Calibration wizard: re-zero first, then 2 quick gestures (turn left, tilt up) */
static void start_calibration(void)
{
	g_calPending = true;
	g_calStage = 0;
	gyro_begin_zero();
}

/* raw = gyro axes (x,y,z) in raw units.  Outputs this frame's look change in radians. */
static void process_gyro(const float raw[3], float *dyaw, float *dpitch)
{
	*dyaw = 0.0f;
	*dpitch = 0.0f;

	if (g_gyroState == 0) {                                   /* warm-up */
		snprintf(g_calMsg, sizeof(g_calMsg), "GYRO: HOLD STILL...");
		if (++g_gyroCount >= GYRO_WARMUP) { g_gyroState = 1; gyro_collect_reset(); }
		return;
	}
	if (g_gyroState == 1) {                                   /* learn the resting offset */
		snprintf(g_calMsg, sizeof(g_calMsg), "GYRO: HOLD STILL...");
		for (int i = 0; i < 3; i++) {
			g_gSum[i] += raw[i];
			if (raw[i] < g_gMin[i]) g_gMin[i] = raw[i];
			if (raw[i] > g_gMax[i]) g_gMax[i] = raw[i];
		}
		if (raw[0] != 0.0f || raw[1] != 0.0f || raw[2] != 0.0f) g_gNonZero++;
		if (++g_gyroCount >= GYRO_COLLECT) {
			bool still = g_gNonZero >= GYRO_COLLECT / 2;      /* sensor really delivering data */
			for (int i = 0; i < 3; i++)
				if (g_gMax[i] - g_gMin[i] > GYRO_STILL) still = false;
			if (!still && ++g_gyroTries < 8) { gyro_collect_reset(); return; }
			for (int i = 0; i < 3; i++) g_gyroBias[i] = g_gSum[i] / (float)g_gyroCount;
			g_gyroState = 2;
			g_calMsg[0] = 0;
			set_msg(still ? "GYRO ZEROED" : "GYRO: NO STEADY SIGNAL", 120);
			if (g_calPending) {
				g_calPending = false;
				g_calStage = 1; g_calTimer = 2.0f;
				memset(g_calSum, 0, sizeof(g_calSum));
			}
		}
		return;
	}

	/* running: keep re-learning the offset while the 3DS is resting */
	g_ring[g_ringPos][0] = raw[0]; g_ring[g_ringPos][1] = raw[1]; g_ring[g_ringPos][2] = raw[2];
	g_ringPos = (g_ringPos + 1) % GYRO_TRACK_N;
	if (g_ringFill < GYRO_TRACK_N) g_ringFill++;
	if (g_ringFill == GYRO_TRACK_N && g_calStage == 0) {
		float mean[3];
		bool resting = true;
		for (int i = 0; i < 3; i++) {
			float lo = 1e9f, hi = -1e9f, sum = 0.0f;
			for (int k = 0; k < GYRO_TRACK_N; k++) {
				float v = g_ring[k][i];
				if (v < lo) lo = v;
				if (v > hi) hi = v;
				sum += v;
			}
			mean[i] = sum / (float)GYRO_TRACK_N;
			if (hi - lo > GYRO_TRACK_SPREAD || fabsf(mean[i] - g_gyroBias[i]) > GYRO_TRACK_MAX) resting = false;
		}
		if (resting)
			for (int i = 0; i < 3; i++) g_gyroBias[i] += (mean[i] - g_gyroBias[i]) * 0.05f;
	}

	float c[3], dps[3];
	for (int i = 0; i < 3; i++) {
		c[i] = raw[i] - g_gyroBias[i];
		g_gyroC[i] = c[i];
		dps[i] = c[i] / GYRO_RAW_PER_DPS;
		if (fabsf(dps[i]) < GYRO_DEADZONE_DPS) dps[i] = 0.0f;
	}

	if (g_calStage != 0) {
		for (int i = 0; i < 3; i++) g_calSum[i] += c[i];
		g_calTimer -= DT;
		if (g_calStage == 1)
			snprintf(g_calMsg, sizeof(g_calMsg), "CAL 1/2: TURN 3DS LEFT  %.1f", g_calTimer > 0 ? g_calTimer : 0.0f);
		else
			snprintf(g_calMsg, sizeof(g_calMsg), "CAL 2/2: TILT 3DS UP    %.1f", g_calTimer > 0 ? g_calTimer : 0.0f);
		if (g_calTimer <= 0.0f) {
			float val;
			int ax = best_axis(g_calSum, g_calStage == 2 ? g_yawAxis : -1, &val);
			if (ax < 0 || fabsf(val) < 3000.0f) {
				g_calStage = 0;
				g_calMsg[0] = 0;
				set_msg("CAL FAILED - move more, retry", 180);
			} else if (g_calStage == 1) {
				g_yawAxis = ax; g_yawSign = signf(val);
				g_calStage = 2; g_calTimer = 2.0f;
				memset(g_calSum, 0, sizeof(g_calSum));
			} else {
				char t[40];
				g_pitchAxis = ax; g_pitchSign = signf(val);
				g_calStage = 0;
				g_calMsg[0] = 0;
				snprintf(t, sizeof(t), "CAL OK  yaw=%c pitch=%c", 'x' + g_yawAxis, 'x' + g_pitchAxis);
				set_msg(t, 180);
			}
		}
		return;
	}
	float sens = st_gyro();
	*dyaw   = g_yawSign   * dps[g_yawAxis]   * sens * DT * DEG2RAD;
	*dpitch = g_pitchSign * dps[g_pitchAxis] * sens * DT * DEG2RAD;
}


/* ---------------------------------------------------------------------------
 *  2D drawing: pixel-font text and rectangles, batched into dynamic vertex
 *  buffers.  The top screen HUD sits on the zero-parallax plane (so it is flat
 *  in 3D); the bottom screen UI is drawn the same way with a mono camera.
 * ------------------------------------------------------------------------- */
typedef struct { float r, g, b, a; } Col;
typedef struct { Vertex *v; int n, cap; } VBuf;
static VBuf g_hudB, g_uiB;

static const Col C_WHITE  = { 1.00f, 1.00f, 1.00f, 1.0f };
static const Col C_CREAM  = { 0.96f, 0.91f, 0.72f, 1.0f };
static const Col C_YELLOW = { 1.00f, 0.86f, 0.25f, 1.0f };
static const Col C_RED    = { 0.95f, 0.14f, 0.10f, 1.0f };
static const Col C_GREEN  = { 0.35f, 0.90f, 0.40f, 1.0f };
static const Col C_GREY   = { 0.62f, 0.60f, 0.54f, 1.0f };
static const Col C_BLACK  = { 0.00f, 0.00f, 0.00f, 0.85f };
static const Col C_PANEL  = { 0.17f, 0.15f, 0.09f, 1.0f };
static const Col C_PANEL2 = { 0.26f, 0.22f, 0.10f, 1.0f };
static const Col C_HDR    = { 0.12f, 0.10f, 0.05f, 1.0f };

static void vb_init(VBuf *b, int start, int cap) { b->v = g_vbo + start; b->n = 0; b->cap = cap; }

static void vb_quad(VBuf *b, float x0, float y0, float x1, float y1, float u0, float v0, float u1, float v1, Col c)
{
	if (b->n + 6 > b->cap) return;
	/* PICA200 textures are stored upside-down: V = 0 is the BOTTOM row of the
	 * atlas.  The font/solid-cell UVs above are written top-down, so flip V here. */
	v0 = 1.0f - v0;
	v1 = 1.0f - v1;
	Vertex q[4] = {
		{ x0, y0, 0, u0, v0, c.r, c.g, c.b, c.a }, { x1, y0, 0, u1, v0, c.r, c.g, c.b, c.a },
		{ x1, y1, 0, u1, v1, c.r, c.g, c.b, c.a }, { x0, y1, 0, u0, v1, c.r, c.g, c.b, c.a }
	};
	static const int idx[6] = { 0, 1, 2, 0, 2, 3 };
	for (int i = 0; i < 6; i++) b->v[b->n++] = q[idx[i]];
}

static void vb_rect(VBuf *b, float x, float y, float w, float h, Col c)
{
	const float t = 4.0f / 64.0f;                       /* middle of the solid font cell */
	vb_quad(b, floorf(x), floorf(y), floorf(x) + w, floorf(y) + h, t, t, t, t, c);
}

static int text_w(const char *s, int scale) { return (int)strlen(s) * 6 * scale; }

static void vb_text(VBuf *b, float x, float y, int scale, const char *s, Col c)
{
	float px = floorf(x), py = floorf(y);
	for (; *s; s++, px += 6.0f * (float)scale) {
		int cell = font_cell(*s);
		if (cell == 1) continue;
		float u0 = (float)((cell % 8) * 8) / 64.0f, u1 = (float)((cell % 8) * 8 + 6) / 64.0f;
		float v0 = (float)((cell / 8) * 8) / 64.0f,  v1 = (float)((cell / 8) * 8 + 8) / 64.0f;
#if TEXT_FLIP_V
		float t = v0; v0 = v1; v1 = t;
#endif
		vb_quad(b, px, py, px + 6.0f * (float)scale, py + 8.0f * (float)scale, u0, v0, u1, v1, c);
	}
}

static void vb_text_sh(VBuf *b, float x, float y, int scale, const char *s, Col c)
{
	float o = (scale >= 3) ? 2.0f : 1.0f;
	vb_text(b, x + o, y + o, scale, s, C_BLACK);
	vb_text(b, x, y, scale, s, c);
}

static void vb_text_c(VBuf *b, float cx, float y, int scale, const char *s, Col c, bool shadow)
{
	float x = cx - (float)text_w(s, scale) * 0.5f;
	if (shadow) vb_text_sh(b, x, y, scale, s, c); else vb_text(b, x, y, scale, s, c);
}

static void vb_bar(VBuf *b, float x, float y, float w, float h, float frac, Col fill)
{
	vb_rect(b, x - 1, y - 1, w + 2, h + 2, C_BLACK);
	vb_rect(b, x, y, w, h, C_PANEL);
	if (frac > 0.0f) vb_rect(b, x, y, w * clampf(frac, 0.0f, 1.0f), h, fill);
}

static void vb_flush(const VBuf *b, int start)
{
	if (b->n > 0) GSPGPU_FlushDataCache(g_vbo + start, (u32)(sizeof(Vertex) * (size_t)b->n));
}

/* ---------------------------------------------------------------------------
 *  Top-screen HUD
 * ------------------------------------------------------------------------- */
static void hud_build(void)
{
	VBuf *b = &g_hudB;
	vb_init(b, g_hudStart, HUD_VERTS);
	const Actor *me = &g_act[0];
	bool dead = !me->alive;
	int secs = (int)ceilf(g_phaseT);
	if (secs < 0) secs = 0;
	char buf[64];

	const bool watching = dead && g_online && g_catcher < 0;      /* online: you joined during a round and just watch */
	if (dead && !watching) vb_rect(b, 0, 0, 400, 240, (Col){ 0.30f, 0.0f, 0.0f, 0.38f });

	/* top bar: role, timer, runners */
	const char *role = dead ? "SPECTATING" : (g_phase == PH_WAIT ? "LOBBY" : (me->monster ? "YOU: MONSTER" : "YOU: RUNNER"));
	vb_text_sh(b, 8, 8, 2, role, dead ? C_GREY : (g_phase == PH_WAIT ? C_CREAM : (me->monster ? C_RED : C_GREEN)));
	if (g_phase == PH_RUNNING) {
		snprintf(buf, sizeof(buf), "%d:%02d", secs / 60, secs % 60);
		vb_text_c(b, 200, 6, 3, buf, secs <= 10 ? C_RED : C_WHITE, true);
	}
	snprintf(buf, sizeof(buf), "RUNNERS %d", count_runners());
	vb_text_sh(b, 392.0f - (float)text_w(buf, 2), 8, 2, buf, C_CREAM);
	snprintf(buf, sizeof(buf), "ROUND %d", g_round);
	vb_text_sh(b, 8, 28, 1, buf, C_GREY);
	snprintf(buf, sizeof(buf), "%d FPS Q%d", (int)(g_fps + 0.5f), g_quality);      /* Q0 = full detail, Q2 = the game lowered detail to keep up */
	vb_text_sh(b, 392.0f - (float)text_w(buf, 1), 230, 1, buf, g_fps < 50.0f ? C_YELLOW : C_GREY);

	/* intermission: big countdown */
	if (g_phase == PH_INTERMISSION) {
		vb_text_c(b, 200, 52, 3, "INTERMISSION", C_YELLOW, true);
		snprintf(buf, sizeof(buf), "%d", secs);
		vb_text_c(b, 200, 88, 8, buf, secs <= 3 ? C_RED : C_WHITE, true);
		if (me->monster) snprintf(buf, sizeof(buf), "YOU ARE THE MONSTER");
		else if (g_monster >= 0) {
			char nm[24];
			who_name(g_monster, nm, sizeof(nm));
			snprintf(buf, sizeof(buf), "%s IS THE MONSTER - RUN!", nm);
		} else buf[0] = 0;
		vb_text_c(b, 200, 164, 2, buf, me->monster ? C_RED : C_CREAM, true);
		vb_text_c(b, 200, 188, 1, "THE MONSTER IS RELEASED WHEN THE TIMER HITS 0", C_GREY, true);
	}

	/* waiting for other players (online lobby) */
	if (g_phase == PH_WAIT && !dead) {
		vb_text_c(b, 200, 52, 3, "WAITING FOR PLAYERS", C_YELLOW, true);
		snprintf(buf, sizeof(buf), "%d OF %d PLAYERS HERE", g_net.nPlayers, NUM_ACTORS);
		vb_text_c(b, 200, 96, 2, buf, C_CREAM, true);
		vb_text_c(b, 200, 124, 1, "A ROUND STARTS WHEN 2 OR MORE PLAYERS ARE ONLINE", C_GREY, true);
		vb_text_c(b, 200, 138, 1, "YOU CAN PRACTISE MOVING AROUND UNTIL THEN", C_GREY, true);
	}

	/* you died */
	if (dead) {
		if (watching) {
			vb_text_c(b, 200, 60, 5, "WATCHING", C_GREY, true);
			snprintf(buf, sizeof(buf), "YOU JOINED DURING A ROUND");
		} else {
			vb_text_c(b, 200, 60, 7, "YOU DIED", C_RED, true);
			if (g_catcher > 0) {
				char nm[24];
				who_name(g_catcher, nm, sizeof(nm));
				snprintf(buf, sizeof(buf), "TORN APART BY %s", nm);
			} else snprintf(buf, sizeof(buf), "YOU WERE TORN APART");
		}
		vb_text_c(b, 200, 130, 2, buf, C_CREAM, true);
		if (g_phase == PH_RUNNING) {
			if (g_online) snprintf(buf, sizeof(buf), "ROUND ENDS IN %d", secs);
			else          snprintf(buf, sizeof(buf), "ROUND ENDS IN %d", (int)ceilf(fmaxf(4.0f - g_deadT, 0.0f)));
		} else            snprintf(buf, sizeof(buf), "NEXT ROUND IN %d", secs);
		vb_text_c(b, 200, 158, 2, buf, C_GREY, true);
	} else if (g_phase == PH_END) {
		if (g_msgTimer > 0) vb_text_c(b, 200, 92, 3, g_msg, C_YELLOW, true);
		snprintf(buf, sizeof(buf), "NEXT ROUND IN %d", secs);
		vb_text_c(b, 200, 136, 2, buf, C_CREAM, true);
	} else if (g_msgTimer > 0) {
		vb_text_c(b, 200, 176, 2, g_msg, C_YELLOW, true);
	}

	/* you are being held by the monster */
	if (!dead && me->holder >= 0) {
		vb_text_c(b, 200, 70, 3, "YOU ARE BEING HELD!", C_RED, true);
		vb_bar(b, 120, 104, 160, 8, me->tear, C_RED);
	}

	/* you are the monster and hold somebody */
	if (!dead && me->monster) {
		int vi = me->hand[0].held >= 0 ? me->hand[0].held : me->hand[1].held;
		if (vi >= 0) {
			bool both = (me->hand[0].held == vi && me->hand[1].held == vi);
			vb_text_c(b, 200, 178, 2, both ? "PULL YOUR ARMS APART TO RIP" : "GRAB WITH BOTH HANDS TO RIP", C_CREAM, true);
			vb_text_c(b, 200, 198, 1, "OR SWING AND LET GO TO THROW", C_YELLOW, true);
			vb_bar(b, 100, 216, 200, 9, g_act[vi].tear, C_RED);
		}
	}

	if (g_online) {                                              /* connection info, bottom left */
		snprintf(buf, sizeof(buf), "ONLINE  %d PLAYERS  PING %d", g_net.nPlayers, g_net.ping);
		vb_text_sh(b, 8, 230, 1, buf, g_net.ping > 250 ? C_YELLOW : C_GREY);
	}
	if (g_calMsg[0]) vb_text_c(b, 200, 224, 1, g_calMsg, C_YELLOW, true);
	vb_flush(b, g_hudStart);
}

/* ---------------------------------------------------------------------------
 *  Bottom-screen menu (touch).  Layout constants are shared by drawing + input.
 * ------------------------------------------------------------------------- */
enum { ID_ARMSPEED, ID_REACH, ID_CSBOOST, ID_DEADZONE, ID_GYRO,
       ID_SCHEME, ID_AUTORESET, ID_SWAP, ID_DPAD, ID_FOV, ID_FUR, ID_CONSOLE, ID_CALIB };
enum { UK_NONE, UK_SLIDER, UK_TOGGLE, UK_BUTTON };
typedef struct { int kind; const char *label; int id; int new3dsOnly; } UiItem;   /* new3dsOnly: hidden in O3DS mode */

#define UI_NPAGES   4
#define UI_TAB_Y    38
#define UI_TAB_H    24
#define UI_TAB_STEP 77
#define UI_ROW_Y0   68
#define UI_ROW_STEP 30

static const UiItem k_pages[UI_NPAGES][5] = {
	{ { UK_SLIDER, "ARM SPEED", ID_ARMSPEED, 0 }, { UK_SLIDER, "ARM REACH", ID_REACH, 0 },
	  { UK_SLIDER, "STICK BOOST", ID_CSBOOST, 1 }, { UK_SLIDER, "DEADZONE", ID_DEADZONE, 0 },
	  { UK_SLIDER, "GYRO LOOK", ID_GYRO, 0 } },
	{ { UK_TOGGLE, "CONTROLS", ID_SCHEME, 0 }, { UK_TOGGLE, "ARM MODE", ID_AUTORESET, 1 },
	  { UK_TOGGLE, "STICKS", ID_SWAP, 0 }, { UK_TOGGLE, "D-PAD TURN", ID_DPAD, 0 },
	  { UK_TOGGLE, "CONSOLE", ID_CONSOLE, 0 } },
	{ { UK_TOGGLE, "FIELD OF VIEW", ID_FOV, 0 }, { UK_TOGGLE, "HAND FUR", ID_FUR, 0 },
	  { UK_BUTTON, "GYRO SETUP", ID_CALIB, 0 }, { UK_NONE, "", 0, 0 }, { UK_NONE, "", 0, 0 } },
	{ { UK_NONE, "", 0, 0 }, { UK_NONE, "", 0, 0 }, { UK_NONE, "", 0, 0 }, { UK_NONE, "", 0, 0 }, { UK_NONE, "", 0, 0 } }
};
static const char *k_pageNames[UI_NPAGES] = { "ARMS", "INPUT", "VIEW", "HELP" };
static const char *k_schemeNames[NUM_SCHEMES] = { "DUAL-STICK", "PAD+TOUCH", "ALT-TOUCH" };

static int  g_page = 0;
static bool g_menuOpen = false;     /* only used in the touch schemes */
static int  g_touchOwner = 0;       /* 0 none, 1 arms, 2 menu         */
static int  g_touchX = 0, g_touchY = 0;

static bool ui_visible(void) { return eff_scheme() == SCHEME_DUAL || g_menuOpen; }

/* the rows of a page that exist in the current mode (O3DS mode hides the New 3DS only ones) */
static int ui_visible_items(int page, const UiItem *out[5])
{
	int n = 0;
	for (int i = 0; i < 5; i++) {
		const UiItem *it = &k_pages[page][i];
		if (it->kind == UK_NONE) continue;
		if (it->new3dsOnly && g_o3ds) continue;
		out[n++] = it;
	}
	return n;
}

/* next control scheme; an old 3DS has no C-Stick, so DUAL-STICK is skipped there */
static int next_scheme(void)
{
	int s = eff_scheme();
	do { s = (s + 1) % NUM_SCHEMES; } while (g_o3ds && s == SCHEME_DUAL);
	return s;
}

static void ui_adjust(int id, int dir)
{
	if (id == ID_CALIB) { start_calibration(); g_menuOpen = false; return; }
	if (id == ID_SCHEME) { g_set.scheme = next_scheme(); mark_dirty(); g_menuOpen = true; return; }
	int *p = setting_slot(id);
	int mx = k_setMax[id], old = *p;
	if (id <= ID_GYRO) *p = clampi(*p + dir, 0, mx);                  /* sliders clamp */
	else               *p = (*p + dir + (mx + 1)) % (mx + 1);         /* toggles cycle */
	if (*p != old) mark_dirty();
	if (id == ID_CONSOLE) { apply_console_mode(); g_menuOpen = true; }   /* keep the menu up */
}

static void cycle_scheme(void)      /* hold-X shortcut */
{
	g_set.scheme = next_scheme();
	mark_dirty();
}

static void ui_value(int id, char *out, size_t n)
{
	switch (id) {
	case ID_ARMSPEED: snprintf(out, n, "%.2fx", st_armSpeed()); break;
	case ID_REACH:    snprintf(out, n, "%.1fx", st_reach()); break;
	case ID_CSBOOST:  snprintf(out, n, "%.2fx", st_csBoost()); break;
	case ID_DEADZONE: snprintf(out, n, "%.2f", st_deadzone()); break;
	case ID_GYRO:     if (g_set.gyro == 0) snprintf(out, n, "OFF"); else snprintf(out, n, "%.2fx", st_gyro()); break;
	case ID_SCHEME:   snprintf(out, n, "%s", k_schemeNames[eff_scheme()]); break;
	case ID_AUTORESET: snprintf(out, n, "%s", eff_autoReset() ? "AUTO RESET" : "MANUAL"); break;
	case ID_SWAP:     snprintf(out, n, "%s", g_set.stickSwap ? "SWAPPED" : "NORMAL"); break;
	case ID_DPAD:     snprintf(out, n, "%s", g_set.dpadMode == DPAD_SMOOTH ? "SMOOTH" : (g_set.dpadMode == DPAD_SNAP45 ? "SNAP 45" : "SNAP 90")); break;
	case ID_FOV:      snprintf(out, n, "%s", g_set.fovMode == FOV_NORMAL ? "75 NORMAL" : (g_set.fovMode == FOV_WIDE ? "95 WIDE" : "DYNAMIC")); break;
	case ID_FUR:      snprintf(out, n, "%s", k_furNames[g_set.furSkin]); break;
	case ID_CONSOLE:  snprintf(out, n, "%s", g_set.console == CONSOLE_AUTO ? (g_hwOld ? "AUTO: OLD" : "AUTO: NEW")
	                                       : (g_set.console == CONSOLE_OLD ? "OLD 3DS" : "NEW 3DS")); break;
	default:          snprintf(out, n, "TAP TO START"); break;
	}
}

/* tap at pixel (px,py) while the menu is visible */
static void ui_tap(int px, int py)
{
	if (py >= UI_TAB_Y && py < UI_TAB_Y + UI_TAB_H + 4) {
		int t = (px - 6) / UI_TAB_STEP;
		if (px >= 6 && t >= 0 && t < UI_NPAGES) g_page = t;
		return;
	}
	if (py < UI_ROW_Y0) return;
	const UiItem *vis[5];
	int nvis = ui_visible_items(g_page, vis);
	int idx = (py - UI_ROW_Y0) / UI_ROW_STEP;
	if (idx >= nvis) return;
	const UiItem *it = vis[idx];
	if (it->kind == UK_SLIDER) {
		if (px >= 140 && px < 230) ui_adjust(it->id, -1);
		else if (px >= 230)        ui_adjust(it->id, +1);
	} else if (it->kind == UK_TOGGLE || it->kind == UK_BUTTON) {
		ui_adjust(it->id, +1);
	}
}

static bool in_menu_button(int px, int py)         /* MENU / CLOSE at the top right */
{
	return eff_scheme() != SCHEME_DUAL && px >= 222 && py < 32;
}

static void ui_build(void)
{
	VBuf *b = &g_uiB;
	vb_init(b, g_uiStart, UI_VERTS);
	char buf[64];
	const Actor *me = &g_act[0];

	/* header */
	vb_rect(b, 0, 0, 320, 34, C_HDR);
	vb_rect(b, 0, 34, 320, 2, C_PANEL2);
	snprintf(buf, sizeof(buf), "ROUND %d", g_round);
	vb_text(b, 8, 4, 2, buf, C_YELLOW);
	{
		const char *role = !me->alive ? "OUT" : (g_phase == PH_WAIT ? "LOBBY" : (me->monster ? "MONSTER" : "RUNNER"));
		Col rc = !me->alive ? C_GREY : (g_phase == PH_WAIT ? C_CREAM : (me->monster ? C_RED : C_GREEN));
		float w = (float)text_w(role, 1) + 10.0f;
		vb_rect(b, 104, 5, w, 14, rc);
		vb_text(b, 109, 9, 1, role, (Col){ 0.05f, 0.04f, 0.02f, 1.0f });
	}
	int secs = (int)ceilf(g_phaseT);
	if (secs < 0) secs = 0;
	if (g_phase == PH_WAIT)          snprintf(buf, sizeof(buf), "WAITING FOR PLAYERS  (%d HERE)", g_net.nPlayers);
	else if (g_phase == PH_INTERMISSION)  snprintf(buf, sizeof(buf), "INTERMISSION  MONSTER FREE IN %d", secs);
	else if (g_phase == PH_RUNNING)  snprintf(buf, sizeof(buf), "TIME %d:%02d   RUNNERS LEFT %d", secs / 60, secs % 60, count_runners());
	else                             snprintf(buf, sizeof(buf), "ROUND OVER  NEXT IN %d", secs);
	vb_text(b, 8, 23, 1, buf, C_CREAM);
	if (eff_scheme() != SCHEME_DUAL) {
		vb_rect(b, 222, 4, 92, 24, g_menuOpen ? C_PANEL2 : C_YELLOW);
		vb_text_c(b, 268, 8, 2, g_menuOpen ? "CLOSE" : "MENU", g_menuOpen ? C_CREAM : (Col){ 0.05f, 0.04f, 0.02f, 1.0f }, false);
	} else {
		snprintf(buf, sizeof(buf), "W %d  L %d", g_wins, g_losses);
		vb_text(b, 314.0f - (float)text_w(buf, 2), 10, 2, buf, C_CREAM);
	}

	if (ui_visible()) {
		/* tabs */
		for (int i = 0; i < UI_NPAGES; i++) {
			float x = 6.0f + (float)(i * UI_TAB_STEP);
			bool sel = (i == g_page);
			vb_rect(b, x, UI_TAB_Y, 73, UI_TAB_H, sel ? C_YELLOW : C_PANEL);
			vb_text_c(b, x + 36.5f, UI_TAB_Y + 5, 2, k_pageNames[i], sel ? (Col){ 0.05f, 0.04f, 0.02f, 1.0f } : C_GREY, false);
		}
		/* rows */
		const UiItem *vis[5];
		int nvis = ui_visible_items(g_page, vis);
		for (int i = 0; i < nvis; i++) {
			const UiItem *it = vis[i];
			float y = (float)(UI_ROW_Y0 + i * UI_ROW_STEP);
			char val[32];
			ui_value(it->id, val, sizeof(val));
			vb_rect(b, 6, y, 308, 28, C_PANEL);
			vb_text(b, 14, y + 7, 2, it->label, C_CREAM);
			if (it->kind == UK_SLIDER) {
				vb_rect(b, 150, y + 2, 40, 24, C_PANEL2);
				vb_text_c(b, 170, y + 2, 3, "-", C_YELLOW, false);
				vb_rect(b, 270, y + 2, 40, 24, C_PANEL2);
				vb_text_c(b, 290, y + 2, 3, "+", C_YELLOW, false);
				vb_text_c(b, 230, y + 5, 2, val, C_WHITE, false);
				int *p = setting_slot(it->id);
				float frac = (float)*p / (float)k_setMax[it->id];
				vb_rect(b, 196, y + 23, 68, 3, (Col){ 0.10f, 0.09f, 0.05f, 1.0f });
				vb_rect(b, 196, y + 23, 68.0f * frac, 3, C_YELLOW);
			} else {
				vb_rect(b, 150, y + 2, 160, 24, C_PANEL2);
				if (it->kind == UK_TOGGLE) {
					vb_text_c(b, 226, y + 7, 2, val, C_WHITE, false);
					vb_text(b, 298, y + 7, 2, ">", C_YELLOW);
				} else {
					vb_text_c(b, 230, y + 7, 2, "TAP TO START", C_YELLOW, false);
				}
			}
		}
		if (g_page == 3) {                                   /* help page */
			static const char *k_helpNew[] = {
				"GYRO + D-PAD ........ LOOK",
				"L/ZL  R/ZR .......... HAND UP/DOWN",
				"L+ZL OR R+ZR ........ THAT HAND GRABS",
				"A ................... BOTH HANDS GRAB",
				"B RESPAWN   START EXIT",
				"SELECT RECENTER (HOLD 1.5S = GYRO SETUP)",
				"HOLD X: CONTROLS   Y: ARM MODE",
				"MONSTER: GRAB A RUNNER AND HOLD.",
				"HOLD WITH BOTH HANDS, THEN PULL YOUR",
				"ARMS APART TO RIP THEM. HOLDING IS SAFE.",
				"SWING YOUR ARMS, LET GO = THROW THEM!"
			};
			static const char *k_helpOld[] = {
				"OLD 3DS MODE (AUTO-RESET ALWAYS ON)",
				"GYRO + D-PAD ........ LOOK",
				"L  R ................ THAT HAND DOWN",
				"A ................... BOTH HANDS GRAB",
				"B RESPAWN   START EXIT",
				"SELECT RECENTER (HOLD 1.5S = GYRO SETUP)",
				"HOLD X: CONTROLS   MENU: SETTINGS",
				"MONSTER: GRAB A RUNNER AND HOLD.",
				"HOLD WITH BOTH HANDS, THEN PULL YOUR",
				"ARMS APART TO RIP THEM. HOLDING IS SAFE.",
				"SWING YOUR ARMS, LET GO = THROW THEM!"
			};
			const char **k_help = g_o3ds ? k_helpOld : k_helpNew;
			for (int i = 0; i < 11; i++) vb_text(b, 12, 72.0f + (float)i * 14.0f, 1, k_help[i], i >= 7 ? C_YELLOW : C_CREAM);
		}
	} else {
		/* touch pad */
		vb_rect(b, 6, 40, 308, 180, C_PANEL);
		vb_rect(b, 6, 40, 308, 2, C_PANEL2); vb_rect(b, 6, 218, 308, 2, C_PANEL2);
		vb_rect(b, 6, 40, 2, 180, C_PANEL2); vb_rect(b, 312, 40, 2, 180, C_PANEL2);
		if (eff_scheme() == SCHEME_ALTTOUCH) {
			vb_rect(b, 159, 42, 2, 176, C_PANEL2);
			vb_text_c(b, 83, 112, 2, "LEFT HAND", C_CREAM, false);
			vb_text_c(b, 237, 112, 2, "RIGHT HAND", C_CREAM, false);
			vb_text_c(b, 83, 134, 1, "SLAP / SWIPE HERE", C_GREY, false);
			vb_text_c(b, 237, 134, 1, "SLAP / SWIPE HERE", C_GREY, false);
		} else {
			snprintf(buf, sizeof(buf), "TOUCH = %s HAND", g_set.stickSwap ? "LEFT" : "RIGHT");
			vb_text_c(b, 160, 108, 2, buf, C_CREAM, false);
			snprintf(buf, sizeof(buf), "CIRCLE PAD = %s HAND", g_set.stickSwap ? "RIGHT" : "LEFT");
			vb_text_c(b, 160, 134, 1, buf, C_GREY, false);
		}
		if (g_touchOwner == 1) vb_rect(b, (float)clampi(g_touchX, 8, 306) - 5, (float)clampi(g_touchY, 42, 214) - 5, 10, 10, C_YELLOW);
	}

	/* footer */
	vb_text(b, 6, 224, 1, g_o3ds ? "OLD 3DS  HOLD X: CONTROLS  SELECT: RECENTER" : "HOLD X: CONTROLS  Y: ARM MODE  SELECT: RECENTER", C_GREY);
	vb_text(b, 6, 232, 1, g_calMsg[0] ? g_calMsg : g_saveStatus, g_calMsg[0] ? C_YELLOW : C_GREY);
	vb_flush(b, g_uiStart);
}

/* ---------------------------------------------------------------------------
 *  Start menu (ONLINE / OFFLINE) and the "connecting" screen
 * ------------------------------------------------------------------------- */
static int   g_menuSel = 0;                  /* 0 = ONLINE, 1 = OFFLINE */
static float g_menuT = 0.0f;
static char  g_serverHost[96] = DEFAULT_SERVER_HOST;

/* "https://Name.workers.dev/ws" -> "name.workers.dev" */
static void server_clean(char *s)
{
	for (char *q = s; *q; q++) *q = (char)tolower((unsigned char)*q);
	char *p = s;
	while (*p == ' ' || *p == '\t' || *p == '\r' || *p == '\n') p++;
	static const char *k_pre[4] = { "https://", "http://", "wss://", "ws://" };
	for (int i = 0; i < 4; i++) {
		size_t l = strlen(k_pre[i]);
		if (strncmp(p, k_pre[i], l) == 0) { p += l; break; }
	}
	size_t n = 0;
	while (p[n] && p[n] != '/' && p[n] != ' ' && p[n] != '\t' && p[n] != '\r' && p[n] != '\n' && n < 90) n++;
	memmove(s, p, n);
	s[n] = 0;
}

static void server_load(void)
{
	FILE *f = fopen(SERVER_PATH, "rb");
	if (!f) { server_clean(g_serverHost); return; }
	char buf[128];
	size_t n = fread(buf, 1, sizeof(buf) - 1, f);
	fclose(f);
	buf[n] = 0;
	server_clean(buf);
	if (buf[0]) snprintf(g_serverHost, sizeof(g_serverHost), "%.90s", buf);
}

static void server_save(void)
{
	FILE *f = fopen(SERVER_PATH, "wb");
	if (!f) return;
	fputs(g_serverHost, f);
	fclose(f);
}

/* the 3DS on-screen keyboard */
static void server_edit(void)
{
	static SwkbdState kb;
	char buf[96];
	snprintf(buf, sizeof(buf), "%s", g_serverHost);
	swkbdInit(&kb, SWKBD_TYPE_NORMAL, 2, 90);
	swkbdSetHintText(&kb, "yourname.workers.dev");
	swkbdSetInitialText(&kb, buf);
	swkbdSetValidation(&kb, SWKBD_NOTEMPTY_NOTBLANK, 0, 0);
	SwkbdButton b = swkbdInputText(&kb, buf, sizeof(buf));
	if (b != SWKBD_BUTTON_NONE && b != SWKBD_BUTTON_LEFT) {
		server_clean(buf);
		if (buf[0]) { snprintf(g_serverHost, sizeof(g_serverHost), "%.90s", buf); server_save(); }
	}
}

static bool hit(int px, int py, int x, int y, int w, int h) { return px >= x && px < x + w && py >= y && py < y + h; }

static void menu_begin_online(void)
{
	g_menuNote[0] = 0;
	if (!g_serverHost[0]) {
		server_edit();
		if (!g_serverHost[0]) { snprintf(g_menuNote, sizeof(g_menuNote), "TYPE YOUR SERVER NAME FIRST"); return; }
	}
	net_reset();
	g_online = false;
	char why[80];
	if (!nt_start(g_serverHost, why, sizeof(why))) { snprintf(g_menuNote, sizeof(g_menuNote), "%s", why); return; }
	g_scene = SC_CONNECT;
}

static void return_to_menu(const char *note)
{
	nt_stop();
	g_online = false;
	memset(g_act, 0, sizeof(g_act));
	memset(g_nr, 0, sizeof(g_nr));
	memset(g_gib, 0, sizeof(g_gib));
	memset(g_half, 0, sizeof(g_half));
	g_hurt = g_slap = g_shake = 0.0f;
	g_monster = 0;
	g_phase = PH_INTERMISSION;
	g_msgTimer = 0;
	g_scene = SC_MENU;
	snprintf(g_menuNote, sizeof(g_menuNote), "%s", note ? note : "");
}

/* while playing online: if the connection dies, go back to the menu with the reason */
static void online_watch(void)
{
	if (g_online) nt_watchdog();
	if (!g_online || g_nt.state != NETS_ERROR) return;
	char st[80];
	nt_get_status(st, sizeof(st));
	return_to_menu(st);
}

static void menu_frame(u32 down)
{
	touchPosition tp;
	tp.px = 0; tp.py = 0;
	bool tap = (down & KEY_TOUCH) != 0;
	if (tap) hidTouchRead(&tp);
	int px = tp.px, py = tp.py;
	g_menuT += DT;

	if (g_scene == SC_MENU) {
		bool goOnline = false, goOffline = false;
		if (down & KEY_DUP) g_menuSel = 0;
		if (down & KEY_DDOWN) g_menuSel = 1;
		if (down & KEY_A) { if (g_menuSel == 0) goOnline = true; else goOffline = true; }
		if (down & KEY_Y) server_edit();
		if (tap) {
			if (hit(px, py, 20, 44, 280, 52)) goOnline = true;
			else if (hit(px, py, 20, 104, 280, 52)) goOffline = true;
			else if (hit(px, py, 20, 166, 280, 26)) server_edit();
		}
		if (goOffline) {
			g_online = false;
			g_menuNote[0] = 0;
			start_round();
			g_scene = SC_GAME;
		} else if (goOnline) {
			menu_begin_online();
		}
	} else if (g_scene == SC_CONNECT) {
		net_pump();                                       /* may switch to SC_GAME once the first snapshot arrives */
		if (g_scene != SC_CONNECT) return;
		nt_watchdog();                                    /* gives up after 25 s instead of waiting for ever */
		char st[80];
		int s = nt_get_status(st, sizeof(st));
		bool err = (s == NETS_ERROR) || g_net.full;
		if (!err) {
			if ((down & KEY_B) || (tap && hit(px, py, 60, 150, 200, 44))) { nt_stop(); g_online = false; g_scene = SC_MENU; }
		} else {
			if (down & KEY_B) { nt_stop(); g_online = false; g_scene = SC_MENU; }
			else if (tap && hit(px, py, 20, 150, 135, 44)) { nt_stop(); g_scene = SC_MENU; menu_begin_online(); }
			else if (tap && hit(px, py, 165, 150, 135, 44)) { nt_stop(); g_online = false; g_scene = SC_MENU; }
			else if ((tap && hit(px, py, 20, 202, 280, 26)) || (down & KEY_Y)) { nt_stop(); g_online = false; g_scene = SC_MENU; server_edit(); }
		}
	}
}

static void menu_btn(VBuf *b, float x, float y, float w, float h, const char *label, int scale, bool hot)
{
	vb_rect(b, x - 2, y - 2, w + 4, h + 4, hot ? C_YELLOW : C_PANEL2);
	vb_rect(b, x, y, w, h, hot ? C_PANEL2 : C_PANEL);
	vb_text_c(b, x + w * 0.5f, y + (h - 8.0f * (float)scale) * 0.5f, scale, label, hot ? C_YELLOW : C_CREAM, false);
}

static void menu_hud_build(void)
{
	VBuf *b = &g_hudB;
	vb_init(b, g_hudStart, HUD_VERTS);
	vb_rect(b, 0, 0, 400, 240, (Col){ 0.0f, 0.0f, 0.0f, 0.45f });
	vb_text_c(b, 200, 24, 4, "BACKROOMS", C_YELLOW, true);
	vb_text_c(b, 200, 62, 3, "MONSTER TAG", C_CREAM, true);
	if (g_scene == SC_MENU) {
		vb_text_c(b, 200, 118, 2, "PICK A MODE ON THE TOUCH SCREEN", C_WHITE, true);
		vb_text_c(b, 200, 148, 1, "ONLINE: PLAY WITH OTHER PEOPLE (NO BOTS)", C_GREEN, true);
		vb_text_c(b, 200, 162, 1, "OFFLINE: PLAY ALONE AGAINST 5 BOTS", C_GREEN, true);
		vb_text_c(b, 200, 190, 1, "D-PAD UP/DOWN + A ALSO WORKS", C_GREY, true);
		if (g_menuNote[0]) vb_text_c(b, 200, 210, 1, g_menuNote, C_YELLOW, true);
	} else {
		char st[80];
		int s = nt_get_status(st, sizeof(st));
		bool err = (s == NETS_ERROR) || g_net.full;
		vb_text_c(b, 200, 118, 3, err ? "COULD NOT JOIN" : "CONNECTING...", err ? C_RED : C_YELLOW, true);
		const char *msg = g_net.full ? "THE SERVER IS FULL (6 PLAYERS MAX)" : st;
		vb_text_c(b, 200, 158, text_w(msg, 2) <= 380 ? 2 : 1, msg, C_CREAM, true);
		vb_text_c(b, 200, 190, 1, g_serverHost, C_GREY, true);
	}
	vb_flush(b, g_hudStart);
}

static void menu_ui_build(void)
{
	VBuf *b = &g_uiB;
	vb_init(b, g_uiStart, UI_VERTS);
	vb_rect(b, 0, 0, 320, 34, C_HDR);
	vb_rect(b, 0, 34, 320, 2, C_PANEL2);
	vb_text(b, 8, 10, 2, g_scene == SC_MENU ? "PLAY" : "ONLINE", C_YELLOW);
	char buf[128];
	if (g_scene == SC_MENU) {
		menu_btn(b, 20, 44, 280, 52, "ONLINE", 3, g_menuSel == 0);
		menu_btn(b, 20, 104, 280, 52, "OFFLINE", 3, g_menuSel == 1);
		menu_btn(b, 20, 166, 280, 26, "SET SERVER NAME", 1, false);
		snprintf(buf, sizeof(buf), "SERVER: %s", g_serverHost[0] ? g_serverHost : "(NOT SET YET)");
		vb_text(b, 8, 200, 1, buf, g_serverHost[0] ? C_CREAM : C_YELLOW);
		if (g_menuNote[0]) vb_text(b, 8, 212, 1, g_menuNote, C_YELLOW);
		vb_text(b, 8, 232, 1, "Y: SET SERVER   START: EXIT", C_GREY);
	} else {
		char st[80];
		int s = nt_get_status(st, sizeof(st));
		bool err = (s == NETS_ERROR) || g_net.full;
		if (!err) {
			int dots = (int)(g_menuT * 3.0f) % 4;
			snprintf(buf, sizeof(buf), "PLEASE WAIT%.*s", dots, "...");
			vb_text_c(b, 160, 70, 2, buf, C_CREAM, false);
			vb_text_c(b, 160, 100, 1, st, C_GREY, false);
			menu_btn(b, 60, 150, 200, 44, "CANCEL", 2, false);
			vb_text(b, 8, 232, 1, "B: CANCEL", C_GREY);
		} else {
			menu_btn(b, 20, 150, 135, 44, "TRY AGAIN", 2, true);
			menu_btn(b, 165, 150, 135, 44, "BACK", 2, false);
			menu_btn(b, 20, 202, 280, 26, "CHANGE SERVER NAME", 1, false);
			vb_text_c(b, 160, 70, 2, "NO CONNECTION", C_RED, false);
			vb_text_c(b, 160, 100, 1, "SEE THE MESSAGE ON THE TOP SCREEN", C_GREY, false);
		}
	}
	vb_flush(b, g_uiStart);
}

/* ---------------------------------------------------------------------------
 *  Input
 * ------------------------------------------------------------------------- */
static float g_xHold = 0.0f;
static bool  g_xFired = false;
static float g_selHold = 0.0f;
static bool  g_selFired = false;

/* radial dead zone + quadratic "boost" curve:  y = x + k*x*(1-x)  (y(1) = 1) */
static void shape_stick(int dx, int dy, float full, float dead, float boost, float *ox, float *oy)
{
	float fx = (float)dx, fy = (float)dy;
	float m = sqrtf(fx * fx + fy * fy);
	if (m <= dead) { *ox = 0.0f; *oy = 0.0f; return; }
	float t = clampf((m - dead) / (full - dead), 0.0f, 1.0f);
	t = t + boost * t * (1.0f - t);
	t = clampf(t, 0.0f, 1.0f);
	*ox = (fx / m) * t;
	*oy = (fy / m) * t;
}

static void read_cstick(circlePosition *cs)
{
	cs->dx = 0; cs->dy = 0;
#ifdef HAVE_IRRST
	if (g_irrstOn) irrstCstickRead(cs);
#else
	if (hidCstickRead) hidCstickRead(cs);
#endif
}

/* Turns hardware state into a GameInput + this frame's D-Pad yaw change */
static void read_input(GameInput *in, float *dpadYaw, float *dpadPitch, u32 down, u32 held)
{
	memset(in, 0, sizeof(*in));
	*dpadYaw = 0.0f;
	*dpadPitch = 0.0f;

	if (g_o3ds) {                               /* an old 3DS has no ZL / ZR (and no C-Stick) */
		held &= ~(u32)(KEY_ZL | KEY_ZR);
		down &= ~(u32)(KEY_ZL | KEY_ZR);
	}

	/* hold X (0.5 s): next control scheme */
	if (held & KEY_X) {
		g_xHold += DT;
		if (g_xHold >= 0.5f && !g_xFired) { cycle_scheme(); g_xFired = true; }
	} else { g_xHold = 0.0f; g_xFired = false; }

	/* SELECT: tap = recenter, hold 1.5 s = calibrate gyro */
	if (down & KEY_SELECT) { g_act[0].yaw = 0.0f; g_act[0].pitch = 0.0f; }
	if (held & KEY_SELECT) {
		g_selHold += DT;
		if (g_selHold >= 1.5f && !g_selFired && g_calStage == 0) { start_calibration(); g_selFired = true; }
	} else { g_selHold = 0.0f; g_selFired = false; }

	if (down & KEY_B) reset_player();
	if (down & KEY_Y) {                         /* MANUAL <-> AUTO-RESET arms */
		if (g_o3ds) {
			set_msg("OLD 3DS: AUTO-RESET ALWAYS ON", 90);
		} else {
			g_set.autoReset ^= 1;
			mark_dirty();
			set_msg(g_set.autoReset ? "ARM MODE: AUTO-RESET" : "ARM MODE: MANUAL", 90);
		}
	}

	/* D-Pad turning */
	if (g_set.dpadMode == DPAD_SMOOTH) {
		if (held & KEY_DLEFT)  *dpadYaw += DPAD_TURN_DPS * DEG2RAD * DT;
		if (held & KEY_DRIGHT) *dpadYaw -= DPAD_TURN_DPS * DEG2RAD * DT;
	} else {
		float step = (g_set.dpadMode == DPAD_SNAP45 ? 45.0f : 90.0f) * DEG2RAD;
		if (down & KEY_DLEFT)  *dpadYaw += step;
		if (down & KEY_DRIGHT) *dpadYaw -= step;
	}

	/* D-Pad Up / Down: look up / down */
	if (held & KEY_DUP)   *dpadPitch += DPAD_PITCH_DPS * DEG2RAD * DT;
	if (held & KEY_DDOWN) *dpadPitch -= DPAD_PITCH_DPS * DEG2RAD * DT;

	/* triggers + grips: L+ZL (left) or R+ZR (right) together = that hand grabs */
	if (g_o3ds) {                               /* old 3DS: the only triggers (L, R) lower that hand */
		in->ydir[0] = (held & KEY_L) ? -1 : 0;
		in->ydir[1] = (held & KEY_R) ? -1 : 0;
	} else {
		in->ydir[0] = ((held & KEY_L) ? 1 : 0) + ((held & KEY_ZL) ? -1 : 0);
		in->ydir[1] = ((held & KEY_R) ? 1 : 0) + ((held & KEY_ZR) ? -1 : 0);
	}
	in->grabA = (held & KEY_A) != 0;
	in->grabH[0] = (held & KEY_L) && (held & KEY_ZL);
	in->grabH[1] = (held & KEY_R) && (held & KEY_ZR);

	/* sticks + touch */
	circlePosition cp, cs;
	hidCircleRead(&cp);
	read_cstick(&cs);
	if (g_o3ds) { cs.dx = 0; cs.dy = 0; }
	bool touching = (held & KEY_TOUCH) != 0;
	touchPosition tp;
	tp.px = 0; tp.py = 0;
	if (touching) { hidTouchRead(&tp); g_touchX = tp.px; g_touchY = tp.py; }

	/* who owns a new touch: the menu button / menu, or the arms */
	if (down & KEY_TOUCH) {
		int px = tp.px, py = tp.py;
		if (in_menu_button(px, py))     { g_menuOpen = !g_menuOpen; g_touchOwner = 2; }
		else if (ui_visible())          { ui_tap(px, py);          g_touchOwner = 2; }
		else                            { g_touchOwner = 1; }
	}
	if (!touching) g_touchOwner = 0;
	bool armTouch = touching && g_touchOwner == 1;

	float tx = 0.0f, tz = 0.0f;
	if (armTouch) {
		tx = ((float)tp.px - 160.0f) / 160.0f;
		tz = (120.0f - (float)tp.py) / 120.0f;
	}
	float dz = st_deadzone();
	float padX, padZ, csX, csZ;
	shape_stick(cp.dx, cp.dy, CPAD_FULL, dz * CPAD_FULL, CPAD_BOOST, &padX, &padZ);
	shape_stick(cs.dx, cs.dy, CSTICK_FULL, dz * CSTICK_FULL, st_csBoost() - 1.0f, &csX, &csZ);
	int L = g_set.stickSwap ? 1 : 0, R = 1 - L;       /* L = hand driven by the Circle Pad */

	switch (eff_scheme()) {
	case SCHEME_DUAL:
		in->sx[L] = padX; in->sz[L] = padZ;
		in->sx[R] = csX;  in->sz[R] = csZ;
		break;
	case SCHEME_PADTOUCH:
		in->sx[L] = padX; in->sz[L] = padZ;
		in->sx[R] = tx;   in->sz[R] = tz;
		break;
	default: /* SCHEME_ALTTOUCH */
		if (armTouch) {
			if (tp.px < 160) { in->sx[0] = ((float)tp.px - 80.0f) / 80.0f;  in->sz[0] = tz; }
			else             { in->sx[1] = ((float)tp.px - 240.0f) / 80.0f; in->sz[1] = tz; }
		}
		break;
	}
}

/* ---------------------------------------------------------------------------
 *  Rendering
 * ------------------------------------------------------------------------- */
static int uLoc_mvp, uLoc_tint;
static const float k_white[4] = { 1, 1, 1, 1 };

static V3    g_camEye;                      /* where the camera is this frame (you, or the spectator view) */
static float g_camYaw, g_camPitch;
static V3    g_specPos;
static bool  g_specInit = false;

static V3    g_camFwd, g_camRight, g_camUp;
static float g_tanV = 0.8f, g_tanH = 1.3f, g_secV = 1.3f, g_secH = 1.6f;

/* once per frame: the camera's axes and view pyramid, used to skip what you can not see */
static void update_view(void)
{
	float cy = cosf(g_camYaw), sy = sinf(g_camYaw), cp = cosf(g_camPitch), sp = sinf(g_camPitch);
	g_camFwd = v3(-sy * cp, sp, -cy * cp);
	g_camRight = v3(cy, 0.0f, -sy);
	g_camUp = v3cross(g_camRight, g_camFwd);
	g_tanV = tanf(0.5f * g_fovCur * DEG2RAD) * 1.10f;               /* a little slack (screen shake, 3D eyes) */
	g_tanH = g_tanV * C3D_AspectRatioTop;
	g_secV = sqrtf(1.0f + g_tanV * g_tanV);
	g_secH = sqrtf(1.0f + g_tanH * g_tanH);
}

/* could a ball of this radius at p be on screen at all? */
static bool in_view(V3 p, float rad)
{
	V3 d = v3sub(p, g_camEye);
	float z = v3dot(d, g_camFwd);
	if (z < -rad) return false;
	float zz = fmaxf(z, 0.0f);
	if (fabsf(v3dot(d, g_camRight)) > zz * g_tanH + rad * g_secH) return false;
	if (fabsf(v3dot(d, g_camUp)) > zz * g_tanV + rad * g_secV) return false;
	return true;
}

/* sphere detail for something at p: 0 smooth (close) .. 2 rough (far).  `extra` makes small parts rougher;
 * g_quality makes everything rougher when the game is struggling. */
static int lod_at(V3 p, int extra)
{
	float d = v3len(v3sub(p, g_camEye));
	int l = (d < 3.0f) ? 0 : ((d < 9.0f) ? 1 : 2);
	l += extra + g_quality;
	return l > 2 ? 2 : l;
}

static void draw_range(const M4 *mvp, int tex, int first, int count, const float tint[4])
{
	if (count <= 0) return;
	C3D_Mtx cm;
	m4_to_c3d(mvp, &cm);
	C3D_FVUnifMtx4x4(GPU_VERTEX_SHADER, uLoc_mvp, &cm);
	C3D_FVUnifSet(GPU_VERTEX_SHADER, uLoc_tint, tint[0], tint[1], tint[2], tint[3]);
	C3D_TexBind(0, &g_tex[tex]);
	C3D_DrawArrays(GPU_TRIANGLES, first, count);
}

static void draw_cube(const M4 *vp, const M4 *model, int tex, const float tint[4])
{
	M4 mvp = m4_mul(vp, model);
	draw_range(&mvp, tex, g_cubeStart, 36, tint);
}

/* Blob shadow on the surface under p (works on the ramps too) */
static void draw_shadow(const M4 *vp, V3 p, float radius, float strength)
{
	float gy;
	V3 n;
	if (!ground_below(p, &gy, &n)) return;
	float h = fmaxf(0.0f, p.y - gy);
	float a = strength * clampf(1.0f - h / 6.0f, 0.0f, 1.0f);
	if (a < 0.03f) return;
	if (!in_view(v3(p.x, gy, p.z), radius * 1.4f + 0.3f)) return;
	float size = radius * 2.0f * (1.0f + 0.12f * h);
	V3 right = v3(1, 0, 0);
	V3 fwd = v3cross(right, n);
	V3 pos = v3(p.x, gy, p.z);
	pos = v3add(pos, v3mul(n, 0.02f));
	M4 m = m4_basis(v3mul(right, size), n, v3mul(fwd, size), pos);
	M4 mvp = m4_mul(vp, &m);
	float tint[4] = { 1, 1, 1, a };
	draw_range(&mvp, T_SHADOW, g_quadStart, 6, tint);
}

static void draw_vignette(float intensity, float r, float g, float b, float fovDeg)
{
	if (intensity < 0.02f) return;
	float hh = STEREO_FOCAL * tanf(0.5f * fovDeg * DEG2RAD);
	float ww = hh * C3D_AspectRatioTop;
	M4 model = m4_basis(v3(ww, 0, 0), v3(0, hh, 0), v3(0, 0, 1), v3(0, 0, -STEREO_FOCAL));
	M4 mvp = m4_mul(&g_proj, &model);
	float tint[4] = { r, g, b, clampf(intensity, 0.0f, 1.0f) };
	draw_range(&mvp, T_WHITE, g_ringStart, 24, tint);
}

/* a pixel-coordinate layer (x right, y down) drawn flat at distance `focal` */
static void draw_layer(const M4 *proj, float focal, float fovDeg, float pxW, float pxH, int start, int count)
{
	if (count <= 0) return;
	float hh = focal * tanf(0.5f * fovDeg * DEG2RAD);
	float s = 2.0f * hh / pxH;
	M4 model = m4_basis(v3(s, 0, 0), v3(0, -s, 0), v3(0, 0, 1), v3(-0.5f * pxW * s, 0.5f * pxH * s, -focal));
	M4 mvp = m4_mul(proj, &model);
	draw_range(&mvp, T_FONT, start, count, k_white);
}

static void draw_sphere(const M4 *vp, V3 c, float radius, int lod, int tex, const float tint[4])
{
	lod = clampi(lod, 0, 2);
	M4 m = m4_basis(v3(2.0f * radius, 0, 0), v3(0, 2.0f * radius, 0), v3(0, 0, 2.0f * radius), c);
	M4 mvp = m4_mul(vp, &m);
	draw_range(&mvp, tex, g_sphereStart[lod], g_sphereCount[lod], tint);
}

/* a box stretched between two points (arm segment) */
static void draw_limb(const M4 *vp, V3 a, V3 b, float thick, int tex, const float tint[4])
{
	V3 d = v3sub(b, a);
	float len = v3len(d);
	if (len < 0.02f) return;
	V3 z = v3mul(d, 1.0f / len);
	V3 x = v3cross(v3(0, 1, 0), z);
	if (v3len(x) < 0.05f) x = v3cross(v3(1, 0, 0), z);
	x = v3norm(x);
	V3 y = v3cross(z, x);
	M4 m = m4_basis(v3mul(x, thick), v3mul(y, thick), v3mul(z, len), v3mul(v3add(a, b), 0.5f));
	draw_cube(vp, &m, tex, tint);
}

/* hand colour shell: 0 none, 1 touching, 2 hanging on a surface, 3 monster / holding someone */
static int hand_vstate(const Actor *a, int e, int h)
{
	if (a->hand[h].grabbed) return 2;
	if (a->hand[h].held >= 0) return 3;
	if (a->monster) return 3;
	if (e == 0 && a->hand[h].contact) return 1;
	return 0;
}

static const float k_state[4][4] = {
	{ 0, 0, 0, 0 },
	{ 1.00f, 0.95f, 0.15f, 0.50f },     /* yellow : touching a surface         */
	{ 1.00f, 0.50f, 0.05f, 0.60f },     /* orange : hanging on a surface       */
	{ 1.00f, 0.10f, 0.05f, 0.45f }      /* red    : monster / holding someone  */
};

/* ---- player model helpers ---- */

/* a point in a head's own frame (r / uh / fh = its axes, sc = stretch, k = size) */
static inline V3 head_pt(V3 hc, V3 r, V3 uh, V3 fh, V3 sc, float k, float x, float y, float z)
{
	return v3add(hc, v3add(v3mul(r, x * k * sc.x), v3add(v3mul(uh, y * k * sc.y), v3mul(fh, z * k * sc.z))));
}

/* an ellipsoid with its own axes (ax / ay / az are unit vectors, hx / hy / hz the half sizes) */
static void draw_ell(const M4 *vp, V3 c, V3 ax, V3 ay, V3 az, float hx, float hy, float hz, int lod, int tex, const float tint[4])
{
	lod = clampi(lod, 0, 2);
	M4 m = m4_basis(v3mul(ax, 2.0f * hx), v3mul(ay, 2.0f * hy), v3mul(az, 2.0f * hz), c);
	M4 mvp = m4_mul(vp, &m);
	draw_range(&mvp, tex, g_sphereStart[lod], g_sphereCount[lod], tint);
}

/* an organic arm segment: a long ellipsoid between two points (thick = its width; the ends overlap the joints) */
static void draw_limb_e(const M4 *vp, V3 a, V3 b, float thick, int lod, int tex, const float tint[4])
{
	V3 d = v3sub(b, a);
	float len = v3len(d);
	if (len < 0.02f) return;
	V3 y = v3mul(d, 1.0f / len);
	V3 x = v3cross(v3(0, 1, 0), y);
	if (v3len(x) < 0.05f) x = v3cross(v3(1, 0, 0), y);
	x = v3norm(x);
	V3 z = v3cross(y, x);
	lod = clampi(lod, 0, 2);
	M4 m = m4_basis(v3mul(x, thick), v3mul(y, len * 1.18f), v3mul(z, thick), v3mul(v3add(a, b), 0.5f));
	M4 mvp = m4_mul(vp, &m);
	draw_range(&mvp, tex, g_sphereStart[lod], g_sphereCount[lod], tint);
}

/* Body pose = the frame the model is drawn in.  Normally the body stands upright and faces its yaw.  While the
 * monster pulls a held body apart, it is turned along the line between the monster's hands (head toward the
 * left hand), centred between them and stretched out like taffy: sc = how much it is stretched along / across
 * that line (the thickness shrinks as it gets longer, so the volume stays the same). */
typedef struct { V3 org, r, up, f, sc, arm[2]; bool stretched; } Pose;

static inline V3 pose_pt(const Pose *pz, float x, float y, float z)
{
	return v3add(pz->org, v3add(v3mul(pz->r, x * pz->sc.x), v3add(v3mul(pz->up, y * pz->sc.y), v3mul(pz->f, z * pz->sc.z))));
}

/* an ellipsoid fixed to the body: position and size follow the pose (and its stretch) */
static void draw_ellp(const M4 *vp, const Pose *pz, float x, float y, float z, float hx, float hy, float hz, int lod, int tex, const float tint[4])
{
	draw_ell(vp, pose_pt(pz, x, y, z), pz->r, pz->up, pz->f, hx * pz->sc.x, hy * pz->sc.y, hz * pz->sc.z, lod, tex, tint);
}

static void actor_pose(const Actor *a, int e, Pose *pz)
{
	pz->org = a->pos;
	pz->up = v3(0, 1, 0);
	pz->f = yaw_rot(v3(0, 0, 1), a->yaw);
	pz->r = yaw_rot(v3(1, 0, 0), a->yaw);
	pz->sc = v3(1, 1, 1);
	pz->arm[0] = pz->arm[1] = v3(0, 0, 0);
	pz->stretched = false;
	if (e == 0 || a->holder < 0 || a->stretch < 1.04f) return;       /* (you see your own body from the inside) */
	const Actor *m = &g_act[a->holder];
	V3 u = v3sub(m->hand[0].H, m->hand[1].H);
	if (v3len(u) < 0.2f) return;
	u = v3norm(u);
	V3 hint = v3sub(m->pos, a->pos);
	hint.y = 0.0f;                                                   /* the face keeps looking at the monster */
	hint = (v3len(hint) > 0.05f) ? v3norm(hint) : pz->f;
	V3 r = v3cross(hint, u);
	if (v3len(r) < 0.1f) return;
	float b = clampf((a->stretch - 1.0f) / 0.4f, 0.0f, 1.0f);       /* slide from the held spot to dead centre between the hands */
	V3 mid = v3mul(v3add(m->hand[0].H, m->hand[1].H), 0.5f);
	pz->org = v3add(a->pos, v3mul(v3sub(mid, a->pos), b));
	pz->r = v3norm(r);
	pz->up = u;
	pz->f = v3cross(u, pz->r);
	float s = a->stretch, w = 1.0f / sqrtf(s);
	pz->sc = v3(w, s, w);
	pz->stretched = true;
	for (int h = 0; h < 2; h++) {                                    /* the arms ride along with their shoulders */
		V3 s1 = pose_pt(pz, h == 0 ? -SHOULDER_X : SHOULDER_X, SHOULDER_Y, 0.0f);
		pz->arm[h] = v3sub(s1, shoulder_pos(a, h));
	}
}

/* Head, brow ridge, ears and the painted face.  hc = head centre, r / uh / fh = head axes, sc = stretch, k = size.
 * tier 0 = everything, 1 = no brow, 2 = just the head. */
static void draw_head(const M4 *vp, V3 hc, V3 r, V3 uh, V3 fh, V3 sc, float k, int tier, bool monster, int fur)
{
	static const float browTint[4] = { 0.50f, 0.45f, 0.42f, 1.0f };       /* the brow is the fur, just darker */
	draw_ell(vp, hc, r, uh, fh, 0.145f * k * sc.x, 0.155f * k * sc.y, 0.150f * k * sc.z, tier, fur, k_white);
	if (tier == 0)
		draw_ell(vp, head_pt(hc, r, uh, fh, sc, k, 0.0f, 0.042f, 0.140f), r, uh, fh, 0.098f * k * sc.x, 0.022f * k * sc.y, 0.042f * k * sc.z, 2, fur, browTint);
	if (tier <= 1) {
		for (int s = -1; s <= 1; s += 2)
			draw_ell(vp, head_pt(hc, r, uh, fh, sc, k, 0.152f * (float)s, 0.010f, -0.010f), r, uh, fh, 0.022f * k * sc.x, 0.046f * k * sc.y, 0.046f * k * sc.z, 2, fur, k_white);
		M4 m = m4_basis(v3mul(r, 0.29f * k * sc.x), v3mul(uh, 0.31f * k * sc.y), v3mul(fh, 0.30f * k * sc.z), hc);
		M4 mvp = m4_mul(vp, &m);
		draw_range(&mvp, monster ? T_FACE_M : T_FACE, g_faceStart, g_faceCount, k_white);
	}
}

/* The player model (same for you, the bots and the monster): a squat gorilla with a barrel chest and
 * belly, a head with brow ridge, ears and a painted face with a muzzle, thick jointed arms and round
 * fists.  (Like the real Gorilla Tag monkey it has no legs.)  You see your own body from the inside
 * (no head, no shoulder caps) so the camera stays clear.
 *
 * Detail drops with distance (and when the game is struggling), so a crowd stays cheap:
 *   tier 0 close  : everything
 *   tier 1 middle : one-piece torso, head + face + ears, box arms
 *   tier 2 far    : torso, head, arms, fists */
static void draw_actor(const M4 *vp, int e)
{
	const Actor *a = &g_act[e];
	if (!a->alive) return;
	const bool self = (e == 0);
	const int fur = T_FUR0 + a->skin;
	const float k = a->monster ? 1.25f : 1.0f;          /* the monster is bigger                */
	const float kb = self ? 1.0f : k;                   /* ... except for your own body          */
	const int tier = self ? 0 : lod_at(a->pos, 0);
	Pose pz;
	actor_pose(a, e, &pz);

	/* torso: chest + belly close up, a single egg shape further away */
	if (tier == 0) {
		draw_ellp(vp, &pz, 0.0f, -0.15f, 0.00f, 0.29f * kb, 0.19f * kb, 0.19f * kb, 1, fur, k_white);
		draw_ellp(vp, &pz, 0.0f, -0.28f, 0.03f, 0.23f * kb, 0.10f * kb, 0.20f * kb, 1, fur, k_white);
	} else {
		draw_ellp(vp, &pz, 0.0f, -0.19f, 0.01f, 0.28f * kb, 0.23f * kb, 0.20f * kb, 2, fur, k_white);
	}

	/* head, brow ridge, ears and the painted face */
	if (!self) {
		const float pp = clampf(a->pitch, -0.6f, 0.6f), cp = cosf(pp), sp = sinf(pp);
		const V3 fh = v3add(v3mul(pz.f, cp), v3mul(pz.up, sp));       /* the head looks up / down with the player */
		const V3 uh = v3add(v3mul(pz.up, cp), v3mul(pz.f, -sp));
		draw_head(vp, pose_pt(&pz, 0.0f, 0.19f + 0.10f * (k - 1.0f), 0.09f), pz.r, uh, fh, pz.sc, k, tier, a->monster, fur);
	}

	/* arms and fists */
	for (int h = 0; h < 2; h++) {
		V3 S = v3add(shoulder_pos(a, h), pz.arm[h]), E = v3add(a->hand[h].elbow, pz.arm[h]), H = v3add(a->hand[h].H, pz.arm[h]);
		float fist = a->hand[h].grabbed ? 0.85f : 1.0f;
		if (tier == 0) {
			if (!self) draw_sphere(vp, S, 0.088f * k, 2, fur, k_white);                   /* shoulder */
			draw_limb_e(vp, S, E, 0.115f * k, lod_at(E, 1), fur, k_white);               /* upper arm */
			draw_limb_e(vp, E, H, 0.100f * k, lod_at(E, 1), fur, k_white);               /* forearm   */
			draw_sphere(vp, E, ELBOW_R * 1.15f * k, 2, fur, k_white);                     /* elbow     */
		} else {
			draw_limb(vp, S, E, 0.085f * k, fur, k_white);
			draw_limb(vp, E, H, 0.075f * k, fur, k_white);
		}
		draw_sphere(vp, H, HAND_R * 1.15f * fist * k, lod_at(H, self ? 0 : 1), fur, k_white);
	}
}

static void draw_actor_overlay(const M4 *vp, int e)
{
	const Actor *a = &g_act[e];
	if (!a->alive) return;
	const bool self = (e == 0);
	const float k = a->monster ? 1.25f : 1.0f;
	const float kb = self ? 1.0f : k;
	const int tier = self ? 0 : lod_at(a->pos, 0);
	Pose pz;
	actor_pose(a, e, &pz);
	if (a->monster || a->holder >= 0) {                     /* red shell round the body (and the head) */
		float al = a->monster ? 0.38f : 0.25f + 0.5f * a->tear;
		float tint[4] = { a->monster ? 1.0f : 0.85f, a->monster ? 0.10f : 0.0f, 0.05f, al };
		draw_ellp(vp, &pz, 0.0f, -0.17f, 0.03f, 0.28f * kb * 1.07f, 0.25f * kb * 1.07f, 0.24f * kb * 1.07f, lod_at(a->pos, 1), T_WHITE, tint);
		if (!self)
			draw_ellp(vp, &pz, 0.0f, 0.19f + 0.10f * (k - 1.0f), 0.09f, 0.145f * k * 1.09f, 0.155f * k * 1.09f, 0.150f * k * 1.09f, lod_at(a->pos, 1), T_WHITE, tint);
	}
	const float hk = k;
	for (int h = 0; h < 2; h++) {
		int st = hand_vstate(a, e, h);
		if (st == 0) continue;
		float fist = (st == 2) ? 0.85f : 1.0f;
		float tint[4] = { k_state[st][0], k_state[st][1], k_state[st][2], k_state[st][3] * 0.45f };
		V3 S = v3add(shoulder_pos(a, h), pz.arm[h]), E = v3add(a->hand[h].elbow, pz.arm[h]), H = v3add(a->hand[h].H, pz.arm[h]);
		draw_sphere(vp, H, HAND_R * 1.15f * fist * hk * 1.07f, lod_at(H, 1), T_WHITE, k_state[st]);
		if (tier == 0) {                                    /* arm shells: you, or anybody close by */
			draw_limb_e(vp, S, E, 0.115f * hk * 1.16f, lod_at(E, 1), T_WHITE, tint);
			draw_limb_e(vp, E, H, 0.100f * hk * 1.16f, lod_at(E, 1), T_WHITE, tint);
			draw_sphere(vp, E, ELBOW_R * hk * 1.15f * 1.12f, 2, T_WHITE, tint);
		}
	}
}

/* One half of a torn body: the upper half (head + chest) or the lower half (belly), each with a raw red cut. */
static void draw_half(const M4 *vp, const Half *h)
{
	float sc = clampf(h->life / 1.5f, 0.0f, 1.0f);
	if (sc <= 0.02f) return;
	const int fur = T_FUR0 + h->skin;
	V3 up = rot_axis(h->up, h->axis, h->ang), hint = rot_axis(h->hint, h->axis, h->ang);
	V3 r = v3cross(hint, up);
	if (v3len(r) < 0.1f) r = v3cross(v3(0, 0, 1), up);
	if (v3len(r) < 0.1f) r = v3(1, 0, 0);
	r = v3norm(r);
	V3 f = v3cross(up, r);
	const int tier = lod_at(h->p, 0);
	static const float wound[4] = { 0.78f, 0.05f, 0.06f, 1.0f };
	if (h->kind == 0) {
		draw_ell(vp, h->p, r, up, f, 0.29f * sc, 0.19f * sc, 0.19f * sc, tier == 0 ? 1 : 2, fur, k_white);
		draw_ell(vp, v3sub(h->p, v3mul(up, 0.175f * sc)), r, up, f, 0.13f * sc, 0.03f * sc, 0.11f * sc, 2, T_WHITE, wound);
		V3 hc = v3add(v3add(h->p, v3mul(up, 0.34f * sc)), v3mul(f, 0.09f * sc));
		draw_head(vp, hc, r, up, f, v3(sc, sc, sc), 1.0f, tier, false, fur);
	} else {
		draw_ell(vp, h->p, r, up, f, 0.25f * sc, 0.12f * sc, 0.22f * sc, tier == 0 ? 1 : 2, fur, k_white);
		draw_ell(vp, v3add(h->p, v3mul(up, 0.105f * sc)), r, up, f, 0.14f * sc, 0.03f * sc, 0.12f * sc, 2, T_WHITE, wound);
	}
}

static void draw_gib(const M4 *vp, const Gib *g)
{
	static const float tint[4] = { 1.0f, 0.55f, 0.55f, 1.0f };
	float sc = clampf(g->life / 1.5f, 0.0f, 1.0f);
	if (g->shape == 2) {                                   /* red chunk */
		static const float red[4] = { 0.80f, 0.06f, 0.06f, 1.0f };
		draw_sphere(vp, g->p, g->r * sc, lod_at(g->p, 1), T_WHITE, red);
	} else if (g->shape == 0) {
		draw_sphere(vp, g->p, g->r * sc, lod_at(g->p, 1), T_FUR0 + g->skin, tint);
	} else {
		V3 ax = v3(cosf(g->ang) * 0.27f * sc, 0.0f, sinf(g->ang) * 0.27f * sc);
		draw_limb(vp, v3sub(g->p, ax), v3add(g->p, ax), 0.11f * sc, T_FUR0 + g->skin, tint);
	}
}

/* the start menu looks around the ground floor */
static void menu_camera(void)
{
	g_camEye = v3(cell_x(5.0f), 1.5f, cell_z(5.0f));
	g_camYaw = g_menuT * 0.20f;
	g_camPitch = 0.04f;
}

/* your camera, or (after you were ripped apart) a chase view of the monster */
static void update_camera(void)
{
	const Actor *me = &g_act[0];
	if (me->alive) {
		g_camEye = v3(me->pos.x, me->pos.y + EYE_UP, me->pos.z);
		g_camYaw = me->yaw;
		g_camPitch = me->pitch;
		g_specInit = false;
		return;
	}
	int tgt = -1;
	if (g_monster > 0 && g_act[g_monster].alive) tgt = g_monster;
	else for (int i = 1; i < NUM_ACTORS; i++) if (g_act[i].alive) { tgt = i; break; }
	V3 tp = (tgt >= 0) ? g_act[tgt].pos : me->pos;
	float tyaw = (tgt >= 0) ? g_act[tgt].yaw : me->yaw;
	V3 want = v3add(v3sub(tp, v3mul(yaw_rot(v3(0, 0, 1), tyaw), 2.8f)), v3(0, 1.4f, 0));
	if (!g_specInit) { g_specPos = want; g_specInit = true; }
	g_specPos = v3add(g_specPos, v3mul(v3sub(want, g_specPos), 0.06f));
	resolve_sphere(&g_specPos, 0.3f, NULL);
	V3 d = v3sub(v3add(tp, v3(0, 0.1f, 0)), g_specPos);
	g_camYaw = atan2f(-d.x, -d.z);
	g_camPitch = atan2f(d.y, sqrtf(d.x * d.x + d.z * d.z));
	g_camEye = g_specPos;
}

static void render_scene(void)
{
	V3 eye = g_camEye;
	if (g_shake > 0.0f) {                                           /* camera shake */
		float a = g_shake * 0.06f;
		eye = v3add(eye, v3(sinf(g_time * 47.0f) * a, sinf(g_time * 61.0f) * a, sinf(g_time * 53.0f) * a));
	}
	M4 view = make_view(eye, g_camYaw, g_camPitch);
	M4 vp = m4_mul(&g_proj, &view);

	/* static world, grouped by texture */
	for (int t = 0; t < NUM_TEX; t++)
		draw_range(&vp, t, g_texStart[t], g_texCount[t], k_white);

	/* drop shadows under bodies and your hands (blended, no depth writes) */
	C3D_DepthTest(true, GPU_GREATER, GPU_WRITE_COLOR);
	if (g_act[0].alive) for (int h = 0; h < 2; h++) draw_shadow(&vp, g_act[0].hand[h].H, 0.16f, 0.55f);
	if (g_quality < 2)
		for (int i = 0; i < NUM_ACTORS; i++)
			if (g_act[i].alive && v3len(v3sub(g_act[i].pos, g_camEye)) < 24.0f) draw_shadow(&vp, g_act[i].pos, 0.35f, 0.6f);
	C3D_DepthTest(true, GPU_GREATER, GPU_WRITE_ALL);

	/* everybody (including you) + torn-apart pieces */
	for (int i = 0; i < NUM_ACTORS; i++)
		if (i == 0 || (v3len(v3sub(g_act[i].pos, g_camEye)) < 32.0f && in_view(g_act[i].pos, 1.7f))) draw_actor(&vp, i);
	for (int i = 0; i < MAX_GIBS; i++)
		if (g_gib[i].on && in_view(g_gib[i].p, 0.5f)) draw_gib(&vp, &g_gib[i]);
	for (int i = 0; i < MAX_HALVES; i++)
		if (g_half[i].on && in_view(g_half[i].p, 0.9f)) draw_half(&vp, &g_half[i]);

	/* colour shells (blended over the fur) */
	C3D_DepthTest(true, GPU_GREATER, GPU_WRITE_COLOR);
	for (int i = 0; i < NUM_ACTORS; i++)
		if (i == 0 || (v3len(v3sub(g_act[i].pos, g_camEye)) < 32.0f && in_view(g_act[i].pos, 1.7f))) draw_actor_overlay(&vp, i);

	/* screen-edge vignettes (no depth test) */
	C3D_DepthTest(false, GPU_ALWAYS, GPU_WRITE_COLOR);
	draw_vignette(g_slap * 0.85f, 1.0f, 0.93f, 0.85f, g_fovCur);                       /* hard slap       */
	draw_vignette(g_hurt * 0.95f, 0.80f, 0.02f, 0.02f, g_fovCur);                      /* torn apart      */
	if (g_act[0].monster && g_act[0].alive)                                              /* you are monster */
		draw_vignette(0.22f + 0.08f * sinf(g_time * 3.0f), 0.75f, 0.08f, 0.05f, g_fovCur);

	/* flat text HUD on the screen plane */
	draw_layer(&g_proj, STEREO_FOCAL, g_fovCur, 400.0f, 240.0f, g_hudStart, g_hudB.n);
	C3D_DepthTest(true, GPU_GREATER, GPU_WRITE_ALL);
}

static void render_eye(C3D_RenderTarget *target, float iod)
{
	C3D_RenderTargetClear(target, C3D_CLEAR_ALL, SKY_COLOR, 0);
	C3D_FrameDrawOn(target);
	C3D_Mtx p;
	Mtx_PerspStereoTilt(&p, C3D_AngleFromDegrees(g_fovCur), C3D_AspectRatioTop, 0.05f, 300.0f,
	                    iod, STEREO_FOCAL, false);
	g_proj = m4_from_c3d(&p);
	render_scene();
}

static void render_bottom(C3D_RenderTarget *target)
{
	C3D_RenderTargetClear(target, C3D_CLEAR_ALL, UI_BG_COLOR, 0);
	C3D_FrameDrawOn(target);
	C3D_DepthTest(false, GPU_ALWAYS, GPU_WRITE_COLOR);
	C3D_Mtx p;
	Mtx_PerspTilt(&p, C3D_AngleFromDegrees(90.0f), 320.0f / 240.0f, 0.1f, 10.0f, false);
	M4 proj = m4_from_c3d(&p);
	draw_layer(&proj, 1.0f, 90.0f, 320.0f, 240.0f, g_uiStart, g_uiB.n);
	C3D_DepthTest(true, GPU_GREATER, GPU_WRITE_ALL);
}

static void update_fov(void)
{
	float target = 75.0f;
	if (g_set.fovMode == FOV_WIDE) target = 95.0f;
	else if (g_set.fovMode == FOV_DYNAMIC) target = 75.0f + 25.0f * clampf((v3len(g_act[0].vel) - 4.0f) / 10.0f, 0.0f, 1.0f);
	g_fovCur += (target - g_fovCur) * 0.12f;
}

/* ---------------------------------------------------------------------------
 *  main
 * ------------------------------------------------------------------------- */
int main(int argc, char **argv)
{
	(void)argc; (void)argv;

	gfxInitDefault();
	gfxSet3D(true);
	C3D_Init(C3D_DEFAULT_CMDBUF_SIZE);
	{                                           /* old or new 3DS? (unknown = assume new) */
		bool isNew = true;
		if (R_SUCCEEDED(APT_CheckNew3DS(&isNew))) g_hwOld = !isNew;
	}
	/* New 3DS: homebrew starts on the OLD 3DS speed (268 MHz).  This switches on the full 804 MHz CPU + L2 cache. */
	if (!g_hwOld) osSetSpeedupEnable(true);
	apply_console_mode();
#ifdef HAVE_IRRST
	if (!g_hwOld) { irrstInit(); g_irrstOn = true; }     /* the C-Stick / ZL / ZR service only exists on a New 3DS */
#endif
	HIDUSER_EnableGyroscope();

	C3D_RenderTarget *topL = C3D_RenderTargetCreate(240, 400, GPU_RB_RGBA8, GPU_RB_DEPTH24_STENCIL8);
	C3D_RenderTarget *topR = C3D_RenderTargetCreate(240, 400, GPU_RB_RGBA8, GPU_RB_DEPTH24_STENCIL8);
	C3D_RenderTarget *bot  = C3D_RenderTargetCreate(240, 320, GPU_RB_RGBA8, GPU_RB_DEPTH24_STENCIL8);
	C3D_RenderTargetSetOutput(topL, GFX_TOP, GFX_LEFT,  DISPLAY_TRANSFER_FLAGS);
	C3D_RenderTargetSetOutput(topR, GFX_TOP, GFX_RIGHT, DISPLAY_TRANSFER_FLAGS);
	C3D_RenderTargetSetOutput(bot, GFX_BOTTOM, GFX_LEFT, DISPLAY_TRANSFER_FLAGS);

	/* shader */
	DVLB_s *vsh_dvlb = DVLB_ParseFile((u32 *)vshader_shbin, vshader_shbin_size);
	shaderProgram_s program;
	shaderProgramInit(&program);
	shaderProgramSetVsh(&program, &vsh_dvlb->DVLE[0]);
	C3D_BindProgram(&program);
	uLoc_mvp  = shaderInstanceGetUniformLocation(program.vertexShader, "mvp");
	uLoc_tint = shaderInstanceGetUniformLocation(program.vertexShader, "tint");

	/* vertex layout: position(3f) texcoord(2f) color(4f) */
	C3D_AttrInfo *attr = C3D_GetAttrInfo();
	AttrInfo_Init(attr);
	AttrInfo_AddLoader(attr, 0, GPU_FLOAT, 3);
	AttrInfo_AddLoader(attr, 1, GPU_FLOAT, 2);
	AttrInfo_AddLoader(attr, 2, GPU_FLOAT, 4);

	build_level();
	build_nav();
	bool ok = build_textures() && build_geometry();

	if (ok) {
		C3D_BufInfo *buf = C3D_GetBufInfo();
		BufInfo_Init(buf);
		BufInfo_Add(buf, g_vbo, sizeof(Vertex), 3, 0x210);

		/* texture * vertex colour (colour = baked shading * tint) */
		C3D_TexEnv *env = C3D_GetTexEnv(0);
		C3D_TexEnvInit(env);
		C3D_TexEnvSrc(env, C3D_Both, GPU_TEXTURE0, GPU_PRIMARY_COLOR, 0);
		C3D_TexEnvFunc(env, C3D_Both, GPU_MODULATE);

		C3D_CullFace(GPU_CULL_NONE);
		C3D_AlphaBlend(GPU_BLEND_ADD, GPU_BLEND_ADD, GPU_SRC_ALPHA, GPU_ONE_MINUS_SRC_ALPHA,
		               GPU_SRC_ALPHA, GPU_ONE_MINUS_SRC_ALPHA);

		load_game();
		apply_console_mode();
		srand((unsigned)osGetTime());
		server_load();                             /* remembered server name (online) */
		net_reset();
		g_scene = SC_MENU;                         /* the game itself starts from the ONLINE / OFFLINE menu */
	} else {
		consoleInit(GFX_BOTTOM, NULL);
		printf("Init failed (texture/vertex memory).\nPress START to exit.\n");
	}

	u64 lastTick = svcGetSystemTick();
	while (aptMainLoop()) {
		/* how long did the last frame really take?  A slow frame runs the game twice instead of in slow motion */
		u64 nowTick = svcGetSystemTick();
		float realDt = (float)(nowTick - lastTick) / (float)SYSCLOCK_ARM11;
		lastTick = nowTick;
		int steps = clampi((int)(realDt / DT + 0.5f), 1, 2);
		if (realDt > 0.0005f) g_fps += (clampf(1.0f / realDt, 1.0f, 120.0f) - g_fps) * 0.08f;
		if (realDt > DT * 1.4f && realDt < 0.5f) g_slowFrames += 2; else if (g_slowFrames > 0) g_slowFrames--;
		if (g_slowFrames >= 24 && g_quality < 2) { g_quality++; g_slowFrames = 0; }     /* keep missing 60 fps: draw less */

		hidScanInput();
		u32 down = hidKeysDown();
		u32 held = hidKeysHeld();
#ifdef HAVE_IRRST
		if (g_irrstOn) {
			irrstScanInput();
			held |= irrstKeysHeld();
		}
#endif
		if (down & KEY_START) break;
		if (!ok) { gspWaitForVBlank(); continue; }

		/* look: gyro + D-Pad (the gyro keeps running in the menus so it is warmed up when the game starts) */
		angularRate gr;
		hidGyroRead(&gr);
		float raw[3] = { (float)gr.x, (float)gr.y, (float)gr.z };
		float dyaw, dpitch;
		process_gyro(raw, &dyaw, &dpitch);

		if (g_scene == SC_GAME) {
			GameInput in;
			float dpadYaw, dpadPitch;
			read_input(&in, &dpadYaw, &dpadPitch, down, held);
			if (g_online) net_pump();              /* what the server told us since last frame */
			for (int st = 0; st < steps; st++)     /* snap-turns only happen once, smooth turning every step */
				update_game(&in, dyaw + ((st == 0 || g_set.dpadMode == DPAD_SMOOTH) ? dpadYaw : 0.0f), dpitch + dpadPitch);
			if (g_online) { net_frame(clampf(realDt, 0.0f, 0.1f)); online_watch(); }
		} else {
			menu_frame(down);
		}

		/* settings auto-save (debounced so rapid taps make one write) */
		if (g_saveDirty && --g_saveDelay <= 0) save_game();

		if (g_scene == SC_GAME) update_camera(); else menu_camera();
		update_fov();
		update_view();
		float iod = osGet3DSliderState() * STEREO_IOD_MAX;

		C3D_FrameBegin(C3D_FRAME_SYNCDRAW);        /* locks to the 60 Hz refresh */
		if (g_scene == SC_GAME) { hud_build(); ui_build(); }      /* dynamic text, written after the GPU finished the last frame */
		else                    { menu_hud_build(); menu_ui_build(); }
		render_eye(topL, -iod);
		if (iod > 0.0f) render_eye(topR, iod);
		render_bottom(bot);
		C3D_FrameEnd(0);
	}

	if (g_saveDirty) save_game();
	nt_shutdown();
	HIDUSER_DisableGyroscope();
#ifdef HAVE_IRRST
	if (g_irrstOn) irrstExit();
#endif
	for (int i = 0; i < NUM_TEX; i++) C3D_TexDelete(&g_tex[i]);
	if (g_vbo) linearFree(g_vbo);
	shaderProgramFree(&program);
	DVLB_Free(vsh_dvlb);
	C3D_Fini();
	gfxExit();
	return 0;
}
