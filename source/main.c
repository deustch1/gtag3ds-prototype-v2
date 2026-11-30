/* ===========================================================================
 *  GORILLA TAG 3DS  -  movement prototype for the New 3DS (.3dsx)
 *  C + devkitARM + libctru + citro3d.  All geometry and textures are made in
 *  code (no asset files).  Fixed 1/60 s physics, stereoscopic 3D (3D slider).
 *
 *  CONTROLS
 *    Gyro ................ look.   SELECT = recenter,  hold SELECT 1.5 s = calibrate gyro
 *    D-Pad Left/Right .... turn (SMOOTH / SNAP 45 / SNAP 90, see settings)
 *    Hold X (0.5 s) ...... cycle control scheme        Y = toggle AUTO-RESET arms
 *    Scheme 1 DUAL-STICK  : Circle Pad = left hand X/Z, C-Stick = right hand X/Z
 *    Scheme 2 PAD+TOUCH   : Circle Pad = left hand, touch screen = right hand
 *    Scheme 3 ALT-TOUCH   : touch LEFT half = left hand, RIGHT half = right hand
 *    L / ZL = left hand up / down     R / ZR = right hand up / down
 *    A (hold) ............ grab: the ball if a hand is close, otherwise any surface
 *                          a hand is touching (ledges, walls, ramp, basket rim)
 *    D-Pad Down .......... tap = summon ball into right hand, hold = grip/throw ball
 *    B ................... respawn      START ... exit
 *    Touch screen ........ settings menu (in touch schemes tap [SETTINGS] / [CLOSE])
 *
 *  WORLD UNITS: 1.0 = 1 metre.  +Y is up.  Yaw 0 looks toward -Z.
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

/* Compiled vertex shader (Makefile: picasso + bin2s from source/vshader.v.pica) */
extern const u8  vshader_shbin[];
extern const u32 vshader_shbin_size;

#ifndef SAVE_PATH
#define SAVE_PATH "sdmc:/gt3ds_save.bin"
#endif

/* ---------------------------------------------------------------------------
 *  TUNING CONSTANTS  (safe to play with)
 * ------------------------------------------------------------------------- */
#define DT                 (1.0f / 60.0f)
#define PI_F               3.14159265f
#define DEG2RAD            (PI_F / 180.0f)
#define GRAVITY            9.8f

#define BODY_R             0.28f    /* body collision sphere                 */
#define EYE_UP             0.12f    /* camera height above body centre       */
#define SHOULDER_X         0.24f    /* shoulder sideways offset              */
#define SHOULDER_Y        (-0.12f)  /* shoulder height relative to body      */
#define ARM_REACH          0.85f    /* base radius of the reach sphere       */
#define HAND_R             0.11f    /* hand collision radius                 */
#define HAND_MAX_SPEED     10.0f    /* m/s an arm can physically move        */
#define Y_RATE             8.0f     /* shoulder-trigger rate (axis units/s)  */
#define READY_Y            0.15f    /* AUTO-RESET: "ready" hand height       */
#define MAX_BODY_SPEED     14.0f    /* hard speed cap for the player         */
#define PUSH_TOLERANCE     0.15f    /* hand counts as pushing if v.n <= this */
#define LAUNCH_SMOOTH      0.5f     /* take-off velocity smoothing (0..1)    */
#define BODY_FLOOR_FRICTION 5.0f    /* 1/s, body resting on a surface        */
#define PLANTED_FRICTION   3.0f     /* 1/s, hand dragging a surface (free)   */
#define SUPPORT_NY         0.5f     /* surfaces this flat can hold you up    */
#define WALL_DRAG          0.08f    /* per-frame drag from one wall contact  */

#define BALL_R             0.26f
#define BALL_CUBE_HALF     0.15f
#define BALL_BOUNCE        0.60f
#define BALL_FRICTION      1.6f
#define GRAB_R             0.36f
#define MAX_BALL_SPEED     30.0f
#define TAP_TIME           0.25f    /* D-Pad Down tap / hold boundary        */

#define GYRO_RAW_PER_DPS   14.375f
#define GYRO_DEADZONE_DPS  0.8f
#define DPAD_TURN_DPS      100.0f

#define CPAD_FULL          150.0f   /* Circle Pad raw full scale             */
#define CPAD_BOOST         0.15f    /* quadratic boost strength (pad)        */
#define CSTICK_FULL        95.0f    /* C-Stick is stiff: reach 1.0 sooner    */

#define STEREO_IOD_MAX     0.14f    /* eye separation at full 3D slider      */
#define STEREO_FOCAL       3.0f     /* zero-parallax distance (metres)       */

/* Basket (rim centre and trigger zone) */
#define BASKET_X           7.0f
#define BASKET_Y           3.1f
#define BASKET_Z          (-13.2f)
#define BASKET_IN          0.6f     /* half-size of the square opening       */
#define GOAL_Y            (BASKET_Y - 0.05f)
#define GOAL_HALF          0.5f

#define SKY_COLOR          0x87CEEBFF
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
static inline float clampf(float v, float lo, float hi) { return v < lo ? lo : (v > hi ? hi : v); }
static inline float signf(float v) { return v < 0.0f ? -1.0f : 1.0f; }
static inline int clampi(int v, int lo, int hi) { return v < lo ? lo : (v > hi ? hi : v); }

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

/* Rotate a vector from the player's yaw-only frame (x right, y up, z forward)
 * into world axes. Hands and shoulders live in this frame. */
static V3 yaw_rot(V3 l, float yaw)
{
	float c = cosf(yaw), s = sinf(yaw);
	return v3(l.x * c - l.z * s, l.y, -l.x * s - l.z * c);
}

/* ---------------------------------------------------------------------------
 *  Settings (edited from the bottom-screen GUI, saved to the SD card)
 * ------------------------------------------------------------------------- */
enum { SCHEME_DUAL, SCHEME_PADTOUCH, SCHEME_ALTTOUCH, NUM_SCHEMES };
enum { DPAD_SMOOTH, DPAD_SNAP45, DPAD_SNAP90 };
enum { FOV_NORMAL, FOV_WIDE, FOV_DYNAMIC };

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
	int ballSkin;    /* 0..3                                  */
} Settings;

static Settings g_set = { 2, 2, 3, 1, 4, SCHEME_DUAL, 0, 0, DPAD_SMOOTH, FOV_NORMAL, 0, 0 };
static u32  g_goals = 0;
static bool g_saveDirty = false;
static int  g_saveDelay = 0;
static char g_saveStatus[32] = "SAVE: --";

static float st_armSpeed(void)  { return 0.50f + 0.25f * (float)g_set.armSpeed; }
static float st_reach(void)     { return 0.80f + 0.10f * (float)g_set.armReach; }
static float st_csBoost(void)   { return 1.00f + 0.25f * (float)g_set.csBoost; }
static float st_deadzone(void)  { return 0.05f + 0.05f * (float)g_set.deadzone; }
static float st_gyro(void)      { return 0.25f * (float)g_set.gyro; }

static void mark_dirty(void) { g_saveDirty = true; g_saveDelay = 24; }

#define SAVE_MAGIC   0x33445447u      /* "GTD3" */
#define SAVE_VERSION 1u
#define SAVE_FIELDS  12
typedef struct { u32 magic, version; u32 v[SAVE_FIELDS]; u32 goals; u32 check; } SaveFile;

static const int k_setMax[SAVE_FIELDS] = { 6, 6, 6, 5, 8, 2, 1, 1, 2, 2, 5, 3 };

static int *setting_slot(int i)
{
	switch (i) {
	case 0: return &g_set.armSpeed;  case 1: return &g_set.armReach;
	case 2: return &g_set.csBoost;   case 3: return &g_set.deadzone;
	case 4: return &g_set.gyro;      case 5: return &g_set.scheme;
	case 6: return &g_set.autoReset; case 7: return &g_set.stickSwap;
	case 8: return &g_set.dpadMode;  case 9: return &g_set.fovMode;
	case 10: return &g_set.furSkin;  default: return &g_set.ballSkin;
	}
}

static u32 save_check(const SaveFile *s)
{
	const u32 *p = (const u32 *)s;
	u32 c = 0x9E3779B9u;
	for (size_t i = 0; i < sizeof(SaveFile) / 4 - 1; i++) c = (c * 31u) ^ p[i];
	return c;
}

static void save_game(void)
{
	SaveFile s;
	memset(&s, 0, sizeof(s));
	s.magic = SAVE_MAGIC;
	s.version = SAVE_VERSION;
	for (int i = 0; i < SAVE_FIELDS; i++) s.v[i] = (u32)*setting_slot(i);
	s.goals = g_goals;
	s.check = save_check(&s);
	FILE *f = fopen(SAVE_PATH, "wb");
	if (!f) { snprintf(g_saveStatus, sizeof(g_saveStatus), "SAVE: NO SD CARD"); return; }
	size_t n = fwrite(&s, sizeof(s), 1, f);
	fclose(f);
	snprintf(g_saveStatus, sizeof(g_saveStatus), n == 1 ? "SAVE: OK" : "SAVE: WRITE FAILED");
	g_saveDirty = false;
}

static void load_game(void)
{
	FILE *f = fopen(SAVE_PATH, "rb");
	if (!f) { snprintf(g_saveStatus, sizeof(g_saveStatus), "SAVE: NEW FILE"); return; }
	SaveFile s;
	size_t n = fread(&s, sizeof(s), 1, f);
	fclose(f);
	if (n != 1 || s.magic != SAVE_MAGIC || s.version != SAVE_VERSION || s.check != save_check(&s)) {
		snprintf(g_saveStatus, sizeof(g_saveStatus), "SAVE: BAD FILE (IGNORED)");
		return;
	}
	for (int i = 0; i < SAVE_FIELDS; i++)
		if (s.v[i] <= (u32)k_setMax[i]) *setting_slot(i) = (int)s.v[i];
	g_goals = s.goals;
	snprintf(g_saveStatus, sizeof(g_saveStatus), "SAVE: LOADED");
}

/* ---------------------------------------------------------------------------
 *  Procedural textures (8x8 Morton-swizzled RGBA8)
 * ------------------------------------------------------------------------- */
enum {
	T_GRASS, T_STONE, T_BLUE, T_YELLOW, T_WOOD, T_RIM, T_BOARD, T_WHITE, T_SHADOW,
	T_FUR0,                      /* 6 hand-fur skins   */
	T_BALL0 = T_FUR0 + 6,        /* 4 ball skins       */
	NUM_TEX = T_BALL0 + 4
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

static void gen_grass(void)          /* 64x64: checkerboard + grid lines */
{
	for (int y = 0; y < 64; y++)
		for (int x = 0; x < 64; x++) {
			int chk = ((x / 8) + (y / 8)) & 1;
			int r = chk ? 64 : 48, g = chk ? 170 : 146, b = chk ? 60 : 50;
			if ((x % 8) == 0 || (y % 8) == 0) { r = 30; g = 108; b = 36; }
			int n = noise_i(8);
			r += n / 2; g += n; b += n / 2;
			if ((rnd() % 31u) == 0) { g -= 30; r -= 10; }
			g_lin[y * 64 + x] = rgba(r, g, b);
		}
}

static void gen_stone(void)          /* 64x64: gray brick wall */
{
	for (int y = 0; y < 64; y++)
		for (int x = 0; x < 64; x++) {
			int row = y / 8, off = (row & 1) ? 8 : 0;
			int bx = (x + off) % 16;
			int id = ((x + off) / 16) * 37 + row * 91;
			if ((y % 8) == 0 || bx == 0) {
				int m = 66 + noise_i(4);
				g_lin[y * 64 + x] = rgba(m, m, m + 6);
			} else {
				int v = 138 + (id % 29) - 14 + noise_i(7);
				if ((y % 8) == 1) v += 14;
				if (bx == 1) v += 10;
				g_lin[y * 64 + x] = rgba(v, v, v + 5);
			}
		}
}

static void gen_tile(int br, int bg, int bb, int dr, int dg, int db, int lr, int lg, int lb)
{                                     /* 32x32: bordered, bevelled 16px tiles */
	for (int y = 0; y < 32; y++)
		for (int x = 0; x < 32; x++) {
			int tx = x % 16, ty = y % 16;
			if (tx < 2 || ty < 2)        g_lin[y * 32 + x] = rgba(dr, dg, db);
			else if (tx == 2 || ty == 2) g_lin[y * 32 + x] = rgba(lr, lg, lb);
			else {
				int n = noise_i(5);
				g_lin[y * 32 + x] = rgba(br + n, bg + n, bb + n);
			}
		}
}

static void gen_wood(void)           /* 64x64: horizontal wooden planks */
{
	for (int y = 0; y < 64; y++)
		for (int x = 0; x < 64; x++) {
			int row = y / 8;
			if ((y % 8) == 0 || x == ((row * 23) % 64)) {
				g_lin[y * 64 + x] = rgba(62, 40, 18);
			} else {
				int v = 172 + ((row * 53) % 23) - 11;
				if (((x * 3 + row * 17) % 13) < 2) v -= 16;
				v += noise_i(4);
				g_lin[y * 64 + x] = rgba(v, (v * 70) / 100, (v * 38) / 100);
			}
		}
}

static void gen_rim(void)            /* 32x32: orange painted metal with dark bands */
{
	for (int y = 0; y < 32; y++)
		for (int x = 0; x < 32; x++) {
			int n = noise_i(6);
			int band = ((x / 8) & 1) ? 0 : -45;
			g_lin[y * 32 + x] = rgba(235 + n + band / 3, 92 + n + band, 20 + n / 2);
		}
}

static void gen_board(void)          /* 32x32: white backboard with red frame lines */
{
	for (int y = 0; y < 32; y++)
		for (int x = 0; x < 32; x++) {
			int n = noise_i(3);
			bool line = (x < 2) || (y < 2) || (x == 15) || (y == 15);
			if (line) g_lin[y * 32 + x] = rgba(200 + n, 40, 40);
			else      g_lin[y * 32 + x] = rgba(238 + n, 238 + n, 244 + n);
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
			a = a * (2.0f - a);                          /* smooth-ish falloff */
			g_lin[y * 32 + x] = rgba_a(0, 0, 0, (int)(a * 200.0f));
		}
}

static const char *k_furNames[6] = { "Monke Brown", "Lava Orange", "Ice Blue", "Gold", "Neon Green", "Ghost White" };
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
			if (y < 3) d -= 28;      /* darker cuff line along one edge */
			g_lin[y * 32 + x] = rgba(c[0] + d, c[1] + d, c[2] + d);
		}
}

static const char *k_ballNames[4] = { "Orange Striped", "Lava Orb", "Beach Ball", "Gold Cube" };

static void gen_ball(int skin)       /* 32x32 ball skins */
{
	if (skin == 3) { gen_tile(240, 190, 40, 150, 100, 10, 255, 240, 150); return; }
	for (int y = 0; y < 32; y++)
		for (int x = 0; x < 32; x++) {
			u32 px;
			if (skin == 0) {                               /* orange/red stripes */
				int s = (y / 4) & 1;
				int n = noise_i(6);
				px = s ? rgba(255 + n, 128 + n, 14) : rgba(214 + n, 26, 26);
				if ((y % 4) == 0) px = rgba(255, 232, 150);
			} else if (skin == 1) {                        /* lava orb */
				bool crack = (((x * 3 + y * 5) % 11) == 0) || (((x * 7 + 64 - y * 2) % 13) == 0);
				int n = noise_i(10);
				px = crack ? rgba(255, 150 + n, 20) : rgba(48 + n, 14 + n / 2, 8);
			} else {                                       /* beach ball panels */
				static const int pan[6][3] = { {230,40,40}, {250,230,70}, {245,245,245}, {50,110,230}, {50,200,90}, {245,245,245} };
				int p = (x * 6) / 32;
				px = rgba(pan[p][0], pan[p][1], pan[p][2]);
				if ((x * 6) % 32 < 2) px = rgba(60, 60, 60);
			}
			g_lin[y * 32 + x] = px;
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
		C3D_TexSetFilter(t, GPU_NEAREST, GPU_LINEAR);
		C3D_TexSetWrap(t, GPU_REPEAT, GPU_REPEAT);
	}
	return true;
}

static bool build_textures(void)
{
	bool ok = true;
	gen_grass();                                               ok &= upload_texture(T_GRASS, 64, 64, false);
	gen_stone();                                               ok &= upload_texture(T_STONE, 64, 64, false);
	gen_tile(46, 96, 214,  18, 36, 128,  120, 168, 255);       ok &= upload_texture(T_BLUE, 32, 32, false);
	gen_tile(240, 200, 44, 156, 108, 10, 255, 238, 140);       ok &= upload_texture(T_YELLOW, 32, 32, false);
	gen_wood();                                                ok &= upload_texture(T_WOOD, 64, 64, false);
	gen_rim();                                                 ok &= upload_texture(T_RIM, 32, 32, false);
	gen_board();                                               ok &= upload_texture(T_BOARD, 32, 32, false);
	gen_white();                                               ok &= upload_texture(T_WHITE, 8, 8, false);
	gen_shadow();                                              ok &= upload_texture(T_SHADOW, 32, 32, true);
	for (int i = 0; i < 6; i++) { gen_fur(i);                  ok &= upload_texture(T_FUR0 + i, 32, 32, false); }
	for (int i = 0; i < 4; i++) { gen_ball(i);                 ok &= upload_texture(T_BALL0 + i, 32, 32, false); }
	return ok;
}

/* ---------------------------------------------------------------------------
 *  Level: solid boxes (optionally tilted about the X axis -> the ramp)
 * ------------------------------------------------------------------------- */
typedef struct {
	V3    c;          /* centre                                   */
	V3    h;          /* half extents (local)                     */
	float cs, sn;     /* cos / sin of the X-axis tilt             */
	int   tex;
	float tile;       /* metres per texture repeat                */
} Solid;

#define MAX_SOLIDS 24
static Solid g_solids[MAX_SOLIDS];
static int   g_nSolids;

static void add_solid(int tex, float cx, float cy, float cz,
                      float hx, float hy, float hz, float angle, float tile)
{
	if (g_nSolids >= MAX_SOLIDS) return;
	Solid *s = &g_solids[g_nSolids++];
	s->c = v3(cx, cy, cz);
	s->h = v3(hx, hy, hz);
	s->cs = cosf(angle);
	s->sn = sinf(angle);
	s->tex = tex;
	s->tile = tile;
}

static void build_level(void)
{
	g_nSolids = 0;

	/* Big flat grass floor (top surface at y = 0) */
	add_solid(T_GRASS, 0.0f, -1.5f, -10.0f, 40.0f, 1.5f, 50.0f, 0.0f, 4.0f);

	/* Stepped blocks on the left: 0.7 m steps you must climb with your arms */
	add_solid(T_BLUE,   -7.0f, 0.35f,  1.5f, 2.0f, 0.35f, 1.25f, 0.0f, 2.0f);
	add_solid(T_YELLOW, -7.0f, 0.70f, -1.0f, 2.0f, 0.70f, 1.25f, 0.0f, 2.0f);
	add_solid(T_BLUE,   -7.0f, 1.05f, -3.5f, 2.0f, 1.05f, 1.25f, 0.0f, 2.0f);
	add_solid(T_YELLOW, -7.0f, 1.40f, -6.0f, 2.0f, 1.40f, 1.25f, 0.0f, 2.0f);

	/* Raised platform (top at y = 2) and the wooden ramp leading up to it */
	add_solid(T_STONE, 7.0f, 1.0f, -9.0f, 2.5f, 1.0f, 5.0f, 0.0f, 2.0f);
	{
		float run = 10.0f, rise = 2.0f, thick = 0.4f;
		float a = atan2f(rise, run);
		float halfLen = 0.5f * sqrtf(run * run + rise * rise);
		float topMidY = 0.5f * rise, topMidZ = 6.0f - 0.5f * run;   /* toe at z = 6 */
		float cy = topMidY - thick * cosf(a);
		float cz = topMidZ - thick * sinf(a);
		add_solid(T_WOOD, 7.0f, cy, cz, 2.5f, thick, halfLen, a, 2.0f);
	}

	/* Two tall parallel walls 1.8 m apart: wall-bounce / pinch-climb corridor */
	add_solid(T_STONE, -1.15f, 5.0f, -12.0f, 0.25f, 5.0f, 6.0f, 0.0f, 2.0f);
	add_solid(T_BLUE,   1.15f, 5.0f, -12.0f, 0.25f, 5.0f, 6.0f, 0.0f, 2.0f);

	/* Goal basket: tall wall behind the platform, backboard, 4 thin rim bars */
	add_solid(T_STONE, 7.0f, 4.5f, -14.5f, 3.5f, 4.5f, 0.5f, 0.0f, 2.0f);               /* wall      */
	add_solid(T_BOARD, BASKET_X, BASKET_Y + 0.5f, -13.94f, 1.3f, 0.8f, 0.06f, 0.0f, 2.6f); /* backboard */
	{
		float t = 0.04f, in = BASKET_IN, e = in + t;
		add_solid(T_RIM, BASKET_X - e, BASKET_Y, BASKET_Z, t, t, in + 2.0f * t, 0.0f, 0.5f); /* left   */
		add_solid(T_RIM, BASKET_X + e, BASKET_Y, BASKET_Z, t, t, in + 2.0f * t, 0.0f, 0.5f); /* right  */
		add_solid(T_RIM, BASKET_X, BASKET_Y, BASKET_Z - e, in, t, t, 0.0f, 0.5f);            /* back   */
		add_solid(T_RIM, BASKET_X, BASKET_Y, BASKET_Z + e, in, t, t, 0.0f, 0.5f);            /* front  */
	}
}

/* local -> world rotation about X (and its inverse), used by solids */
static inline V3 rotx(V3 p, float cs, float sn) { return v3(p.x, p.y * cs - p.z * sn, p.y * sn + p.z * cs); }
static inline V3 rotx_inv(V3 p, float cs, float sn) { return v3(p.x, p.y * cs + p.z * sn, -p.y * sn + p.z * cs); }

/* Sphere vs (possibly tilted) box. Returns true on overlap with the outward
 * push direction n and penetration depth pen. */
static bool sphere_vs_solid(const Solid *s, V3 p, float r, V3 *outN, float *outPen)
{
	V3 q = rotx_inv(v3sub(p, s->c), s->cs, s->sn);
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
		for (int i = 0; i < g_nSolids; i++) {
			V3 n; float pen;
			if (sphere_vs_solid(&g_solids[i], *p, r, &n, &pen)) {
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

/* Highest top surface directly below p (used for drop shadows). */
static bool ground_below(V3 p, float *outY, V3 *outN)
{
	bool found = false;
	float bestY = -1e9f;
	V3 bestN = v3(0, 1, 0);
	for (int i = 0; i < g_nSolids; i++) {
		const Solid *s = &g_solids[i];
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
 *  Geometry -> one vertex buffer in linear memory
 * ------------------------------------------------------------------------- */
typedef struct { float x, y, z, u, v, r, g, b, a; } Vertex;

#define MAX_VERTS 1280
static Vertex g_cpuVerts[MAX_VERTS];
static int    g_nVerts;
static Vertex *g_vbo;
static int    g_texStart[NUM_TEX], g_texCount[NUM_TEX];
static int    g_cubeStart, g_quadStart, g_ringStart;

static float shade_for_normal(V3 n)
{
	V3 l = v3norm(v3(0.35f, 0.85f, 0.40f));
	float d = v3dot(n, l);
	return 0.60f + 0.40f * (d > 0.0f ? d : 0.0f);
}

static void push_quad(const Vertex q[4])
{
	static const int idx[6] = { 0, 1, 2, 0, 2, 3 };
	if (g_nVerts + 6 > MAX_VERTS) return;
	for (int i = 0; i < 6; i++) g_cpuVerts[g_nVerts++] = q[idx[i]];
}

/* One box. UVs follow world metres so patterns stay a constant size. */
static void emit_box(V3 c, V3 hv, float cs, float sn, float tile, bool worldUV)
{
	float h[3] = { hv.x, hv.y, hv.z };
	float cen[3] = { c.x, c.y, c.z };
	for (int a = 0; a < 3; a++) {
		for (int sg = -1; sg <= 1; sg += 2) {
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

static bool build_geometry(void)
{
	g_nVerts = 0;
	for (int t = 0; t < NUM_TEX; t++) {
		g_texStart[t] = g_nVerts;
		for (int i = 0; i < g_nSolids; i++)
			if (g_solids[i].tex == t)
				emit_box(g_solids[i].c, g_solids[i].h, g_solids[i].cs, g_solids[i].sn, g_solids[i].tile, true);
		g_texCount[t] = g_nVerts - g_texStart[t];
	}
	/* unit cube (side 1, centred) used for hands, arms and the ball */
	g_cubeStart = g_nVerts;
	emit_box(v3(0, 0, 0), v3(0.5f, 0.5f, 0.5f), 1.0f, 0.0f, 1.0f, false);

	/* unit quad lying in the XZ plane (drop shadows) */
	g_quadStart = g_nVerts;
	{
		Vertex q[4] = { mkv(-0.5f, 0, -0.5f, 0, 0, 1), mkv(0.5f, 0, -0.5f, 1, 0, 1),
		                mkv(0.5f, 0, 0.5f, 1, 1, 1),   mkv(-0.5f, 0, 0.5f, 0, 1, 1) };
		push_quad(q);
	}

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

	size_t bytes = sizeof(Vertex) * (size_t)g_nVerts;
	g_vbo = (Vertex *)linearAlloc(bytes);
	if (!g_vbo) return false;
	memcpy(g_vbo, g_cpuVerts, bytes);
	GSPGPU_FlushDataCache(g_vbo, (u32)bytes);
	return true;
}

/* ---------------------------------------------------------------------------
 *  Game state
 * ------------------------------------------------------------------------- */
typedef struct {
	V3    L;            /* arm "controller" position, relative to shoulder, yaw frame */
	V3    vrel;         /* arm velocity relative to the body, world axes              */
	V3    H;            /* real hand position (world), stopped by geometry             */
	V3    anchor;       /* world position locked while grabbing a surface              */
	V3    launch;       /* smoothed push/pull velocity, used for take-off              */
	V3    n;            /* last contact normal                                         */
	float y;            /* vertical axis -1..1 from the shoulder triggers              */
	bool  contact;      /* hand overlaps a surface                                     */
	bool  wasContact;
	bool  pushing;      /* ... and is moving into / along it                           */
	bool  grabbed;      /* locked onto a surface with A                                */
	bool  engaged, wasEngaged;   /* pushing || grabbed                                 */
} Hand;

typedef struct {
	V3    p, v, w;      /* position, velocity, angular velocity (world)  */
	float q[4];         /* orientation quaternion (w, x, y, z)            */
	int   held;         /* -1 = free, 0 = left hand, 1 = right hand       */
} Ball;

typedef struct {
	float sx[2], sz[2]; /* per hand: X (right +) and Z (forward +), -1..1 */
	int   ydir[2];      /* per hand: +1 raise, -1 lower, 0 neutral        */
	bool  gripA;        /* A held: grab ball or surface                   */
	bool  gripD;        /* D-Pad Down held: ball grip                     */
	bool  summon;       /* D-Pad Down pressed this frame                  */
	bool  gripPress;    /* A or D-Pad Down pressed this frame             */
} GameInput;

static V3    g_pos, g_vel;
static float g_yaw, g_pitch;               /* radians */
static Hand  g_hand[2];
static Ball  g_ball;
static V3    g_ballPrev;
static bool  g_latch = false;              /* summoned ball stays in hand */
static float g_dHold = 0.0f;
static M4    g_proj;

/* effects / messages */
static float g_goalFlash = 0.0f;           /* 1 -> 0, gold border + "GOAL!" */
static float g_goalCooldown = 0.0f;
static float g_slap = 0.0f;                /* 1 -> 0, hard-slap vignette    */
static float g_fovCur = 75.0f;
static char  g_msg[40] = "";
static int   g_msgTimer = 0;

static void set_msg(const char *s, int frames)
{
	snprintf(g_msg, sizeof(g_msg), "%s", s);
	g_msgTimer = frames;
}

static float reach_now(void) { return ARM_REACH * st_reach(); }

static V3 shoulder_pos(int h)
{
	V3 local = v3(h == 0 ? -SHOULDER_X : SHOULDER_X, SHOULDER_Y, 0.0f);
	return v3add(g_pos, yaw_rot(local, g_yaw));
}

static void ball_reset(void)
{
	g_ball.p = v3(1.5f, 0.5f, 6.5f);
	g_ball.v = v3(0, 0, 0);
	g_ball.w = v3(0, 0, 0);
	g_ball.q[0] = 1; g_ball.q[1] = g_ball.q[2] = g_ball.q[3] = 0;
	g_ball.held = -1;
	g_ballPrev = g_ball.p;
	g_latch = false;
}

static void reset_player(void)
{
	g_pos = v3(0.0f, 0.5f, 9.0f);
	g_vel = v3(0, 0, 0);
	for (int h = 0; h < 2; h++) {
		Hand *hd = &g_hand[h];
		memset(hd, 0, sizeof(*hd));
		hd->n = v3(0, 1, 0);
		hd->y = g_set.autoReset ? READY_Y : 0.0f;
		hd->H = shoulder_pos(h);
		hd->anchor = hd->H;
	}
	ball_reset();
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

static void body_collide(void)
{
	for (int it = 0; it < 4; it++) {
		bool any = false;
		for (int i = 0; i < g_nSolids; i++) {
			V3 n; float pen;
			if (sphere_vs_solid(&g_solids[i], g_pos, BODY_R, &n, &pen)) {
				g_pos = v3add(g_pos, v3mul(n, pen));
				float vn = v3dot(g_vel, n);
				if (vn < 0.0f) g_vel = v3sub(g_vel, v3mul(n, vn));
				if (n.y > 0.6f) {                    /* standing / lying on something */
					float f = 1.0f - BODY_FLOOR_FRICTION * DT;
					g_vel.x *= f; g_vel.z *= f;
				}
				any = true;
			}
		}
		if (!any) break;
	}
}

static void ball_step(void)
{
	Ball *b = &g_ball;
	const int SUB = 2;
	const float h = DT / (float)SUB;
	for (int s = 0; s < SUB; s++) {
		b->v.y -= GRAVITY * h;
		b->p = v3add(b->p, v3mul(b->v, h));
		for (int it = 0; it < 3; it++) {
			bool any = false;
			for (int i = 0; i < g_nSolids; i++) {
				V3 n; float pen;
				if (!sphere_vs_solid(&g_solids[i], b->p, BALL_R, &n, &pen)) continue;
				any = true;
				b->p = v3add(b->p, v3mul(n, pen));
				float vn = v3dot(b->v, n);
				if (vn < 0.0f) {
					float e = (vn < -1.2f) ? BALL_BOUNCE : 0.0f;   /* no jitter when resting */
					b->v = v3sub(b->v, v3mul(n, (1.0f + e) * vn));
				}
				V3 vn_v = v3mul(n, v3dot(b->v, n));
				V3 vt = v3sub(b->v, vn_v);
				b->v = v3add(vn_v, v3mul(vt, clampf(1.0f - BALL_FRICTION * h, 0.0f, 1.0f)));
				V3 wr = v3mul(v3cross(n, vt), 1.0f / BALL_R);        /* rolling spin */
				b->w = v3add(b->w, v3mul(v3sub(wr, b->w), clampf(10.0f * h, 0.0f, 1.0f)));
			}
			if (!any) break;
		}
		b->v = v3mul(b->v, 1.0f - 0.02f * h);
		b->w = v3mul(b->w, 1.0f - 0.40f * h);
	}
	{ float sp = v3len(b->v); if (sp > MAX_BALL_SPEED) b->v = v3mul(b->v, MAX_BALL_SPEED / sp); }
}

static void ball_integrate_orientation(void)
{
	Ball *b = &g_ball;
	float qw = b->q[0], qx = b->q[1], qy = b->q[2], qz = b->q[3];
	float wx = b->w.x, wy = b->w.y, wz = b->w.z;
	float hd = 0.5f * DT;
	float nw = qw + hd * (-wx * qx - wy * qy - wz * qz);
	float nx = qx + hd * ( wx * qw + wy * qz - wz * qy);
	float ny = qy + hd * ( wy * qw + wz * qx - wx * qz);
	float nz = qz + hd * ( wz * qw + wx * qy - wy * qx);
	float l = sqrtf(nw * nw + nx * nx + ny * ny + nz * nz);
	if (l < 1e-6f) { nw = 1; nx = ny = nz = 0; l = 1; }
	b->q[0] = nw / l; b->q[1] = nx / l; b->q[2] = ny / l; b->q[3] = nz / l;
}

static void ball_basis(V3 *ax, V3 *ay, V3 *az)
{
	float w = g_ball.q[0], x = g_ball.q[1], y = g_ball.q[2], z = g_ball.q[3];
	*ax = v3(1 - 2 * (y * y + z * z), 2 * (x * y + w * z),     2 * (x * z - w * y));
	*ay = v3(2 * (x * y - w * z),     1 - 2 * (x * x + z * z), 2 * (y * z + w * x));
	*az = v3(2 * (x * z + w * y),     2 * (y * z - w * x),     1 - 2 * (x * x + y * y));
}

static void score_goal(void)
{
	g_goals++;
	g_goalFlash = 1.0f;
	g_goalCooldown = 1.2f;
	save_game();                         /* goals are saved right away */
}

/* One fixed 1/60 s simulation step. dyaw/dpitch = gyro/D-Pad look (radians). */
static void update_game(const GameInput *in, float dyaw, float dpitch)
{
	const float dt = DT;
	const float reach = reach_now();
	const float vmax = HAND_MAX_SPEED * st_armSpeed();
	const float yrate = Y_RATE * st_armSpeed();

	g_yaw += dyaw;
	if (g_yaw > PI_F) g_yaw -= 2.0f * PI_F; else if (g_yaw < -PI_F) g_yaw += 2.0f * PI_F;
	g_pitch = clampf(g_pitch + dpitch, -1.50f, 1.50f);

	/* 1) Arms: the stick/touch position is a TARGET inside the reach sphere. The
	 *    arm follows it as fast as a real arm can (HAND_MAX_SPEED x sensitivity). */
	for (int h = 0; h < 2; h++) {
		Hand *hd = &g_hand[h];
		if (g_set.autoReset) {
			float yt = (in->ydir[h] != 0) ? (float)in->ydir[h] : READY_Y;
			hd->y += clampf(yt - hd->y, -yrate * dt, yrate * dt);
		} else {
			hd->y = clampf(hd->y + (float)in->ydir[h] * yrate * dt, -1.0f, 1.0f);
		}
		V3 cmd = v3(in->sx[h] * reach, hd->y * reach, in->sz[h] * reach);
		cmd = v3clamp(cmd, reach);
		V3 step = v3clamp(v3sub(cmd, hd->L), vmax * dt);
		hd->L = v3add(hd->L, step);
		hd->vrel = yaw_rot(v3mul(step, 1.0f / dt), g_yaw);   /* velocity relative to the body */
	}

	/* 2) Hands move to where the arms want them but cannot enter solid geometry.
	 *    A hand that is gripping a surface stays locked on its anchor. */
	for (int h = 0; h < 2; h++) {
		Hand *hd = &g_hand[h];
		hd->wasContact = hd->contact;
		if (hd->grabbed) {
			hd->H = hd->anchor;
			hd->contact = true;
		} else {
			V3 target = v3add(shoulder_pos(h), yaw_rot(hd->L, g_yaw));
			V3 n = hd->n;
			hd->contact = move_hand(&hd->H, target, &n);
			hd->n = n;
			if (hd->contact && !hd->wasContact) {        /* hard-slap vignette */
				float vin = -v3dot(hd->vrel, n);
				if (vin > 3.5f) g_slap = fmaxf(g_slap, clampf(0.25f + (vin - 3.5f) / 9.0f, 0.25f, 1.0f));
			}
		}
	}

	/* 3) Ball grip decisions (summon / latch / grab / release) */
	bool gripWant = in->gripA || in->gripD;
	bool thrown = false;
	int  thrownHand = -1;
	if (in->summon) {
		if (g_ball.held < 0) {                           /* D-Pad Down tap: ball jumps into right hand */
			g_ball.p = g_hand[1].H;
			g_ball.v = v3(0, 0, 0);
			g_ball.w = v3(0, 0, 0);
			g_ball.held = 1;
			g_ballPrev = g_ball.p;
			g_latch = true;
			g_dHold = 0.0f;
			g_hand[1].grabbed = false;
		} else {
			g_latch = false;                             /* already holding: ordinary grip press */
		}
	} else if (in->gripPress) {
		g_latch = false;
	}
	if (g_latch && in->gripD) {
		g_dHold += dt;
		if (g_dHold >= TAP_TIME) g_latch = false;        /* it was a hold, not a tap */
	}
	if (g_ball.held >= 0 && !gripWant && !g_latch) {     /* release -> throw */
		thrown = true;
		thrownHand = g_ball.held;
		g_ball.held = -1;
	}
	if (g_ball.held < 0 && gripWant) {                   /* grab if a free hand is close */
		float best = GRAB_R;
		int bh = -1;
		for (int h = 0; h < 2; h++) {
			if (g_hand[h].grabbed) continue;
			float d = v3len(v3sub(g_hand[h].H, g_ball.p));
			if (d < best) { best = d; bh = h; }
		}
		if (bh >= 0) g_ball.held = bh;
	}

	/* 4) Surface grabs: hold A while a hand touches something (and has no ball) */
	for (int h = 0; h < 2; h++) {
		Hand *hd = &g_hand[h];
		if (!in->gripA || g_ball.held == h) {
			hd->grabbed = false;
		} else if (!hd->grabbed && hd->contact) {
			hd->grabbed = true;
			hd->anchor = hd->H;
		}
	}

	/* 5) Which hands are acting on the body */
	for (int h = 0; h < 2; h++) {
		Hand *hd = &g_hand[h];
		hd->pushing = hd->contact && !hd->grabbed && (v3dot(hd->vrel, hd->n) <= PUSH_TOLERANCE);
		hd->wasEngaged = hd->engaged;
		hd->engaged = hd->pushing || hd->grabbed;
	}

	/* 6) Body velocity.  Gravity always acts.  A hand hanging from a surface (A),
	 *    pushing on a floor-like surface, or pinched against two opposing walls
	 *    replaces the velocity with the exact inverse of its own velocity.  A single
	 *    wall/ceiling contact lets you bounce off it, but you still slide down it. */
	V3 v = g_vel;
	v.y -= GRAVITY * dt;
	int nEng = 0, nPush = 0;
	bool support = false;
	V3 acc = v3(0, 0, 0), nrm[2];
	for (int h = 0; h < 2; h++) {
		Hand *hd = &g_hand[h];
		if (!hd->engaged) continue;
		V3 inv = v3mul(hd->vrel, -1.0f);
		acc = v3add(acc, inv);
		nEng++;
		hd->launch = v3add(v3mul(hd->launch, LAUNCH_SMOOTH), v3mul(inv, 1.0f - LAUNCH_SMOOTH));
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
				Hand *hd = &g_hand[h];
				if (!hd->engaged) continue;
				V3 inv = v3mul(hd->vrel, -1.0f), n = hd->n;
				float vnI = v3dot(inv, n), vnF = v3dot(v, n);
				if (vnI > vnF) v = v3add(v, v3mul(n, vnI - vnF));               /* bounce away */
				V3 vt = v3sub(v, v3mul(n, v3dot(v, n)));
				V3 it = v3sub(inv, v3mul(n, v3dot(inv, n)));
				v = v3add(v, v3mul(v3sub(it, vt), WALL_DRAG));                  /* drag along it */
			}
		}
	} else {
		V3 best = v3(0, 0, 0);
		bool released = false;
		for (int h = 0; h < 2; h++) {
			Hand *hd = &g_hand[h];
			if (hd->wasEngaged && !hd->engaged) {        /* let go: keep the speed it gave us */
				if (!released || v3len(hd->launch) > v3len(best)) best = hd->launch;
				released = true;
			}
		}
		if (released) {
			if (v3len(best) > v3len(v)) v = best;
		} else if (g_hand[0].contact || g_hand[1].contact) {   /* planted hand dragging: friction */
			float f = clampf(1.0f - PLANTED_FRICTION * dt, 0.0f, 1.0f);
			v.x *= f; v.z *= f;
		}
	}
	for (int h = 0; h < 2; h++)
		if (!g_hand[h].engaged) g_hand[h].launch = v3(0, 0, 0);
	g_vel = v3clamp(v, MAX_BODY_SPEED);

	if (thrown) g_ball.v = v3add(g_hand[thrownHand].vrel, g_vel);

	/* 7) Integrate the body, keep it within arm's length of anchored hands,
	 *    then keep it out of solid objects */
	g_pos = v3add(g_pos, v3mul(g_vel, dt));
	for (int h = 0; h < 2; h++) {
		Hand *hd = &g_hand[h];
		if (!hd->grabbed) continue;
		V3 d = v3sub(hd->anchor, shoulder_pos(h));
		float dist = v3len(d), maxD = reach * 1.03f;
		if (dist > maxD) g_pos = v3add(g_pos, v3mul(d, 1.0f - maxD / dist));
	}
	body_collide();

	/* 8) Ball: follow hand / hand taps / free physics / goal */
	if (g_ball.held >= 0) {
		Hand *hd = &g_hand[g_ball.held];
		g_ball.p = v3add(g_ball.p, v3mul(v3sub(hd->H, g_ball.p), 0.45f));
		g_ball.v = v3add(hd->vrel, g_vel);
		g_ball.w = v3mul(g_ball.w, 0.9f);
	} else {
		for (int h = 0; h < 2; h++) {                    /* slap the ball with a hand */
			Hand *hd = &g_hand[h];
			V3 d = v3sub(g_ball.p, hd->H);
			float dist = v3len(d), minD = HAND_R + BALL_R;
			if (dist < minD && dist > 1e-4f) {
				V3 n = v3mul(d, 1.0f / dist);
				V3 vh = v3add(hd->vrel, g_vel);
				float rel = v3dot(v3sub(g_ball.v, vh), n);
				g_ball.p = v3add(hd->H, v3mul(n, minD));
				if (rel < 0.0f) g_ball.v = v3sub(g_ball.v, v3mul(n, 1.6f * rel));
			}
		}
		ball_step();
	}
	ball_integrate_orientation();

	if (g_goalCooldown > 0.0f) g_goalCooldown -= dt;
	if (g_goalCooldown <= 0.0f && g_ballPrev.y > GOAL_Y && g_ball.p.y <= GOAL_Y &&
	    fabsf(g_ball.p.x - BASKET_X) < GOAL_HALF && fabsf(g_ball.p.z - BASKET_Z) < GOAL_HALF)
		score_goal();
	g_ballPrev = g_ball.p;

	/* 9) effects + safety respawns */
	g_slap = fmaxf(0.0f, g_slap - 3.0f * dt);
	g_goalFlash = fmaxf(0.0f, g_goalFlash - 0.55f * dt);
	if (g_msgTimer > 0) g_msgTimer--;
	if (g_pos.y < -12.0f || fabsf(g_pos.x) > 60.0f || fabsf(g_pos.z) > 80.0f) reset_player();
	if (g_ball.p.y < -12.0f) ball_reset();
}

/* ---------------------------------------------------------------------------
 *  Gyroscope handling + calibration wizard
 * ------------------------------------------------------------------------- */
static int   g_yawAxis = 2, g_pitchAxis = 1;     /* 0=x 1=y 2=z of angularRate */
static float g_yawSign = 1.0f, g_pitchSign = 1.0f;
static int   g_calStage = 0;                     /* 0 idle, 1 yaw, 2 pitch */
static float g_calTimer = 0.0f;
static float g_calSum[3];
static char  g_calMsg[48] = "";
static float g_gyroBias[3];
static bool  g_gyroInit = false;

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

static void start_calibration(void)
{
	g_calStage = 1;
	g_calTimer = 2.0f;
	memset(g_calSum, 0, sizeof(g_calSum));
}

/* raw = gyro axes (x,y,z) in raw units.  Outputs this frame's look change in radians. */
static void process_gyro(const float raw[3], float *dyaw, float *dpitch)
{
	float c[3], dps[3];
	if (!g_gyroInit) {
		for (int i = 0; i < 3; i++) g_gyroBias[i] = raw[i];
		g_gyroInit = true;
	}
	for (int i = 0; i < 3; i++) {
		float d = raw[i] - g_gyroBias[i];
		if (fabsf(d) < 25.0f) g_gyroBias[i] += d * 0.003f;   /* follow slow sensor drift */
		c[i] = raw[i] - g_gyroBias[i];
		dps[i] = c[i] / GYRO_RAW_PER_DPS;
		if (fabsf(dps[i]) < GYRO_DEADZONE_DPS) dps[i] = 0.0f;
	}
	*dyaw = 0.0f;
	*dpitch = 0.0f;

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
				snprintf(g_calMsg, sizeof(g_calMsg), "CAL FAILED - move more, retry");
			} else if (g_calStage == 1) {
				g_yawAxis = ax; g_yawSign = signf(val);
				g_calStage = 2; g_calTimer = 2.0f;
				memset(g_calSum, 0, sizeof(g_calSum));
			} else {
				g_pitchAxis = ax; g_pitchSign = signf(val);
				g_calStage = 0;
				snprintf(g_calMsg, sizeof(g_calMsg), "CAL OK  yaw=%c pitch=%c", 'x' + g_yawAxis, 'x' + g_pitchAxis);
			}
		}
		return;
	}
	float sens = st_gyro();
	*dyaw   = g_yawSign   * dps[g_yawAxis]   * sens * DT * DEG2RAD;
	*dpitch = g_pitchSign * dps[g_pitchAxis] * sens * DT * DEG2RAD;
}

/* ---------------------------------------------------------------------------
 *  Bottom-screen GUI: a 39 x 30 text grid drawn with the console.
 *  Top part = telemetry, bottom part = settings (3-row tall buttons / boxes).
 * ------------------------------------------------------------------------- */
#define GRID_W 39
#define GRID_H 30
static char g_grid[GRID_H][GRID_W + 1];
static char g_rowSgr[GRID_H];

enum { ID_ARMSPEED, ID_REACH, ID_CSBOOST, ID_DEADZONE, ID_GYRO,
       ID_SCHEME, ID_AUTORESET, ID_SWAP, ID_DPAD, ID_FOV, ID_FUR, ID_BALL, ID_CALIB };
enum { UK_NONE, UK_SLIDER, UK_TOGGLE, UK_BUTTON };
typedef struct { int kind; const char *label; int id; } UiItem;

static const UiItem k_pages[3][5] = {
	{ { UK_SLIDER, "Arm Speed", ID_ARMSPEED }, { UK_SLIDER, "Arm Reach", ID_REACH },
	  { UK_SLIDER, "C-Stick Boost", ID_CSBOOST }, { UK_SLIDER, "Stick Deadzone", ID_DEADZONE },
	  { UK_SLIDER, "Gyro Look", ID_GYRO } },
	{ { UK_TOGGLE, "Ctrl Scheme", ID_SCHEME }, { UK_TOGGLE, "Arm Mode", ID_AUTORESET },
	  { UK_TOGGLE, "Stick Swap", ID_SWAP }, { UK_TOGGLE, "D-Pad Turn", ID_DPAD }, { UK_NONE, "", 0 } },
	{ { UK_TOGGLE, "Camera FOV", ID_FOV }, { UK_TOGGLE, "Hand Fur", ID_FUR },
	  { UK_TOGGLE, "Ball Skin", ID_BALL }, { UK_BUTTON, "Gyro Calib", ID_CALIB }, { UK_NONE, "", 0 } }
};
static const int   k_pageCount[3] = { 5, 4, 4 };
static const char *k_pageNames[3] = { "SLIDERS", "CONTROLS", "VISUALS" };
static const char *k_schemeNames[NUM_SCHEMES] = { "DUAL-STICK", "PAD+TOUCH", "ALT-TOUCH" };

static int  g_page = 0;
static bool g_menuOpen = false;     /* only used in the touch schemes */
static int  g_touchOwner = 0;       /* 0 none, 1 arms, 2 menu         */
static int  g_touchX = 0, g_touchY = 0;   /* last touch position (pixels)   */

static bool ui_visible(void) { return g_set.scheme == SCHEME_DUAL || g_menuOpen; }

static int setting_max_for(int id) { return k_setMax[id]; }
static int *setting_for(int id)      { return setting_slot(id); }

static void ui_adjust(int id, int dir)
{
	if (id == ID_CALIB) { start_calibration(); return; }
	int *p = setting_for(id);
	int mx = setting_max_for(id), old = *p;
	if (id <= ID_GYRO) *p = clampi(*p + dir, 0, mx);                  /* sliders clamp */
	else               *p = (*p + dir + (mx + 1)) % (mx + 1);         /* toggles cycle */
	if (*p != old) mark_dirty();
	if (id == ID_SCHEME) g_menuOpen = true;                           /* keep the menu up */
}

static void cycle_scheme(void)      /* hold-X shortcut */
{
	g_set.scheme = (g_set.scheme + 1) % NUM_SCHEMES;
	mark_dirty();
}

static void ui_value(int id, char *out, size_t n)
{
	switch (id) {
	case ID_ARMSPEED: snprintf(out, n, "%.2fx", st_armSpeed()); break;
	case ID_REACH:    snprintf(out, n, "%.1fx", st_reach()); break;
	case ID_CSBOOST:  snprintf(out, n, "%.2fx", st_csBoost()); break;
	case ID_DEADZONE: snprintf(out, n, "%.2f", st_deadzone()); break;
	case ID_GYRO:     if (g_set.gyro == 0) snprintf(out, n, "OFF (0.0x)"); else snprintf(out, n, "%.2fx", st_gyro()); break;
	case ID_SCHEME:   snprintf(out, n, "%s", k_schemeNames[g_set.scheme]); break;
	case ID_AUTORESET: snprintf(out, n, "%s", g_set.autoReset ? "AUTO-RESET" : "MANUAL"); break;
	case ID_SWAP:     snprintf(out, n, "%s", g_set.stickSwap ? "SWAPPED L=C-Stk R=Pad" : "NORMAL L=Pad R=C-Stk"); break;
	case ID_DPAD:     snprintf(out, n, "%s", g_set.dpadMode == DPAD_SMOOTH ? "SMOOTH" : (g_set.dpadMode == DPAD_SNAP45 ? "SNAP 45deg" : "SNAP 90deg")); break;
	case ID_FOV:      snprintf(out, n, "%s", g_set.fovMode == FOV_NORMAL ? "75deg NORMAL" : (g_set.fovMode == FOV_WIDE ? "95deg WIDE" : "DYNAMIC")); break;
	case ID_FUR:      snprintf(out, n, "%s", k_furNames[g_set.furSkin]); break;
	case ID_BALL:     snprintf(out, n, "%s", k_ballNames[g_set.ballSkin]); break;
	default:          snprintf(out, n, "TAP TO START"); break;
	}
}

/* Tap at console cell (col,row) while the menu is visible */
static void ui_tap(int col, int row)
{
	if (row >= 9 && row <= 11) {                                       /* page strip */
		if (col <= 6)       g_page = (g_page + 2) % 3;
		else if (col >= 32) g_page = (g_page + 1) % 3;
		return;
	}
	if (row < 12) return;
	int idx = (row - 12) / 3;
	if (idx >= k_pageCount[g_page]) return;
	const UiItem *it = &k_pages[g_page][idx];
	if (it->kind == UK_SLIDER) {
		if (col >= 26 && col < 32)  ui_adjust(it->id, -1);
		else if (col >= 32)         ui_adjust(it->id, +1);
	} else if (it->kind == UK_TOGGLE || it->kind == UK_BUTTON) {
		ui_adjust(it->id, +1);
	}
}

static bool in_menu_button(int col, int row)       /* [SETTINGS] / [CLOSE] in the top-right */
{
	return g_set.scheme != SCHEME_DUAL && row <= 3 && col >= 25;
}

static void g_clear(void)
{
	for (int r = 0; r < GRID_H; r++) {
		memset(g_grid[r], ' ', GRID_W);
		g_grid[r][GRID_W] = 0;
		g_rowSgr[r] = 0;
	}
}

static void g_put(int r, int c, const char *s)
{
	if (r < 0 || r >= GRID_H) return;
	for (; *s && c < GRID_W; s++, c++)
		if (c >= 0) g_grid[r][c] = *s;
}

static void g_putf(int r, int c, const char *fmt, ...)
{
	char buf[64];
	va_list ap;
	va_start(ap, fmt);
	vsnprintf(buf, sizeof(buf), fmt, ap);
	va_end(ap);
	g_put(r, c, buf);
}

static void g_box(int r0, int c0, int r1, int c1)
{
	for (int c = c0 + 1; c < c1; c++) { g_grid[r0][c] = '-'; g_grid[r1][c] = '-'; }
	for (int r = r0 + 1; r < r1; r++) { g_grid[r][c0] = '|'; g_grid[r][c1] = '|'; }
	g_grid[r0][c0] = g_grid[r0][c1] = g_grid[r1][c0] = g_grid[r1][c1] = '+';
}

static const char *hand_state(int h)
{
	if (g_hand[h].grabbed) return "WALL_GRAB";
	if (g_ball.held == h) return "GRABBING";
	if (g_hand[h].contact) return "SURFACE";
	return "FREE";
}

static void draw_telemetry(void)
{
	g_box(0, 0, 8, 38);
	g_putf(1, 2, "SCHEME %s", k_schemeNames[g_set.scheme]);
	g_putf(2, 2, "GYRO P%+6.1f Y%+6.1f", g_pitch / DEG2RAD, g_yaw / DEG2RAD);
	g_putf(3, 2, "VEL %+5.1f %+5.1f %+5.1f", g_vel.x, g_vel.y, g_vel.z);
	g_putf(4, 2, "SPD %4.1f m/s  HGT %4.1f", v3len(g_vel), g_pos.y);
	g_putf(5, 2, "L:%-9s R:%-9s", hand_state(0), hand_state(1));
	g_putf(6, 2, "GOALS: %u", (unsigned)g_goals);
	g_putf(4, 28, "ARM %s", g_set.autoReset ? "AUTO" : "MAN");
	if (g_goalFlash > 0.35f) {
		g_put(7, 2, "*** GOAL! ***   *** GOAL! ***");
		g_rowSgr[7] = '3';
	} else if (g_msgTimer > 0) {
		g_put(7, 2, g_msg);
	} else if (g_calMsg[0]) {
		g_put(7, 2, g_calMsg);
	} else {
		g_put(7, 2, g_saveStatus);
	}
	if (g_set.scheme != SCHEME_DUAL) {              /* big top-right toggle for touch schemes */
		g_put(1, 26, "############");
		g_put(2, 26, g_menuOpen ? "# [CLOSE]  #" : "#[SETTINGS]#");
		g_put(3, 26, "############");
	}
}

static void draw_menu(void)
{
	g_box(9, 0, 11, 4);   g_put(10, 2, "<");
	g_box(9, 34, 11, 38); g_put(10, 36, ">");
	g_putf(10, 8, "PAGE %d/3  %s", g_page + 1, k_pageNames[g_page]);
	for (int i = 0; i < k_pageCount[g_page]; i++) {
		const UiItem *it = &k_pages[g_page][i];
		int r0 = 12 + 3 * i, rc = r0 + 1;
		char val[32];
		g_box(r0, 0, r0 + 2, 38);
		g_put(rc, 2, it->label);
		ui_value(it->id, val, sizeof(val));
		if (it->kind == UK_SLIDER) {
			g_put(rc, 17, val);
			g_put(rc, 27, "[ - ]");
			g_put(rc, 33, "[ + ]");
		} else if (it->kind == UK_TOGGLE) {
			g_put(rc, 16, val);
			g_put(rc, 37, ">");
		} else {
			g_put(rc, 16, "[ TAP TO START ]");
		}
	}
}

static void draw_touchzone(void)
{
	g_box(9, 0, 29, 38);
	if (g_set.scheme == SCHEME_ALTTOUCH) {
		for (int r = 10; r < 29; r++) g_grid[r][19] = '|';
		g_put(11, 5, "LEFT HAND");  g_put(11, 24, "RIGHT HAND");
		g_put(13, 3, "slap / swipe here");  g_put(13, 22, "slap / swipe here");
	} else {
		g_putf(11, 2, "Touch screen = %s hand", g_set.stickSwap ? "LEFT" : "RIGHT");
		g_putf(13, 2, "Circle Pad   = %s hand", g_set.stickSwap ? "RIGHT" : "LEFT");
	}
	g_put(24, 2, "L/ZL, R/ZR : hand up / down");
	g_put(25, 2, "A: grab ball/surface  B: respawn");
	g_put(26, 2, "D-Down tap: ball to hand");
	g_put(27, 2, "X(hold): scheme   Y: arm mode");
	g_put(28, 2, "tap [SETTINGS] for options");
	if (g_touchOwner == 1) {                                 /* live finger marker */
		int c = clampi(g_touchX / 8, 1, 37), r = clampi(g_touchY / 8, 10, 28);
		g_grid[r][c] = 'O';
	}
}

static void ui_render(void)
{
	g_clear();
	draw_telemetry();
	if (ui_visible()) draw_menu(); else draw_touchzone();
	for (int r = 0; r < GRID_H; r++) {
		if (g_rowSgr[r]) printf("\x1b[%d;1H\x1b[3%cm%s\x1b[0m", r + 1, g_rowSgr[r], g_grid[r]);
		else             printf("\x1b[%d;1H%s", r + 1, g_grid[r]);
	}
	gfxFlushBuffers();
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
	irrstCstickRead(cs);
#else
	if (hidCstickRead) hidCstickRead(cs);
#endif
}

/* Turns hardware state into a GameInput + this frame's D-Pad yaw change */
static void read_input(GameInput *in, float *dpadYaw, u32 down, u32 held)
{
	memset(in, 0, sizeof(*in));
	*dpadYaw = 0.0f;

	/* hold X (0.5 s): next control scheme */
	if (held & KEY_X) {
		g_xHold += DT;
		if (g_xHold >= 0.5f && !g_xFired) { cycle_scheme(); g_xFired = true; }
	} else { g_xHold = 0.0f; g_xFired = false; }

	/* SELECT: tap = recenter, hold 1.5 s = calibrate gyro */
	if (down & KEY_SELECT) { g_yaw = 0.0f; g_pitch = 0.0f; }
	if (held & KEY_SELECT) {
		g_selHold += DT;
		if (g_selHold >= 1.5f && !g_selFired && g_calStage == 0) { start_calibration(); g_selFired = true; }
	} else { g_selHold = 0.0f; g_selFired = false; }

	if (down & KEY_B) reset_player();
	if (down & KEY_Y) {                         /* MANUAL <-> AUTO-RESET arms */
		g_set.autoReset ^= 1;
		mark_dirty();
		set_msg(g_set.autoReset ? "ARM MODE: AUTO-RESET" : "ARM MODE: MANUAL", 90);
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

	/* triggers + grips */
	in->ydir[0] = ((held & KEY_L) ? 1 : 0) + ((held & KEY_ZL) ? -1 : 0);
	in->ydir[1] = ((held & KEY_R) ? 1 : 0) + ((held & KEY_ZR) ? -1 : 0);
	in->gripA     = (held & KEY_A) != 0;
	in->gripD     = (held & KEY_DDOWN) != 0;
	in->summon    = (down & KEY_DDOWN) != 0;
	in->gripPress = (down & (KEY_A | KEY_DDOWN)) != 0;

	/* sticks + touch */
	circlePosition cp, cs;
	hidCircleRead(&cp);
	read_cstick(&cs);
	bool touching = (held & KEY_TOUCH) != 0;
	touchPosition tp;
	tp.px = 0; tp.py = 0;
	if (touching) { hidTouchRead(&tp); g_touchX = tp.px; g_touchY = tp.py; }

	/* who owns a new touch: the menu button / menu, or the arms */
	if (down & KEY_TOUCH) {
		int col = tp.px / 8, row = tp.py / 8;
		if (in_menu_button(col, row))   { g_menuOpen = !g_menuOpen; g_touchOwner = 2; }
		else if (ui_visible())          { ui_tap(col, row);        g_touchOwner = 2; }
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

	switch (g_set.scheme) {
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

/* Blob shadow on the surface under p (works on the ramp too) */
static void draw_shadow(const M4 *vp, V3 p, float radius, float strength)
{
	float gy;
	V3 n;
	if (!ground_below(p, &gy, &n)) return;
	float h = fmaxf(0.0f, p.y - gy);
	float a = strength * clampf(1.0f - h / 6.0f, 0.0f, 1.0f);
	if (a < 0.03f) return;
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

/* colour overlay for hand state: 0 none, 1 contact, 2 ball grip, 3 wall grab */
static int hand_visual_state(int h)
{
	if (g_hand[h].grabbed) return 3;
	if (g_ball.held == h)  return 2;
	if (g_hand[h].contact) return 1;
	return 0;
}

static void render_scene(void)
{
	V3 eye = v3(g_pos.x, g_pos.y + EYE_UP, g_pos.z);
	M4 view = make_view(eye, g_yaw, g_pitch);
	M4 vp = m4_mul(&g_proj, &view);

	/* static world, grouped by texture */
	for (int t = 0; t < NUM_TEX; t++)
		draw_range(&vp, t, g_texStart[t], g_texCount[t], k_white);

	/* drop shadows (blended, no depth writes) */
	C3D_DepthTest(true, GPU_GREATER, GPU_WRITE_COLOR);
	draw_shadow(&vp, g_ball.p, BALL_R * 1.2f, 0.75f);
	for (int h = 0; h < 2; h++) draw_shadow(&vp, g_hand[h].H, 0.16f, 0.55f);
	C3D_DepthTest(true, GPU_GREATER, GPU_WRITE_ALL);

	/* ball (spinning cube) */
	{
		V3 ax, ay, az;
		ball_basis(&ax, &ay, &az);
		float s = BALL_CUBE_HALF * 2.0f;
		M4 m = m4_basis(v3mul(ax, s), v3mul(ay, s), v3mul(az, s), g_ball.p);
		draw_cube(&vp, &m, T_BALL0 + g_set.ballSkin, k_white);
	}

	/* arms + hands */
	static const float k_state[4][4] = {
		{ 0, 0, 0, 0 },
		{ 1.00f, 0.95f, 0.15f, 0.50f },     /* yellow : touching a surface  */
		{ 0.20f, 1.00f, 1.00f, 0.50f },     /* cyan   : gripping the ball   */
		{ 1.00f, 0.50f, 0.05f, 0.60f }      /* orange : grabbing a surface  */
	};
	for (int h = 0; h < 2; h++) {
		int st = hand_visual_state(h);
		V3 S = shoulder_pos(h), H = g_hand[h].H;
		V3 d = v3sub(H, S);
		float len = v3len(d);
		V3 armX = v3(0, 0, 0), armY = v3(0, 0, 0), armZ = v3(0, 0, 0), mid = v3(0, 0, 0);
		bool drawArm = len > 0.03f;
		if (drawArm) {
			armZ = v3mul(d, 1.0f / len);
			armX = v3cross(v3(0, 1, 0), armZ);
			if (v3len(armX) < 0.05f) armX = v3cross(v3(1, 0, 0), armZ);
			armX = v3norm(armX);
			armY = v3cross(armZ, armX);
			mid = v3mul(v3add(S, H), 0.5f);
			M4 m = m4_basis(v3mul(armX, 0.075f), v3mul(armY, 0.075f), v3mul(armZ, len), mid);
			draw_cube(&vp, &m, T_FUR0 + g_set.furSkin, k_white);
		}
		float c = cosf(g_yaw), s = sinf(g_yaw);
		float fist = (st == 3) ? 0.78f : 1.0f;            /* closed fist when hanging on */
		M4 hm = m4_basis(v3(0.17f * c * fist, 0, -0.17f * s * fist), v3(0, 0.13f * fist, 0),
		                 v3(0.22f * s * fist, 0, 0.22f * c * fist), H);
		draw_cube(&vp, &hm, T_FUR0 + g_set.furSkin, k_white);
	}

	/* state colour shells (blended over the fur) */
	C3D_DepthTest(true, GPU_GREATER, GPU_WRITE_COLOR);
	for (int h = 0; h < 2; h++) {
		int st = hand_visual_state(h);
		if (st == 0) continue;
		V3 H = g_hand[h].H;
		float c = cosf(g_yaw), s = sinf(g_yaw);
		float fist = (st == 3) ? 0.78f : 1.0f, grow = 1.06f;
		M4 hm = m4_basis(v3(0.17f * c * fist * grow, 0, -0.17f * s * fist * grow), v3(0, 0.13f * fist * grow, 0),
		                 v3(0.22f * s * fist * grow, 0, 0.22f * c * fist * grow), H);
		draw_cube(&vp, &hm, T_WHITE, k_state[st]);
		V3 S = shoulder_pos(h);
		V3 d = v3sub(H, S);
		float len = v3len(d);
		if (len > 0.03f) {
			V3 z = v3mul(d, 1.0f / len);
			V3 x = v3cross(v3(0, 1, 0), z);
			if (v3len(x) < 0.05f) x = v3cross(v3(1, 0, 0), z);
			x = v3norm(x);
			V3 y = v3cross(z, x);
			float tint[4] = { k_state[st][0], k_state[st][1], k_state[st][2], k_state[st][3] * 0.45f };
			M4 m = m4_basis(v3mul(x, 0.082f), v3mul(y, 0.082f), v3mul(z, len), v3mul(v3add(S, H), 0.5f));
			draw_cube(&vp, &m, T_WHITE, tint);
		}
	}

	/* screen-edge vignettes (no depth test) */
	C3D_DepthTest(false, GPU_ALWAYS, GPU_WRITE_COLOR);
	draw_vignette(g_slap * 0.85f, 1.0f, 0.93f, 0.85f, g_fovCur);        /* slap: bright white-warm */
	draw_vignette(g_goalFlash * 0.90f, 1.0f, 0.80f, 0.10f, g_fovCur);   /* goal: gold              */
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

static void update_fov(void)
{
	float target = 75.0f;
	if (g_set.fovMode == FOV_WIDE) target = 95.0f;
	else if (g_set.fovMode == FOV_DYNAMIC) target = 75.0f + 25.0f * clampf((v3len(g_vel) - 4.0f) / 10.0f, 0.0f, 1.0f);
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
	consoleInit(GFX_BOTTOM, NULL);
	C3D_Init(C3D_DEFAULT_CMDBUF_SIZE);
#ifdef HAVE_IRRST
	irrstInit();
#endif
	HIDUSER_EnableGyroscope();

	C3D_RenderTarget *topL = C3D_RenderTargetCreate(240, 400, GPU_RB_RGBA8, GPU_RB_DEPTH24_STENCIL8);
	C3D_RenderTarget *topR = C3D_RenderTargetCreate(240, 400, GPU_RB_RGBA8, GPU_RB_DEPTH24_STENCIL8);
	C3D_RenderTargetSetOutput(topL, GFX_TOP, GFX_LEFT,  DISPLAY_TRANSFER_FLAGS);
	C3D_RenderTargetSetOutput(topR, GFX_TOP, GFX_RIGHT, DISPLAY_TRANSFER_FLAGS);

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
		reset_player();
	} else {
		printf("Init failed (texture/vertex memory).\nPress START to exit.\n");
	}

	u32 frame = 0;
	while (aptMainLoop()) {
		hidScanInput();
		u32 down = hidKeysDown();
		u32 held = hidKeysHeld();
#ifdef HAVE_IRRST
		irrstScanInput();
		held |= irrstKeysHeld();
#endif
		if (down & KEY_START) break;
		if (!ok) { gspWaitForVBlank(); continue; }

		GameInput in;
		float dpadYaw;
		read_input(&in, &dpadYaw, down, held);

		/* look: gyro + D-Pad */
		angularRate gr;
		hidGyroRead(&gr);
		float raw[3] = { (float)gr.x, (float)gr.y, (float)gr.z };
		float dyaw, dpitch;
		process_gyro(raw, &dyaw, &dpitch);

		update_game(&in, dyaw + dpadYaw, dpitch);

		/* settings auto-save (debounced so rapid taps make one write) */
		if (g_saveDirty && --g_saveDelay <= 0) save_game();

		update_fov();
		float iod = osGet3DSliderState() * STEREO_IOD_MAX;

		C3D_FrameBegin(C3D_FRAME_SYNCDRAW);        /* locks to the 60 Hz refresh */
		render_eye(topL, -iod);
		if (iod > 0.0f) render_eye(topR, iod);
		C3D_FrameEnd(0);

		if ((frame++ & 1u) == 0u) ui_render();
	}

	if (g_saveDirty) save_game();
	HIDUSER_DisableGyroscope();
#ifdef HAVE_IRRST
	irrstExit();
#endif
	for (int i = 0; i < NUM_TEX; i++) C3D_TexDelete(&g_tex[i]);
	if (g_vbo) linearFree(g_vbo);
	shaderProgramFree(&program);
	DVLB_Free(vsh_dvlb);
	C3D_Fini();
	gfxExit();
	return 0;
}
