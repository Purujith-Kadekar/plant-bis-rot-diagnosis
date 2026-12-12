// =====================================================================
//  Plant_BIS_F446RE.ino   (v3.3: default calibration from the 4.7k run + Health Index)
//  4-electrode bio-impedance spectroscopy, NUCLEO-F446RE (STM32duino)
//
//  v3.2 changes:
//    - Default calibration (ratio 1+0j) is used when no valid calibration is in flash,
//      so S and B1 scan immediately. C and X keep working.
//    - Health Index 0..100 from Zr = |Z(1k)|/|Z(100k)| and |most negative phase|,
//      shown on serial and on the result screen.
//    - A failed calibration falls back to the default values (no partial data in use).
//  Driver, UI layout, banana classifier, capture code and serial commands are unchanged from v3.1.
//
//  Buttons (the only user button readable by firmware is B1, the blue one;
//           the black NUCLEO button is RESET):
//    Menu:    short press = next plant, hold 2 s = select, otherwise auto-select after 5 s
//    Plant:   short press = scan, hold 2 s = calibrate
//    Power-up with B1 held = calibrate (as before)
//  Serial (115200): S scan, C calibrate, P plant menu, W TFT wiring, D diagnostics,
//                   T self-test, M live monitor, O old-style test, R register dump,
//                   K DC bias test, X erase stored cal, H help
// =====================================================================
#include <SPI.h>
#include <string.h>
#include <stdio.h>
#include <stdlib.h>
#include <math.h>

// ---------- Pins (your existing ST7735 wiring) ----------
#define TFT_CS   D10          // CS
#define TFT_DC   D9           // A0 / DC
#define TFT_RST  D8           // RESET
#define BTN_PIN  PC13         // B1, blue user button
// SPI: SCK = D13 (PA5), MOSI = D11 (PA7). VCC = 3V3, GND = GND.

#define TFT_SPI_HZ 8000000UL  // lower to 2000000UL if you use long jumper wires

// ---------- Display geometry and colours (RGB565) ----------
#define TW        160
#define TH        128
#define C_BLACK   0x0000
#define C_WHITE   0xFFFF
#define C_BG      0x0841      // near-black navy background
#define C_PANEL   0x1082      // raised panel
#define C_LINE    0x39E7      // hairlines and inactive frames
#define C_DIM     0x8C71      // secondary text
#define C_CYAN    0x07FF
#define C_YEL     0xFFE0
#define C_ORANGE  0xFD20
#define C_GREEN   0x07E0
#define C_LIME    0x9FE0
#define C_RED     0xF800
#define C_MAG     0xF81F
#define C_GREY    0x8410
#define C_BORDER  0x39E7
#define C_BLUE    0x001F

// Graph geometry (inside the 160 x 128 frame)
#define GX0   26
#define GW    126
#define GY0   36
#define GH    48
#define GY1   (GY0 + GH)

static uint16_t fb[ TW * TH ];

// ---------- Sweep table ----------
#define NUM_FREQS 15
const float FREQS[ NUM_FREQS ] = {
  1000, 1250, 2000, 2500, 4000, 5000, 6250, 10000,
  12500, 20000, 25000, 31250, 50000, 62500, 100000
};
// DAC samples per period at 1 MS/s; ADC runs at 500 kS/s so M = N/2 ADC samples per period
const uint16_t DAC_N[ NUM_FREQS ] = {
  1000, 800, 500, 400, 250, 200, 160, 100,
  80, 50, 40, 32, 20, 16, 10
};

// ---------- Measurement settings ----------
#define CAPTURE_SAMPLES   50000UL   // 100 ms at 500 kS/s; divisible by every M in the table
#define DAC_CENTER        1870
#define DAC_FULLSCALE     1240.0f   // DAC counts at drive amplitude 1.0
#define DRIVE_AMP_START   0.85f     // auto-reduced if the ADC clips
#define SETTLE_MS         40
#define SETTLE_FIRST_MS   150
#define CAL_REPEATS       3
#define SCAN_REPEATS      2
#define MAX_REPEATS       4
#define CLIP_LO           40
#define CLIP_HI           4055
#define MIN_I_AMP_COUNTS  15.0      // below this the current path is open / no contact
#define NOISY_PCT         5.0       // repeat-to-repeat spread limits
#define NOISY_DEG         3.0
#define Z_SHORT_OHM       100.0f    // below this |Z| = short
#define Z_OPEN_OHM        200000.0f // above this |Z| = open
const float R_CAL_OHMS = 4700.0f;

// ---------- Banana peel references (|Z| at 1 kHz, ohm) ----------
#define BANANA_FRESH_Z1K    1200.0f   // > 1103 ohm needed for fresh/intact tissue (1103 was already ripened)
#define BANANA_MID_Z1K       900.0f   // transition / early breakdown above the 700s rotted band
#define BANANA_ROTTED_Z1K    750.0f   // <= 750 ohm = rotted (700s rotted, ~600 completely rotted)
#define MENU_AUTO_MS        5000UL

// ---------- Health Index tuning (placeholders: set them on known fresh / rotten samples) ----------
#define HI_ZR_LO    1.00f   // Zr at or below this scores 0
#define HI_ZR_FULL  1.50f   // Zr at or above this scores full
#define HI_PH_FULL  20.0f   // |peak phase| (deg) at or above this scores full

// ---------- Result flags ----------
#define F_CLIP    0x01
#define F_OVR     0x02
#define F_NOISY   0x04
#define F_OPEN    0x08
#define F_TIMING  0x10
#define F_TIMEOUT 0x20

// ---------- Types (must precede the first function) ----------
struct Block {
  double   vRe, vIm, iRe, iIm;       // peak-amplitude phasors, ADC counts
  double   vMean, iMean, vRms, iRms; // DC level and total AC rms
  uint32_t vMin, vMax, iMin, iMax;
  uint32_t cycles;                   // CPU cycles the capture took (DWT)
  uint32_t iCross;                   // rising crossings of PA1 through DAC_CENTER (frequency check)
  bool     ovr;
};

struct Meas {
  double  ratioRe, ratioIm;          // V/I in counts/counts (complex, averaged)
  double  spreadPct, spreadDeg;      // worst repeat vs. mean
  double  iAmp, vAmp;
  float   drive;
  uint8_t flags;
};

struct Btn {                         // non-blocking, debounced button
  uint32_t pin;
  bool     down;
  bool     longFired;
  uint32_t tChange;
  uint32_t tDown;
};

enum PeelState  { PEEL_INVALID = 0, PEEL_MORE_FRESH, PEEL_FRESH_EARLY, PEEL_SLIGHT_ROT, PEEL_ROTTED };
enum CalOutcome { CAL_OK = 0, CAL_NOISY, CAL_FAIL };
enum UiMode     { M_MENU = 0, M_HOME, M_RESULT };

// ---------- Calibration storage (flash sector 7 = last 128 KB of the 512 KB flash) ----------
#define CAL_FLASH_ADDR  0x08060000UL
#define CAL_MAGIC       0xB15CA11BUL
struct CalStore {
  uint32_t magic;
  uint32_t tableSig;                 // hash of frequency list + R_CAL: stale data is rejected
  uint32_t crc;                      // over re[] and im[]
  uint32_t pad;
  double   re[ NUM_FREQS ];
  double   im[ NUM_FREQS ];
};

// ---------- Default calibration: 4.7k standard (from the 13:50 calibration run) ----------
// Used when no valid calibration is in flash. Table order = FREQS[].
// MAG = |V/I| of the 4.7k fixture, PH = phase in degrees.
// 4 kHz and 20 kHz were noisy in that run (spread 96% and 70%), so they are interpolated
// from their neighbours (4 kHz: 2.5k and 5k; 20 kHz: 12.5k and 25k).
static const double DEFAULT_CAL_MAG[ NUM_FREQS ] = {
  0.09382, 0.09380, 0.09377, 0.09376, 0.09375,
  0.09375, 0.09378, 0.09381, 0.09385, 0.09400,
  0.09408, 0.09417, 0.09496, 0.09491, 0.09637
};
static const double DEFAULT_CAL_PH_DEG[ NUM_FREQS ] = {
  0.02, 0.09, 0.12, 0.14, 0.19,
  0.22, 0.25, 0.40, 0.55, 0.85,
  0.99, 1.27, 1.77, 2.41, 2.75
};

// ---------- State ----------
static double  calRe[ NUM_FREQS ], calIm[ NUM_FREQS ];
static bool    isCalibrated = false;
static bool    calFallback = false;  // true while the default calibration is in use
static float   magZ[ NUM_FREQS ];
static float   phaseDeg[ NUM_FREQS ];
static uint8_t flagsF[ NUM_FREQS ];
static bool    verboseMode = false;
static uint8_t adc2Channel = 1;      // 1 = PA1 (current); 4 = PA4 (DAC read-back, self-test only)

static int16_t  lutC[ 500 ], lutS[ 500 ];
static uint16_t dacBuf[ 1000 ];

// UI state
static UiMode   uiMode = M_MENU;
static uint8_t  uiSweepKind = 0;     // 0 none, 1 calibration sweep, 2 scan sweep
static int      menuSel = 0;
static uint32_t menuT0 = 0;
static uint32_t lastMenuDraw = 0;
#define PLANT_COUNT 1
static const char *const PLANT_NAME[ PLANT_COUNT ]  = { "BANANA" };
static const char *const PLANT_SUB[ PLANT_COUNT ]   = { "PEEL FRESHNESS" };
static const char *const PLANT_TITLE[ PLANT_COUNT ] = { "BANANA PEEL" };

// Last result (kept so the result screen can be redrawn after debug commands)
static float    lastZ1k = 0.0f;
static double   lastR10 = 0.0;
static PeelState lastPeel = PEEL_INVALID;
static uint8_t  lastFlag = 0;
static bool     haveResult = false;
static int      lastHi = 0;
static bool     lastHiValid = false;

static Btn b1 = { BTN_PIN, false, false, 0, 0 };

// ---------- Prototypes ----------
static void initAnalogPeripherals();
static void buildLut(uint16_t M);
static void buildDac(uint16_t N, float amp);
static void dacStartDrive(uint16_t N);
static void dacSoftStop(uint16_t N);
static bool captureBlock(uint16_t M, Block &b);
static bool measureFreq(int idx, int repeats, Meas &m);
static int  runSweep(bool calMode, int repeats);
static void doCalibration();
static void doScan();
static void doDiag();
static void doSelfTest();
static void doMonitor();
static void doOldStyle();
static void doRegDump();
static void doDcTest();
static void showResults();
static bool saveCalibration();
static bool loadCalibration();
static bool clearCalibration();
static void setFallbackCal();
static void printHelp();
static void drawScreen(uint16_t banner, const char *title, const char *l1, const char *l2, const char *l3, const char *l4);
static void uiSplash();
static void uiDrawMenu(uint32_t remainMs);
static void uiEnterMenu();
static void uiSelectPlant();
static void uiDrawHome();
static void uiDrawResult();
static void uiRestore();
static void uiSweepStep(int i);
static void uiDrawCal(int i);
static void uiDrawScanProgress(int i, float ymax);
static void uiCalResult(CalOutcome o, int n);
static void uiMessage(uint16_t col, const char *t, const char *l1, const char *l2);
static void uiNotCalibrated();
static void uiWiring();
static void waitRelease();

// ---------- ST7735 driver ----------
// NOTE: SPI.transfer(buf, n) in STM32duino is an IN-PLACE full-duplex transfer (received
// bytes are written back into buf). Never pass it a const / flash table. Data bytes of
// commands are therefore sent one by one.
static void tftCmd(uint8_t c, const uint8_t *d, uint8_t n) {
  digitalWrite(TFT_DC, LOW);
  digitalWrite(TFT_CS, LOW);
  SPI.transfer(c);
  if (n) {
    digitalWrite(TFT_DC, HIGH);
    for (uint8_t i = 0; i < n; i++) SPI.transfer(d[ i ]);
  }
  digitalWrite(TFT_CS, HIGH);
}

static void tftInit() {
  digitalWrite(TFT_RST, LOW);
  delay(20);
  digitalWrite(TFT_RST, HIGH);
  delay(120);
  tftCmd(0x01, NULL, 0);
  delay(150);
  tftCmd(0x11, NULL, 0);
  delay(255);
  static const uint8_t frm1[ 3 ] = { 0x01, 0x2C, 0x2D };
  static const uint8_t frm3[ 6 ] = { 0x01, 0x2C, 0x2D, 0x01, 0x2C, 0x2D };
  static const uint8_t inv1[ 1 ] = { 0x07 };
  static const uint8_t c0[ 3 ] = { 0xA2, 0x02, 0x84 };
  static const uint8_t c1[ 1 ] = { 0xC5 };
  static const uint8_t c2[ 2 ] = { 0x0A, 0x00 };
  static const uint8_t c3[ 2 ] = { 0x8A, 0x2A };
  static const uint8_t c4[ 2 ] = { 0x8A, 0xEE };
  static const uint8_t c5[ 1 ] = { 0x0E };
  static const uint8_t madctl[ 1 ] = { 0xA0 };
  static const uint8_t pix16[ 1 ] = { 0x05 };
  static const uint8_t e0[ 16 ] = { 0x02, 0x1C, 0x07, 0x12, 0x37, 0x32, 0x29, 0x2D, 0x29, 0x25, 0x2B, 0x39, 0x00, 0x01, 0x03, 0x10 };
  static const uint8_t e1[ 16 ] = { 0x03, 0x1D, 0x07, 0x06, 0x2E, 0x2C, 0x29, 0x2D, 0x2E, 0x2E, 0x37, 0x3F, 0x00, 0x00, 0x02, 0x10 };
  tftCmd(0xB1, frm1, 3);
  tftCmd(0xB2, frm1, 3);
  tftCmd(0xB3, frm3, 6);
  tftCmd(0xB4, inv1, 1);
  tftCmd(0xC0, c0, 3);
  tftCmd(0xC1, c1, 1);
  tftCmd(0xC2, c2, 2);
  tftCmd(0xC3, c3, 2);
  tftCmd(0xC4, c4, 2);
  tftCmd(0xC5, c5, 1);
  tftCmd(0x20, NULL, 0);                 // INVOFF (use 0x21 if colours look inverted)
  tftCmd(0x36, madctl, 1);               // MADCTL (try 0xA8 if red/blue are swapped)
  tftCmd(0x3A, pix16, 1);                // 16 bit / pixel
  tftCmd(0xE0, e0, 16);
  tftCmd(0xE1, e1, 16);
  tftCmd(0x13, NULL, 0);                 // normal display mode
  delay(10);
  tftCmd(0x29, NULL, 0);                 // display on
  delay(100);
}

static void tftPush() {
  uint8_t ca[ 4 ] = { 0, 0, 0, (uint8_t)(TW - 1) };
  uint8_t ra[ 4 ] = { 0, 0, 0, (uint8_t)(TH - 1) };
  tftCmd(0x2A, ca, 4);
  tftCmd(0x2B, ra, 4);
  digitalWrite(TFT_DC, LOW);
  digitalWrite(TFT_CS, LOW);
  SPI.transfer(0x2C);
  digitalWrite(TFT_DC, HIGH);
  static uint8_t row[ TW * 2 ];          // RAM buffer: safe for the in-place transfer
  for (int y = 0; y < TH; y++) {
    const uint16_t *src = &fb[ y * TW ];
    for (int x = 0; x < TW; x++) {
      row[ 2 * x ]     = (uint8_t)(src[ x ] >> 8);
      row[ 2 * x + 1 ] = (uint8_t)(src[ x ] & 0xFF);
    }
    SPI.transfer(row, TW * 2);
  }
  digitalWrite(TFT_CS, HIGH);
}

// ---------- Framebuffer drawing ----------
static inline void fbPix(int x, int y, uint16_t c) {
  if (x >= 0 && x < TW && y >= 0 && y < TH) fb[ y * TW + x ] = c;
}

static void fbRect(int x, int y, int w, int h, uint16_t c) {
  for (int j = y; j < y + h; j++)
    for (int i = x; i < x + w; i++) fbPix(i, j, c);
}

static void fbFrame(int x, int y, int w, int h, uint16_t c) {
  fbRect(x, y, w, 1, c);
  fbRect(x, y + h - 1, w, 1, c);
  fbRect(x, y, 1, h, c);
  fbRect(x + w - 1, y, 1, h, c);
}

static void fbLine(int x0, int y0, int x1, int y1, uint16_t c) {
  int dx = abs(x1 - x0), sx = (x0 < x1) ? 1 : -1;
  int dy = -abs(y1 - y0), sy = (y0 < y1) ? 1 : -1;
  int err = dx + dy;
  for (;;) {
    fbPix(x0, y0, c);
    if (x0 == x1 && y0 == y1) break;
    int e2 = 2 * err;
    if (e2 >= dy) { err += dy; x0 += sx; }
    if (e2 <= dx) { err += dx; y0 += sy; }
  }
}

static void fbLineT(int x0, int y0, int x1, int y1, uint16_t c) {   // 2 px thick
  fbLine(x0, y0, x1, y1, c);
  fbLine(x0, y0 + 1, x1, y1 + 1, c);
}

static void fbCircle(int cx, int cy, int r, uint16_t c) {           // filled
  for (int y = -r; y <= r; y++)
    for (int x = -r; x <= r; x++)
      if (x * x + y * y <= r * r) fbPix(cx + x, cy + y, c);
}

struct Glyph {
  char c;
  uint8_t col[ 5 ];
};

static const Glyph font[] = {
  { ' ', { 0, 0, 0, 0, 0 } }, { '.', { 0, 0x60, 0x60, 0, 0 } }, { ':', { 0, 0x36, 0x36, 0, 0 } }, { '-', { 8, 8, 8, 8, 8 } },
  { '/', { 0x20, 0x10, 8, 4, 2 } }, { '|', { 0, 0, 0x7F, 0, 0 } }, { '0', { 0x3E, 0x51, 0x49, 0x45, 0x3E } },
  { '1', { 0, 0x42, 0x7F, 0x40, 0 } }, { '2', { 0x42, 0x61, 0x51, 0x49, 0x46 } }, { '3', { 0x21, 0x41, 0x45, 0x4B, 0x31 } },
  { '4', { 0x18, 0x14, 0x12, 0x7F, 0x10 } }, { '5', { 0x27, 0x45, 0x45, 0x45, 0x39 } }, { '6', { 0x3C, 0x4A, 0x49, 0x49, 0x30 } },
  { '7', { 1, 0x71, 9, 5, 3 } }, { '8', { 0x36, 0x49, 0x49, 0x49, 0x36 } }, { '9', { 6, 0x49, 0x49, 0x29, 0x1E } },
  { 'A', { 0x7E, 0x11, 0x11, 0x11, 0x7E } }, { 'B', { 0x7F, 0x49, 0x49, 0x49, 0x36 } }, { 'C', { 0x3E, 0x41, 0x41, 0x41, 0x22 } },
  { 'D', { 0x7F, 0x41, 0x41, 0x22, 0x1C } }, { 'E', { 0x7F, 0x49, 0x49, 0x49, 0x41 } }, { 'F', { 0x7F, 0x09, 0x09, 0x09, 0x01 } },
  { 'G', { 0x3E, 0x41, 0x49, 0x49, 0x7A } }, { 'H', { 0x7F, 8, 8, 8, 0x7F } }, { 'I', { 0, 0x41, 0x7F, 0x41, 0 } },
  { 'J', { 0x20, 0x40, 0x41, 0x3F, 0x01 } }, { 'K', { 0x7F, 8, 0x14, 0x22, 0x41 } }, { 'L', { 0x7F, 0x40, 0x40, 0x40, 0x40 } },
  { 'M', { 0x7F, 2, 0x0C, 2, 0x7F } }, { 'N', { 0x7F, 4, 8, 0x10, 0x7F } }, { 'O', { 0x3E, 0x41, 0x41, 0x41, 0x3E } },
  { 'P', { 0x7F, 9, 9, 9, 6 } }, { 'Q', { 0x3E, 0x41, 0x51, 0x21, 0x5E } }, { 'R', { 0x7F, 9, 0x19, 0x29, 0x46 } },
  { 'S', { 0x46, 0x49, 0x49, 0x49, 0x31 } }, { 'T', { 1, 1, 0x7F, 1, 1 } }, { 'U', { 0x3F, 0x40, 0x40, 0x40, 0x3F } },
  { 'V', { 0x1F, 0x20, 0x40, 0x20, 0x1F } }, { 'W', { 0x3F, 0x40, 0x38, 0x40, 0x3F } }, { 'X', { 0x63, 0x14, 0x08, 0x14, 0x63 } },
  { 'Y', { 0x07, 0x08, 0x70, 0x08, 0x07 } }, { 'Z', { 0x61, 0x51, 0x49, 0x45, 0x43 } },
  { '+', { 0x08, 0x08, 0x3E, 0x08, 0x08 } }, { '=', { 0x14, 0x14, 0x14, 0x14, 0x14 } }, { '%', { 0x23, 0x13, 0x08, 0x64, 0x62 } },
  { '(', { 0x00, 0x1C, 0x22, 0x41, 0x00 } }, { ')', { 0x00, 0x41, 0x22, 0x1C, 0x00 } }, { ',', { 0x00, 0x50, 0x30, 0x00, 0x00 } },
  { '?', { 0x02, 0x01, 0x51, 0x09, 0x06 } }
};
static const int FONT_N = sizeof(font) / sizeof(font[ 0 ]);

static const uint8_t *glyphFor(char c) {
  if (c >= 'a' && c <= 'z') c = c - 'a' + 'A';
  for (int i = 0; i < FONT_N; i++)
    if (font[ i ].c == c) return font[ i ].col;
  return NULL;
}

static int fbTextW(const char *s, int sc) {
  int n = (int)strlen(s);
  return n ? n * 6 * sc - sc : 0;
}

static void fbTextS(int x, int y, const char *s, uint16_t c, int sc) {
  for (; *s; s++, x += 6 * sc) {
    const uint8_t *g = glyphFor(*s);
    if (!g) continue;
    for (int col = 0; col < 5; col++)
      for (int row = 0; row < 7; row++)
        if (g[ col ] & (1 << row)) fbRect(x + col * sc, y + row * sc, sc, sc, c);
  }
}

static void fbText(int x, int y, const char *s, uint16_t c) { fbTextS(x, y, s, c, 1); }

static void fbTextC(int y, const char *s, uint16_t c, int sc) {
  fbTextS((TW - fbTextW(s, sc)) / 2, y, s, c, sc);
}

static void appendUnsigned(char *s, unsigned long v) {
  char t[ 16 ];
  int n = 0;
  do {
    t[ n++ ] = '0' + (v % 10);
    v /= 10;
  } while (v && n < 16);
  int p = strlen(s);
  while (n) s[ p++ ] = t[ --n ];
  s[ p ] = '\0';
}

static void appendFixed2(char *s, float v) {
  if (v < 0) v = 0;
  unsigned long n = (unsigned long)(v * 100.0f + 0.5f);
  appendUnsigned(s, n / 100);
  int p = strlen(s);
  s[ p++ ] = '.';
  s[ p++ ] = '0' + (n / 10) % 10;
  s[ p++ ] = '0' + n % 10;
  s[ p ] = '\0';
}

// frequency as "1K", "1.25K", "12.5K", "100K"
static void appendFreq(char *s, float f) {
  unsigned long x = (unsigned long)(f / 10.0f + 0.5f);      // units of 10 Hz -> kHz * 100
  appendUnsigned(s, x / 100);
  unsigned long fr = x % 100;
  if (fr) {
    int p = strlen(s);
    s[ p++ ] = '.';
    s[ p++ ] = '0' + fr / 10;
    if (fr % 10) s[ p++ ] = '0' + fr % 10;
    s[ p ] = '\0';
  }
  strcat(s, "K");
}

static double wrap180(double d) {
  while (d > 180.0) d -= 360.0;
  while (d <= -180.0) d += 360.0;
  return d;
}

// Generic full-screen message (used by debug commands and the rare error paths)
static void drawScreen(uint16_t banner, const char *title, const char *l1, const char *l2, const char *l3, const char *l4) {
  fbRect(0, 0, TW, TH, C_BG);
  fbRect(0, 0, TW, 16, banner);
  fbText(6, 4, title, C_WHITE);
  if (l1) fbText(6, 26, l1, C_WHITE);
  if (l2) fbText(6, 44, l2, C_WHITE);
  if (l3) fbText(6, 62, l3, C_WHITE);
  if (l4) fbText(6, 80, l4, C_WHITE);
  fbFrame(0, 0, TW, TH, C_BORDER);
  tftPush();
}

// =====================================================================
// Calibration persistence (internal flash, survives power-off and normal re-flashing)
static uint32_t crc32(const uint8_t *p, size_t n) {
  uint32_t c = 0xFFFFFFFFUL;
  while (n--) {
    c ^= *p++;
    for (int k = 0; k < 8; k++) c = (c >> 1) ^ ((c & 1) ? 0xEDB88320UL : 0UL);
  }
  return ~c;
}

static uint32_t tableSignature() {
  uint32_t a = crc32((const uint8_t *)FREQS, sizeof(FREQS));
  float r = R_CAL_OHMS;
  return a ^ crc32((const uint8_t *)&r, sizeof(r));
}

static bool eraseCalSector() {
  FLASH_EraseInitTypeDef e;
  memset(&e, 0, sizeof(e));
  uint32_t err = 0;
  e.TypeErase = FLASH_TYPEERASE_SECTORS;
  e.Sector = FLASH_SECTOR_7;
  e.NbSectors = 1;
  e.VoltageRange = FLASH_VOLTAGE_RANGE_3;      // 2.7-3.6 V, 32-bit programming
  HAL_FLASH_Unlock();
  bool ok = (HAL_FLASHEx_Erase(&e, &err) == HAL_OK);
  HAL_FLASH_Lock();
  return ok;
}

static bool saveCalibration() {
  static CalStore s;
  memset(&s, 0, sizeof(s));
  s.magic = CAL_MAGIC;
  s.tableSig = tableSignature();
  memcpy(s.re, calRe, sizeof(calRe));
  memcpy(s.im, calIm, sizeof(calIm));
  s.crc = crc32((const uint8_t *)s.re, sizeof(s.re) + sizeof(s.im));

  if (!eraseCalSector()) return false;       // takes up to ~2 s, the CPU stalls: normal
  bool ok = true;
  const uint32_t *w = (const uint32_t *)&s;
  HAL_FLASH_Unlock();
  for (uint32_t i = 0; ok && i < sizeof(s) / 4; i++)
    ok = (HAL_FLASH_Program(FLASH_TYPEPROGRAM_WORD, CAL_FLASH_ADDR + 4UL * i, w[ i ]) == HAL_OK);
  HAL_FLASH_Lock();
  return ok && memcmp((const void *)CAL_FLASH_ADDR, &s, sizeof(s)) == 0;
}

static bool loadCalibration() {
  const CalStore *s = (const CalStore *)CAL_FLASH_ADDR;
  if (s->magic != CAL_MAGIC || s->tableSig != tableSignature()) return false;
  if (crc32((const uint8_t *)s->re, sizeof(s->re) + sizeof(s->im)) != s->crc) return false;
  for (int i = 0; i < NUM_FREQS; i++) {
    double m2 = s->re[ i ] * s->re[ i ] + s->im[ i ] * s->im[ i ];
    if (!(m2 > 1e-18) || m2 > 1e18) return false;     // also rejects NaN
  }
  memcpy(calRe, s->re, sizeof(calRe));
  memcpy(calIm, s->im, sizeof(calIm));
  return true;
}

// Default calibration: used when no valid calibration is in flash, and after a failed or erased calibration
static void setFallbackCal() {
  for (int i = 0; i < NUM_FREQS; i++) {
    const double ph = DEFAULT_CAL_PH_DEG[ i ] * M_PI / 180.0;
    calRe[ i ] = DEFAULT_CAL_MAG[ i ] * cos(ph);
    calIm[ i ] = DEFAULT_CAL_MAG[ i ] * sin(ph);
  }
  isCalibrated = false;
  calFallback = true;
}

static bool clearCalibration() {
  setFallbackCal();
  return eraseCalSector();
}

// =====================================================================
// Banana peel classifier (primary metric: |Z| at 1 kHz)
// =====================================================================
// Sort the references high -> low so the rules always see fresh >= mid >= rot.
static void bananaRefs(float &fresh, float &mid, float &rot) {
  float a = BANANA_FRESH_Z1K, b = BANANA_MID_Z1K, c = BANANA_ROTTED_Z1K, t;
  if (a < b) { t = a; a = b; b = t; }
  if (b < c) { t = b; b = c; c = t; }
  if (a < b) { t = a; a = b; b = t; }
  fresh = a; mid = b; rot = c;
}

static PeelState classifyBanana(float z1k, uint8_t anyFlag) {
  // Bad contact or measurement problem: never report a peel state for a reading we cannot trust.
  // The negated range test also catches NaN.
  if ((anyFlag & (F_OPEN | F_TIMEOUT)) || !(z1k >= Z_SHORT_OHM && z1k <= Z_OPEN_OHM)) return PEEL_INVALID;
  float fresh, mid, rot;
  bananaRefs(fresh, mid, rot);
  if (z1k <= rot)   return PEEL_ROTTED;        // at or below the rotted reference
  if (z1k >= fresh) return PEEL_MORE_FRESH;    // at or above the initial baseline
  if (z1k >= mid)   return PEEL_FRESH_EARLY;   // mid <= z1k < fresh
  return PEEL_SLIGHT_ROT;                      // rot < z1k < mid
}

static const char *peelName(PeelState p) {
  switch (p) {
    case PEEL_MORE_FRESH:  return "MORE FRESH / INTACT";
    case PEEL_FRESH_EARLY: return "FRESH / EARLY DRIFT";
    case PEEL_SLIGHT_ROT:  return "SLIGHTLY ROTTED / BREAKDOWN";
    case PEEL_ROTTED:      return "COMPLETELY ROTTED";
    default:               return "CONTACT / MEASUREMENT ISSUE";
  }
}

static const char *peelShort(PeelState p) {
  switch (p) {
    case PEEL_MORE_FRESH:  return "MORE FRESH";
    case PEEL_FRESH_EARLY: return "FRESH / EARLY DRIFT";
    case PEEL_SLIGHT_ROT:  return "SLIGHTLY ROTTED";
    case PEEL_ROTTED:      return "COMPLETELY ROTTED";
    default:               return "CONTACT ISSUE";
  }
}

static const char *invalidReason(float z1k, uint8_t f) {
  if (f & F_TIMEOUT)     return "ADC TIMEOUT - CHECK BOARD";
  if (f & F_OPEN)        return "NO CURRENT - PROBES?";
  if (z1k < Z_SHORT_OHM) return "SHORT - PROBES TOUCHING?";
  return "OPEN - NOT ON SAMPLE";
}

// Position 0..1 on the freshness meter (four equal zones: rotted | slight | early | more fresh)
static float meterPos(float z) {
  float fresh, mid, rot;
  bananaRefs(fresh, mid, rot);
  float t;
  if (z <= rot)        t = 0.25f * ((rot > 1e-6f) ? (z / rot) : 0.0f);
  else if (z < mid)    t = 0.25f + 0.25f * (z - rot) / (mid - rot);
  else if (z < fresh)  t = 0.50f + 0.25f * (z - mid) / (fresh - mid);
  else                 t = 0.75f + 0.25f * ((fresh > 1e-6f) ? ((z - fresh) / fresh) : 0.0f);
  if (t < 0.0f) t = 0.0f;
  if (t > 1.0f) t = 1.0f;
  return t;
}

// =====================================================================
// Button handling (non-blocking, debounced)
// 0 = nothing, 1 = short press (reported on release), 2 = long press (reported once, while held)
static uint8_t pollBtn(Btn &b, uint32_t longMs) {
  const bool pressed = (digitalRead(b.pin) == LOW);
  const uint32_t now = millis();
  if (pressed != b.down) {
    if (now - b.tChange < 30) return 0;
    b.tChange = now;
    b.down = pressed;
    if (pressed) { b.tDown = now; b.longFired = false; return 0; }
    return b.longFired ? 0 : 1;
  }
  if (pressed && !b.longFired && (now - b.tDown) >= longMs) { b.longFired = true; return 2; }
  return 0;
}

// After a blocking action forget presses that happened meanwhile
static void syncBtn(Btn &b) {
  b.down = (digitalRead(b.pin) == LOW);
  b.longFired = true;
  b.tChange = millis();
  b.tDown = b.tChange;
}

static void waitRelease() {
  while (digitalRead(BTN_PIN) == LOW) delay(5);
  delay(30);
}

// =====================================================================
// User interface (all drawing goes to the framebuffer, then one tftPush)
// The TFT is only drawn between frequency points, never during a capture.
// =====================================================================
static void uiHeader(const char *title, bool calOk) {
  fbRect(0, 0, TW, 14, C_PANEL);
  fbRect(0, 14, TW, 1, C_CYAN);
  fbText(4, 3, title, C_WHITE);
  fbCircle(152, 7, 3, calOk ? C_GREEN : C_RED);        // green = calibrated
}

static void uiDrawBanana(int cx, int cy, int r, uint16_t bg) {
  fbCircle(cx, cy, r, C_YEL);
  fbCircle(cx + r / 2 + 1, cy - r / 2 - 1, r - 1, bg);   // carve the crescent
  fbRect(cx - r - 2, cy + r / 2, 3, 3, 0x6200);          // stem
}

static void uiSplash() {
  for (int f = 0; f <= 24; f++) {
    fbRect(0, 0, TW, TH, C_BG);
    for (int x = 0; x < TW; x++) {
      int y = 70 + (int)(8.0f * sinf(x * 0.09f + f * 0.35f));
      fbPix(x, y, C_CYAN);
    }
    fbTextC(20, "PLANT BIS", C_WHITE, 2);
    fbTextC(44, "BIO-IMPEDANCE SCAN", C_DIM, 1);
    fbFrame(20, 100, 120, 8, C_LINE);
    fbRect(22, 102, (116 * f) / 24, 4, C_CYAN);
    tftPush();
    delay(40);
  }
  delay(200);
}

static void uiDrawMenu(uint32_t remainMs) {
  fbRect(0, 0, TW, TH, C_BG);
  uiHeader("CHOOSE YOUR PLANT", isCalibrated);
  for (int i = 0; i < PLANT_COUNT; i++) {
    const int y = 22 + i * 34;
    const bool sel = (i == menuSel);
    fbRect(8, y, 144, 30, sel ? C_PANEL : C_BG);
    fbFrame(8, y, 144, 30, sel ? C_CYAN : C_LINE);
    if (sel) fbFrame(9, y + 1, 142, 28, C_CYAN);
    uiDrawBanana(28, y + 15, 9, sel ? C_PANEL : C_BG);
    fbTextS(50, y + 5, PLANT_NAME[ i ], sel ? C_WHITE : C_DIM, 2);
    fbText(50, y + 20, PLANT_SUB[ i ], sel ? C_CYAN : C_DIM);
  }
  char b[ 32 ] = "AUTO-SELECT IN ";
  appendUnsigned(b, (remainMs + 999UL) / 1000UL);
  strcat(b, " S");
  fbTextC(86, b, C_CYAN, 1);
  fbFrame(8, 98, 144, 8, C_LINE);
  fbRect(9, 99, (int)(142UL * remainMs / MENU_AUTO_MS), 6, C_CYAN);
  fbTextC(114, "B1 = NEXT   HOLD = OK", C_DIM, 1);
  tftPush();
}

static void uiEnterMenu() {
  uiMode = M_MENU;
  menuT0 = millis();
  lastMenuDraw = millis();
  uiDrawMenu(MENU_AUTO_MS);
}

static void uiSelectPlant() {
  fbRect(20, 48, 120, 30, C_PANEL);
  fbFrame(20, 48, 120, 30, C_GREEN);
  fbTextC(56, "SELECTED", C_GREEN, 2);
  tftPush();
  delay(500);
  uiMode = M_HOME;
  uiDrawHome();
}

static void uiDrawHome() {
  fbRect(0, 0, TW, TH, C_BG);
  uiHeader(PLANT_TITLE[ menuSel ], isCalibrated);
  uiDrawBanana(26, 32, 14, C_BG);
  if (isCalibrated) {
    fbRect(50, 26, 100, 13, C_GREEN);
    fbText(56, 29, "CALIBRATED", C_BLACK);
  } else {
    fbRect(50, 26, 100, 13, C_RED);
    fbText(53, 29, "NOT CALIBRATED", C_WHITE);
  }
  fbText(10, 52, "B1 SHORT PRESS = SCAN", C_WHITE);
  fbText(10, 66, "B1 HOLD 2 S    = CAL", C_ORANGE);
  fbText(10, 80, "PUT SAMPLE ON PROBES", C_DIM);
  if (!isCalibrated) fbTextC(100, "DEFAULT CAL - RUN C", C_ORANGE, 1);
  else               fbTextC(100, "P ON SERIAL = MENU", C_DIM, 1);
  tftPush();
}

// Bar chart style graph: log frequency on x (1 kHz..100 kHz), |Z| on y
static int gxOf(int i) {
  float t = (log10f(FREQS[ i ]) - 3.0f) / 2.0f;
  if (t < 0.0f) t = 0.0f;
  if (t > 1.0f) t = 1.0f;
  return GX0 + (int)(t * (GW - 1) + 0.5f);
}

static int gyOf(float z, float ymax) {
  float t = z / ymax;
  if (t < 0.0f) t = 0.0f;
  if (t > 1.0f) t = 1.0f;
  return GY1 - (int)(t * (GH - 1) + 0.5f);
}

// Draws the points 0..upto with their connecting lines
static void uiDrawGraph(float ymax, int upto) {
  fbRect(0, GY0 - 3, TW, GH + 8, C_BG);
  fbFrame(GX0 - 1, GY0 - 1, GW + 2, GH + 2, C_LINE);
  fbRect(gxOf(7), GY0, 1, GH, C_LINE);                    // 10 kHz marker
  for (int x = GX0; x < GX0 + GW; x += 4) fbPix(x, GY0 + GH / 2, C_LINE);

  for (int i = 0; i <= upto && i < NUM_FREQS; i++) {
    if (flagsF[ i ] & F_TIMEOUT) continue;
    int x = gxOf(i), y = gyOf(magZ[ i ], ymax);
    if (i > 0 && !(flagsF[ i - 1 ] & F_TIMEOUT))
      fbLine(gxOf(i - 1), gyOf(magZ[ i - 1 ], ymax), x, y, C_CYAN);
    fbCircle(x, y, 1, C_WHITE);
  }

  char ym[ 12 ] = "";
  appendUnsigned(ym, (unsigned long)ymax);
  fbText(0, GY0, ym, C_DIM);
  fbText(GX0 - 2, 88, "1K", C_DIM);
  fbText(gxOf(7) - 9, 88, "10K", C_DIM);
  fbText(GX0 + GW - 24, 88, "100K", C_DIM);
}

static void uiDrawCal(int i) {
  fbRect(0, 0, TW, TH, C_BG);
  uiHeader("CALIBRATING", isCalibrated);
  fbTextC(20, "KEEP STILL, 4.7K ON", C_DIM, 1);
  for (int k = 0; k < NUM_FREQS; k++) {
    int x = 5 + k * 10;
    if (k <= i) fbRect(x, 36, 8, 14, C_CYAN);
    else        fbFrame(x, 36, 8, 14, C_LINE);
  }
  int pct = (i < 0) ? 0 : (i + 1) * 100 / NUM_FREQS;
  char b[ 8 ] = "";
  appendUnsigned(b, pct);
  strcat(b, "%");
  fbTextS((TW - fbTextW(b, 3)) / 2, 58, b, C_WHITE, 3);
  fbFrame(10, 100, 140, 8, C_LINE);
  fbRect(11, 101, (138 * pct) / 100, 6, C_CYAN);
  char f[ 24 ] = "";
  if (i >= 0) { strcpy(f, "MEASURING "); appendFreq(f, FREQS[ i ]); }
  fbTextC(114, f, C_DIM, 1);
  tftPush();
}

static void uiDrawScanProgress(int i, float ymax) {
  fbRect(0, 0, TW, TH, C_BG);
  uiHeader("SCANNING", isCalibrated);
  int pct = (i + 1) * 100 / NUM_FREQS;
  if (i >= 0) {
    char b[ 24 ] = "F ";
    appendFreq(b, FREQS[ i ]);
    fbText(4, 18, b, C_CYAN);
  }
  char p[ 8 ] = "";
  appendUnsigned(p, pct);
  strcat(p, "%");
  fbText(TW - fbTextW(p, 1) - 4, 18, p, C_WHITE);
  uiDrawGraph(ymax, i);
  fbFrame(10, 112, 140, 7, C_LINE);
  fbRect(11, 113, (138 * (pct < 0 ? 0 : pct)) / 100, 5, C_CYAN);
  tftPush();
}

static void uiSweepStep(int i) {
  if (uiSweepKind == 1) { uiDrawCal(i); return; }
  if (uiSweepKind == 2) {
    float mx = 50.0f;
    for (int k = 0; k <= i; k++)
      if (!(flagsF[ k ] & F_TIMEOUT) && magZ[ k ] * 1.2f > mx) mx = magZ[ k ] * 1.2f;
    uiDrawScanProgress(i, mx);
  }
}

static void uiMessage(uint16_t col, const char *t, const char *l1, const char *l2) {
  fbRect(0, 0, TW, TH, C_BG);
  fbRect(0, 0, TW, 22, col);
  fbTextC(7, t, C_BLACK, 1);
  fbTextC(44, l1, C_WHITE, 1);
  fbTextC(62, l2, C_DIM, 1);
  tftPush();
}

static void uiNotCalibrated() {
  uiMessage(C_RED, "NOT CALIBRATED", "HOLD B1 2 S TO CALIBRATE", "ON THE 4.7K FIXTURE");
  delay(2000);
  uiMode = M_HOME;
  uiDrawHome();
}

// Calibration end screen (animated icon, then text)
static void uiCalResult(CalOutcome o, int n) {
  uint16_t col = (o == CAL_OK) ? C_GREEN : (o == CAL_NOISY ? C_YEL : C_RED);
  const int cx = 80, cy = 34;
  for (int r = 2; r <= 14; r += 3) {                       // grow animation
    fbRect(0, 0, TW, TH, C_BG);
    fbCircle(cx, cy, r, col);
    tftPush();
    delay(25);
  }
  fbCircle(cx, cy, 14, col);
  if (o == CAL_FAIL) {
    fbLineT(cx - 6, cy - 6, cx + 6, cy + 6, C_BLACK);
    fbLineT(cx + 6, cy - 6, cx - 6, cy + 6, C_BLACK);
  } else {
    fbLineT(cx - 6, cy, cx - 2, cy + 5, C_BLACK);
    fbLineT(cx - 2, cy + 5, cx + 7, cy - 5, C_BLACK);
  }
  char b[ 32 ];
  if (o == CAL_OK) {
    fbTextC(60, "CALIBRATED", C_WHITE, 2);
    fbTextC(86, "YOU CAN TEST ANY SAMPLE", C_CYAN, 1);
    fbTextC(110, "B1 = SCAN", C_DIM, 1);
  } else if (o == CAL_NOISY) {
    fbTextC(60, "CALIBRATED", C_WHITE, 2);
    b[ 0 ] = 0; appendUnsigned(b, n); strcat(b, " NOISY POINTS");
    fbTextC(86, b, C_YEL, 1);
    fbTextC(110, "REPEAT IF UNSURE", C_DIM, 1);
  } else {
    fbTextC(60, "CAL FAILED", C_WHITE, 2);
    b[ 0 ] = 0; appendUnsigned(b, n); strcat(b, " FREQS FAULTED");
    fbTextC(86, b, C_RED, 1);
    fbTextC(110, "CHECK 4.7K FIXTURE", C_DIM, 1);
  }
  tftPush();
  delay(2200);
}

// Result screen: status banner, live graph, freshness meter, numbers and Health Index
static void uiDrawResult() {
  fbRect(0, 0, TW, TH, C_BG);
  uiHeader("RESULT", isCalibrated);

  uint16_t col, txt = C_BLACK;
  switch (lastPeel) {
    case PEEL_MORE_FRESH:  col = C_GREEN;  break;
    case PEEL_FRESH_EARLY: col = C_LIME;   break;
    case PEEL_SLIGHT_ROT:  col = C_ORANGE; break;
    case PEEL_ROTTED:      col = C_RED;    txt = C_WHITE; break;
    default:               col = C_MAG;    txt = C_WHITE; break;
  }
  fbRect(0, 16, TW, 15, col);
  fbTextC(20, peelShort(lastPeel), txt, 1);

  float mx = 50.0f;
  for (int i = 0; i < NUM_FREQS; i++)
    if (!(flagsF[ i ] & F_TIMEOUT) && magZ[ i ] > mx) mx = magZ[ i ];
  uiDrawGraph(mx * 1.15f, NUM_FREQS - 1);

  const int x0 = 8, w = 144;
  static const uint16_t zc[ 4 ] = { C_RED, C_ORANGE, C_LIME, C_GREEN };
  for (int k = 0; k < 4; k++) fbRect(x0 + k * w / 4, 98, w / 4, 5, zc[ k ]);
  if (lastPeel != PEEL_INVALID) {
    int mxp = x0 + (int)(meterPos(lastZ1k) * (w - 1));
    fbRect(mxp - 1, 95, 3, 11, C_WHITE);
  }

  if (lastPeel == PEEL_INVALID) {
    fbTextC(107, invalidReason(lastZ1k, lastFlag), C_MAG, 1);
  } else {
    char b[ 40 ] = "1K:";
    appendUnsigned(b, (unsigned long)(lastZ1k + 0.5f));
    strcat(b, " OHM  1K/10K:");
    appendFixed2(b, (float)lastR10);
    fbTextC(107, b, C_WHITE, 1);
  }

  if (lastHiValid) {
    char h[ 32 ] = "HEALTH INDEX ";
    appendUnsigned(h, (unsigned long)lastHi);
    strcat(h, "/100");
    fbTextC(117, h, C_CYAN, 1);
  } else {
    fbTextC(117, "HEALTH INDEX --", C_DIM, 1);
  }
  tftPush();
}

static void uiRestore() {
  if (uiMode == M_MENU)        uiEnterMenu();
  else if (uiMode == M_RESULT) uiDrawResult();
  else                         uiDrawHome();
}

// Wiring page: shown with serial 'W'.
static void uiWiring() {
  static const char *const rows[ 8 ] = {
    "TFT ST7735 1.8IN",
    "VCC    3V3",
    "GND    GND",
    "CS     D10 (PB6)",
    "DC     D9  (PC7)",
    "RST    D8  (PA9)",
    "SDA    D11 (PA7)",
    "SCK    D13 (PA5)"
  };
  Serial.println("\n=== 1.8\" TFT WIRING ===");
  for (int i = 0; i < 8; i++) Serial.println(rows[ i ]);

  fbRect(0, 0, TW, TH, C_BG);
  fbRect(0, 0, TW, 14, C_PANEL);
  fbText(4, 3, "TFT WIRING", C_WHITE);
  for (int i = 0; i < 8; i++) fbText(10, 20 + i * 10, rows[ i ], i ? C_WHITE : C_CYAN);
  fbTextC(116, "B1 TO CONTINUE", C_DIM, 1);
  tftPush();

  waitRelease();
  uint32_t t0 = millis();
  while (millis() - t0 < 10000UL && digitalRead(BTN_PIN) == HIGH) delay(10);
  waitRelease();
  uiRestore();
}

// =====================================================================
void setup() {
  Serial.begin(115200);

  pinMode(TFT_CS, OUTPUT);
  digitalWrite(TFT_CS, HIGH);
  pinMode(TFT_DC, OUTPUT);
  pinMode(TFT_RST, OUTPUT);
  pinMode(BTN_PIN, INPUT_PULLUP);

  analogWriteResolution(12);
  analogReadResolution(12);           // core default is 10-bit: keeps analogRead tests in the same units as the capture
  analogWrite(PA4, DAC_CENTER);      // park the DAC at the sine centre (was 2048 -> startup step)

  SPI.begin();
  SPI.beginTransaction(SPISettings(TFT_SPI_HZ, MSBFIRST, SPI_MODE0));
  Serial.println("TFT init...");
  tftInit();
  Serial.println("TFT init done.");

  for (int i = 0; i < NUM_FREQS; i++) { flagsF[ i ] = 0; magZ[ i ] = 0.0f; phaseDeg[ i ] = 0.0f; }

  initAnalogPeripherals();

  if (loadCalibration()) {
    isCalibrated = true;
    calFallback = false;
    Serial.println("Calibration loaded from flash.");
  } else {
    setFallbackCal();
    Serial.println("No valid calibration in flash: using default calibration (1+0j). Run C for a real calibration.");
  }

  uiSplash();
  delay(300);
  if (digitalRead(BTN_PIN) == LOW) {    // B1 held at power-up = calibrate (as before)
    doCalibration();
    waitRelease();
  }
  printHelp();
  uiEnterMenu();
  syncBtn(b1);
}

static void printHelp() {
  Serial.println("Commands: S scan | C calibrate | P plant menu | W TFT wiring | D diagnostics");
  Serial.println("          T self-test | M live monitor | X erase stored cal | H help");
  Serial.println("Button B1: short press = next (menu) / scan (plant screen). Hold 2 s = select / calibrate.");
}

// =====================================================================
void loop() {
  const uint8_t e = pollBtn(b1, 2000);      // 1 = short press, 2 = held 2 s

  if (uiMode == M_MENU) {
    if (e == 1) {
      menuSel = (menuSel + 1) % PLANT_COUNT;
      menuT0 = millis();
      lastMenuDraw = millis();
      uiDrawMenu(MENU_AUTO_MS);
    } else if (e == 2) {
      uiSelectPlant();
    } else {
      const uint32_t el = millis() - menuT0;
      if (el >= MENU_AUTO_MS) {
        uiSelectPlant();                                   // auto-select after 5 s
      } else if (millis() - lastMenuDraw >= 250) {
        lastMenuDraw = millis();
        uiDrawMenu(MENU_AUTO_MS - el);                     // smooth countdown bar
      }
    }
  } else {
    if (e == 1) {
      doScan();
      waitRelease();
      syncBtn(b1);
    } else if (e == 2) {
      doCalibration();
      waitRelease();
      syncBtn(b1);
    }
  }

  if (Serial.available()) {
    char c = Serial.read();
    if (c == 's' || c == 'S') { doScan(); syncBtn(b1); }
    else if (c == 'c' || c == 'C') { doCalibration(); syncBtn(b1); }
    else if (c == 'p' || c == 'P') uiEnterMenu();
    else if (c == 'w' || c == 'W') uiWiring();
    else if (c == 'd' || c == 'D') doDiag();
    else if (c == 't' || c == 'T') doSelfTest();
    else if (c == 'm' || c == 'M') doMonitor();
    else if (c == 'o' || c == 'O') doOldStyle();
    else if (c == 'r' || c == 'R') doRegDump();
    else if (c == 'k' || c == 'K') doDcTest();
    else if (c == 'h' || c == 'H' || c == '?') printHelp();
    else if (c == 'x' || c == 'X') {
      Serial.println(clearCalibration() ? "Stored calibration erased. Default calibration in use." : "Flash erase failed.");
      uiMessage(C_ORANGE, "CAL ERASED", "DEFAULT CAL IN USE", "RUN C FOR REAL CAL");
      delay(1500);
      uiRestore();
    }
  }
}

// =====================================================================
static void doCalibration() {
  Serial.println("\n=== CALIBRATING ON 4.7K STANDARD (E2-E3 = 4.7k) ===");
  isCalibrated = false;
  uiSweepKind = 1;
  uiDrawCal(-1);
  runSweep(true, CAL_REPEATS);
  uiSweepKind = 0;

  int noisy = 0, hard = 0, openCnt = 0;
  for (int i = 0; i < NUM_FREQS; i++) {
    if (flagsF[ i ] & F_OPEN) openCnt++;
    if (flagsF[ i ] & (F_OPEN | F_TIMEOUT | F_CLIP | F_OVR)) hard++;
    else if (flagsF[ i ] & (F_NOISY | F_TIMING)) noisy++;
  }

  if (openCnt >= 3) {
    Serial.println("*** NO CURRENT RETURNS: the I channel (PA1) sees ~0. This is the fixture/wiring, not the maths.");
    Serial.println("*** Needed: E1 -2.2k- E2 -4.7k- E3 -2.2k- E4, with E4 on U2 pin 6 (TIA input). Send 'T' for a self-test.");
    uiCalResult(CAL_FAIL, openCnt);
    setFallbackCal();
    uiMode = M_HOME;
    uiDrawHome();
    return;
  }
  if (hard) {
    Serial.println("=== CALIBRATION FAILED (see flags above) ===");
    uiCalResult(CAL_FAIL, hard);
    setFallbackCal();
    uiMode = M_HOME;
    uiDrawHome();
    return;
  }

  isCalibrated = true;
  calFallback = false;
  uiMessage(C_CYAN, "CALIBRATION", "SAVING TO FLASH", "PLEASE WAIT");
  bool saved = saveCalibration();
  if (!saved) {
    Serial.println("WARNING: flash write failed; calibration is in RAM only.");
    uiMessage(C_ORANGE, "NOT STORED", "FLASH WRITE FAILED", "VALID UNTIL RESET");
    delay(2000);
  } else {
    Serial.println("Calibration stored in flash (kept after power-off).");
    Serial.println(noisy ? "=== CALIBRATION SAVED, BUT SOME FREQUENCIES WERE NOISY ===" : "=== CALIBRATION SAVED! Send 'S' to scan ===");
    uiCalResult(noisy ? CAL_NOISY : CAL_OK, noisy);
  }
  uiMode = M_HOME;
  uiDrawHome();
}

static void doScan() {
  if (!isCalibrated) Serial.println("Note: default calibration (1+0j) in use; |Z| is relative until C is run.");
  Serial.println("\n=== STARTING 15-FREQ SCAN ===");
  uiSweepKind = 2;
  uiDrawScanProgress(-1, 50.0f);
  runSweep(false, SCAN_REPEATS);
  uiSweepKind = 0;
  showResults();
  Serial.println("Ready. B1 or 'S' = scan, 'C' = calibrate, 'P' = menu.");
}

static void doDiag() {
  Serial.println("\n=== DIAGNOSTIC: raw V and I per capture (no calibration used) ===");
  Serial.println("Per capture: I,V = amplitude in ADC counts; dPh = phase(V)-phase(I); mean/rms/min/max;");
  Serial.println("t = capture time / expected (must be 1.000). Phase dPh must repeat within ~1 deg.");
  drawScreen(C_GREY, "DIAGNOSTIC", "SEE SERIAL MONITOR", "", "", "");
  verboseMode = true;
  for (int i = 0; i < NUM_FREQS; i++) {
    Meas m;
    Serial.print("f=");
    Serial.print(FREQS[ i ], 0);
    Serial.println(" Hz");
    bool ok = measureFreq(i, 3, m);
    Serial.print("   -> ");
    if (!ok) { Serial.println("ADC TIMEOUT (no conversions: trigger/ADC config problem)"); continue; }
    Serial.print("drive=");
    Serial.print(m.drive, 2);
    Serial.print(" |V/I|=");
    Serial.print(sqrt(m.ratioRe * m.ratioRe + m.ratioIm * m.ratioIm), 5);
    Serial.print(" ph=");
    Serial.print(atan2(m.ratioIm, m.ratioRe) * 180.0 / M_PI, 2);
    Serial.print(" spread=");
    Serial.print(m.spreadPct, 2);
    Serial.print("% ");
    Serial.print(m.spreadDeg, 2);
    Serial.print("deg flags=");
    Serial.println(m.flags);
  }
  verboseMode = false;
  Serial.println("=== END DIAGNOSTIC ===");
  uiRestore();
}

// =====================================================================
// Self-test: reads the DAC output back on PA4 (ADC2 ch4) to prove the drive works, then
// checks the current (PA1) and voltage (PA0) channels.  Works with the fixture connected.
static void doSelfTest() {
  Serial.println("\n=== SELF-TEST ===");
  drawScreen(C_GREY, "SELF TEST", "SEE SERIAL MONITOR", "", "", "");
  const int idxs[ 2 ] = { 0, 7 };
  const double expDac = (double)DRIVE_AMP_START * DAC_FULLSCALE;
  bool dacBad = false, iBad = false;

  for (int t = 0; t < 2; t++) {
    int idx = idxs[ t ];
    uint16_t N = DAC_N[ idx ], M = N / 2;
    buildLut(M);
    buildDac(N, DRIVE_AMP_START);
    dacStartDrive(N);
    delay(150);
    Block bd, bi;
    adc2Channel = 4;
    bool ok1 = captureBlock(M, bd);
    adc2Channel = 1;
    bool ok2 = captureBlock(M, bi);
    dacSoftStop(N);
    if (!ok1 || !ok2) { Serial.println("ADC timeout: ADC not converting"); adc2Channel = 1; uiRestore(); return; }
    double dacA = sqrt(bd.iRe * bd.iRe + bd.iIm * bd.iIm);
    double iA = sqrt(bi.iRe * bi.iRe + bi.iIm * bi.iIm);
    double vA = sqrt(bi.vRe * bi.vRe + bi.vIm * bi.vIm);
    Serial.print("f="); Serial.print(FREQS[ idx ], 0);
    Serial.print(" Hz | DAC pin PA4 amp="); Serial.print(dacA, 0);
    Serial.print(" (expect ~"); Serial.print(expDac, 0);
    Serial.print(") | I (PA1) amp="); Serial.print(iA, 1);
    Serial.print(" (expect ~800-1000 with a correct fixture) | V (PA0) amp="); Serial.print(vA, 2);
    Serial.print(" | I mean="); Serial.print(bi.iMean, 0);
    Serial.print(" V mean="); Serial.println(bi.vMean, 0);
    if (dacA < 0.3 * expDac) dacBad = true;
    if (iA < 100.0) iBad = true;
  }

  if (dacBad) {
    Serial.println("RESULT: DAC is NOT producing the sine (firmware/timer/DMA side). Send me this output.");
  } else if (iBad) {
    Serial.println("RESULT: DAC drive is OK, but NO CURRENT comes back into PA1.");
    Serial.println("  Check: fixture is E1 -2.2k- E2 -4.7k- E3 -2.2k- E4; E1 on the 100k resistor from U2A;");
    Serial.println("  E4 on U2 pin 6; U2 pin 5 on Vmid; 100k + 10pF between U2 pins 6 and 7; 220R from pin 7 to PA1.");
    Serial.println("  Quick check: touch a 4.7k directly from the 100k's free end (E1) to U2 pin 6; I amp must jump to ~hundreds.");
  } else {
    Serial.println("RESULT: drive and current path are OK. Run C (calibrate), then S.");
  }
  adc2Channel = 1;
  uiRestore();
}

// =====================================================================
// Live monitor: holds a 1 kHz sine and prints I/V swing every ~200 ms until a key is sent.
#define NS_TIME_S 0.1   // 50000 samples at 500 kS/s
static void doMonitor() {
  Serial.println("\n=== LIVE MONITOR, 1 kHz drive. Send any key to stop. ===");
  Serial.println("Multimeter AC now: U2 pin 1 (expect ~0.6 V), free end of the 100k (E1), E2, E3, U2 pin 7.");
  Serial.println("Then wiggle / re-seat the fixture wires and watch I and V p-p change.");
  drawScreen(C_GREY, "LIVE MONITOR", "SEE SERIAL MONITOR", "", "", "");
  const uint16_t N = DAC_N[ 0 ], M = N / 2;
  buildLut(M);
  buildDac(N, DRIVE_AMP_START);
  dacStartDrive(N);
  delay(SETTLE_FIRST_MS);
  adc2Channel = 1;
  while (!Serial.available()) {
    Block b;
    if (!captureBlock(M, b)) { Serial.println("ADC timeout"); break; }
    Serial.print("I p-p="); Serial.print(b.iMax - b.iMin);
    Serial.print(" (mean "); Serial.print(b.iMean, 0);
    Serial.print(")   V p-p="); Serial.print(b.vMax - b.vMin);
    Serial.print(" (mean "); Serial.print(b.vMean, 0);
    Serial.print(")   I amp@1k="); Serial.print(sqrt(b.iRe * b.iRe + b.iIm * b.iIm), 1);
    Serial.print("  V amp@1k="); Serial.print(sqrt(b.vRe * b.vRe + b.vIm * b.vIm), 2);
    Serial.print("  | I freq="); Serial.print(b.iCross / (NS_TIME_S), 1);
    Serial.print(" Hz  I time-amp="); Serial.print((b.iMax - b.iMin) / 2.0, 1);
    Serial.print("  TIMING t="); Serial.println((double)b.cycles / ((double)HAL_RCC_GetHCLKFreq() * NS_TIME_S), 4);
    delay(200);
  }
  while (Serial.available()) Serial.read();
  dacSoftStop(N);
  Serial.println("=== MONITOR STOPPED ===");
  uiRestore();
}

// =====================================================================
// 'O': reproduces the ORIGINAL sketch's drive and capture (0.95 amplitude, original DAC/DMA start
// sequence, hard stop, 20 ms raw capture) and prints the plain min/max of PA1 and PA0.
static void doOldStyle() {
  Serial.println("\n=== OLD-STYLE TEST (original drive + capture) ===");
  const int idxs[ 2 ] = { 0, 7 };
  adc2Channel = 1;
  for (int t = 0; t < 2; t++) {
    int idx = idxs[ t ];
    uint16_t N = DAC_N[ idx ];
    buildDac(N, 0.95f);

    TIM6->CR1 &= ~TIM_CR1_CEN;
    TIM2->CR1 &= ~TIM_CR1_CEN;
    DMA1_Stream5->CR &= ~DMA_SxCR_EN;
    while (DMA1_Stream5->CR & DMA_SxCR_EN) {}
    DMA1->HIFCR = 0x0F7D0F7DUL;
    DMA1_Stream5->CR = (7U << 25) | (1U << 16) | (1U << 13) | (1U << 11) | (1U << 10) | (1U << 8) | (1U << 6);
    DMA1_Stream5->NDTR = N;
    DMA1_Stream5->PAR = (uint32_t)&(DAC->DHR12R1);
    DMA1_Stream5->M0AR = (uint32_t)dacBuf;
    DMA1_Stream5->CR |= DMA_SxCR_EN;
    DAC->CR = (DAC->CR & 0xFFFF0000UL) | DAC_CR_EN1 | DAC_CR_TEN1 | DAC_CR_DMAEN1;
    TIM6->CNT = 0;
    TIM6->CR1 |= TIM_CR1_CEN;
    delay(150);

    volatile uint32_t d1 = ADC1->DR;
    volatile uint32_t d2 = ADC2->DR;
    (void)d1; (void)d2;
    ADC1->SR = 0; ADC2->SR = 0;
    ADC2->SQR3 = 1;
    TIM2->CNT = 0; TIM2->SR = 0;
    uint32_t vmin = 4095, vmax = 0, imin = 4095, imax = 0;
    bool ok = true;
    noInterrupts();
    TIM2->CR1 |= TIM_CR1_CEN;
    while (!(TIM2->SR & TIM_SR_UIF)) {}
    TIM2->SR = 0;
    for (uint32_t n = 0; n < 10000; n++) {
      uint32_t g = 3000;
      while (!(ADC1->SR & ADC_SR_EOC)) { if (--g == 0) { ok = false; break; } }
      if (!ok) break;
      g = 3000;
      while (!(ADC2->SR & ADC_SR_EOC)) { if (--g == 0) { ok = false; break; } }
      if (!ok) break;
      uint32_t v = ADC1->DR & 0xFFFu;
      uint32_t i = ADC2->DR & 0xFFFu;
      if (v < vmin) vmin = v;
      if (v > vmax) vmax = v;
      if (i < imin) imin = i;
      if (i > imax) imax = i;
    }
    TIM2->CR1 &= ~TIM_CR1_CEN;
    interrupts();

    TIM6->CR1 &= ~TIM_CR1_CEN;
    DAC->CR = (DAC->CR & 0xFFFF0000UL) | DAC_CR_EN1;
    DAC->DHR12R1 = DAC_CENTER;

    Serial.print("f="); Serial.print(FREQS[ idx ], 0);
    if (!ok) { Serial.println(" Hz: ADC timeout"); continue; }
    Serial.print(" Hz | PA1 min/max="); Serial.print(imin); Serial.print("/"); Serial.print(imax);
    Serial.print(" p-p="); Serial.print(imax - imin);
    Serial.print(" | PA0 min/max="); Serial.print(vmin); Serial.print("/"); Serial.print(vmax);
    Serial.print(" p-p="); Serial.println(vmax - vmin);
  }
  Serial.println("Your earlier reference: PA1 ~430..2900 (p-p ~2450), PA0 ~1800..1940.");
  Serial.println("PA1 p-p > 500 here but ~0 in 'M'/'T'  => the new drive path differs: send me both outputs.");
  Serial.println("PA1 p-p ~ 0 here too                  => original-style drive also gets no current right now.");
  DMA1_Stream5->CR &= ~DMA_SxCR_EN;
  while (DMA1_Stream5->CR & DMA_SxCR_EN) {}
}

// =====================================================================
// 'R': starts the drive, then reads the timer, DMA, DAC and ADC registers twice, 100 ms apart.
static void doRegDump() {
  Serial.println("\n=== REGISTER DUMP ===");
  const uint16_t N = DAC_N[ 0 ];
  buildDac(N, DRIVE_AMP_START);
  dacStartDrive(N);
  delay(100);
  for (int pass = 0; pass < 2; pass++) {
    Serial.print("pass "); Serial.println(pass);
    Serial.print("  TIM6 CR1="); Serial.print(TIM6->CR1, HEX);
    Serial.print(" CR2="); Serial.print(TIM6->CR2, HEX);
    Serial.print(" CNT="); Serial.print(TIM6->CNT);
    Serial.print(" ARR="); Serial.println(TIM6->ARR);
    Serial.print("  DAC  CR="); Serial.print(DAC->CR, HEX);
    Serial.print(" SR="); Serial.print(DAC->SR, HEX);
    Serial.print(" DHR12R1="); Serial.println(DAC->DHR12R1);
    Serial.print("  DMA1_S5 CR="); Serial.print(DMA1_Stream5->CR, HEX);
    Serial.print(" NDTR="); Serial.print(DMA1_Stream5->NDTR);
    Serial.print(" PAR="); Serial.print(DMA1_Stream5->PAR, HEX);
    Serial.print(" M0AR="); Serial.println(DMA1_Stream5->M0AR, HEX);
    Serial.print("  RCC AHB1ENR="); Serial.print(RCC->AHB1ENR, HEX);
    Serial.print(" APB1ENR="); Serial.println(RCC->APB1ENR, HEX);
    delay(100);
  }
  Serial.print("expected dacBuf[0]="); Serial.print(dacBuf[0]);
  Serial.print(" dacBuf[250]="); Serial.println(dacBuf[250]);

  uint16_t i1min = 4095, i1max = 0, v0min = 4095, v0max = 0;
  for (int k = 0; k < 400; k++) {
    uint16_t a1 = analogRead(PA1);
    uint16_t a0 = analogRead(PA0);
    if (a1 < i1min) i1min = a1;
    if (a1 > i1max) i1max = a1;
    if (a0 < v0min) v0min = a0;
    if (a0 > v0max) v0max = a0;
  }
  Serial.print("analogRead PA1 min/max="); Serial.print(i1min); Serial.print("/"); Serial.print(i1max);
  Serial.print("  PA0 min/max="); Serial.print(v0min); Serial.print("/"); Serial.println(v0max);
  Serial.println("Expect PA1 swing in the hundreds, PA0 swing around 100 or more.");

  (void)analogRead(PA1);
  Serial.println("ADC registers after core analogRead(PA1):");
  Serial.print("  ADC1 CR1="); Serial.print(ADC1->CR1, HEX);
  Serial.print(" CR2="); Serial.print(ADC1->CR2, HEX);
  Serial.print(" SQR3="); Serial.print(ADC1->SQR3, HEX);
  Serial.print(" SMPR1="); Serial.print(ADC1->SMPR1, HEX);
  Serial.print(" SMPR2="); Serial.println(ADC1->SMPR2, HEX);
  Serial.print("  ADC2 CR1="); Serial.print(ADC2->CR1, HEX);
  Serial.print(" CR2="); Serial.print(ADC2->CR2, HEX);
  Serial.print(" SQR3="); Serial.print(ADC2->SQR3, HEX);
  Serial.print(" SMPR1="); Serial.print(ADC2->SMPR1, HEX);
  Serial.print(" SMPR2="); Serial.println(ADC2->SMPR2, HEX);
  Serial.print("  ADC common CCR="); Serial.println(ADC->CCR, HEX);
  Serial.println("Our capture sets: ADC1 CR2=10000000|60000000, SQR3=0, SMPR2=1; ADC2 SQR3=1, SMPR2=1<<3|1<<12, CCR=10000.");

  dacSoftStop(N);
  initAnalogPeripherals();
  Serial.println("=== END REGISTER DUMP ===");
  uiRestore();
}

// =====================================================================
// 'K': software-only bias test. Stops the sine, holds PA4 at fixed DC levels and reads
// PA4, PA1 and PA0 with the core's analogRead.
static void doDcTest() {
  Serial.println("\n=== DC BIAS TEST (no sine, PA4 held at fixed level) ===");
  TIM6->CR1 &= ~TIM_CR1_CEN;
  DMA1_Stream5->CR &= ~DMA_SxCR_EN;
  while (DMA1_Stream5->CR & DMA_SxCR_EN) {}
  DAC->CR = (DAC->CR & 0xFFFF0000UL) | DAC_CR_EN1;   // DAC on, no trigger, no DMA
  const uint16_t levels[ 3 ] = { 1000, 1870, 2800 };
  for (int L = 0; L < 3; L++) {
    DAC->DHR12R1 = levels[ L ];
    delay(200);
    uint32_t sa4 = 0, sa1 = 0, sa0 = 0;
    uint16_t a1min = 4095, a1max = 0, a0min = 4095, a0max = 0;
    for (int k = 0; k < 200; k++) {
      uint16_t p4 = analogRead(PA4);
      uint16_t p1 = analogRead(PA1);
      uint16_t p0 = analogRead(PA0);
      sa4 += p4; sa1 += p1; sa0 += p0;
      if (p1 < a1min) a1min = p1;
      if (p1 > a1max) a1max = p1;
      if (p0 < a0min) a0min = p0;
      if (p0 > a0max) a0max = p0;
    }
    Serial.print("DAC set="); Serial.print(levels[ L ]);
    Serial.print("  PA4 mean="); Serial.print(sa4 / 200);
    Serial.print("  PA1 mean="); Serial.print(sa1 / 200);
    Serial.print(" ("); Serial.print(a1min); Serial.print("-"); Serial.print(a1max); Serial.print(")");
    Serial.print("  PA0 mean="); Serial.print(sa0 / 200);
    Serial.print(" ("); Serial.print(a0min); Serial.print("-"); Serial.print(a0max); Serial.println(")");
  }
  Serial.println("Expected with a correct front end: PA1 and PA0 near 1865 at DAC 1870, and PA1 near 1865 at every level.");
  DAC->DHR12R1 = DAC_CENTER;
  initAnalogPeripherals();
  Serial.println("=== END DC BIAS TEST ===");
  uiRestore();
}

// =====================================================================
// =====================================================================
// Called after every scan: classify, compute dynamic Health Index, print on serial, show result screen.
static void showResults() {
  const float z1k = magZ[ 0 ];
  const float z10k = magZ[ 7 ];
  const float z100k = magZ[ NUM_FREQS - 1 ];
  const double r10 = (z10k > 1.0f) ? (double)(z1k / z10k) : 1.0;
  const double r100 = (z100k > 1.0f) ? (double)(z1k / z100k) : 1.0;
  const float zr = (z100k > 1.0f) ? (z1k / z100k) : 1.0f;

  float peakPhase = 0.0f;
  float peakFreq = FREQS[ 0 ];
  uint8_t anyFlag = 0;
  for (int i = 0; i < NUM_FREQS; i++) {
    anyFlag |= flagsF[ i ];
    if (phaseDeg[ i ] < peakPhase) { peakPhase = phaseDeg[ i ]; peakFreq = FREQS[ i ]; }
  }

  const PeelState peel = classifyBanana(z1k, anyFlag);
  const bool hiValid = !((anyFlag & (F_OPEN | F_TIMEOUT)) || !(z1k >= Z_SHORT_OHM && z1k <= Z_OPEN_OHM));

  // Dynamic Health Index (0..100): adapts to the measured sweep spread (zr) and phase response,
  // without fixed HI_ZR_LO / HI_ZR_FULL / HI_PH_FULL thresholds.
  int hi = 0;
  if (hiValid) {
    // Smooth saturation around the sweep's own dispersion ratio (zr > 1 means higher low-freq Z)
    float excessZr = (zr > 1.0f) ? (zr - 1.0f) : 0.0f;
    float sZr = (excessZr > 0.0f) ? (excessZr / (0.35f + excessZr)) : 0.0f;

    // Smooth saturation on negative (capacitive) peak phase angle
    float absPh = (peakPhase < 0.0f) ? (-peakPhase) : 0.0f;
    float sPh = (absPh > 0.0f) ? (absPh / (12.0f + absPh)) : 0.0f;

    // Bonus if 10 kHz sits between 1 kHz and 100 kHz (typical biological dispersion curve)
    float midOrder = ((z1k >= z10k) && (z10k >= z100k) && (z1k > z100k)) ? 1.0f : 0.0f;

    float rawHi = 100.0f * (0.45f * sZr + 0.40f * sPh + 0.15f * midOrder);

    // Keep rotted readings from getting a high Health Index
    if (peel == PEEL_ROTTED) {
      if (rawHi > 25.0f) rawHi = 25.0f;
    } else if (peel == PEEL_SLIGHT_ROT) {
      if (rawHi > 55.0f) rawHi = 55.0f;
    }

    if (rawHi < 0.0f) rawHi = 0.0f;
    if (rawHi > 100.0f) rawHi = 100.0f;
    hi = (int)(rawHi + 0.5f);
  }

  lastZ1k = z1k;
  lastR10 = r10;
  lastPeel = peel;
  lastFlag = anyFlag;
  lastHi = hi;
  lastHiValid = hiValid;
  haveResult = true;

  Serial.println("--- SUMMARY ---");
  Serial.print("|Z| 1 kHz     : "); Serial.print(z1k, 1); Serial.println(" ohm");
  Serial.print("|Z| 10 kHz    : "); Serial.print(z10k, 1); Serial.println(" ohm");
  Serial.print("|Z| 100 kHz   : "); Serial.print(z100k, 1); Serial.println(" ohm");
  Serial.print("ratio 1k/10k  : "); Serial.println(r10, 3);
  Serial.print("ratio 1k/100k : "); Serial.println(r100, 3);
  Serial.print("Zr (1k/100k)  : "); Serial.println(zr, 3);
  Serial.print("Peak phase    : "); Serial.print(peakPhase, 1);
  Serial.print(" deg at "); Serial.print(peakFreq, 0); Serial.println(" Hz");
  Serial.print("Health Index  : ");
  if (hiValid) { Serial.print(hi); Serial.println(" / 100"); }
  else Serial.println("-- (no valid reading)");
  Serial.print("Flags (OR)    : "); Serial.println(anyFlag);
  Serial.print("Banana peel   : "); Serial.println(peelName(peel));
  {
    float bf, bm, br;
    bananaRefs(bf, bm, br);
    Serial.print("  basis |Z|1k : fresh >= "); Serial.print(bf, 2);
    Serial.print(", mid >= "); Serial.print(bm, 2);
    Serial.print(", rotted <= "); Serial.print(br, 2);
    Serial.println(" ohm");
  }
  if (calFallback) Serial.println("NOTE: default calibration (1+0j): |Z| is relative until C is run.");

  uiMode = M_RESULT;
  uiDrawResult();
}
// =====================================================================
// Sweep: returns number of frequencies that failed outright
static int runSweep(bool calMode, int repeats) {
  int failed = 0;
  Serial.println(calMode ? "Freq_Hz,Cal_VoverI_Mag,Cal_VoverI_Ph_Deg,Spread_Pct,Spread_Deg,Flags"
                         : "Freq_Hz,Z_Mag_Ohm,Phase_Deg,Spread_Pct,Spread_Deg,Flags");
  for (int i = 0; i < NUM_FREQS; i++) {
    Meas m;
    m.ratioRe = m.ratioIm = m.spreadPct = m.spreadDeg = m.iAmp = m.vAmp = 0.0;
    m.drive = 0; m.flags = 0;
    bool ok = measureFreq(i, repeats, m);
    flagsF[ i ] = m.flags;
    if (!ok) failed++;

    if (calMode) {
      calRe[ i ] = m.ratioRe;
      calIm[ i ] = m.ratioIm;
      Serial.print(FREQS[ i ], 0);
      Serial.print(",");
      Serial.print(sqrt(m.ratioRe * m.ratioRe + m.ratioIm * m.ratioIm), 5);
      Serial.print(",");
      Serial.print(atan2(m.ratioIm, m.ratioRe) * 180.0 / M_PI, 2);
    } else {
      // Z = R_CAL * ratio / ratio_cal
      double hMag2 = calRe[ i ] * calRe[ i ] + calIm[ i ] * calIm[ i ];
      if (hMag2 < 1e-18) hMag2 = 1e-18;
      double zr = (m.ratioRe * calRe[ i ] + m.ratioIm * calIm[ i ]) / hMag2;
      double zi = (m.ratioIm * calRe[ i ] - m.ratioRe * calIm[ i ]) / hMag2;
      double zMag = (double)R_CAL_OHMS * sqrt(zr * zr + zi * zi);
      double zPh = atan2(zi, zr) * 180.0 / M_PI;
      magZ[ i ] = (float)zMag;
      phaseDeg[ i ] = (float)zPh;
      Serial.print(FREQS[ i ], 0);
      Serial.print(",");
      Serial.print(zMag, 2);
      Serial.print(",");
      Serial.print(zPh, 2);
    }
    Serial.print(",");
    Serial.print(m.spreadPct, 2);
    Serial.print(",");
    Serial.print(m.spreadDeg, 2);
    Serial.print(",");
    Serial.println(m.flags);

    uiSweepStep(i);                         // live progress / graph after every point
  }
  return failed;
}

// =====================================================================
// Build cos/sin tables (Q15) for M samples per period; each table sums to exactly 0,
// so any DC level in the ADC data cancels exactly.
static void buildLut(uint16_t M) {
  int32_t sc = 0, ss = 0;
  for (uint16_t k = 0; k < M; k++) {
    float th = 2.0f * PI * (float)k / (float)M;
    lutC[ k ] = (int16_t)lroundf(32767.0f * cosf(th));
    lutS[ k ] = (int16_t)lroundf(32767.0f * sinf(th));
    sc += lutC[ k ];
    ss += lutS[ k ];
  }
  for (uint16_t k = 0; sc != 0 && k < M; k++) { if (sc > 0) { lutC[ k ]--; sc--; } else { lutC[ k ]++; sc++; } }
  for (uint16_t k = 0; ss != 0 && k < M; k++) { if (ss > 0) { lutS[ k ]--; ss--; } else { lutS[ k ]++; ss++; } }
}

static void buildDac(uint16_t N, float amp) {
  float a = amp * DAC_FULLSCALE;
  for (uint16_t n = 0; n < N; n++) {
    float s = sinf(2.0f * PI * (float)n / (float)N);
    dacBuf[ n ] = (uint16_t)((float)DAC_CENTER + a * s + 0.5f);   // n = 0 -> exactly DAC_CENTER
  }
}

// Start the DAC sine. Same register sequence as the original working sketch.
static void dacStartDrive(uint16_t N) {
  TIM6->CR1 &= ~TIM_CR1_CEN;
  DMA1_Stream5->CR &= ~DMA_SxCR_EN;
  while (DMA1_Stream5->CR & DMA_SxCR_EN) {}
  DMA1->HIFCR = 0x0F7D0F7DUL;

  DMA1_Stream5->CR = (7U << 25) | (1U << 16) | (1U << 13) | (1U << 11) | (1U << 10) | (1U << 8) | (1U << 6);
  DMA1_Stream5->NDTR = N;
  DMA1_Stream5->PAR = (uint32_t)&(DAC->DHR12R1);
  DMA1_Stream5->M0AR = (uint32_t)dacBuf;
  DMA1_Stream5->CR |= DMA_SxCR_EN;

  DAC->CR = (DAC->CR & 0xFFFF0000UL) | DAC_CR_EN1 | DAC_CR_TEN1 | DAC_CR_DMAEN1;
  TIM6->CNT = 0;
  TIM6->CR1 |= TIM_CR1_CEN;
}

// Stop the sine exactly at its zero crossing (DOR = centre) so the 1 uF blocking
// capacitor sees no step.
static void dacSoftStop(uint16_t N) {
  uint32_t guard = 300000UL;
  noInterrupts();
  while (DMA1_Stream5->NDTR != (uint32_t)(N - 2) && --guard) {}
  TIM6->CR1 &= ~TIM_CR1_CEN;
  interrupts();
  DAC->CR = (DAC->CR & 0xFFFF0000UL) | DAC_CR_EN1;  // TEN1 = 0, DMAEN1 = 0
  DAC->DHR12R1 = DAC_CENTER;
  DMA1_Stream5->CR &= ~DMA_SxCR_EN;
  while (DMA1_Stream5->CR & DMA_SxCR_EN) {}
}

// =====================================================================
// One lock-in capture of CAPTURE_SAMPLES simultaneous V/I samples.
static bool captureBlock(uint16_t M, Block &b) {
  const uint32_t NS = CAPTURE_SAMPLES;
  int64_t  vc = 0, vs = 0, ic = 0, is = 0;
  uint64_t svv = 0, sii = 0;
  uint32_t sv = 0, si = 0;
  uint32_t vmin = 4095, vmax = 0, imin = 4095, imax = 0;
  uint32_t k = 0;
  uint32_t iCross = 0, prevI = 0;
  bool ok = true;

  TIM2->CR1 &= ~TIM_CR1_CEN;
  ADC2->SQR3 = adc2Channel;
  volatile uint32_t d1 = ADC1->DR;
  volatile uint32_t d2 = ADC2->DR;
  (void)d1; (void)d2;
  ADC1->SR = 0;
  ADC2->SR = 0;
  TIM2->CNT = 0;
  TIM2->SR = 0;

  noInterrupts();
  TIM2->CR1 |= TIM_CR1_CEN;
  uint32_t to = 100000UL;
  while (!(TIM2->SR & TIM_SR_UIF)) { if (--to == 0) { ok = false; break; } }
  TIM2->SR = 0;
  uint32_t t0 = DWT->CYCCNT;
  uint32_t tEnd = t0;

  if (ok) {
    for (uint32_t n = 0; n < NS; n++) {
      uint32_t g = 3000;
      while (!(ADC1->SR & ADC_SR_EOC)) { if (--g == 0) { ok = false; break; } }
      if (!ok) break;
      g = 3000;
      while (!(ADC2->SR & ADC_SR_EOC)) { if (--g == 0) { ok = false; break; } }
      if (!ok) break;
      uint32_t v = ADC1->DR & 0xFFFu;
      uint32_t i = ADC2->DR & 0xFFFu;
      int32_t c = lutC[ k ];
      int32_t s = lutS[ k ];
      if (++k == M) k = 0;
      vc += (int32_t)v * c;
      vs += (int32_t)v * s;
      ic += (int32_t)i * c;
      is += (int32_t)i * s;
      if (prevI < 1760 && i > 1960) iCross++;   // hysteresis: ignores noise chatter
      prevI = i;
      sv += v;
      si += i;
      svv += (uint64_t)(v * v);
      sii += (uint64_t)(i * i);
      if (v < vmin) vmin = v;
      if (v > vmax) vmax = v;
      if (i < imin) imin = i;
      if (i > imax) imax = i;
    }
    tEnd = DWT->CYCCNT;
  }
  b.ovr = ((ADC1->SR | ADC2->SR) & ADC_SR_OVR) != 0;
  TIM2->CR1 &= ~TIM_CR1_CEN;
  interrupts();

  if (!ok) return false;

  const double scale = 2.0 / (32767.0 * (double)NS);
  b.vRe = (double)vc * scale;
  b.vIm = -(double)vs * scale;
  b.iRe = (double)ic * scale;
  b.iIm = -(double)is * scale;
  b.vMean = (double)sv / NS;
  b.iMean = (double)si / NS;
  double vv = (double)svv / NS - b.vMean * b.vMean;
  double ii = (double)sii / NS - b.iMean * b.iMean;
  b.vRms = sqrt(vv > 0 ? vv : 0);
  b.iRms = sqrt(ii > 0 ? ii : 0);
  b.vMin = vmin; b.vMax = vmax; b.iMin = imin; b.iMax = imax;
  b.cycles = tEnd - t0;
  b.iCross = iCross;
  return true;
}

// =====================================================================
// Measure V/I at one frequency, `repeats` back-to-back captures, auto-reducing drive if the ADC clips.
static bool measureFreq(int idx, int repeats, Meas &m) {
  const uint16_t N = DAC_N[ idx ];
  const uint16_t M = N / 2;
  if (repeats > MAX_REPEATS) repeats = MAX_REPEATS;
  Block blk[ MAX_REPEATS ];
  float amp = DRIVE_AMP_START;
  uint8_t flags = 0;
  const double expectCycles = (double)HAL_RCC_GetHCLKFreq() * ((double)CAPTURE_SAMPLES * 2e-6);

  buildLut(M);

  for (int attempt = 0; attempt < 4; attempt++) {
    flags = 0;
    buildDac(N, amp);
    dacStartDrive(N);
    delay((idx == 0 && attempt == 0) ? SETTLE_FIRST_MS : SETTLE_MS);

    for (int r = 0; r < repeats; r++) {
      if (!captureBlock(M, blk[ r ])) {
        dacSoftStop(N);
        m.flags = F_TIMEOUT;
        m.drive = amp;
        return false;
      }
      Block &b = blk[ r ];
      if (b.vMin < CLIP_LO || b.vMax > CLIP_HI || b.iMin < CLIP_LO || b.iMax > CLIP_HI) flags |= F_CLIP;
      if (b.ovr) flags |= F_OVR;
      double tr = (double)b.cycles / expectCycles;
      if (tr < 0.995 || tr > 1.005) flags |= F_TIMING;

      if (verboseMode) {
        double iA = sqrt(b.iRe * b.iRe + b.iIm * b.iIm);
        double vA = sqrt(b.vRe * b.vRe + b.vIm * b.vIm);
        double dPh = wrap180((atan2(b.vIm, b.vRe) - atan2(b.iIm, b.iRe)) * 180.0 / M_PI);
        Serial.print("   r"); Serial.print(r);
        Serial.print(" I="); Serial.print(iA, 1);
        Serial.print(" V="); Serial.print(vA, 2);
        Serial.print(" dPh="); Serial.print(dPh, 2);
        Serial.print(" | Imean="); Serial.print(b.iMean, 0);
        Serial.print(" Vmean="); Serial.print(b.vMean, 0);
        Serial.print(" Irms="); Serial.print(b.iRms, 1);
        Serial.print(" Vrms="); Serial.print(b.vRms, 1);
        Serial.print(" I["); Serial.print(b.iMin); Serial.print(","); Serial.print(b.iMax);
        Serial.print("] V["); Serial.print(b.vMin); Serial.print(","); Serial.print(b.vMax);
        Serial.print("] t="); Serial.println(tr, 4);
      }
    }
    dacSoftStop(N);
    if (!(flags & F_CLIP)) break;
    amp *= 0.6f;                      // clipped: retry with less drive
  }

  // complex ratio V/I per capture, then average
  double rr[ MAX_REPEATS ], ri[ MAX_REPEATS ];
  double sRe = 0, sIm = 0, iAmpSum = 0, vAmpSum = 0;
  for (int r = 0; r < repeats; r++) {
    Block &b = blk[ r ];
    double den = b.iRe * b.iRe + b.iIm * b.iIm;
    if (den < 1e-9) den = 1e-9;
    rr[ r ] = (b.vRe * b.iRe + b.vIm * b.iIm) / den;
    ri[ r ] = (b.vIm * b.iRe - b.vRe * b.iIm) / den;
    sRe += rr[ r ];
    sIm += ri[ r ];
    iAmpSum += sqrt(den);
    vAmpSum += sqrt(b.vRe * b.vRe + b.vIm * b.vIm);
  }
  double mRe = sRe / repeats, mIm = sIm / repeats;
  double mMag = sqrt(mRe * mRe + mIm * mIm);
  if (mMag < 1e-12) mMag = 1e-12;
  double maxPct = 0, maxDeg = 0;
  for (int r = 0; r < repeats; r++) {
    double pct = sqrt((rr[ r ] - mRe) * (rr[ r ] - mRe) + (ri[ r ] - mIm) * (ri[ r ] - mIm)) / mMag * 100.0;
    double ang = atan2(ri[ r ] * mRe - rr[ r ] * mIm, rr[ r ] * mRe + ri[ r ] * mIm) * 180.0 / M_PI;
    if (pct > maxPct) maxPct = pct;
    if (fabs(ang) > maxDeg) maxDeg = fabs(ang);
  }

  m.ratioRe = mRe;
  m.ratioIm = mIm;
  m.spreadPct = maxPct;
  m.spreadDeg = maxDeg;
  m.iAmp = iAmpSum / repeats;
  m.vAmp = vAmpSum / repeats;
  m.drive = amp;
  if (m.iAmp < MIN_I_AMP_COUNTS) flags |= F_OPEN;
  if (repeats > 1 && (maxPct > NOISY_PCT || maxDeg > NOISY_DEG)) flags |= F_NOISY;
  m.flags = flags;
  return true;
}

// =====================================================================
static void initAnalogPeripherals() {
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_DAC_CLK_ENABLE();
  __HAL_RCC_ADC1_CLK_ENABLE();
  __HAL_RCC_ADC2_CLK_ENABLE();
  __HAL_RCC_DMA1_CLK_ENABLE();
  __HAL_RCC_TIM6_CLK_ENABLE();
  __HAL_RCC_TIM2_CLK_ENABLE();

  GPIO_InitTypeDef GPIO_InitStruct = { 0 };
  GPIO_InitStruct.Pin = GPIO_PIN_0 | GPIO_PIN_1 | GPIO_PIN_4;
  GPIO_InitStruct.Mode = GPIO_MODE_ANALOG;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  // CPU cycle counter, used to verify the capture really takes 100.0 ms
  CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
  DWT->CYCCNT = 0;
  DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;

  uint32_t pclk1 = HAL_RCC_GetPCLK1Freq();
  uint32_t timClk = ((RCC->CFGR & RCC_CFGR_PPRE1) != 0) ? (pclk1 * 2) : pclk1;
  Serial.print("HCLK="); Serial.print(HAL_RCC_GetHCLKFreq());
  Serial.print(" PCLK1="); Serial.print(pclk1);
  Serial.print(" TIMCLK="); Serial.println(timClk);

  TIM6->CR1 = 0;
  TIM6->PSC = 0;
  TIM6->ARR = (timClk / 1000000UL) - 1;   // 1 MS/s DAC update
  TIM6->CR2 = (2U << 4);                  // TRGO = update
  TIM6->EGR = TIM_EGR_UG;

  TIM2->CR1 = 0;
  TIM2->PSC = 0;
  TIM2->ARR = (timClk / 500000UL) - 1;    // 500 kS/s ADC trigger
  TIM2->CR2 = (2U << 4);                  // TRGO = update
  TIM2->EGR = TIM_EGR_UG;

  // Independent mode, ADCCLK = PCLK2/4 (22.5 MHz); ADC1 and ADC2 both start on TIM2 TRGO
  ADC->CCR = (1U << 16);

  ADC1->CR1 = 0;
  ADC1->CR2 = (1U << 28) | (6U << 24);    // EXTEN = rising, EXTSEL = 0110 (TIM2 TRGO)
  ADC1->SQR1 = 0;
  ADC1->SQR3 = 0;                         // PA0 = V
  ADC1->SMPR2 = (1U << 0);                // 15 cycles -> 1.2 us conversion < 2.0 us period

  ADC2->CR1 = 0;
  ADC2->CR2 = (1U << 28) | (6U << 24);
  ADC2->SQR1 = 0;
  ADC2->SQR3 = 1;                         // PA1 = I
  ADC2->SMPR2 = (1U << 3) | (1U << 12);  // 15 cycles on ch1 (PA1) and ch4 (PA4)

  ADC1->CR2 |= ADC_CR2_ADON;
  ADC2->CR2 |= ADC_CR2_ADON;
  delay(5);
}