/*
 * Breadcrumbs - drop a GPS pin, walk away for hours, get pointed back to it.
 *
 * Board: Waveshare RP2350-Zero  (Tools > Board > Raspberry Pi Pico/RP2040/RP2350)
 * Panel: SSD1306 128x32, 0.91"
 *
 * Wiring:
 *   OLED VCC -> 3V3      COMPASS VCC -> 3V3     GPS VCC -> 3V3
 *   OLED GND -> GND      COMPASS GND -> GND     GPS GND -> GND
 *   OLED SDA -> GP4      COMPASS SDA -> GP4     GPS TX  -> GP1
 *   OLED SCL -> GP5      COMPASS SCL -> GP5     GPS RX  -> not connected
 *
 *   BUTTON A -> GP2 and GND       BUTTON B -> GP3 and GND
 *   BUZZER + -> GP6               BUZZER - -> GND
 *
 *   The buzzer must be PASSIVE - tone() sets the pitch, and an active one has
 *   its own oscillator and would ignore it, beeping at one fixed frequency.
 *
 * IMPORTANT board setting:
 *   Tools > Flash Size > "4MB (Sketch: 1MB, FS: 3MB)"
 *   Without a filesystem partition there is nowhere to log and LittleFS will
 *   refuse to mount. The sketch is ~124KB, so 1MB of program space is plenty.
 *
 * Controls - B walks the screens, A does whatever the current screen offers:
 *   B tap        next screen
 *   B hold       jump back to HOME
 *   A tap        context action   (see the table below)
 *   A hold       context secondary
 *   A + B hold   compass calibration
 *
 *     HOME    tap: reset trip distance
 *     NAV     tap: next slot
 *     SLOTS   tap: save here to selected slot     hold: clear it
 *     SATS    -
 *     LOG     tap: start/stop recording           hold: next interval
 *     SET     tap: move cursor                    hold: do the selected thing
 *
 * Libraries to install (Sketch > Include Library > Manage Libraries):
 *   U8g2          by oliver
 *   TinyGPSPlus   by Mikal Hart
 * EEPROM and LittleFS ship with the arduino-pico core. The compass is driven
 * with raw I2C here, so it needs no library at all.
 */

#include <Arduino.h>
#include <Wire.h>
#include <U8g2lib.h>
#include <TinyGPSPlus.h>
#include <EEPROM.h>
#include <LittleFS.h>
#include <math.h>

// ---------------------------------------------------------------- config ---

U8G2_SSD1306_128X32_UNIVISION_F_HW_I2C display(U8G2_R0, U8X8_PIN_NONE);

static const uint8_t PIN_SDA     = 4;
static const uint8_t PIN_SCL     = 5;
static const uint8_t PIN_GPS_RX  = 1;   // into the RP2350, from the GPS TX pin
static const uint8_t PIN_GPS_TX  = 0;   // unused, but UART0 claims the pair
static const uint8_t PIN_BTN_A   = 2;
static const uint8_t PIN_BTN_B   = 3;
static const uint8_t PIN_BUZZ    = 6;

static const uint8_t  NUM_SLOTS     = 3;
static const float    WALKING_MPS   = 1.2f;  // above this, trust GPS heading
static const uint16_t LONG_PRESS_MS = 700;
static const uint16_t BOTH_HOLD_MS  = 2000;
static const uint16_t CAL_SECONDS   = 25;

// Trip distance gates. A receiver sitting still still wanders, and without
// these two the trip counter climbs all night while the thing is on a shelf.
static const double TRIP_MIN_STEP_M = 3.0;
static const float  TRIP_MIN_MPS    = 0.25f;

// I2C addresses. GY-271 boards ship with one of three different chips on them,
// so we probe for all of them and adapt rather than guessing.
// Note: boards sold as "GY-271 QMC5883L" now routinely ship a QMC5883P
// instead - different address, different register map, identical silkscreen.
// Verified on this build: chip ID reg 0x00 reads 0x80 at address 0x2C.
static const uint8_t ADDR_QMC5883P = 0x2C;
static const uint8_t ADDR_QMC5883L = 0x0D;
static const uint8_t ADDR_HMC5883L = 0x1E;

static const uint16_t LOG_INTERVALS[] = {1, 3, 5, 10, 30, 60, 300, 600, 1800, 3600};
static const char *LOG_LABELS[]       = {"1s","3s","5s","10s","30s","1m","5m","10m","30m","1h"};
static const uint8_t NUM_INTERVALS    = sizeof(LOG_INTERVALS) / sizeof(LOG_INTERVALS[0]);

// The track file is a fixed-size ring of 20-byte records that overwrites its
// oldest entry once full. 100k records is 2MB inside a 3MB partition - the
// spare third is deliberate, because LittleFS needs free blocks to copy into
// and spends a few percent of the file on its own block pointers. That buys
// 5.8 days at a 5 second interval, or 28 hours at 1.
static const char    *TRACK_PATH    = "/track.bin";
static const uint32_t RING_RECORDS  = 100000;
static const uint8_t  FLUSH_EVERY   = 10;

// ------------------------------------------------------------- timezones ---

// The continental US only, which is what this is for. Zone edges are political
// and jagged, so the longitude bands below are wrong within roughly 50 miles of
// a boundary - western Texas, Indiana, the Dakotas, the Florida panhandle,
// Malheur County Oregon. That is what the manual override on SET is for.
struct Zone {
  int8_t      offset;   // hours from UTC, standard time
  bool        usesDst;
  const char *stdName;
  const char *dstName;
};
static const Zone ZONES[] = {
  {  -5, true,  "EST",  "EDT"  },
  {  -6, true,  "CST",  "CDT"  },
  {  -7, true,  "MST",  "MDT"  },
  {  -7, false, "MST",  "MST"  },   // Arizona, which skips DST entirely
  {  -8, true,  "PST",  "PDT"  },
  {  -9, true,  "AKST", "AKDT" },
  { -10, false, "HST",  "HST"  },
};
static const uint8_t NUM_ZONES = sizeof(ZONES) / sizeof(ZONES[0]);

// ----------------------------------------------------------------- state ---

TinyGPSPlus gps;

enum MagType { MAG_NONE, MAG_QMCP, MAG_QMC, MAG_HMC };
static MagType magType = MAG_NONE;

struct Slot {
  bool   used;
  double lat;
  double lon;
};

// Everything that has to survive a power cut, in one blob. The core has no
// Preferences library, so this goes straight into flash-backed EEPROM.
struct Config {
  uint32_t magic;
  Slot     slots[NUM_SLOTS];
  uint8_t  activeSlot;
  float    magOffX, magOffY, magSclX, magSclY;
  double   alignSin, alignCos;
  uint32_t alignN;
  int8_t   tzOverride;    // -1 means work it out from the coordinates
  uint8_t  syncBeep;      // chirp on every SD write, for bench testing
  uint8_t  buzzerOn;
  uint8_t  logInterval;   // index into LOG_INTERVALS
};
static const uint32_t CONFIG_MAGIC = 0x43484B33;  // 'CHK3'
static Config cfg;
// EEPROM.begin() below reserves this much; put()/get() would silently run off
// the end of the buffer if Config ever outgrew it.
static_assert(sizeof(Config) <= 512, "Config no longer fits the EEPROM buffer");

static float headingOffset = 0;

// Alignment settles after the first straight walk and then barely moves, so
// persisting it on a fixed cadence would rewrite identical bytes forever.
// EEPROM here is emulated on flash - one fixed sector, no wear levelling, and
// a finite number of erases - so we only commit when the value has genuinely
// shifted, and never more often than this.
static const uint32_t ALIGN_SAVE_MS  = 300000UL;   // 5 minutes
static const float    ALIGN_SAVE_DEG = 1.0f;
static float    savedOffset  = 0;
static uint32_t lastAlignSave = 0;

// Trip odometer, RAM only - it is a "since boot" number by definition.
static double   tripM = 0;
static double   tripLat = 0, tripLon = 0;
static bool     tripStarted = false;

// Belongs with the buzzer code further down, but it appears in a function
// signature and the .ino preprocessor hoists generated prototypes above the
// first function definition - so the type has to be declared before that point.
struct Note { uint16_t freq; uint16_t ms; };

// One logged fix, packed to exactly 20 bytes. Coordinates are kept as integers
// scaled by 1e7 rather than floats: that is ~1cm of resolution and it is exact,
// where a 32-bit float only carries about 7 significant digits and would start
// losing metres at three-digit longitudes.
struct __attribute__((packed)) Rec {
  uint32_t utc;      // seconds since 1970, and the ring's ordering key
  int32_t  lat;      // degrees * 1e7
  int32_t  lon;      // degrees * 1e7
  int16_t  altFt;
  uint16_t speed;    // mph * 100
  uint16_t course;   // degrees * 10
  uint8_t  sats;
  uint8_t  hdop;     // hdop * 10, saturating at 25.5
};
static_assert(sizeof(Rec) == 20, "Rec must stay 20 bytes - capacity maths assumes it");

enum Screen { SCR_HOME, SCR_NAV, SCR_SLOTS, SCR_SATS, SCR_LOG, SCR_SET, SCR_COUNT };
static uint8_t screen = SCR_HOME;

// SET holds more entries than the four-row panel can show at once, so the
// cursor scrolls a three-row window over them.
enum { SET_TZ, SET_SYNCBEEP, SET_BUZZER, SET_DUMP, SET_ERASE, SET_ITEMS };
static uint8_t setCursor = 0;
static uint8_t setTop    = 0;
static uint32_t eraseArmedUntil = 0;

static char     toast[26] = "";
static uint32_t toastUntil = 0;

// Log state. ringHead is the slot the next record goes into; once ringFull is
// set it is also the slot holding the oldest record still on the device.
static bool     fsReady   = false;
static bool     logging   = false;
static uint32_t ringHead  = 0;
static bool     ringFull  = false;
static uint32_t lastLogAt = 0;
static uint8_t  sinceFlush = 0;
static File     trackFile;

static bool hadFix = false;

// --------------------------------------------------------------- buttons ---

struct Button {
  uint8_t  pin;
  bool     down;         // debounced state
  bool     raw;
  uint32_t changedAt;
  uint32_t downAt;
  bool     longFired;
  bool     tapEvent;
  bool     longEvent;
};
static Button btnA = {PIN_BTN_A};
static Button btnB = {PIN_BTN_B};

static void buttonUpdate(Button &b, uint32_t now) {
  b.tapEvent = false;
  b.longEvent = false;

  bool raw = (digitalRead(b.pin) == LOW);  // pull-up: pressed reads LOW
  if (raw != b.raw) {
    b.raw = raw;
    b.changedAt = now;
  }
  // 25ms of a steady reading before we believe it. Mechanical contacts bounce.
  if (now - b.changedAt > 25 && raw != b.down) {
    b.down = raw;
    if (b.down) {
      b.downAt = now;
      b.longFired = false;
    } else if (!b.longFired) {
      b.tapEvent = true;   // released before it became a hold
    }
  }
  if (b.down && !b.longFired && now - b.downAt > LONG_PRESS_MS) {
    b.longFired = true;
    b.longEvent = true;    // fires once, while still held
  }
}

static void say(const char *msg) {
  strncpy(toast, msg, sizeof(toast) - 1);
  toast[sizeof(toast) - 1] = 0;
  toastUntil = millis() + 2000;
}

// --------------------------------------------------------------- buzzer ---

// Non-blocking, because tone() with a delay() would stall the GPS reader and we
// would drop NMEA sentences. Everything is a short note list - a plain repeated
// beep is just a list with rests in it - so the arrival fanfare needs no
// special case. A note with freq 0 is a rest. (struct Note is declared up in
// the state section; see the comment there for why.)
static const uint8_t BZ_MAX = 8;
static Note     bzNotes[BZ_MAX];
static uint8_t  bzCount = 0, bzIdx = 0;
static bool     bzPlaying = false;
static uint32_t bzNextAt = 0;

static bool buzzerBusy() { return bzPlaying || bzIdx < bzCount; }

static void buzzerStop() {
  noTone(PIN_BUZZ);
  bzPlaying = false;
  bzCount = bzIdx = 0;
  bzNextAt = 0;
}

static void playNotes(const Note *n, uint8_t count) {
  if (!cfg.buzzerOn) return;
  if (count > BZ_MAX) count = BZ_MAX;
  memcpy(bzNotes, n, count * sizeof(Note));
  bzCount = count;
  bzIdx = 0;
  bzPlaying = false;
  bzNextAt = 0;
}

static void beep(uint16_t freq, uint16_t onMs, uint16_t offMs, uint8_t times) {
  Note n[BZ_MAX];
  uint8_t c = 0;
  for (uint8_t i = 0; i < times && c < BZ_MAX; i++) {
    n[c++] = {freq, onMs};
    if (offMs && i + 1 < times && c < BZ_MAX) n[c++] = {0, offMs};
  }
  playNotes(n, c);
}

static void buzzerUpdate(uint32_t now) {
  if (!buzzerBusy()) return;
  if (bzNextAt != 0 && now < bzNextAt) return;   // current note still running

  if (bzIdx >= bzCount) {                        // last note just finished
    noTone(PIN_BUZZ);
    bzPlaying = false;
    return;
  }
  Note &n = bzNotes[bzIdx++];
  if (n.freq) tone(PIN_BUZZ, n.freq); else noTone(PIN_BUZZ);
  bzPlaying = true;
  bzNextAt = now + n.ms;
}

// ----------------------------------------------------------- persistence ---

static void saveConfig() {
  EEPROM.put(0, cfg);
  EEPROM.commit();
}

static void loadConfig() {
  EEPROM.begin(512);
  EEPROM.get(0, cfg);
  if (cfg.magic != CONFIG_MAGIC) {
    memset(&cfg, 0, sizeof(cfg));
    cfg.magic       = CONFIG_MAGIC;
    cfg.magSclX     = 1;
    cfg.magSclY     = 1;
    cfg.tzOverride  = -1;
    cfg.buzzerOn    = 1;
    cfg.syncBeep    = 0;
    cfg.logInterval = 2;   // 10s
    saveConfig();
  }
  if (cfg.activeSlot >= NUM_SLOTS)     cfg.activeSlot = 0;
  if (cfg.logInterval >= NUM_INTERVALS) cfg.logInterval = 2;
  if (cfg.alignN > 0) headingOffset = degrees(atan2(cfg.alignSin, cfg.alignCos));
  savedOffset = headingOffset;
}

// --------------------------------------------------------------- compass ---

static bool i2cPresent(uint8_t addr) {
  Wire.beginTransmission(addr);
  return Wire.endTransmission() == 0;
}

static void regWrite(uint8_t addr, uint8_t reg, uint8_t val) {
  Wire.beginTransmission(addr);
  Wire.write(reg);
  Wire.write(val);
  Wire.endTransmission();
}

// One register, with a real success flag. The QMC5883P is read a byte at a
// time here rather than as a burst because that is the access pattern that was
// actually verified working on this hardware.
static bool regRead(uint8_t addr, uint8_t reg, uint8_t &out) {
  Wire.beginTransmission(addr);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(addr, (uint8_t)1) != 1) return false;
  out = Wire.read();
  return true;
}

static void compassBegin() {
  uint8_t id;
  if (i2cPresent(ADDR_QMC5883P) && regRead(ADDR_QMC5883P, 0x00, id) && id == 0x80) {
    magType = MAG_QMCP;
    regWrite(ADDR_QMC5883P, 0x0A, 0x80); delay(20);  // soft reset
    regWrite(ADDR_QMC5883P, 0x29, 0x06);             // set/reset mode, per QST
    regWrite(ADDR_QMC5883P, 0x0B, 0x08);             // 8 gauss range
    regWrite(ADDR_QMC5883P, 0x0A, 0xC3); delay(20);  // normal, 200Hz, OSR 8
  } else if (i2cPresent(ADDR_QMC5883L)) {
    magType = MAG_QMC;
    regWrite(ADDR_QMC5883L, 0x0B, 0x01);  // SET/RESET period, datasheet says 0x01
    // 0x09: OSR 512 | range 8G | 50Hz | continuous
    regWrite(ADDR_QMC5883L, 0x09, 0x15);
  } else if (i2cPresent(ADDR_HMC5883L)) {
    magType = MAG_HMC;
    regWrite(ADDR_HMC5883L, 0x00, 0x70);  // 8 samples averaged, 15Hz
    regWrite(ADDR_HMC5883L, 0x01, 0xA0);  // gain
    regWrite(ADDR_HMC5883L, 0x02, 0x00);  // continuous
  } else {
    magType = MAG_NONE;
  }
}

// Raw magnetometer read. Returns false if the chip did not answer.
static bool compassRaw(float &x, float &y) {
  if (magType == MAG_NONE) return false;

  if (magType == MAG_QMCP) {
    uint8_t xl, xh, yl, yh;
    if (!regRead(ADDR_QMC5883P, 0x01, xl)) return false;
    if (!regRead(ADDR_QMC5883P, 0x02, xh)) return false;
    if (!regRead(ADDR_QMC5883P, 0x03, yl)) return false;
    if (!regRead(ADDR_QMC5883P, 0x04, yh)) return false;
    x = (int16_t)(xl | (xh << 8));   // little-endian, like the QMC5883L
    y = (int16_t)(yl | (yh << 8));
    return true;
  }

  if (magType == MAG_QMC) {
    Wire.beginTransmission(ADDR_QMC5883L);
    Wire.write(0x00);
    if (Wire.endTransmission(false) != 0) return false;
    if (Wire.requestFrom((uint8_t)ADDR_QMC5883L, (uint8_t)6) != 6) return false;
    int16_t rx = Wire.read() | (Wire.read() << 8);   // QMC is little-endian
    int16_t ry = Wire.read() | (Wire.read() << 8);
    Wire.read(); Wire.read();                        // Z, unused without tilt data
    x = rx; y = ry;
    return true;
  }

  Wire.beginTransmission(ADDR_HMC5883L);
  Wire.write(0x03);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom((uint8_t)ADDR_HMC5883L, (uint8_t)6) != 6) return false;
  int16_t rx = (Wire.read() << 8) | Wire.read();     // HMC is big-endian, X Z Y
  Wire.read(); Wire.read();                          // Z
  int16_t ry = (Wire.read() << 8) | Wire.read();
  x = rx; y = ry;
  return true;
}

// Corrected heading in degrees, or -1 if unavailable.
static float compassHeading() {
  float x, y;
  if (!compassRaw(x, y)) return -1;
  x = (x - cfg.magOffX) * cfg.magSclX;
  y = (y - cfg.magOffY) * cfg.magSclY;
  float h = degrees(atan2f(y, x)) + headingOffset;
  return fmodf(h + 3600.0f, 360.0f);
}

// ------------------------------------------------------------- geo maths ---

static double distanceM(double lat1, double lon1, double lat2, double lon2) {
  const double R = 6371000.0;
  double p1 = radians(lat1), p2 = radians(lat2);
  double dp = radians(lat2 - lat1), dl = radians(lon2 - lon1);
  double a = sin(dp / 2) * sin(dp / 2) +
             cos(p1) * cos(p2) * sin(dl / 2) * sin(dl / 2);
  return R * 2 * atan2(sqrt(a), sqrt(1 - a));
}

static double bearingDeg(double lat1, double lon1, double lat2, double lon2) {
  double p1 = radians(lat1), p2 = radians(lat2), dl = radians(lon2 - lon1);
  double y = sin(dl) * cos(p2);
  double x = cos(p1) * sin(p2) - sin(p1) * cos(p2) * cos(dl);
  double b = degrees(atan2(y, x));
  return fmod(b + 360.0, 360.0);
}

static const char *CARD16[] = {
  "N","NNE","NE","ENE","E","ESE","SE","SSE",
  "S","SSW","SW","WSW","W","WNW","NW","NNW"
};
static const char *cardinal(float deg) {
  return CARD16[(int)((deg + 11.25f) / 22.5f) % 16];
}

// Feet under a tenth of a mile, miles above it. Pacing off 300 feet is useful,
// "0.06mi" is not.
static void fmtDist(double m, char *buf, size_t n) {
  double mi = m / 1609.344;
  if (mi < 0.1) snprintf(buf, n, "%dft", (int)lround(m * 3.28084));
  else          snprintf(buf, n, "%.2fmi", mi);
}

static bool haveFix() {
  return gps.location.isValid() && gps.location.age() < 5000;
}

// ------------------------------------------------------------------ time ---

// Days since 1970-01-01 from a civil date, and back again. Needed because
// applying a negative UTC offset rolls the date backwards and the screen would
// otherwise show tomorrow's date all evening.
static long daysFromCivil(int y, unsigned m, unsigned d) {
  y -= m <= 2;
  long     era = (y >= 0 ? y : y - 399) / 400;
  unsigned yoe = (unsigned)(y - era * 400);
  unsigned doy = (153 * (m + (m > 2 ? -3 : 9)) + 2) / 5 + d - 1;
  unsigned doe = yoe * 365 + yoe / 4 - yoe / 100 + doy;
  return era * 146097L + (long)doe - 719468L;
}

static void civilFromDays(long z, int &y, unsigned &m, unsigned &d) {
  z += 719468L;
  long     era = (z >= 0 ? z : z - 146096) / 146097;
  unsigned doe = (unsigned)(z - era * 146097);
  unsigned yoe = (doe - doe / 1460 + doe / 36524 - doe / 146096) / 365;
  long     yy  = (long)yoe + era * 400;
  unsigned doy = doe - (365 * yoe + yoe / 4 - yoe / 100);
  unsigned mp  = (5 * doy + 2) / 153;
  d = doy - (153 * mp + 2) / 5 + 1;
  m = mp + (mp < 10 ? 3 : -9);
  y = (int)(yy + (m <= 2));
}

// GPS satellites send the date as a 10-bit week counter that wraps every 1024
// weeks - about 19.6 years, most recently in April 2019. Receivers with the
// well-known rollover bug report every date exactly that far in the past, and
// they do it permanently rather than occasionally. So the fix is to add the
// missing cycles back, not to discard the fix: discarding would mean such a
// receiver logged nothing at all, forever.
static const long ROLLOVER_DAYS = 7168L;   // 1024 weeks

// UTC seconds since 1970, rollover-corrected. False if the date is unusable
// even after correction, which is the only case worth refusing to log.
static bool gpsUtcSeconds(long &secs) {
  if (!gps.date.isValid() || !gps.time.isValid()) return false;

  long days    = daysFromCivil(gps.date.year(), gps.date.month(), gps.date.day());
  long minDays = daysFromCivil(2020, 1, 1);
  for (uint8_t i = 0; i < 2 && days < minDays; i++) days += ROLLOVER_DAYS;
  if (days < minDays) return false;

  secs = days * 86400L + gps.time.hour() * 3600L
                       + gps.time.minute() * 60L + gps.time.second();
  return true;
}

// Sakamoto. 0 = Sunday.
static int dayOfWeek(int y, int m, int d) {
  static const int t[] = {0,3,2,5,0,3,5,1,4,6,2,4};
  if (m < 3) y -= 1;
  return (y + y/4 - y/100 + y/400 + t[m-1] + d) % 7;
}

// US rule since 2007: second Sunday in March to first Sunday in November,
// switching at 2am local. Deterministic from the date, so no table needed.
static bool isUsDst(int y, unsigned m, unsigned d, int hour) {
  if (m < 3 || m > 11) return false;
  if (m > 3 && m < 11) return true;
  if (m == 3) {
    int firstSun  = 1 + ((7 - dayOfWeek(y, 3, 1)) % 7);
    int secondSun = firstSun + 7;
    if ((int)d > secondSun) return true;
    return ((int)d == secondSun && hour >= 2);
  }
  int firstSun = 1 + ((7 - dayOfWeek(y, 11, 1)) % 7);
  if ((int)d < firstSun) return true;
  return ((int)d == firstSun && hour < 2);
}

static uint8_t zoneFromCoords(double lat, double lon) {
  if (lat >= 18.0 && lat <= 23.0 && lon >= -161.0 && lon <= -154.0) return 6;  // Hawaii
  if (lon <= -129.0) return 5;                                                 // Alaska
  if (lat >= 31.3 && lat <= 37.05 && lon >= -114.85 && lon <= -109.0) return 3;// Arizona
  if (lon >= -82.5)  return 0;
  if (lon >= -97.0)  return 1;
  if (lon >= -114.0) return 2;
  return 4;
}

// Resolve the active zone. Returns false when there is nothing to go on yet.
static bool activeZone(uint8_t &idx) {
  if (cfg.tzOverride >= 0 && cfg.tzOverride < (int8_t)NUM_ZONES) {
    idx = (uint8_t)cfg.tzOverride;
    return true;
  }
  if (!haveFix()) return false;
  idx = zoneFromCoords(gps.location.lat(), gps.location.lng());
  return true;
}

// Local wall-clock time, and the abbreviation to label it with.
static bool localTime(int &hh, int &mm, int &ss, int &mon, int &day, const char *&label) {
  long secs;
  if (!gpsUtcSeconds(secs)) return false;
  uint8_t z;
  if (!activeZone(z)) return false;

  secs += (long)ZONES[z].offset * 3600L;

  long  ld = secs / 86400L;
  long  lr = secs % 86400L;
  if (lr < 0) { lr += 86400L; ld -= 1; }

  int      ly; unsigned lm, ldd;
  civilFromDays(ld, ly, lm, ldd);

  bool dst = ZONES[z].usesDst && isUsDst(ly, lm, ldd, (int)(lr / 3600));
  if (dst) {
    secs += 3600L;
    ld = secs / 86400L;
    lr = secs % 86400L;
    if (lr < 0) { lr += 86400L; ld -= 1; }
    civilFromDays(ld, ly, lm, ldd);
  }

  hh = (int)(lr / 3600);
  mm = (int)((lr % 3600) / 60);
  ss = (int)(lr % 60);
  mon = (int)lm;
  day = (int)ldd;
  label = dst ? ZONES[z].dstName : ZONES[z].stdName;
  return true;
}

// ------------------------------------------------------------ track ring ---

// Zero means "no trustworthy timestamp", which is the one thing that must
// never reach the ring - findOldest() assumes the stored times only ever step
// backwards once, at the wrap point.
static uint32_t utcEpoch() {
  long secs;
  return gpsUtcSeconds(secs) ? (uint32_t)secs : 0;
}

static uint32_t recordCount() {
  return ringFull ? RING_RECORDS : ringHead;
}

static bool readRec(uint32_t idx, Rec &r) {
  if (!trackFile) return false;
  if (!trackFile.seek((uint32_t)idx * sizeof(Rec), SeekSet)) return false;
  return trackFile.read((uint8_t *)&r, sizeof(Rec)) == (int)sizeof(Rec);
}

static uint32_t utcAt(uint32_t idx) {
  Rec r;
  return readRec(idx, r) ? r.utc : 0;
}

// A full ring is a rotated ascending array of timestamps, so the oldest record
// - which is also the next slot to be overwritten - is the single point where
// the sequence steps backwards. Binary search finds it in ~17 reads instead of
// scanning 2.6MB at every boot.
static uint32_t findOldest(uint32_t n) {
  if (n == 0) return 0;
  uint32_t lo = 0, hi = n - 1;
  if (utcAt(lo) <= utcAt(hi)) return 0;      // never wrapped
  while (lo < hi) {
    uint32_t mid = lo + (hi - lo) / 2;
    if (utcAt(mid) > utcAt(hi)) lo = mid + 1;
    else                        hi = mid;
  }
  return lo;
}

static void logBegin() {
  fsReady = LittleFS.begin();
  if (!fsReady) return;

  trackFile = LittleFS.open(TRACK_PATH, LittleFS.exists(TRACK_PATH) ? "r+" : "w+");
  if (!trackFile) { fsReady = false; return; }

  uint32_t recs = trackFile.size() / sizeof(Rec);
  if (recs >= RING_RECORDS) {
    ringFull = true;
    ringHead = findOldest(RING_RECORDS);
  } else {
    ringFull = false;
    ringHead = recs;                          // still growing, append at the end
  }
}

static void logStart() {
  if (!fsReady) { say("no filesystem"); return; }
  logging   = true;
  lastLogAt = 0;                              // write the first record at once
  say("recording");
}

static void logStop() {
  if (trackFile) trackFile.flush();
  sinceFlush = 0;
  logging = false;
  say("stopped");
}

static void logWrite() {
  if (!logging || !trackFile) return;

  Rec r;
  r.utc = utcEpoch();
  if (r.utc == 0) return;                     // no usable date, do not corrupt the ring
  r.lat    = (int32_t)lround(gps.location.lat() * 1e7);
  r.lon    = (int32_t)lround(gps.location.lng() * 1e7);
  r.altFt  = gps.altitude.isValid() ? (int16_t)lround(gps.altitude.feet()) : 0;
  r.speed  = gps.speed.isValid() ? (uint16_t)lround(gps.speed.mph() * 100) : 0;
  r.course = gps.course.isValid() ? (uint16_t)lround(gps.course.deg() * 10) : 0;
  r.sats   = (uint8_t)min((uint32_t)gps.satellites.value(), (uint32_t)255);
  double hd = gps.hdop.isValid() ? gps.hdop.hdop() : 25.5;
  r.hdop   = (uint8_t)min(lround(hd * 10), 255L);

  if (!trackFile.seek(ringHead * sizeof(Rec), SeekSet) ||
      trackFile.write((const uint8_t *)&r, sizeof(Rec)) != sizeof(Rec)) {
    beep(400, 200, 120, 3);
    say("flash write failed");
    logging = false;
    return;
  }

  ringHead++;
  if (ringHead >= RING_RECORDS) { ringHead = 0; ringFull = true; }

  // Buffered writes are cheap; a flush costs a whole erase block. Every tenth
  // record keeps the worst case of a yanked battery down to ~200 bytes.
  if (++sinceFlush >= FLUSH_EVERY) { trackFile.flush(); sinceFlush = 0; }
  if (cfg.syncBeep) beep(3000, 25, 0, 1);
}

static void logErase() {
  if (trackFile) trackFile.close();
  LittleFS.remove(TRACK_PATH);
  trackFile = LittleFS.open(TRACK_PATH, "w+");
  ringHead = 0;
  ringFull = false;
  sinceFlush = 0;
  logging = false;
  say("log erased");
  beep(1800, 60, 40, 3);
}

// Integer-scaled degrees back to text. Done by hand rather than with %f
// because the sign lives in the whole part, and a coordinate between -1 and 0
// has a whole part of zero - so "-0.5" would print as "0.5" if the minus were
// left to come out of the division.
static void fmtScaled7(int32_t v, char *buf, size_t n) {
  uint32_t a = (uint32_t)(v < 0 ? -(int64_t)v : v);
  snprintf(buf, n, "%s%lu.%07lu", v < 0 ? "-" : "",
           (unsigned long)(a / 10000000UL), (unsigned long)(a % 10000000UL));
}

// Walks the ring oldest-first and prints CSV. Storing binary and decoding on
// the way out is the whole trick here: 20 bytes on flash, but what lands in
// your terminal is a spreadsheet, with no decoder script to write.
static void logDump() {
  if (!trackFile) { say("no log"); return; }
  // This tests whether something on the PC has actually opened the port, not
  // merely that a cable is in. Dumping with no listener would crawl along
  // filling a buffer nobody drains, and look like a hang.
  if (!Serial)   { say("open serial monitor"); beep(400, 200, 120, 2); return; }
  uint32_t n = recordCount();
  if (n == 0) { say("log empty"); return; }
  if (trackFile) trackFile.flush();

  uint32_t start = ringFull ? ringHead : 0;

  Serial.println();
  Serial.println("utc_date,utc_time,lat,lon,alt_ft,speed_mph,course_deg,sats,hdop");

  for (uint32_t i = 0; i < n; i++) {
    Rec r;
    if (!readRec((start + i) % RING_RECORDS, r)) break;
    if (r.utc == 0) continue;                 // never-written slot

    long  days = (long)(r.utc / 86400UL);
    long  rem  = (long)(r.utc % 86400UL);
    int      y; unsigned mo, d;
    civilFromDays(days, y, mo, d);

    char latS[16], lonS[16], line[96];
    fmtScaled7(r.lat, latS, sizeof(latS));
    fmtScaled7(r.lon, lonS, sizeof(lonS));
    snprintf(line, sizeof(line),
             "%04d-%02u-%02u,%02ld:%02ld:%02ld,%s,%s,%d,%u.%02u,%u.%u,%u,%u.%u",
             y, mo, d, rem / 3600, (rem % 3600) / 60, rem % 60,
             latS, lonS,
             r.altFt, r.speed / 100, r.speed % 100,
             r.course / 10, r.course % 10, r.sats, r.hdop / 10, r.hdop % 10);
    Serial.println(line);

    if ((i & 0x3FF) == 0) {
      display.clearBuffer();
      display.setFont(u8g2_font_5x8_tf);
      display.drawStr(0, 7, "DUMPING TO SERIAL");
      char buf[24];
      snprintf(buf, sizeof(buf), "%lu / %lu", (unsigned long)i, (unsigned long)n);
      display.drawStr(0, 23, buf);
      display.drawStr(0, 31, "hold B to abort");
      display.sendBuffer();

      if (digitalRead(PIN_BTN_B) == LOW) { Serial.println("# aborted"); break; }
    }
  }
  Serial.println("# end");
  say("dump complete");
  beep(2600, 80, 60, 2);
}

// ------------------------------------------------------------- rendering ---

// Rotate a point about (cx,cy). Zero degrees points up the screen.
static void polar(int cx, int cy, float r, float deg, int &px, int &py) {
  float a = radians(deg) - HALF_PI;
  px = cx + (int)lroundf(r * cosf(a));
  py = cy + (int)lroundf(r * sinf(a));
}

static void drawArrow(int cx, int cy, float r, float deg) {
  int tx, ty, lx, ly, rx, ry, bx, by;
  polar(cx, cy, r,         deg,        tx, ty);
  polar(cx, cy, r * 0.85f, deg + 145,  lx, ly);
  polar(cx, cy, r * 0.85f, deg - 145,  rx, ry);
  polar(cx, cy, r * 0.35f, deg + 180,  bx, by);
  display.drawTriangle(tx, ty, lx, ly, bx, by);
  display.drawTriangle(tx, ty, rx, ry, bx, by);
}

// 128x32 gives four rows of the 5x8 font at 25 characters each. That is the
// whole design budget, so every screen below is written to that grid.
static const int R1 = 7, R2 = 15, R3 = 23, R4 = 31;

static void screenHome() {
  display.setFont(u8g2_font_5x8_tf);
  char buf[32];

  snprintf(buf, sizeof(buf), "HOME S%u", cfg.activeSlot + 1);
  display.drawStr(0, R1, buf);
  snprintf(buf, sizeof(buf), "SAT %u %s", (unsigned)gps.satellites.value(),
           haveFix() ? "FIX" : "---");
  display.drawStr(128 - display.getStrWidth(buf), R1, buf);

  if (haveFix()) {
    snprintf(buf, sizeof(buf), "%.5f %.5f", gps.location.lat(), gps.location.lng());
    display.drawStr(0, R2, buf);
  } else {
    display.drawStr(0, R2, "waiting for fix...");
  }

  float heading = -1;
  float mps = gps.speed.isValid() ? gps.speed.mps() : 0;
  if (mps > WALKING_MPS && gps.course.isValid()) heading = gps.course.deg();
  else                                           heading = compassHeading();

  if (heading >= 0) {
    snprintf(buf, sizeof(buf), "%.1fmph %s %d", gps.speed.isValid() ? gps.speed.mph() : 0.0,
             cardinal(heading), (int)lroundf(heading));
  } else {
    snprintf(buf, sizeof(buf), "%.1fmph --", gps.speed.isValid() ? gps.speed.mph() : 0.0);
  }
  display.drawStr(0, R3, buf);

  char d[16];
  fmtDist(tripM, d, sizeof(d));
  snprintf(buf, sizeof(buf), "TRIP %s  ALT %dft", d,
           gps.altitude.isValid() ? (int)lround(gps.altitude.feet()) : 0);
  display.drawStr(0, R4, buf);
}

static void screenNav() {
  display.setFont(u8g2_font_5x8_tf);
  char buf[32];

  Slot &s = cfg.slots[cfg.activeSlot];

  if (!s.used) {
    snprintf(buf, sizeof(buf), "NAV S%u", cfg.activeSlot + 1);
    display.drawStr(0, R1, buf);
    display.drawStr(0, R3, "slot empty - set it");
    display.drawStr(0, R4, "on the SLOTS screen");
    return;
  }
  if (!haveFix()) {
    snprintf(buf, sizeof(buf), "NAV S%u", cfg.activeSlot + 1);
    display.drawStr(0, R1, buf);
    display.drawStr(0, R3, "no fix - needs sky");
    snprintf(buf, sizeof(buf), "%u satellites", (unsigned)gps.satellites.value());
    display.drawStr(0, R4, buf);
    return;
  }

  double lat = gps.location.lat(), lon = gps.location.lng();
  double dist = distanceM(lat, lon, s.lat, s.lon);
  double brg  = bearingDeg(lat, lon, s.lat, s.lon);

  // Which way are we facing? While walking, GPS course is exact and needs no
  // calibration at all, so it wins. Standing still it is pure noise, and the
  // magnetometer takes over.
  float heading = -1;
  const char *src = "--";
  float mps = gps.speed.isValid() ? gps.speed.mps() : 0;
  if (mps > WALKING_MPS && gps.course.isValid()) {
    heading = gps.course.deg();
    src = "GPS";
  } else {
    heading = compassHeading();
    if (heading >= 0) src = (cfg.alignN >= 20) ? "MAG" : "MAG?";
  }

  snprintf(buf, sizeof(buf), "NAV S%u %s", cfg.activeSlot + 1, src);
  display.drawStr(0, R1, buf);
  if (cfg.alignN >= 20) {
    snprintf(buf, sizeof(buf), "%+d", (int)lroundf(headingOffset));
    display.drawStr(128 - display.getStrWidth(buf), R1, buf);
  }

  if (heading >= 0) {
    drawArrow(14, 21, 10, (float)fmod(brg - heading + 360.0, 360.0));
  }

  char d[16];
  fmtDist(dist, d, sizeof(d));
  display.setFont(u8g2_font_profont17_tf);
  display.drawStr(30, 22, d);

  display.setFont(u8g2_font_5x8_tf);
  snprintf(buf, sizeof(buf), "brg %d %s", (int)lround(brg), cardinal(brg));
  display.drawStr(30, R4, buf);
}

static void screenSlots() {
  display.setFont(u8g2_font_5x8_tf);
  display.drawStr(0, R1, "SLOTS");
  display.drawStr(50, R1, "A=set hold=clr");

  for (uint8_t i = 0; i < NUM_SLOTS; i++) {
    int y = R2 + i * 8;
    if (i == cfg.activeSlot) display.drawStr(0, y, ">");

    char buf[26];
    if (cfg.slots[i].used) {
      if (haveFix()) {
        char d[16];
        fmtDist(distanceM(gps.location.lat(), gps.location.lng(),
                          cfg.slots[i].lat, cfg.slots[i].lon), d, sizeof(d));
        snprintf(buf, sizeof(buf), "%u  %s away", i + 1, d);
      } else {
        snprintf(buf, sizeof(buf), "%u  set", i + 1);
      }
    } else {
      snprintf(buf, sizeof(buf), "%u  empty", i + 1);
    }
    display.drawStr(7, y, buf);
  }
}

static void screenSats() {
  display.setFont(u8g2_font_5x8_tf);
  char buf[32];

  snprintf(buf, sizeof(buf), "SATS %u  HDOP %.1f", (unsigned)gps.satellites.value(),
           gps.hdop.isValid() ? gps.hdop.hdop() : 99.9);
  display.drawStr(0, R1, buf);

  const char *chip = magType == MAG_QMCP ? "QMC5883P"
                   : magType == MAG_QMC  ? "QMC5883L"
                   : magType == MAG_HMC  ? "HMC5883L" : "NO MAG";
  snprintf(buf, sizeof(buf), "ALT %dft  %s",
           gps.altitude.isValid() ? (int)lround(gps.altitude.feet()) : 0, chip);
  display.drawStr(0, R2, buf);

  // Shown through the same rollover correction the logger uses, so a receiver
  // with the week-counter bug never displays a date from 2007 here either.
  long usecs;
  if (gpsUtcSeconds(usecs)) {
    long ur = usecs % 86400L;
    int      uy; unsigned um, ud;
    civilFromDays(usecs / 86400L, uy, um, ud);
    snprintf(buf, sizeof(buf), "UTC %02ld:%02ld:%02ld %02u/%02u",
             ur / 3600, (ur % 3600) / 60, ur % 60, um, ud);
    display.drawStr(0, R3, buf);
  } else {
    display.drawStr(0, R3, "UTC --:--:--");
  }

  int hh, mm, ss, mon, day;
  const char *label;
  if (localTime(hh, mm, ss, mon, day, label)) {
    snprintf(buf, sizeof(buf), "%s %02d:%02d:%02d %02d/%02d",
             label, hh, mm, ss, mon, day);
    display.drawStr(0, R4, buf);
  } else {
    display.drawStr(0, R4, "local: no fix yet");
  }
}

static void screenLog() {
  display.setFont(u8g2_font_5x8_tf);
  char buf[32];

  display.drawStr(0, R1, logging ? "LOG  RECORDING" : "LOG  STOPPED");

  if (!fsReady) {
    display.drawStr(0, R3, "no filesystem - set");
    display.drawStr(0, R4, "Flash Size to 3MB FS");
    return;
  }

  uint32_t n = recordCount();
  snprintf(buf, sizeof(buf), "%lu recs  %lu%% full",
           (unsigned long)n, (unsigned long)(n * 100UL / RING_RECORDS));
  display.drawStr(0, R2, buf);

  // How much runway is left at the current interval, which is the number you
  // actually want when deciding whether to dump before a trip.
  uint32_t left = RING_RECORDS - n;
  uint32_t secs = left * LOG_INTERVALS[cfg.logInterval];
  if (ringFull) snprintf(buf, sizeof(buf), "EVERY %s  wrapping", LOG_LABELS[cfg.logInterval]);
  else if (secs >= 172800UL)
    snprintf(buf, sizeof(buf), "EVERY %s  %lud left", LOG_LABELS[cfg.logInterval],
             (unsigned long)(secs / 86400UL));
  else
    snprintf(buf, sizeof(buf), "EVERY %s  %luh left", LOG_LABELS[cfg.logInterval],
             (unsigned long)(secs / 3600UL));
  display.drawStr(0, R3, buf);

  display.drawStr(0, R4, "A=start/stop hold=int");
}

static void setItemText(uint8_t item, char *buf, size_t n) {
  switch (item) {
    case SET_TZ:
      // On AUTO, show what it actually resolved to - that is how you catch a
      // bad guess near a zone boundary without waiting to be an hour off.
      if (cfg.tzOverride >= 0) {
        snprintf(buf, n, "TZ        %s", ZONES[cfg.tzOverride].stdName);
      } else {
        int hh, mm, ss, mon, day;
        const char *label;
        if (localTime(hh, mm, ss, mon, day, label))
          snprintf(buf, n, "TZ        AUTO %s", label);
        else
          snprintf(buf, n, "TZ        AUTO --");
      }
      break;
    case SET_SYNCBEEP: snprintf(buf, n, "SYNC BEEP %s", cfg.syncBeep ? "ON" : "OFF"); break;
    case SET_BUZZER:   snprintf(buf, n, "BUZZER    %s", cfg.buzzerOn ? "ON" : "OFF"); break;
    case SET_DUMP:     snprintf(buf, n, "DUMP LOG  serial");                          break;
    case SET_ERASE:
      snprintf(buf, n, "ERASE LOG %s",
               millis() < eraseArmedUntil ? "SURE?" : "hold");
      break;
    default: buf[0] = 0; break;
  }
}

static void screenSet() {
  display.setFont(u8g2_font_5x8_tf);
  char buf[32];

  display.drawStr(0, R1, "SET");
  display.drawStr(40, R1, "A=move  hold=do");

  for (uint8_t row = 0; row < 3; row++) {
    uint8_t item = setTop + row;
    if (item >= SET_ITEMS) break;
    setItemText(item, buf, sizeof(buf));
    display.drawStr(7, R2 + row * 8, buf);
    if (item == setCursor) display.drawStr(0, R2 + row * 8, ">");
  }
}

static void render() {
  display.clearBuffer();
  switch (screen) {
    case SCR_HOME:  screenHome();  break;
    case SCR_NAV:   screenNav();   break;
    case SCR_SLOTS: screenSlots(); break;
    case SCR_SATS:  screenSats();  break;
    case SCR_LOG:   screenLog();   break;
    case SCR_SET:   screenSet();   break;
  }
  if (millis() < toastUntil) {
    display.setFont(u8g2_font_6x10_tf);
    int w = display.getStrWidth(toast);
    display.setDrawColor(0);
    display.drawBox(63 - w / 2 - 4, 9, w + 8, 14);
    display.setDrawColor(1);
    display.drawFrame(63 - w / 2 - 4, 9, w + 8, 14);
    display.drawStr(64 - w / 2, 19, toast);
  }
  display.sendBuffer();
}

// ----------------------------------------------------------- calibration ---

// Spin the device slowly through every orientation for 25 seconds. We watch the
// biggest and smallest reading each axis produces; the midpoint of that range is
// the constant offset the surrounding metal is adding, which we then subtract.
static void runCalibration() {
  if (magType == MAG_NONE) { say("no compass found"); return; }

  float minX = 1e9, maxX = -1e9, minY = 1e9, maxY = -1e9;
  uint32_t end = millis() + CAL_SECONDS * 1000UL;

  while (millis() < end) {
    float x, y;
    if (compassRaw(x, y)) {
      if (x < minX) minX = x;  if (x > maxX) maxX = x;
      if (y < minY) minY = y;  if (y > maxY) maxY = y;
    }

    int left = (int)((end - millis()) / 1000);
    display.clearBuffer();
    display.setFont(u8g2_font_5x8_tf);
    display.drawStr(0, R1, "COMPASS CALIBRATION");
    display.drawStr(0, R2, "rotate slowly, every");
    display.drawStr(0, R3, "orientation");
    char buf[16];
    snprintf(buf, sizeof(buf), "%ds", left);
    display.drawStr(0, R4, buf);
    int w = (int)(100.0f * (float)(CAL_SECONDS * 1000UL - (end - millis()))
                         / (float)(CAL_SECONDS * 1000UL));
    display.drawFrame(26, 25, 102, 7);
    if (w > 0) display.drawBox(27, 26, min(w, 100), 5);
    display.sendBuffer();
    delay(40);
  }

  if (maxX - minX < 50 || maxY - minY < 50) {
    say("cal failed, retry");
    beep(400, 200, 120, 2);
    return;
  }

  cfg.magOffX = (maxX + minX) / 2;
  cfg.magOffY = (maxY + minY) / 2;
  // Soft-iron: stretch the smaller axis so the readings trace a circle, not
  // an ellipse. Without this the heading drifts as you turn.
  float rx = (maxX - minX) / 2, ry = (maxY - minY) / 2;
  float ravg = (rx + ry) / 2;
  cfg.magSclX = ravg / rx;
  cfg.magSclY = ravg / ry;
  saveConfig();
  say("compass calibrated");
  beep(2600, 80, 60, 2);
}

// ------------------------------------------------------------ navigation ---

static void nextScreen() {
  screen = (screen + 1) % SCR_COUNT;
}

// A means something different on every screen. This is the whole point of the
// modal layout - two buttons cover six screens without inventing gestures.
static void actionTap() {
  switch (screen) {
    case SCR_HOME:
      tripM = 0;
      tripStarted = false;
      say("trip reset");
      break;

    case SCR_NAV:
      cfg.activeSlot = (cfg.activeSlot + 1) % NUM_SLOTS;
      saveConfig();
      break;

    case SCR_SLOTS:
      if (!haveFix()) {
        say("no GPS fix yet");
        beep(400, 150, 0, 1);
      } else {
        cfg.slots[cfg.activeSlot] = {true, gps.location.lat(), gps.location.lng()};
        saveConfig();
        say("checkpoint saved");
        beep(2600, 70, 50, 2);
      }
      break;

    case SCR_LOG:
      if (logging) logStop();
      else         logStart();
      break;

    case SCR_SET:
      setCursor = (setCursor + 1) % SET_ITEMS;
      eraseArmedUntil = 0;                  // moving off ERASE disarms it
      if (setCursor < setTop)          setTop = setCursor;
      else if (setCursor >= setTop + 3) setTop = setCursor - 2;
      break;

    default:
      break;
  }
}

static void actionHold() {
  switch (screen) {
    case SCR_SLOTS:
      cfg.slots[cfg.activeSlot].used = false;
      saveConfig();
      say("slot cleared");
      beep(1800, 60, 40, 3);
      break;

    case SCR_LOG:
      cfg.logInterval = (cfg.logInterval + 1) % NUM_INTERVALS;
      saveConfig();
      say(LOG_LABELS[cfg.logInterval]);
      break;

    case SCR_SET:
      switch (setCursor) {
        case SET_TZ:
          // -1 is AUTO, then each zone in turn, then back to AUTO.
          cfg.tzOverride++;
          if (cfg.tzOverride >= (int8_t)NUM_ZONES) cfg.tzOverride = -1;
          saveConfig();
          break;
        case SET_SYNCBEEP:
          cfg.syncBeep = !cfg.syncBeep;
          saveConfig();
          break;
        case SET_BUZZER:
          cfg.buzzerOn = !cfg.buzzerOn;
          if (!cfg.buzzerOn) buzzerStop();
          saveConfig();
          break;
        case SET_DUMP:
          logDump();
          break;
        case SET_ERASE:
          // Two holds, because one slip should not cost a week of track.
          if (millis() < eraseArmedUntil) {
            eraseArmedUntil = 0;
            logErase();
          } else {
            eraseArmedUntil = millis() + 4000;
            say("hold again to erase");
          }
          break;
      }
      break;

    default:
      break;
  }
}

// Chirps faster as the checkpoint gets closer, so you can walk with the thing
// in your pocket. Only on NAV - stepping to another screen is how you mute it.
static const double PROX_RANGE_M  = 50.0;
static const double PROX_ARRIVE_M = 10.0;
static const Note   ARRIVAL[]     = {{1800,90},{2400,90},{3200,260}};

static void proximityUpdate(uint32_t now) {
  static uint32_t nextAt = 0;
  static bool     arrived = false;

  if (screen != SCR_NAV || !cfg.buzzerOn) return;
  if (buzzerBusy()) return;                     // an event beep is mid-flight
  if (!haveFix()) return;

  Slot &s = cfg.slots[cfg.activeSlot];
  if (!s.used) return;

  double dist = distanceM(gps.location.lat(), gps.location.lng(), s.lat, s.lon);

  // Once the fanfare has played, stay quiet until you have clearly left again.
  // The 1.8x margin is hysteresis - a fix wobbling across the 10m line would
  // otherwise replay it every few seconds while you stand on the spot.
  if (arrived) {
    if (dist > PROX_ARRIVE_M * 1.8) arrived = false;
    return;
  }
  if (dist <= PROX_ARRIVE_M) {
    arrived = true;
    playNotes(ARRIVAL, sizeof(ARRIVAL) / sizeof(ARRIVAL[0]));
    return;
  }

  if (dist > PROX_RANGE_M) return;
  if (now < nextAt) return;
  beep(2200, 45, 0, 1);
  nextAt = now + (uint32_t)(150 + dist * 36);   // 10m -> 510ms, 50m -> ~1.9s
}

// ---------------------------------------------------------------- setup ----

void setup() {
  Serial.begin(115200);

  pinMode(PIN_BTN_A, INPUT_PULLUP);
  pinMode(PIN_BTN_B, INPUT_PULLUP);
  pinMode(PIN_BUZZ, OUTPUT);

  Wire.setSDA(PIN_SDA);
  Wire.setSCL(PIN_SCL);
  Wire.begin();
  Wire.setClock(400000);

  display.begin();
  display.setFont(u8g2_font_5x8_tf);
  display.clearBuffer();
  display.drawStr(0, R2, "Breadcrumbs");
  display.drawStr(0, R3, "starting...");
  display.sendBuffer();

  Serial1.setRX(PIN_GPS_RX);
  Serial1.setTX(PIN_GPS_TX);
  Serial1.begin(9600);

  loadConfig();
  compassBegin();
  logBegin();

  delay(600);
}

// ----------------------------------------------------------------- loop ----

void loop() {
  uint32_t now = millis();

  // Drain the GPS. It streams NMEA sentences continuously at 9600 baud and the
  // buffer is small, so this has to happen every pass through the loop.
  while (Serial1.available()) gps.encode(Serial1.read());

  buttonUpdate(btnA, now);
  buttonUpdate(btnB, now);

  // Both held together is the hidden gesture for calibration. Once both are
  // down we swallow every single-button event until both come back up, or the
  // 700ms long-press would fire first and clear a slot on the way past.
  static bool combo = false;
  static bool comboFired = false;
  if (btnA.down && btnB.down) combo = true;

  if (combo) {
    if (btnA.down && btnB.down && !comboFired &&
        now - max(btnA.downAt, btnB.downAt) > BOTH_HOLD_MS) {
      comboFired = true;
      runCalibration();
    }
    btnA.tapEvent = btnA.longEvent = false;
    btnB.tapEvent = btnB.longEvent = false;
    if (!btnA.down && !btnB.down) { combo = false; comboFired = false; }
  } else {
    if (btnA.tapEvent)  actionTap();
    if (btnA.longEvent) actionHold();
    if (btnB.tapEvent)  nextScreen();
    if (btnB.longEvent) screen = SCR_HOME;
  }

  bool fix = haveFix();

  // Fix acquired / lost, so you know without looking.
  if (fix != hadFix) {
    hadFix = fix;
    if (fix) beep(2400, 90, 70, 2);
    else     beep(900, 250, 0, 1);
  }

  if (fix && gps.location.age() < 2000) {
    double lat = gps.location.lat(), lon = gps.location.lng();

    // Trip odometer. Both gates matter: without the speed check a stationary
    // receiver's wander accumulates, and without the distance check the jitter
    // between consecutive fixes does the same on a smaller scale.
    if (!tripStarted) {
      tripLat = lat; tripLon = lon; tripStarted = true;
    } else {
      double step = distanceM(tripLat, tripLon, lat, lon);
      float  mps  = gps.speed.isValid() ? gps.speed.mps() : 0;
      if (step >= TRIP_MIN_STEP_M && mps >= TRIP_MIN_MPS) {
        tripM += step;
        tripLat = lat; tripLon = lon;
      }
    }

    // Learn the compass mounting angle by comparing it to GPS course while
    // walking. Averaged as vectors, because you cannot average 359 and 1 and
    // get 0 any other way.
    static uint32_t lastAlign = 0;
    if (gps.speed.isValid() && gps.speed.mps() > WALKING_MPS &&
        gps.course.isValid() && now - lastAlign > 500) {
      lastAlign = now;
      float x, y;
      if (compassRaw(x, y)) {
        x = (x - cfg.magOffX) * cfg.magSclX;
        y = (y - cfg.magOffY) * cfg.magSclY;
        float rawH = degrees(atan2f(y, x));
        double diff = radians(gps.course.deg() - rawH);
        cfg.alignSin = cfg.alignSin * 0.999 + sin(diff);
        cfg.alignCos = cfg.alignCos * 0.999 + cos(diff);
        if (cfg.alignN < 100000) cfg.alignN++;
        headingOffset = degrees(atan2(cfg.alignSin, cfg.alignCos));

        // Commit only when it has actually moved, and at most every few
        // minutes. Once converged this stops writing to flash entirely.
        float drift = fabsf(headingOffset - savedOffset);
        if (drift > 180.0f) drift = 360.0f - drift;      // 359 and 1 are 2 apart
        if (drift >= ALIGN_SAVE_DEG && now - lastAlignSave >= ALIGN_SAVE_MS) {
          lastAlignSave = now;
          savedOffset   = headingOffset;
          saveConfig();
        }
      }
    }
  }

  // Log records are written on a wall-clock interval, not per fix, so "every
  // 30m" means what it says regardless of how chatty the receiver is.
  if (logging && fix && gps.date.isValid() && gps.time.isValid()) {
    uint32_t period = (uint32_t)LOG_INTERVALS[cfg.logInterval] * 1000UL;
    if (lastLogAt == 0 || now - lastLogAt >= period) {
      lastLogAt = now;
      logWrite();
    }
  }

  proximityUpdate(now);
  buzzerUpdate(now);

  static uint32_t lastDraw = 0;
  if (now - lastDraw > 100) {
    lastDraw = now;
    render();
  }
}
