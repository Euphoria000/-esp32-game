#include <Arduino.h>
#include <Wire.h>
#if defined(ARDUINO_ARCH_ESP32)
#include <driver/gpio.h>
#include <pgmspace.h>
#else
#include <avr/pgmspace.h>
#endif
#include <math.h>
#include <string.h>

namespace {
constexpr uint8_t WIDTH = 128;
constexpr uint8_t HEIGHT = 64;
constexpr uint8_t PAGES = HEIGHT / 8;
#ifndef FLUID_OLED_Y_OFFSET
#define FLUID_OLED_Y_OFFSET 0
#endif
#ifndef FLUID_OLED_ACTIVE_HEIGHT
#define FLUID_OLED_ACTIVE_HEIGHT 64
#endif
static_assert(FLUID_OLED_Y_OFFSET >= 0 &&
              FLUID_OLED_Y_OFFSET + FLUID_OLED_ACTIVE_HEIGHT <= HEIGHT,
              "Fluid viewport must fit the panel");
static_assert(FLUID_OLED_ACTIVE_HEIGHT >= 16 && FLUID_OLED_ACTIVE_HEIGHT % 16 == 0,
              "Fluid viewport height must be a multiple of the 16-pixel grid cell");
constexpr uint8_t VIEW_TOP = FLUID_OLED_Y_OFFSET;
constexpr uint8_t VIEW_HEIGHT = FLUID_OLED_ACTIVE_HEIGHT;
constexpr uint8_t FILL_PERCENT = 20;
constexpr uint8_t FULL_PARTICLES = 240 * VIEW_HEIGHT / HEIGHT;
constexpr uint8_t PARTICLES = FULL_PARTICLES * FILL_PERCENT / 100;
constexpr uint8_t STEP_MS = 40;
#if defined(ARDUINO_ARCH_ESP32)
constexpr uint8_t SDA_PIN = FLUID_I2C_SDA;
constexpr uint8_t SCL_PIN = FLUID_I2C_SCL;
constexpr uint32_t BUS_HZ = FLUID_I2C_HZ;
constexpr uint8_t OLED_DATA_CHUNK = 63;
#else
constexpr uint8_t SDA_PIN = SDA;
constexpr uint8_t SCL_PIN = SCL;
constexpr uint32_t BUS_HZ = 100000UL;
constexpr uint8_t OLED_DATA_CHUNK = 31;
#endif
constexpr uint16_t RETRY_MS = 1000;
constexpr float GRAVITY_G = 1.2f;
// Match the browser's 36 cells/s² per g and 4 display pixels per browser cell.
constexpr float PIXELS_PER_SECOND_SQUARED_PER_G = 144.0f;

// The visible viewport is surrounded by one ring of solid grid cells.
// Positions and velocities are signed Q6 pixels and Q6 pixels per step.
constexpr int16_t PIXEL = 64;
constexpr uint8_t CELL_PIXELS = 16;
constexpr int16_t CELL = CELL_PIXELS * PIXEL;
constexpr uint8_t COLS = WIDTH / CELL_PIXELS + 2;
constexpr uint8_t ROWS = VIEW_HEIGHT / CELL_PIXELS + 2;
constexpr uint8_t CELLS = COLS * ROWS;
constexpr int16_t SPACING = 400;  // 6.25 pixels
constexpr int16_t RADIUS = SPACING / 2;
constexpr int16_t LEFT = CELL + RADIUS;
constexpr int16_t RIGHT = (COLS - 1) * CELL - RADIUS;
constexpr int16_t TOP = CELL + RADIUS;
constexpr int16_t BOTTOM = (ROWS - 1) * CELL - RADIUS;
constexpr int16_t MAX_STEP = 224;
constexpr uint8_t PRESSURE_PASSES = 8;
constexpr uint8_t PIC_PERCENT = 6;

struct Particle {
  int16_t x, y;
  int16_t vx, vy;
};

struct Faces {
  int16_t speed[CELLS];
  int16_t before[CELLS];
};

// Deposition scratch and OLED page data have disjoint lifetimes.
union Scratch {
  int32_t depositedSpeed[CELLS];
  uint8_t page[WIDTH];
};

Particle particles[PARTICLES];
Faces u, v;
Scratch scratch;
uint8_t density[CELLS];
uint8_t oledAddress, mpuAddress;
#if defined(ARDUINO_ARCH_ESP32)
uint8_t oledShadow[PAGES][WIDTH];
bool oledShadowValid;
#else
// Each bit describes a 16-column block that may still be lit on the OLED.
uint8_t lastOledBlocks[PAGES];
#endif
uint16_t physicsMs, displayMs;
float filteredX, filteredY, filteredZ;
float gravityX, gravityY;
int16_t gravityStepX, gravityStepY;
uint32_t lastFrame, lastLog;
uint16_t displayedFrames, imuErrors;
uint8_t consecutiveImuErrors;
const __FlashStringHelper *startupError;

const uint8_t oledInit[] PROGMEM = {
  0xAE, 0xD5, 0x80, 0xA8, 0x3F, 0xD3, 0x00, 0x40, 0x8D, 0x14,
  0x20, 0x02,  // Page addressing
  0xA1, 0xC8, 0xDA, 0x12, 0x81, 0xCF, 0xD9, 0xF1, 0xDB, 0x40,
  0xA4, 0xA6, 0x2E
};
const uint8_t dotHalfWidth[] PROGMEM = {1, 2, 3, 3, 3, 2, 1};

bool beginBus() {
#if defined(ARDUINO_ARCH_ESP32)
  Wire.setTimeOut(8);  // ESP32 Wire uses milliseconds.
  return Wire.begin(SDA_PIN, SCL_PIN, BUS_HZ);
#else
  Wire.begin();
  // The OLED and IMU use 3.3 V external pull-ups.
  digitalWrite(SDA, LOW);
  digitalWrite(SCL, LOW);
  Wire.setClock(BUS_HZ);
  Wire.setWireTimeout(8000);
  return true;
#endif
}

bool busTimedOut() {
#if defined(ARDUINO_ARCH_ESP32)
  // The ESP32 Wire API reports write timeouts as status 5 and read failures
  // as short reads. It has no persistent timeout flag.
  return false;
#else
  return Wire.getWireTimeoutFlag();
#endif
}

void pullLow(uint8_t pin) {
#if defined(ARDUINO_ARCH_ESP32)
  gpio_set_level(static_cast<gpio_num_t>(pin), 0);
  pinMode(pin, OUTPUT_OPEN_DRAIN);
#else
  digitalWrite(pin, LOW);
  pinMode(pin, OUTPUT);
#endif
}

bool releaseClock() {
  pinMode(SCL_PIN, INPUT);
  for (uint8_t attempt = 0; attempt < 40; ++attempt) {
    if (digitalRead(SCL_PIN)) return true;
    delayMicroseconds(5);
  }
  return false;
}

bool clearBus() {
  Wire.end();
  pinMode(SDA_PIN, INPUT);
  pinMode(SCL_PIN, INPUT);
  delayMicroseconds(20);
  if (!digitalRead(SCL_PIN)) return false;
  if (digitalRead(SDA_PIN)) return true;

  // A device interrupted during a read may keep SDA asserted until clocked.
  // Only drive low; all high levels come from the external pull-ups.
  for (uint8_t pulse = 0; pulse < 9 && !digitalRead(SDA_PIN); ++pulse) {
    pullLow(SCL_PIN);
    delayMicroseconds(5);
    if (!releaseClock()) return false;
    delayMicroseconds(5);
  }
  if (!digitalRead(SDA_PIN)) return false;

  pullLow(SCL_PIN);
  pullLow(SDA_PIN);
  delayMicroseconds(5);
  const bool clockReady = releaseClock();
  delayMicroseconds(5);
  pinMode(SDA_PIN, INPUT);  // STOP: release SDA while SCL is high.
  delayMicroseconds(5);
  return clockReady && digitalRead(SDA_PIN);
}

bool probe(uint8_t address) {
  Wire.beginTransmission(address);
  return Wire.endTransmission() == 0 && !busTimedOut();
}

void logAddress(const __FlashStringHelper *label, uint8_t address) {
  Serial.print(label);
  Serial.print(F("0x"));
  Serial.println(address, HEX);
}

bool oledCommand(uint8_t command) {
  Wire.beginTransmission(oledAddress);
  Wire.write(uint8_t{0x00});
  Wire.write(command);
  return Wire.endTransmission() == 0 && !busTimedOut();
}

bool writePage(uint8_t page, uint8_t firstColumn, uint8_t endColumn) {
  Wire.beginTransmission(oledAddress);
  Wire.write(uint8_t{0x00});
  Wire.write(0xB0 | page);
  Wire.write(firstColumn & 0x0F);
  Wire.write(0x10 | (firstColumn >> 4));
  if (Wire.endTransmission() != 0 || busTimedOut()) return false;

  for (uint8_t offset = firstColumn; offset < endColumn;) {
    const uint8_t count = min(OLED_DATA_CHUNK, uint8_t(endColumn - offset));
    Wire.beginTransmission(oledAddress);
    Wire.write(uint8_t{0x40});
    Wire.write(scratch.page + offset, count);
    if (Wire.endTransmission() != 0 || busTimedOut()) return false;
    offset += count;
  }
  return true;
}

bool startOled() {
  Wire.beginTransmission(oledAddress);
  Wire.write(uint8_t{0x00});
  for (uint8_t i = 0; i < sizeof(oledInit); ++i) Wire.write(pgm_read_byte(oledInit + i));
  if (Wire.endTransmission() != 0 || busTimedOut()) return false;

  // Treat all controller RAM as dirty after initialization or a bus fault.
#if defined(ARDUINO_ARCH_ESP32)
  oledShadowValid = false;
#else
  memset(lastOledBlocks, 0xFF, sizeof(lastOledBlocks));
#endif
  return true;
}

bool mpuWrite(uint8_t reg, uint8_t value) {
  Wire.beginTransmission(mpuAddress);
  Wire.write(reg);
  Wire.write(value);
  return Wire.endTransmission() == 0 && !busTimedOut();
}

bool mpuRead(uint8_t reg, uint8_t *data, uint8_t count) {
  Wire.beginTransmission(mpuAddress);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0 || busTimedOut()) return false;
  if (Wire.requestFrom(mpuAddress, count) != count || busTimedOut()) return false;
  for (uint8_t i = 0; i < count; ++i) data[i] = Wire.read();
  return true;
}

bool startMpu() {
  uint8_t identity;
  if (!mpuRead(0x75, &identity, 1)) return false;
  logAddress(F("MPU WHO_AM_I="), identity);
  if (!mpuWrite(0x6B, 0x00)) return false;
  delay(100);
  return mpuWrite(0x1A, 0x03) && mpuWrite(0x19, 0x09) && mpuWrite(0x1C, 0x00);
}

int16_t signedSample(const uint8_t *bytes) {
  return static_cast<int16_t>((uint16_t(bytes[0]) << 8) | bytes[1]);
}

int16_t nearestInt(float value) {
  return static_cast<int16_t>(value + (value < 0.0f ? -0.5f : 0.5f));
}

bool updateGravity(float alpha) {
  uint8_t bytes[6];
  if (!mpuRead(0x3B, bytes, sizeof(bytes))) return false;
  // Accelerometer specific force points opposite gravity. Mount MPU6050 +X
  // toward screen right and +Y toward screen top, viewed from the front.
  const float sx = -static_cast<float>(signedSample(bytes));
  const float sy = static_cast<float>(signedSample(bytes + 2));
  const float sz = static_cast<float>(signedSample(bytes + 4));
  filteredX += alpha * (sx - filteredX);
  filteredY += alpha * (sy - filteredY);
  filteredZ += alpha * (sz - filteredZ);
  const float magnitude2 = filteredX * filteredX + filteredY * filteredY + filteredZ * filteredZ;
  if (magnitude2 > 4096.0f * 4096.0f) {
    const float scale = GRAVITY_G / sqrtf(magnitude2);
    gravityX = filteredX * scale;
    gravityY = filteredY * scale;
    const float stepSeconds = STEP_MS * 0.001f;
    const float stepScale = PIXELS_PER_SECOND_SQUARED_PER_G * PIXEL * stepSeconds * stepSeconds;
    gravityStepX = nearestInt(gravityX * stepScale);
    gravityStepY = nearestInt(gravityY * stepScale);
  }
  return true;
}

void initializeParticles() {
  constexpr uint8_t PER_ROW = 19;
  for (uint8_t i = 0; i < PARTICLES; ++i) {
    const uint8_t row = i / PER_ROW;
    const uint8_t inRow = min(PER_ROW, uint8_t(PARTICLES - row * PER_ROW));
    uint8_t column = i % PER_ROW;
    if (inRow < PER_ROW) {
      column = (2 * column + 1) * PER_ROW / (2 * inRow);
    }
    particles[i] = {static_cast<int16_t>(LEFT + column * SPACING + (row % 2) * RADIUS),
                    static_cast<int16_t>(BOTTOM - row * 346), 0, 0};
  }
}

void constrainToTank(Particle &p) {
  if ((p.x <= LEFT && p.vx < 0) || (p.x >= RIGHT && p.vx > 0)) p.vx = -p.vx / 7;
  if ((p.y <= TOP && p.vy < 0) || (p.y >= BOTTOM && p.vy > 0)) p.vy = -p.vy / 7;
  p.x = constrain(p.x, LEFT, RIGHT);
  p.y = constrain(p.y, TOP, BOTTOM);
}

void separateParticles() {
  constexpr int32_t SPACING2 = int32_t(SPACING) * SPACING;
  for (uint8_t i = 0; i < PARTICLES; ++i) {
    auto &a = particles[i];
    for (uint8_t j = i + 1; j < PARTICLES; ++j) {
      auto &b = particles[j];
      const int16_t dx = b.x - a.x;
      const int16_t dy = b.y - a.y;
      if (abs(dx) >= SPACING || abs(dy) >= SPACING) continue;
      const int32_t distance2 = int32_t(dx) * dx + int32_t(dy) * dy;
      if (distance2 >= SPACING2) continue;
      if (distance2 == 0) {
        a.x -= RADIUS;
        b.x += RADIUS;
        continue;
      }
      const float distance = sqrtf(static_cast<float>(distance2));
      const float push = (SPACING - distance) * 0.5f / distance;
      const int16_t px = nearestInt(dx * push);
      const int16_t py = nearestInt(dy * push);
      a.x -= px;
      a.y -= py;
      b.x += px;
      b.y += py;
    }
  }
  for (auto &p : particles) constrainToTank(p);
}

bool solid(uint8_t cell) {
  const uint8_t x = cell % COLS;
  return x == 0 || x == COLS - 1 || cell < COLS || cell >= CELLS - COLS;
}

uint8_t particleCell(const Particle &p) {
  return p.x / CELL + COLS * (p.y / CELL);
}

struct Stencil {
  uint8_t cell;
  uint16_t weights[4];
};

Stencil stencil(const Particle &p, bool vertical) {
  const uint16_t x = p.x - (vertical ? CELL / 2 : 0);
  const uint16_t y = p.y - (vertical ? 0 : CELL / 2);
  const uint8_t tx = (x % CELL) / 64;
  const uint8_t ty = (y % CELL) / 64;
  const uint8_t sx = 16 - tx;
  const uint8_t sy = 16 - ty;
  return {static_cast<uint8_t>(x / CELL + COLS * (y / CELL)),
          {uint16_t(sx * sy), uint16_t(tx * sy), uint16_t(sx * ty), uint16_t(tx * ty)}};
}

uint8_t sampleCell(const Stencil &sample, uint8_t corner) {
  return sample.cell + (corner & 1) + ((corner & 2) ? COLS : 0);
}

void deposit(Faces &faces, bool vertical) {
  memset(scratch.depositedSpeed, 0, sizeof(scratch.depositedSpeed));
  // The old grid is saved after deposition. Until then reuse it for weights.
  memset(faces.before, 0, sizeof(faces.before));
  for (const auto &p : particles) {
    const Stencil sample = stencil(p, vertical);
    const int16_t speed = vertical ? p.vy : p.vx;
    for (uint8_t j = 0; j < 4; ++j) {
      const uint8_t cell = sampleCell(sample, j);
      const uint16_t w = sample.weights[j];
      scratch.depositedSpeed[cell] += int32_t(speed) * w;
      faces.before[cell] += w;  // At most PARTICLES * 256 (12288).
    }
  }
  const uint8_t across = vertical ? COLS : 1;
  for (uint8_t cell = 0; cell < CELLS; ++cell) {
    const uint16_t w = faces.before[cell];
    const int16_t speed = w && cell >= across && !solid(cell) && !solid(cell - across)
                        ? scratch.depositedSpeed[cell] / w : 0;
    faces.speed[cell] = speed;
    faces.before[cell] = speed;
  }
}

void project() {
  for (uint8_t pass = 0; pass < PRESSURE_PASSES; ++pass) {
    for (uint8_t i = COLS + 1; i < CELLS - COLS - 1; ++i) {
      const uint8_t cell = (pass & 1) ? CELLS - 1 - i : i;
      if (!density[cell]) continue;
      const bool left = !solid(cell - 1);
      const bool right = !solid(cell + 1);
      const bool top = !solid(cell - COLS);
      const bool bottom = !solid(cell + COLS);
      const uint8_t open = left + right + top + bottom;
      const int16_t divergence = u.speed[cell + 1] - u.speed[cell] + v.speed[cell + COLS] - v.speed[cell];
      const int16_t compression = max(0, int(density[cell]) - 8) * 4;
      const int16_t pressure = (compression - divergence) * 7 / (4 * open);
      if (left) u.speed[cell] -= pressure;
      if (right) u.speed[cell + 1] += pressure;
      if (top) v.speed[cell] -= pressure;
      if (bottom) v.speed[cell + COLS] += pressure;
    }
  }
}

int16_t retrieve(const Particle &p, const Faces &faces, bool vertical) {
  const uint8_t across = vertical ? COLS : 1;
  const Stencil sample = stencil(p, vertical);
  const int16_t previous = vertical ? p.vy : p.vx;
  uint16_t weight = 0;
  int32_t pic = 0;
  int32_t difference = 0;
  for (uint8_t j = 0; j < 4; ++j) {
    const uint8_t cell = sampleCell(sample, j);
    if (!density[cell] && (cell < across || !density[cell - across])) continue;
    const uint16_t w = sample.weights[j];
    weight += w;
    pic += int32_t(faces.speed[cell]) * w;
    difference += int32_t(faces.speed[cell] - faces.before[cell]) * w;
  }
  if (!weight) return previous;
  const int32_t mixed = (100 - PIC_PERCENT) * (int32_t(previous) * weight + difference) + PIC_PERCENT * pic;
  const int16_t speed = mixed / (int32_t(weight) * 100);
  return constrain(speed, -MAX_STEP, MAX_STEP);
}

void advanceFluid() {
  for (auto &p : particles) {
    p.vx += gravityStepX;
    p.vy += gravityStepY;
    p.x += p.vx;
    p.y += p.vy;
    constrainToTank(p);
  }
  separateParticles();
  memset(density, 0, sizeof(density));
  for (const auto &p : particles) ++density[particleCell(p)];
  deposit(u, false);
  deposit(v, true);
  project();
  for (auto &p : particles) {
    p.vx = retrieve(p, u, false);
    p.vy = retrieve(p, v, true);
  }
}

uint8_t rasterPage(uint8_t page) {
  memset(scratch.page, 0, WIDTH);
  const int16_t top = page * 8;
  uint8_t blocks = 0;
  for (const auto &p : particles) {
    const int16_t x = (p.x - CELL) / PIXEL;
    const int16_t y = VIEW_TOP + (p.y - CELL) / PIXEL;
    const int16_t y0 = max(int(top), max(int(VIEW_TOP), y - 3));
    const int16_t y1 = min(top + 7, min(VIEW_TOP + VIEW_HEIGHT - 1, y + 3));
    for (int16_t row = y0; row <= y1; ++row) {
      const uint8_t halfWidth = pgm_read_byte(dotHalfWidth + row - y + 3);
      const int16_t start = max(0, x - halfWidth);
      const int16_t end = min(int(WIDTH) - 1, x + halfWidth);
      const uint8_t bit = 1 << (row - top);
      for (int16_t col = start; col <= end; ++col) scratch.page[col] |= bit;
      blocks |= (1 << (start / 16)) | (1 << (end / 16));
    }
  }
  return blocks;
}

bool renderFluid() {
  for (uint8_t page = 0; page < PAGES; ++page) {
    const uint8_t lit = rasterPage(page);
#if defined(ARDUINO_ARCH_ESP32)
    uint8_t dirty = oledShadowValid ? 0 : 0xFF;
    if (oledShadowValid) {
      for (uint8_t block = 0; block < 8; ++block) {
        const uint8_t offset = block * 16;
        if (memcmp(scratch.page + offset, oledShadow[page] + offset, 16) != 0) {
          dirty |= 1 << block;
        }
      }
    }
    (void)lit;
#else
    const uint8_t dirty = lit | lastOledBlocks[page];
#endif
    for (uint8_t start = 0; start < 8;) {
      if (!(dirty & (1 << start))) { ++start; continue; }
      uint8_t end = start + 1;
      while (end < 8 && (dirty & (1 << end))) ++end;
      if (!writePage(page, 16 * start, 16 * end)) return false;
      start = end;
    }
#if defined(ARDUINO_ARCH_ESP32)
    memcpy(oledShadow[page], scratch.page, WIDTH);
#else
    lastOledBlocks[page] = lit;
#endif
  }
#if defined(ARDUINO_ARCH_ESP32)
  oledShadowValid = true;
#endif
  return true;
}

bool startDevices() {
  Wire.end();
  pinMode(SDA_PIN, INPUT);
  pinMode(SCL_PIN, INPUT);
  delayMicroseconds(50);
  const bool sdaHigh = digitalRead(SDA_PIN);
  const bool sclHigh = digitalRead(SCL_PIN);
  Serial.print(F("I2C idle SDA/SCL="));
  Serial.print(sdaHigh);
  Serial.print('/');
  Serial.println(sclHigh);
  startupError = F("I2C line low at idle; check VCC, GND, SDA/SCL and pull-ups");
  if (!sdaHigh || !sclHigh) {
    if (!clearBus()) return false;
    Serial.println(F("I2C bus clear OK"));
  }

  startupError = F("I2C controller init failed");
  if (!beginBus()) return false;
  oledAddress = probe(0x3C) ? 0x3C : (probe(0x3D) ? 0x3D : 0);
  startupError = F("OLED missing at 0x3C/0x3D");
  if (!oledAddress) return false;
  logAddress(F("SSD1306 ACK "), oledAddress);
  startupError = F("OLED init or page write failed");
  if (!startOled() || !renderFluid() || !oledCommand(0xAF)) return false;

  mpuAddress = probe(0x68) ? 0x68 : (probe(0x69) ? 0x69 : 0);
  startupError = F("MPU6050 init failed; check 0x68/0x69");
  if (!mpuAddress || !startMpu() || !updateGravity(1.0f)) return false;

  startupError = nullptr;
  Serial.println(F("Liquid ready"));
  return true;
}

void scheduleReconnect(const __FlashStringHelper *message, bool immediate) {
  Wire.end();
  startupError = message;
  Serial.println(message);
  // Recover at the next loop iteration after a running device fails.
  // If startup still fails, give the bus one second before trying again.
  lastLog = millis() - (immediate ? RETRY_MS : 0);
}

void tryStartDevices() {
  if (!startDevices()) {
    scheduleReconnect(startupError, false);
    return;
  }
  displayedFrames = imuErrors = consecutiveImuErrors = 0;
  lastFrame = lastLog = millis();
}

void logFrame(uint32_t elapsed) {
  int32_t sumX = 0;
  int32_t sumY = 0;
  for (const auto &p : particles) {
    sumX += p.x - CELL;
    sumY += p.y - CELL;
  }
  Serial.print(F("gxy="));
  Serial.print(gravityX, 2);
  Serial.print(',');
  Serial.print(gravityY, 2);
  Serial.print(F(" center="));
  Serial.print(sumX / (int32_t(PARTICLES) * PIXEL));
  Serial.print(',');
  Serial.print(VIEW_TOP + sumY / (int32_t(PARTICLES) * PIXEL));
  Serial.print(F(" fps="));
  Serial.print(displayedFrames * 1000UL / elapsed);
  Serial.print(F(" physics/display ms="));
  Serial.print(physicsMs);
  Serial.print('/');
  Serial.print(displayMs);
  Serial.print(F(" MPU errors="));
  Serial.println(imuErrors);
  displayedFrames = imuErrors = 0;
}
}  // namespace

void __attribute__((noinline)) setup() {
  Serial.begin(115200);
#if defined(ARDUINO_ARCH_ESP32)
  Serial.print(F("ESP32-C3 SSD1306 FLIP fill="));
#else
  pinMode(LED_BUILTIN, OUTPUT);
  Serial.print(F("UNO SSD1306 FLIP fill="));
#endif
  Serial.print(FILL_PERCENT);
  Serial.print(F("% particles="));
  Serial.print(PARTICLES);
  Serial.println(F(" gravity=1.2g"));
  Serial.print(F("OLED active rows="));
  Serial.print(VIEW_TOP);
  Serial.print('-');
  Serial.println(VIEW_TOP + VIEW_HEIGHT - 1);
  Serial.print(F("I2C bus Hz="));
  Serial.println(BUS_HZ);
  delay(150);
  initializeParticles();
  tryStartDevices();
}

void __attribute__((noinline)) loop() {
  const uint32_t now = millis();
  if (startupError) {
#if !defined(ARDUINO_ARCH_ESP32)
    digitalWrite(LED_BUILTIN, (now / 250) & 1);
#endif
    if (now - lastLog >= RETRY_MS) {
      tryStartDevices();
#if !defined(ARDUINO_ARCH_ESP32)
      if (!startupError) digitalWrite(LED_BUILTIN, LOW);
#endif
    }
#if defined(ARDUINO_ARCH_ESP32)
    delay(1);
#endif
    return;
  }
  if (now - lastFrame < STEP_MS) {
#if defined(ARDUINO_ARCH_ESP32)
    delay(1);
#endif
    return;
  }
  // Drop overdue frames so a slow transfer cannot queue more work.
  lastFrame = now;
  if (updateGravity(0.35f)) {
    consecutiveImuErrors = 0;
  } else {
    ++imuErrors;
    if (busTimedOut() || ++consecutiveImuErrors >= 3) {
      scheduleReconnect(F("MPU I2C error; reconnecting"), true);
      return;
    }
  }

  const uint32_t startPhysics = millis();
  advanceFluid();
  const uint32_t startDisplay = millis();
  physicsMs = startDisplay - startPhysics;
  if (!renderFluid()) {
    scheduleReconnect(F("OLED I2C error; reconnecting"), true);
    return;
  }
  ++displayedFrames;
  displayMs = millis() - startDisplay;
  if (now - lastLog >= 1000) {
    logFrame(now - lastLog);
    lastLog = now;
  }
}
