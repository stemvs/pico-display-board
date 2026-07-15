/**
 * @file example.cpp
 * @brief HX8357D PIO + DMA parallel example for the Raspberry Pi Pico
 *
 * Wiring
 * ─────────────────────────────────────────────────────────────────────────
 *  Display pin  │ Pico GPIO  │ Notes
 * ──────────────┼────────────┼──────────────────────────────────────────────
 *  D0           │ GP2        │ Data bus LSB
 *  D1           │ GP3        │
 *  D2           │ GP4        │
 *  D3           │ GP5        │
 *  D4           │ GP6        │
 *  D5           │ GP7        │
 *  D6           │ GP8        │
 *  D7           │ GP9        │ Data bus MSB
 *  WR           │ GP10       │ *** MUST be D0 + 8 (PIO side-set) ***
 *  CS           │ GP11       │ Chip select
 *  DC           │ GP12       │ Data / Command
 *  RD           │ GP13       │ Read strobe (tie to 3.3 V if unused)
 *  RST          │ GP14       │ Hardware reset
 *  BL           │ GP18       │ Backlight (PWM)
 *  GND          │ GND        │
 *  VCC          │ 3.3 V      │
 * ─────────────────────────────────────────────────────────────────────────
 *
 * Reserved (do not use):  GP0, GP1, GP15, GP16, GP17
 * Note: WR must be D0+8.  CS, DC, RD, RST, BL can be any free GPIOs.
 */

#include "pico/stdlib.h"
#include "hx8357d.h"
#include <cstdio>
#include <cstring>
#include <cmath>

// ── Pin definitions ──────────────────────────────────────────────────────────
// GP0, GP1, GP15, GP16, GP17 are reserved for other peripherals.
//
// Data bus: GP2–GP9  (D0–D7)
// WR:       GP10     (automatic — always D0 + 8, PIO side-set)
// Control:  GP11–GP14 for CS/DC/RD/RST, GP18 for BL
static constexpr uint8_t PIN_D0  =  2;   // WR = PIN_D0 + 8 = GP10 (automatic)
static constexpr uint8_t PIN_CS  = 11;
static constexpr uint8_t PIN_DC  = 12;
static constexpr uint8_t PIN_RD  = 13;
static constexpr uint8_t PIN_RST = 14;
static constexpr uint8_t PIN_BL  = 18;   // GP15/16/17 reserved, skip to GP18

HX8357D tft(PIN_D0, PIN_CS, PIN_DC, PIN_RD, PIN_RST, PIN_BL, pio0, 0);

// ── Helpers ───────────────────────────────────────────────────────────────────

void demo_colourBars() {
    static const uint16_t colours[] = {
        Color::RED, Color::GREEN, Color::BLUE,
        Color::CYAN, Color::MAGENTA, Color::YELLOW,
        Color::WHITE, Color::BLACK
    };
    uint16_t bw = tft.width() / 8;
    for (int i = 0; i < 8; ++i)
        tft.fillRect(i * bw, 0, bw, tft.height(), colours[i]);
    sleep_ms(1500);
}

void demo_primitives() {
    tft.fillScreen(Color::BLACK);
    tft.drawRect(10, 10, 120, 70, Color::WHITE);
    tft.fillRect(140, 10, 120, 70, Color::BLUE);
    tft.drawCircle(70, 130, 50, Color::RED);
    tft.fillCircle(200, 130, 50, Color::GREEN);
    for (int x = 0; x < tft.width(); x += 24)
        tft.drawLine(0, tft.height(), x, 0,
                     Color::rgb(x * 255 / tft.width(), 80, 200));
    tft.drawTriangle(310, 10, 400, 90, 220, 90, Color::YELLOW);
    tft.fillTriangle(420, 10, 470, 90, 370, 90, Color::CYAN);
    sleep_ms(2000);
}

void demo_text() {
    tft.fillScreen(Color::BLACK);
    tft.setTextColor(Color::WHITE, Color::BLACK);
    tft.setTextSize(1);
    tft.print(0, 0, "Hello, HX8357D! (PIO + DMA)");
    tft.setTextColor(Color::YELLOW, Color::BLACK);
    tft.setTextSize(2);
    tft.print(0, 14, "Pico 8-bit parallel");
    tft.setTextColor(Color::GREEN, Color::BLACK);
    tft.setTextSize(3);
    tft.print(0, 50, "RGB565");
    tft.setTextSize(1);
    tft.setTextColor(Color::CYAN, Color::BLACK);
    char buf[48];
    for (int y = 90; y < tft.height() - 8; y += 10) {
        snprintf(buf, sizeof(buf), "y=%d  -- PIO clock = sys_clk (125 MHz)", y);
        tft.print(0, y, buf);
    }
    sleep_ms(2000);
}

void demo_rotations() {
    const char* labels[] = {
        "Portrait 0", "Landscape 90", "Portrait 180", "Landscape 270"
    };
    Rotation rots[] = {
        Rotation::Portrait_0, Rotation::Landscape_90,
        Rotation::Portrait_180, Rotation::Landscape_270
    };
    for (int i = 0; i < 4; ++i) {
        tft.setRotation(rots[i]);
        tft.fillScreen(Color::BLACK);
        tft.fillRect(0, 0, tft.width(), 4, Color::RED);
        tft.fillRect(0, tft.height() - 4, tft.width(), 4, Color::BLUE);
        tft.fillRect(0, 0, 4, tft.height(), Color::GREEN);
        tft.setTextColor(Color::WHITE, Color::BLACK);
        tft.setTextSize(2);
        tft.print(10, 10, labels[i]);
        sleep_ms(1500);
    }
    tft.setRotation(Rotation::Landscape_90);
}

// ---------------------------------------------------------------------------
// DMA blit demo: fill a static framebuffer with a gradient then blit it
// in one shot via DMA while the CPU is free.
//
// We keep the buffer static to avoid a 300 KB stack allocation.
// At 480×320 pixels, 16-bit colour = 307200 bytes = 300 KB.
// ---------------------------------------------------------------------------
static uint16_t framebuf[HX8357D_WIDTH * HX8357D_HEIGHT];

void demo_dma_blit() {
    // Build gradient on the CPU while the display shows the previous frame
    for (int y = 0; y < HX8357D_HEIGHT; ++y) {
        for (int x = 0; x < HX8357D_WIDTH; ++x) {
            uint8_t r = static_cast<uint8_t>(x * 255 / HX8357D_WIDTH);
            uint8_t g = static_cast<uint8_t>(y * 255 / HX8357D_HEIGHT);
            uint8_t b = 128;
            framebuf[y * HX8357D_WIDTH + x] = Color::rgb(r, g, b);
        }
    }

    // Set the window for the full screen
    tft.setAddrWindow(0, 0, HX8357D_WIDTH - 1, HX8357D_HEIGHT - 1);

    // Launch DMA — returns immediately
    tft.writeDMA(framebuf, HX8357D_WIDTH * HX8357D_HEIGHT);

    // The CPU is now free to do other work here while the display is being
    // written.  For this demo we just wait, but in a real app you could be
    // computing the next frame, handling UI events, etc.
    printf("DMA transfer launched — CPU is free!\n");

    tft.waitDMA();  // block until the blit is complete
    printf("DMA done.\n");
    sleep_ms(1500);
}

// ---------------------------------------------------------------------------
// Animated double-buffered sine wave to showcase DMA throughput
// ---------------------------------------------------------------------------
void demo_animation() {
    // Use only the top half of the display to keep the buffer manageable
    // within SRAM (RP2040 has 264 KB total — two full frames won't fit).
    static constexpr int16_t H = 160;
    static uint16_t buf[HX8357D_WIDTH * H];

    tft.fillScreen(Color::BLACK);

    for (int frame = 0; frame < 120; ++frame) {
        float phase = frame * 0.08f;

        // Render frame into buffer (CPU, while previous DMA finishes)
        tft.waitDMA();

        for (int y = 0; y < H; ++y) {
            for (int x = 0; x < HX8357D_WIDTH; ++x) {
                float fx = static_cast<float>(x) / HX8357D_WIDTH;
                float fy = static_cast<float>(y) / H;
                float v  = sinf(fx * 6.28f * 2 + phase) * 0.5f + 0.5f;
                float u  = cosf(fy * 6.28f * 1.5f + phase * 0.7f) * 0.5f + 0.5f;
                buf[y * HX8357D_WIDTH + x] = Color::rgb(
                    static_cast<uint8_t>(v * 255),
                    static_cast<uint8_t>(u * 200),
                    static_cast<uint8_t>((1.f - v * u) * 255)
                );
            }
        }

        tft.setAddrWindow(0, 0, HX8357D_WIDTH - 1, H - 1);
        tft.writeDMA(buf, HX8357D_WIDTH * H);
        // Don't waitDMA() here — let the next iteration's CPU render overlap
        // with the ongoing DMA blit for maximum parallelism.
    }
    tft.waitDMA();
    sleep_ms(500);
}

// ── main ─────────────────────────────────────────────────────────────────────
void demo() {
    sleep_ms(1000);
    printf("Starting...\n");

    tft.begin();
    printf("begin() done\n");
    sleep_ms(100);

    tft.setTextColor(Color::WHITE);
    tft.fillScreen(Color::BLACK);
    tft.setTextSize(3);
    tft.print("send a message");

    while(true)
    {
        tight_loop_contents();
    }
}