/**
 * @file hx8357d.hpp
 * @brief HX8357D 3.5" TFT Display Driver for Raspberry Pi Pico (RP2040)
 *        8-bit Intel 8080 (i80) parallel interface — PIO + DMA backend
 *
 * Wiring (8080 parallel, 8-bit):
 *   D0–D7   : Data bus  — 8 CONSECUTIVE GPIOs starting at d0
 *   WR      : Write strobe — MUST be the GPIO immediately after D7 (d0 + 8)
 *             because it is driven as a PIO side-set pin on the same bank.
 *   CS      : Chip Select    (active LOW, driven by CPU GPIO)
 *   DC      : Data/Command   (HIGH=data, LOW=command, driven by CPU GPIO)
 *   RD      : Read Strobe    (active LOW; tie HIGH if reads are unused)
 *   RST     : Reset          (active LOW; optional)
 *   BL      : Backlight      (optional PWM)
 *
 * Example pin block: d0=0 → D0–D7 on GP0–GP7, WR on GP8.
 *   Then CS, DC, RD, RST, BL can be any remaining free GPIOs.
 *
 * Display: 480 × 320, RGB565 (16-bit colour).
 */

#pragma once

#include "pico/stdlib.h"
#include "hardware/pio.h"
#include "hardware/dma.h"
#include "hardware/gpio.h"
#include "hardware/pwm.h"
#include "hx_bus.pio.h"
#include <cstdint>
#include <cstddef>
#include <cmath>

static constexpr uint16_t HX8357D_WIDTH = 480;
static constexpr uint16_t HX8357D_HEIGHT = 320;

namespace HX8357D_CMD
{
    static constexpr uint8_t NOP = 0x00;
    static constexpr uint8_t SWRESET = 0x01;
    static constexpr uint8_t RDDID = 0x04;
    static constexpr uint8_t RDDST = 0x09;
    static constexpr uint8_t SLPIN = 0x10;
    static constexpr uint8_t SLPOUT = 0x11;
    static constexpr uint8_t PTLON = 0x12;
    static constexpr uint8_t NORON = 0x13;
    static constexpr uint8_t INVOFF = 0x20;
    static constexpr uint8_t INVON = 0x21;
    static constexpr uint8_t DISPOFF = 0x28;
    static constexpr uint8_t DISPON = 0x29;
    static constexpr uint8_t CASET = 0x2A;
    static constexpr uint8_t PASET = 0x2B;
    static constexpr uint8_t RAMWR = 0x2C;
    static constexpr uint8_t RAMRD = 0x2E;
    static constexpr uint8_t TEON = 0x35;
    static constexpr uint8_t MADCTL = 0x36;
    static constexpr uint8_t COLMOD = 0x3A;
    static constexpr uint8_t TEARLINE = 0x44;
    static constexpr uint8_t SETEXTC = 0xB9;
    static constexpr uint8_t SETRGB = 0xB3;
    static constexpr uint8_t SETOSC = 0xB0;
    static constexpr uint8_t SETPWR1 = 0xB1;
    static constexpr uint8_t SETCYC = 0xB4;
    static constexpr uint8_t SETCOM = 0xB6;
    static constexpr uint8_t SETSTBA = 0xC0;
    static constexpr uint8_t SETPANEL = 0xCC;
    static constexpr uint8_t SETGAMMA = 0xE0;
}

namespace HX8357D_MADCTL
{
    static constexpr uint8_t MY = 0x80;
    static constexpr uint8_t MX = 0x40;
    static constexpr uint8_t MV = 0x20;
    static constexpr uint8_t ML = 0x10;
    static constexpr uint8_t BGR = 0x08;
    static constexpr uint8_t MH = 0x04;
}

enum class Rotation : uint8_t
{
    Portrait_0 = 0,
    Landscape_90 = 1,
    Portrait_180 = 2,
    Landscape_270 = 3,
};

namespace Color
{
    static constexpr uint16_t BLACK = 0x0000;
    static constexpr uint16_t WHITE = 0xFFFF;
    static constexpr uint16_t RED = 0xF800;
    static constexpr uint16_t GREEN = 0x07E0;
    static constexpr uint16_t BLUE = 0x001F;
    static constexpr uint16_t CYAN = 0x07FF;
    static constexpr uint16_t MAGENTA = 0xF81F;
    static constexpr uint16_t YELLOW = 0xFFE0;
    static constexpr uint16_t ORANGE = 0xFD20;

    static constexpr uint16_t rgb(uint8_t r, uint8_t g, uint8_t b)
    {
        int red5 = round(static_cast<double>(r) / 255 * 31);
        int green6 = round(static_cast<double>(g) / 255 * 63);
        int blue5 = round(static_cast<double>(b) / 255 * 31);

        return static_cast<uint16_t>(
            (red5 << 11) | (green6 << 5) | blue5);
    }
    static uint16_t from_rgb8(uint8_t r, uint8_t g, uint8_t b)
    {
        int red5 = round(static_cast<double>(r) / 255 * 31);
        int green6 = round(static_cast<double>(g) / 255 * 63);
        int blue5 = round(static_cast<double>(b) / 255 * 31);

        return static_cast<uint16_t>(
            (red5 << 11) | (green6 << 5) | blue5);
    }
}

class HX8357D
{
public:
    /**
     * @param d0    GPIO of data bit 0.  D1–D7 follow on d0+1…d0+7.
     *              WR is AUTOMATICALLY assigned to d0+8 (PIO side-set).
     * @param cs    Chip select (active LOW).
     * @param dc    Data/Command (HIGH=data, LOW=command).
     * @param rd    Read strobe (active LOW).  Pass 0xFF to skip.
     * @param rst   Reset (active LOW).        Pass 0xFF to skip.
     * @param bl    Backlight PWM pin.         Pass 0xFF to skip.
     * @param pio   PIO block to use (pio0 or pio1).  Default: pio0.
     * @param sm    PIO state machine index (0–3).    Default: 0.
     */
    HX8357D(uint8_t d0,
            uint8_t cs,
            uint8_t dc,
            uint8_t rd = 0xFF,
            uint8_t rst = 0xFF,
            uint8_t bl = 0xFF,
            PIO pio = pio0,
            uint sm = 0);

    void begin();
    void reset();
    void displayOn();
    void displayOff();
    void setBacklight(uint8_t brightness);

    void setRotation(Rotation r);
    Rotation getRotation() const { return _rotation; }
    uint16_t width() const { return _width; }
    uint16_t height() const { return _height; }
    int16_t cursorX() const { return _cursorX; }
    int16_t cursorY() const { return _cursorY; }
    void invertDisplay(bool invert);

    void fillScreen(uint16_t colour);
    void fillScreenRGB888(uint8_t r, uint8_t g, uint8_t b);
    void drawPixelRGB888(int16_t x, int16_t y, uint8_t r, uint8_t g, uint8_t b);
    void drawVLineRGB888(int16_t x, int16_t y, int16_t h,
                         uint8_t r, uint8_t g, uint8_t b);
    void fillRectRGB888(int16_t x, int16_t y, int16_t w, int16_t h,
                        uint8_t r, uint8_t g, uint8_t b);
    void drawPixel(int16_t x, int16_t y, uint16_t colour);
    void drawHLine(int16_t x, int16_t y, int16_t w, uint16_t colour);
    void drawVLine(int16_t x, int16_t y, int16_t h, uint16_t colour);
    void drawRect(int16_t x, int16_t y, int16_t w, int16_t h, uint16_t colour);
    void fillRect(int16_t x, int16_t y, int16_t w, int16_t h, uint16_t colour);
    void drawLine(int16_t x0, int16_t y0, int16_t x1, int16_t y1, uint16_t colour);
    void drawCircle(int16_t cx, int16_t cy, int16_t r, uint16_t colour);
    void fillCircle(int16_t cx, int16_t cy, int16_t r, uint16_t colour);
    void drawTriangle(int16_t x0, int16_t y0, int16_t x1, int16_t y1,
                      int16_t x2, int16_t y2, uint16_t colour);
    void fillTriangle(int16_t x0, int16_t y0, int16_t x1, int16_t y1,
                      int16_t x2, int16_t y2, uint16_t colour);

    // 6 x 8 font
    void setCursor(int16_t x, int16_t y);
    void setTextColor(uint16_t fg, uint16_t bg = 0x0000);
    void setTextSize(uint8_t s);
    void drawChar(int16_t x, int16_t y, char c,
                  uint16_t fg, uint16_t bg, uint8_t size);
    void print(const char *str);
    void print(int16_t x, int16_t y, const char *str);

    // Liberation sans
    void printSmooth(int16_t x, int16_t y, const char *str,
                     uint16_t fg, uint16_t bg, uint8_t size = 16);
    void printSmooth(const char *str);
    void setSmoothLineSpacing(int8_t spacing) { _smoothLineSpacing = spacing; }
    int16_t smoothTextWidth(const char *str, uint8_t size = 0);
    int16_t smoothCharsFit(int16_t maxWidth, const char *str, uint8_t size = 0);
    bool smoothTextFits(int16_t maxWidth, int16_t maxHeight,
                        const char *str, uint8_t size);
    uint8_t bestFitSize(int16_t maxWidth, int16_t maxHeight,
                        const char *str,
                        const uint8_t *sizes, uint8_t numSizes);

    // ------------------------------------------------------------------
    // Bulk pixel / image API
    // ------------------------------------------------------------------
    /**
     * @brief Set the GRAM write window and issue RAMWR.
     *        Follow with writePixels() or writeDMA().
     */
    void setAddrWindow(uint16_t x0, uint16_t y0, uint16_t x1, uint16_t y1);

    /**
     * @brief CPU-assisted pixel write (PIO does the clocking, CPU feeds FIFO).
     *        Blocks until all pixels are accepted by the PIO FIFO.
     *        Good for small counts; for large blits prefer writeDMA().
     */
    void writePixels(const uint16_t *pixels, uint32_t count);

    /**
     * @brief DMA-driven bulk write — returns immediately after launching DMA.
     *
     *        The DMA engine feeds bytes directly into the PIO TX FIFO; the
     *        CPU is completely free while the transfer runs.
     *
     *        *** The pixel buffer MUST remain valid until waitDMA() returns. ***
     *        *** Do NOT issue any other drawing command before waitDMA().    ***
     *
     * @param pixels  RGB565 pixel array.
     * @param count   Number of pixels (each pixel = 2 bytes on the bus).
     */
    void writeDMA(const uint16_t *pixels, uint32_t count);

    /**
     * @brief Block until the in-flight DMA transfer completes and the PIO
     *        output shift register has fully drained.  Also de-asserts CS.
     *        Safe to call even when no DMA is in flight.
     */
    void waitDMA();

    // ------------------------------------------------------------------
    // Low-level bus access (public for advanced users)
    // ------------------------------------------------------------------
    void writeCommand(uint8_t cmd);
    void writeData(uint8_t data);
    void writeData16(uint16_t data);
    void fillScreenDMA(uint16_t colour);

    // ------------------------------------------------------------------
    // Diagnostics — read register bytes back from the display
    // Requires RD pin to be connected (not 0xFF).
    // Returns number of bytes actually read (0 if RD not available).
    // ------------------------------------------------------------------
    uint8_t readRegister(uint8_t cmd, uint8_t *buf, uint8_t len);

private:
    // Pin assignments
    uint8_t _d0; // data bus base (D0)
    uint8_t _wr; // = _d0 + 8, managed automatically
    uint8_t _cs, _dc, _rd, _rst, _bl;

    // PIO resources
    PIO _pio;
    uint _sm;
    uint _pio_offset;
    int _dma_chan; // -1 until claimed

    // State
    Rotation _rotation = Rotation::Landscape_90;
    uint16_t _width = HX8357D_WIDTH;
    uint16_t _height = HX8357D_HEIGHT;

    // Text state
    int16_t _cursorX = 0;
    int16_t _cursorY = 0;
    uint16_t _textFg = Color::WHITE;
    uint16_t _textBg = Color::BLACK;
    uint8_t _textSize = 1;
    uint16_t _smoothFg = Color::WHITE;
    uint16_t _smoothBg = Color::BLACK;
    uint8_t _smoothSize = 16;
    int8_t _smoothLineSpacing = 1; // extra pixels between lines (can be negative)

    // ------------------------------------------------------------------
    // Internal helpers
    // ------------------------------------------------------------------
    void _initGPIO();
    void _initPIO();
    void _initDMA();
    void _initDisplay();
    void _writeCommandData(uint8_t cmd, const uint8_t *data, size_t len);

    inline void _cs_low() { gpio_put(_cs, 0); }
    inline void _cs_high() { gpio_put(_cs, 1); }
    inline void _dc_cmd() { gpio_put(_dc, 0); }
    inline void _dc_dat() { gpio_put(_dc, 1); }

    /**
     * Push one byte to the PIO TX FIFO (blocking if full).
     * AUTOPULL threshold = 8 means the SM consumes exactly 8 bits per OUT.
     */
    inline void _pio_write8(uint8_t b)
    {
        pio_sm_put_blocking(_pio, _sm, static_cast<uint32_t>(b));
    }

    /**
     * Wait for the PIO TX FIFO to empty AND the state machine to stall
     * (meaning the last byte has been fully clocked out onto the bus).
     */
    inline void
    _pio_flush()
    {
        uint32_t stall_mask = 1u << (PIO_FDEBUG_TXSTALL_LSB + _sm);
        _pio->fdebug = stall_mask; // clear stale stall flag
        while (!(_pio->fdebug & stall_mask))
        {
        } // wait for it to re-assert
    }

    // Drawing helpers
    void _drawCircleHelper(int16_t cx, int16_t cy, int16_t r,
                           uint8_t corners, uint16_t colour);
    void _fillCircleHelper(int16_t cx, int16_t cy, int16_t r,
                           uint8_t sides, int16_t delta, uint16_t colour);
};