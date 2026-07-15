/**
 * @file hx8357d.cpp
 * @brief HX8357D TFT driver for RP2040 — 8-bit parallel (i80), PIO + DMA backend
 */

#include "gfont.h"
#include "hx8357d.h"
#include "hx_bus.pio.h"
#include "pico/stdlib.h"
#include "hardware/pio.h"
#include "hardware/dma.h"
#include "hardware/gpio.h"
#include "hardware/pwm.h"
#include "hardware/clocks.h"
#include <cstring>
#include <algorithm>

static const uint8_t FONT6X8[][6] = {
    {0x00, 0x00, 0x00, 0x00, 0x00, 0x00}, // ' '
    {0x00, 0x00, 0x5F, 0x00, 0x00, 0x00}, // '!'
    {0x00, 0x07, 0x00, 0x07, 0x00, 0x00}, // '"'
    {0x14, 0x7F, 0x14, 0x7F, 0x14, 0x00}, // '#'
    {0x24, 0x2A, 0x7F, 0x2A, 0x12, 0x00}, // '$'
    {0x23, 0x13, 0x08, 0x64, 0x62, 0x00}, // '%'
    {0x36, 0x49, 0x56, 0x20, 0x50, 0x00}, // '&'
    {0x00, 0x08, 0x07, 0x03, 0x00, 0x00}, // '''
    {0x00, 0x1C, 0x22, 0x41, 0x00, 0x00}, // '('
    {0x00, 0x41, 0x22, 0x1C, 0x00, 0x00}, // ')'
    {0x2A, 0x1C, 0x7F, 0x1C, 0x2A, 0x00}, // '*'
    {0x08, 0x08, 0x3E, 0x08, 0x08, 0x00}, // '+'
    {0x00, 0x80, 0x70, 0x30, 0x00, 0x00}, // ','
    {0x08, 0x08, 0x08, 0x08, 0x08, 0x00}, // '-'
    {0x00, 0x00, 0x60, 0x60, 0x00, 0x00}, // '.'
    {0x20, 0x10, 0x08, 0x04, 0x02, 0x00}, // '/'
    {0x3E, 0x51, 0x49, 0x45, 0x3E, 0x00}, // '0'
    {0x00, 0x42, 0x7F, 0x40, 0x00, 0x00}, // '1'
    {0x72, 0x49, 0x49, 0x49, 0x46, 0x00}, // '2'
    {0x21, 0x41, 0x49, 0x4D, 0x33, 0x00}, // '3'
    {0x18, 0x14, 0x12, 0x7F, 0x10, 0x00}, // '4'
    {0x27, 0x45, 0x45, 0x45, 0x39, 0x00}, // '5'
    {0x3C, 0x4A, 0x49, 0x49, 0x31, 0x00}, // '6'
    {0x41, 0x21, 0x11, 0x09, 0x07, 0x00}, // '7'
    {0x36, 0x49, 0x49, 0x49, 0x36, 0x00}, // '8'
    {0x46, 0x49, 0x49, 0x29, 0x1E, 0x00}, // '9'
    {0x00, 0x00, 0x36, 0x36, 0x00, 0x00}, // ':'
    {0x00, 0x40, 0x36, 0x36, 0x00, 0x00}, // ';'
    {0x08, 0x14, 0x22, 0x41, 0x00, 0x00}, // '<'
    {0x14, 0x14, 0x14, 0x14, 0x14, 0x00}, // '='
    {0x00, 0x41, 0x22, 0x14, 0x08, 0x00}, // '>'
    {0x02, 0x01, 0x59, 0x09, 0x06, 0x00}, // '?'
    {0x3E, 0x41, 0x5D, 0x59, 0x4E, 0x00}, // '@'
    {0x7C, 0x12, 0x11, 0x12, 0x7C, 0x00}, // 'A'
    {0x7F, 0x49, 0x49, 0x49, 0x36, 0x00}, // 'B'
    {0x3E, 0x41, 0x41, 0x41, 0x22, 0x00}, // 'C'
    {0x7F, 0x41, 0x41, 0x22, 0x1C, 0x00}, // 'D'
    {0x7F, 0x49, 0x49, 0x49, 0x41, 0x00}, // 'E'
    {0x7F, 0x09, 0x09, 0x09, 0x01, 0x00}, // 'F'
    {0x3E, 0x41, 0x49, 0x49, 0x7A, 0x00}, // 'G'
    {0x7F, 0x08, 0x08, 0x08, 0x7F, 0x00}, // 'H'
    {0x00, 0x41, 0x7F, 0x41, 0x00, 0x00}, // 'I'
    {0x20, 0x40, 0x41, 0x3F, 0x01, 0x00}, // 'J'
    {0x7F, 0x08, 0x14, 0x22, 0x41, 0x00}, // 'K'
    {0x7F, 0x40, 0x40, 0x40, 0x40, 0x00}, // 'L'
    {0x7F, 0x02, 0x0C, 0x02, 0x7F, 0x00}, // 'M'
    {0x7F, 0x04, 0x08, 0x10, 0x7F, 0x00}, // 'N'
    {0x3E, 0x41, 0x41, 0x41, 0x3E, 0x00}, // 'O'
    {0x7F, 0x09, 0x09, 0x09, 0x06, 0x00}, // 'P'
    {0x3E, 0x41, 0x51, 0x21, 0x5E, 0x00}, // 'Q'
    {0x7F, 0x09, 0x19, 0x29, 0x46, 0x00}, // 'R'
    {0x46, 0x49, 0x49, 0x49, 0x31, 0x00}, // 'S'
    {0x01, 0x01, 0x7F, 0x01, 0x01, 0x00}, // 'T'
    {0x3F, 0x40, 0x40, 0x40, 0x3F, 0x00}, // 'U'
    {0x1F, 0x20, 0x40, 0x20, 0x1F, 0x00}, // 'V'
    {0x3F, 0x40, 0x38, 0x40, 0x3F, 0x00}, // 'W'
    {0x63, 0x14, 0x08, 0x14, 0x63, 0x00}, // 'X'
    {0x07, 0x08, 0x70, 0x08, 0x07, 0x00}, // 'Y'
    {0x61, 0x51, 0x49, 0x45, 0x43, 0x00}, // 'Z'
    {0x00, 0x7F, 0x41, 0x41, 0x00, 0x00}, // '['
    {0x02, 0x04, 0x08, 0x10, 0x20, 0x00}, // '\'
    {0x00, 0x41, 0x41, 0x7F, 0x00, 0x00}, // ']'
    {0x04, 0x02, 0x01, 0x02, 0x04, 0x00}, // '^'
    {0x40, 0x40, 0x40, 0x40, 0x40, 0x00}, // '_'
    {0x00, 0x03, 0x07, 0x08, 0x00, 0x00}, // '`'
    {0x20, 0x54, 0x54, 0x54, 0x78, 0x00}, // 'a'
    {0x7F, 0x44, 0x44, 0x44, 0x38, 0x00}, // 'b'
    {0x38, 0x44, 0x44, 0x44, 0x20, 0x00}, // 'c'
    {0x38, 0x44, 0x44, 0x44, 0x7F, 0x00}, // 'd'
    {0x38, 0x54, 0x54, 0x54, 0x18, 0x00}, // 'e'
    {0x08, 0x7E, 0x09, 0x01, 0x02, 0x00}, // 'f'
    {0x18, 0xA4, 0xA4, 0xA4, 0x7C, 0x00}, // 'g'
    {0x7F, 0x08, 0x04, 0x04, 0x78, 0x00}, // 'h'
    {0x00, 0x44, 0x7D, 0x40, 0x00, 0x00}, // 'i'
    {0x40, 0x80, 0x84, 0x7D, 0x00, 0x00}, // 'j'
    {0x7F, 0x10, 0x28, 0x44, 0x00, 0x00}, // 'k'
    {0x00, 0x41, 0x7F, 0x40, 0x00, 0x00}, // 'l'
    {0x7C, 0x04, 0x18, 0x04, 0x7C, 0x00}, // 'm'
    {0x7C, 0x08, 0x04, 0x04, 0x78, 0x00}, // 'n'
    {0x38, 0x44, 0x44, 0x44, 0x38, 0x00}, // 'o'
    {0xFC, 0x24, 0x24, 0x24, 0x18, 0x00}, // 'p'
    {0x18, 0x24, 0x24, 0x24, 0xFC, 0x00}, // 'q'
    {0x7C, 0x08, 0x04, 0x04, 0x08, 0x00}, // 'r'
    {0x48, 0x54, 0x54, 0x54, 0x24, 0x00}, // 's'
    {0x04, 0x3F, 0x44, 0x40, 0x20, 0x00}, // 't'
    {0x3C, 0x40, 0x40, 0x20, 0x7C, 0x00}, // 'u'
    {0x1C, 0x20, 0x40, 0x20, 0x1C, 0x00}, // 'v'
    {0x3C, 0x40, 0x30, 0x40, 0x3C, 0x00}, // 'w'
    {0x44, 0x28, 0x10, 0x28, 0x44, 0x00}, // 'x'
    {0x1C, 0xA0, 0xA0, 0xA0, 0x7C, 0x00}, // 'y'
    {0x44, 0x64, 0x54, 0x4C, 0x44, 0x00}, // 'z'
    {0x00, 0x08, 0x36, 0x41, 0x00, 0x00}, // '{'
    {0x00, 0x00, 0x77, 0x00, 0x00, 0x00}, // '|'
    {0x00, 0x41, 0x36, 0x08, 0x00, 0x00}, // '}'
    {0x08, 0x04, 0x08, 0x10, 0x08, 0x00}, // '~'
};

static const uint8_t FONT5X7[][5] = {
    {0x00, 0x00, 0x00, 0x00, 0x00}, // ' '
    {0x00, 0x00, 0x5F, 0x00, 0x00}, // '!'
    {0x00, 0x07, 0x00, 0x07, 0x00}, // '"'
    {0x14, 0x7F, 0x14, 0x7F, 0x14}, // '#'
    {0x24, 0x2A, 0x7F, 0x2A, 0x12}, // '$'
    {0x23, 0x13, 0x08, 0x64, 0x62}, // '%'
    {0x36, 0x49, 0x55, 0x22, 0x50}, // '&'
    {0x00, 0x05, 0x03, 0x00, 0x00}, // '''
    {0x00, 0x1C, 0x22, 0x41, 0x00}, // '('
    {0x00, 0x41, 0x22, 0x1C, 0x00}, // ')'
    {0x14, 0x08, 0x3E, 0x08, 0x14}, // '*'
    {0x08, 0x08, 0x3E, 0x08, 0x08}, // '+'
    {0x00, 0x50, 0x30, 0x00, 0x00}, // ','
    {0x08, 0x08, 0x08, 0x08, 0x08}, // '-'
    {0x00, 0x60, 0x60, 0x00, 0x00}, // '.'
    {0x20, 0x10, 0x08, 0x04, 0x02}, // '/'
    {0x3E, 0x51, 0x49, 0x45, 0x3E}, // '0'
    {0x00, 0x42, 0x7F, 0x40, 0x00}, // '1'
    {0x42, 0x61, 0x51, 0x49, 0x46}, // '2'
    {0x21, 0x41, 0x45, 0x4B, 0x31}, // '3'
    {0x18, 0x14, 0x12, 0x7F, 0x10}, // '4'
    {0x27, 0x45, 0x45, 0x45, 0x39}, // '5'
    {0x3C, 0x4A, 0x49, 0x49, 0x30}, // '6'
    {0x01, 0x71, 0x09, 0x05, 0x03}, // '7'
    {0x36, 0x49, 0x49, 0x49, 0x36}, // '8'
    {0x06, 0x49, 0x49, 0x29, 0x1E}, // '9'
    {0x00, 0x36, 0x36, 0x00, 0x00}, // ':'
    {0x00, 0x56, 0x36, 0x00, 0x00}, // ';'
    {0x08, 0x14, 0x22, 0x41, 0x00}, // '<'
    {0x14, 0x14, 0x14, 0x14, 0x14}, // '='
    {0x00, 0x41, 0x22, 0x14, 0x08}, // '>'
    {0x02, 0x01, 0x51, 0x09, 0x06}, // '?'
    {0x32, 0x49, 0x79, 0x41, 0x3E}, // '@'
    {0x7E, 0x11, 0x11, 0x11, 0x7E}, // 'A'
    {0x7F, 0x49, 0x49, 0x49, 0x36}, // 'B'
    {0x3E, 0x41, 0x41, 0x41, 0x22}, // 'C'
    {0x7F, 0x41, 0x41, 0x22, 0x1C}, // 'D'
    {0x7F, 0x49, 0x49, 0x49, 0x41}, // 'E'
    {0x7F, 0x09, 0x09, 0x09, 0x01}, // 'F'
    {0x3E, 0x41, 0x49, 0x49, 0x7A}, // 'G'
    {0x7F, 0x08, 0x08, 0x08, 0x7F}, // 'H'
    {0x00, 0x41, 0x7F, 0x41, 0x00}, // 'I'
    {0x20, 0x40, 0x41, 0x3F, 0x01}, // 'J'
    {0x7F, 0x08, 0x14, 0x22, 0x41}, // 'K'
    {0x7F, 0x40, 0x40, 0x40, 0x40}, // 'L'
    {0x7F, 0x02, 0x0C, 0x02, 0x7F}, // 'M'
    {0x7F, 0x04, 0x08, 0x10, 0x7F}, // 'N'
    {0x3E, 0x41, 0x41, 0x41, 0x3E}, // 'O'
    {0x7F, 0x09, 0x09, 0x09, 0x06}, // 'P'
    {0x3E, 0x41, 0x51, 0x21, 0x5E}, // 'Q'
    {0x7F, 0x09, 0x19, 0x29, 0x46}, // 'R'
    {0x46, 0x49, 0x49, 0x49, 0x31}, // 'S'
    {0x01, 0x01, 0x7F, 0x01, 0x01}, // 'T'
    {0x3F, 0x40, 0x40, 0x40, 0x3F}, // 'U'
    {0x1F, 0x20, 0x40, 0x20, 0x1F}, // 'V'
    {0x3F, 0x40, 0x38, 0x40, 0x3F}, // 'W'
    {0x63, 0x14, 0x08, 0x14, 0x63}, // 'X'
    {0x07, 0x08, 0x70, 0x08, 0x07}, // 'Y'
    {0x61, 0x51, 0x49, 0x45, 0x43}, // 'Z'
    {0x00, 0x7F, 0x41, 0x41, 0x00}, // '['
    {0x02, 0x04, 0x08, 0x10, 0x20}, // '\'
    {0x00, 0x41, 0x41, 0x7F, 0x00}, // ']'
    {0x04, 0x02, 0x01, 0x02, 0x04}, // '^'
    {0x40, 0x40, 0x40, 0x40, 0x40}, // '_'
    {0x00, 0x01, 0x02, 0x04, 0x00}, // '`'
    {0x20, 0x54, 0x54, 0x54, 0x78}, // 'a'
    {0x7F, 0x48, 0x44, 0x44, 0x38}, // 'b'
    {0x38, 0x44, 0x44, 0x44, 0x20}, // 'c'
    {0x38, 0x44, 0x44, 0x48, 0x7F}, // 'd'
    {0x38, 0x54, 0x54, 0x54, 0x18}, // 'e'
    {0x08, 0x7E, 0x09, 0x01, 0x02}, // 'f'
    {0x0C, 0x52, 0x52, 0x52, 0x3E}, // 'g'
    {0x7F, 0x08, 0x04, 0x04, 0x78}, // 'h'
    {0x00, 0x44, 0x7D, 0x40, 0x00}, // 'i'
    {0x20, 0x40, 0x44, 0x3D, 0x00}, // 'j'
    {0x7F, 0x10, 0x28, 0x44, 0x00}, // 'k'
    {0x00, 0x41, 0x7F, 0x40, 0x00}, // 'l'
    {0x7C, 0x04, 0x18, 0x04, 0x78}, // 'm'
    {0x7C, 0x08, 0x04, 0x04, 0x78}, // 'n'
    {0x38, 0x44, 0x44, 0x44, 0x38}, // 'o'
    {0x7C, 0x14, 0x14, 0x14, 0x08}, // 'p'
    {0x08, 0x14, 0x14, 0x18, 0x7C}, // 'q'
    {0x7C, 0x08, 0x04, 0x04, 0x08}, // 'r'
    {0x48, 0x54, 0x54, 0x54, 0x20}, // 's'
    {0x04, 0x3F, 0x44, 0x40, 0x20}, // 't'
    {0x3C, 0x40, 0x40, 0x20, 0x7C}, // 'u'
    {0x1C, 0x20, 0x40, 0x20, 0x1C}, // 'v'
    {0x3C, 0x40, 0x30, 0x40, 0x3C}, // 'w'
    {0x44, 0x28, 0x10, 0x28, 0x44}, // 'x'
    {0x0C, 0x50, 0x50, 0x50, 0x3C}, // 'y'
    {0x44, 0x64, 0x54, 0x4C, 0x44}, // 'z'
    {0x00, 0x08, 0x36, 0x41, 0x00}, // '{'
    {0x00, 0x00, 0x7F, 0x00, 0x00}, // '|'
    {0x00, 0x41, 0x36, 0x08, 0x00}, // '}'
    {0x10, 0x08, 0x08, 0x10, 0x08}, // '~'
};

HX8357D::HX8357D(uint8_t d0, uint8_t cs, uint8_t dc,
                 uint8_t rd, uint8_t rst, uint8_t bl,
                 PIO pio, uint sm)
    : _d0(d0), _wr(d0 + 8),
      _cs(cs), _dc(dc), _rd(rd), _rst(rst), _bl(bl),
      _pio(pio), _sm(sm), _pio_offset(0), _dma_chan(-1)
{
}

void HX8357D::_initGPIO()
{
    auto out = [](uint8_t pin, bool val)
    {
        if (pin == 0xFF)
            return;
        gpio_init(pin);
        gpio_set_dir(pin, GPIO_OUT);
        gpio_put(pin, val);
    };
    out(_cs, true);
    out(_dc, true);
    out(_rst, true);

    // RD must always be high even if unused — floating RD causes bus contention
    if (_rd != 0xFF)
    {
        out(_rd, true);
    }
    else
    {
        // No RD pin specified but we still need it high on the display side
        // Connect RD to 3.3V physically, or specify the pin
    }
}

void HX8357D::_initPIO()
{
    _pio_offset = pio_add_program(_pio, &hx8357d_bus_program);
    hx8357d_bus_program_init(_pio, _sm, _pio_offset,
                             _d0, _wr,
                             clock_get_hz(clk_sys));
}

void HX8357D::_initDMA()
{
    _dma_chan = dma_claim_unused_channel(true);
    dma_channel_config cfg = dma_channel_get_default_config(_dma_chan);
    channel_config_set_transfer_data_size(&cfg, DMA_SIZE_8);
    channel_config_set_read_increment(&cfg, true);
    channel_config_set_write_increment(&cfg, false);
    channel_config_set_dreq(&cfg, hx8357d_bus_dreq(_pio, _sm));
    dma_channel_configure(_dma_chan, &cfg, &_pio->txf[_sm], nullptr, 0, false);
}

// ===========================================================================
// Display register init sequence
// Exactly as it was when things were working, with no changes.
// ===========================================================================
void HX8357D::_initDisplay()
{
    writeCommand(HX8357D_CMD::SWRESET);
    sleep_ms(120);

    {
        uint8_t d[] = {0xFF, 0x83, 0x57};
        _writeCommandData(HX8357D_CMD::SETEXTC, d, 3);
    }
    {
        uint8_t d[] = {0x00, 0x00, 0x06, 0x06}; // changed first byte to 00 instead of 80
        _writeCommandData(HX8357D_CMD::SETRGB, d, 4);
    }
    { // moved com above set cyc
        uint8_t d[] = {0x25, 0x00};
        _writeCommandData(HX8357D_CMD::SETCOM, d, 2);
    }
    {
        uint8_t d[] = {0x68, 0x01};
        _writeCommandData(HX8357D_CMD::SETOSC, d, 2);
    }
    {
        uint8_t d[] = {0x09};
        _writeCommandData(HX8357D_CMD::SETPANEL, d, 1);
    }
    {
        uint8_t d[] = {0x00, 0x15, 0x1C, 0x1C, 0x83, 0xAA};
        _writeCommandData(HX8357D_CMD::SETPWR1, d, sizeof(d));
    }
    {
        // uint8_t d[] = {0x00, 0x01, 0x3C, 0x1E, 0x03};
        // _writeCommandData(HX8357D_CMD::SETSTBA, d, 5);
        // Adafruit's SETSTBA
        uint8_t d[] = {0x50, 0x50, 0x01, 0x3C, 0x1E, 0x08};
        _writeCommandData(HX8357D_CMD::SETSTBA, d, 6);
    }
    {
        uint8_t g[] = {0x02, 0x0a, 0x11, 0x1d, 0x23, 0x35, 0x41, 0x4b,
                       0x4b, 0x42, 0x3A, 0x27, 0x1B, 0x08, 0x09};
        _writeCommandData(HX8357D_CMD::SETGAMMA, g, sizeof(g));
    }
    {
        // uint8_t d[] = {0x02};
        // _writeCommandData(HX8357D_CMD::SETCYC, d, 1);
        // Adafruit's full SETCYC
        uint8_t d[] = {0x02, 0x40, 0x00, 0x2A, 0x2A, 0x0D, 0x78};
        _writeCommandData(HX8357D_CMD::SETCYC, d, 7);
    }
    {
        uint8_t d[] = {0x05};
        _writeCommandData(HX8357D_CMD::COLMOD, d, 1);
    }
    {
        uint8_t d[] = {0x00};
        _writeCommandData(HX8357D_CMD::TEON, d, 1);
    }
    {
        uint8_t d[] = {0x00, 0x02};
        _writeCommandData(HX8357D_CMD::TEARLINE, d, 2);
    }
    // At end of _initDisplay, before SLPOUT
    {
        uint8_t madctl = HX8357D_MADCTL::BGR | HX8357D_MADCTL::MV | HX8357D_MADCTL::MX;
        _writeCommandData(HX8357D_CMD::MADCTL, &madctl, 1);
    }

    writeCommand(HX8357D_CMD::SLPOUT);
    sleep_ms(6);
    writeCommand(HX8357D_CMD::DISPON);
    // sleep_ms(50);
}
#include <stdio.h>

void HX8357D::begin()
{
    _initGPIO();
    _initPIO();
    _initDMA();
    reset();
    // pio_sm_set_clkdiv(_pio, _sm, 3.0f);
    double safeDiv = (double)clock_get_hz(clk_sys) / 100097755.0f;

    if (safeDiv < 1.0f)
        safeDiv = 1.0f;
    pio_sm_set_clkdiv(_pio, _sm, safeDiv);
    _initDisplay();
    safeDiv = (double)clock_get_hz(clk_sys) / 100097755.0f;
    pio_sm_set_clkdiv(_pio, _sm, safeDiv);
    // pio_sm_set_clkdiv(_pio, _sm, 1.0f);
    printf("clk: %uhz\n", clock_get_hz(clk_sys));
    pio_sm_clkdiv_restart(_pio, _sm);
}

void HX8357D::reset()
{
    if (_rst == 0xFF)
        return;
    gpio_put(_rst, 0);
    sleep_ms(50);
    gpio_put(_rst, 1);
    sleep_ms(150);
}

void HX8357D::displayOn() { writeCommand(HX8357D_CMD::DISPON); }
void HX8357D::displayOff() { writeCommand(HX8357D_CMD::DISPOFF); }

void HX8357D::setBacklight(uint8_t brightness)
{
    // if (_bl == 0xFF)
    //     return;
    if (brightness == 0)
    {
        gpio_put(_bl, 0);
        return;
    }
    if (brightness == 127)
    {
        gpio_put(_bl, 1);
        return;
    }
    uint slice = pwm_gpio_to_slice_num(_bl);
    uint channel = pwm_gpio_to_channel(_bl);
    pwm_set_wrap(slice, 127);
    pwm_set_clkdiv(slice, 6250.0f);
    pwm_set_gpio_level(_bl, brightness);
    pwm_set_enabled(slice, true);
    gpio_set_function(_bl, GPIO_FUNC_PWM);
}

// FIX 1: removed BGR bit — colours were swapped (blue appeared pink).
void HX8357D::setRotation(Rotation r)
{
    _rotation = r;
    uint8_t madctl{};
    switch (r)
    {
    case Rotation::Portrait_0:
        _width = HX8357D_HEIGHT;
        _height = HX8357D_WIDTH;
        break;
    case Rotation::Landscape_90:
        madctl |= HX8357D_MADCTL::MV | HX8357D_MADCTL::MY;
        _width = HX8357D_WIDTH;
        _height = HX8357D_HEIGHT;
        break;
    case Rotation::Portrait_180:
        madctl |= HX8357D_MADCTL::MX | HX8357D_MADCTL::MY;
        _width = HX8357D_HEIGHT;
        _height = HX8357D_WIDTH;
        break;
    case Rotation::Landscape_270:
        madctl |= HX8357D_MADCTL::MV | HX8357D_MADCTL::MX;
        _width = HX8357D_WIDTH;
        _height = HX8357D_HEIGHT;
        break;
    }
    writeCommand(HX8357D_CMD::MADCTL);
    writeData(madctl);
}

uint8_t HX8357D::readRegister(uint8_t cmd, uint8_t *buf, uint8_t len)
{
    if (_rd == 0xFF || len == 0)
        return 0;

    // 1. Flush PIO and pause it
    _pio_flush();
    pio_sm_set_enabled(_pio, _sm, false);

    // 2. Take WR high and switch to plain GPIO output
    gpio_init(_wr);
    gpio_set_dir(_wr, GPIO_OUT);
    gpio_put(_wr, 1);

    // 3. Switch D0-D7 to plain GPIO outputs for writing the command
    for (uint8_t i = 0; i < 8; ++i)
    {
        gpio_init(_d0 + i);
        gpio_set_dir(_d0 + i, GPIO_OUT);
        gpio_put(_d0 + i, (cmd >> i) & 1);
    }

    // 4. Write command byte — DC low, CS low, pulse WR
    _dc_cmd();
    _cs_low();
    sleep_us(1);
    gpio_put(_wr, 0);
    sleep_us(10);
    gpio_put(_wr, 1);
    sleep_us(10);

    // 5. Switch D0-D7 to inputs for reading
    for (uint8_t i = 0; i < 8; ++i)
    {
        gpio_init(_d0 + i);
        gpio_set_dir(_d0 + i, GPIO_IN);
        gpio_pull_up(_d0 + i);
    }

    // 6. Switch to data phase
    _dc_dat();
    sleep_us(10);

    // 7. Dummy read cycle (HX8357D requires one dummy before real data)
    gpio_put(_rd, 0);
    sleep_us(10);
    gpio_put(_rd, 1);
    sleep_us(10);

    // 8. Read bytes
    uint8_t count = 0;
    for (uint8_t i = 0; i < len; ++i)
    {
        gpio_put(_rd, 0);
        sleep_us(10);
        uint8_t val = 0;
        for (uint8_t bit = 0; bit < 8; ++bit)
            val |= (gpio_get(_d0 + bit) << bit);
        gpio_put(_rd, 1);
        sleep_us(10);
        buf[count++] = val;
    }

    _cs_high();

    // 9. Restore everything back to PIO control
    // Re-initialise data pins and WR under PIO ownership
    pio_sm_set_consecutive_pindirs(_pio, _sm, _d0, 8, true);
    pio_sm_set_consecutive_pindirs(_pio, _sm, _wr, 1, true);
    for (uint8_t i = 0; i < 8; ++i)
        pio_gpio_init(_pio, _d0 + i);
    pio_gpio_init(_pio, _wr);

    // Restart the state machine cleanly
    pio_sm_restart(_pio, _sm);
    pio_sm_exec(_pio, _sm, pio_encode_jmp(_pio_offset));
    pio_sm_set_enabled(_pio, _sm, true);

    return count;
}

void HX8357D::invertDisplay(bool inv)
{
    writeCommand(inv ? HX8357D_CMD::INVON : HX8357D_CMD::INVOFF);
}

void HX8357D::writeCommand(uint8_t cmd)
{
    _pio_flush();
    _dc_cmd();
    _cs_low();
    _pio_write8(cmd);
    _pio_flush();
    _cs_high();
    // sleep_us(2); // tCSH — CS must stay high briefly between transactions
    _dc_dat();
}

void HX8357D::writeData(uint8_t data)
{
    _dc_dat();
    _cs_low();
    _pio_write8(data);
    _pio_flush();
    _cs_high();
}

void HX8357D::writeData16(uint16_t data)
{
    _dc_dat();
    _cs_low();
    _pio_write8(static_cast<uint8_t>(data >> 8));
    _pio_write8(static_cast<uint8_t>(data & 0xFF));
    _pio_flush();
    _cs_high();
}

void HX8357D::_writeCommandData(uint8_t cmd, const uint8_t *data, size_t len)
{
    writeCommand(cmd);
    // sleep_us(5); // give display time to process command before data
    _dc_dat();
    _cs_low();
    for (size_t i = 0; i < len; ++i)
        _pio_write8(data[i]);
    _pio_flush();
    _cs_high();
}

void HX8357D::setAddrWindow(uint16_t x0, uint16_t y0, uint16_t x1, uint16_t y1)
{
    _pio_flush();
    _cs_low(); // CS low FIRST
    _dc_cmd(); // then DC

    _pio_write8(HX8357D_CMD::CASET);
    _pio_flush();
    _dc_dat();
    _pio_write8(x0 >> 8);
    _pio_write8(x0 & 0xFF);
    _pio_write8(x1 >> 8);
    _pio_write8(x1 & 0xFF);

    _pio_flush();
    _dc_cmd();
    _pio_write8(HX8357D_CMD::PASET);
    _pio_flush();
    _dc_dat();
    _pio_write8(y0 >> 8);
    _pio_write8(y0 & 0xFF);
    _pio_write8(y1 >> 8);
    _pio_write8(y1 & 0xFF);

    _pio_flush();
    _dc_cmd();
    _pio_write8(HX8357D_CMD::RAMWR);
    _pio_flush();
    _dc_dat();
    // CS stays LOW — caller releases with _cs_high()
}

void HX8357D::writePixels(const uint16_t *pixels, uint32_t count)
{
    dma_channel_config cfg = dma_channel_get_default_config(_dma_chan);
    channel_config_set_transfer_data_size(&cfg, DMA_SIZE_8);
    channel_config_set_read_increment(&cfg, true);
    channel_config_set_write_increment(&cfg, false);
    channel_config_set_dreq(&cfg, hx8357d_bus_dreq(_pio, _sm));
    dma_channel_configure(_dma_chan, &cfg, &_pio->txf[_sm], pixels, count * 2, true);
}

void HX8357D::writeDMA(const uint16_t *pixels, uint32_t count)
{
    waitDMA();
    dma_channel_config cfg = dma_channel_get_default_config(_dma_chan);
    channel_config_set_transfer_data_size(&cfg, DMA_SIZE_8);
    channel_config_set_read_increment(&cfg, true);
    channel_config_set_write_increment(&cfg, false);
    channel_config_set_dreq(&cfg, hx8357d_bus_dreq(_pio, _sm));
    dma_channel_configure(_dma_chan, &cfg,
                          (uint8_t *)&_pio->txf[_sm] + 3, // MSB of 32-bit FIFO word
                          (const uint8_t *)pixels, count * 2, true);
}

void HX8357D::fillScreenDMA(uint16_t colour)

{

    uint8_t hi = colour >> 8;

    uint8_t lo = colour & 0xFF;

    static uint8_t dmaBuf[960]; // one row at a time

    for (int i = 0; i < 960; i += 2)

    {

        dmaBuf[i] = hi;

        dmaBuf[i + 1] = lo;
    }

    setAddrWindow(0, 0, _width - 1, _height - 1);

    for (int row = 0; row < _height; row++)

    {

        dma_channel_config cfg = dma_channel_get_default_config(_dma_chan);

        channel_config_set_transfer_data_size(&cfg, DMA_SIZE_8);

        channel_config_set_read_increment(&cfg, true);

        channel_config_set_write_increment(&cfg, false);

        channel_config_set_dreq(&cfg, hx8357d_bus_dreq(_pio, _sm));

        dma_channel_configure(_dma_chan, &cfg, &_pio->txf[_sm], dmaBuf, 960, true);

        dma_channel_wait_for_finish_blocking(_dma_chan);
    }

    _pio_flush();

    _cs_high();
}

void HX8357D::waitDMA()
{
    if (_dma_chan >= 0)
        dma_channel_wait_for_finish_blocking(_dma_chan);
    _pio_flush();
    _cs_high();
}

void HX8357D::fillScreen(uint16_t colour)
{
    fillRect(0, 0, _width, _height, colour);
}

void HX8357D::fillScreenRGB888(uint8_t r, uint8_t g, uint8_t b)
{
    setAddrWindow(0, 0, _width - 1, _height - 1);
    uint32_t count = (uint32_t)_width * _height;
    for (uint32_t i = 0; i < count; ++i)
    {
        _pio_write8(r);
        _pio_write8(g);
        _pio_write8(b);
    }
    _pio_flush();
    _cs_high();
}

void HX8357D::drawPixelRGB888(int16_t x, int16_t y, uint8_t r, uint8_t g, uint8_t b)
{
    if (x < 0 || y < 0 || x >= _width || y >= _height)
        return;
    setAddrWindow(x, y, x, y);
    _pio_write8(r);
    _pio_write8(g);
    _pio_write8(b);
    _pio_flush();
    _cs_high();
}

void HX8357D::drawVLineRGB888(int16_t x, int16_t y, int16_t h,
                              uint8_t r, uint8_t g, uint8_t b)
{
    if (x < 0 || x >= _width || y >= _height || h <= 0)
        return;
    if (y < 0)
    {
        h += y;
        y = 0;
    }
    if (y + h > _height)
        h = _height - y;
    setAddrWindow(x, y, x, y + h - 1);
    for (int16_t i = 0; i < h; ++i)
    {
        _pio_write8(r);
        _pio_write8(g);
        _pio_write8(b);
    }
    _pio_flush();
    _cs_high();
}

void HX8357D::fillRectRGB888(int16_t x, int16_t y, int16_t w, int16_t h,
                             uint8_t r, uint8_t g, uint8_t b)
{
    if (x >= _width || y >= _height || w <= 0 || h <= 0)
        return;
    if (x < 0)
    {
        w += x;
        x = 0;
    }
    if (y < 0)
    {
        h += y;
        y = 0;
    }
    if (x + w > _width)
        w = _width - x;
    if (y + h > _height)
        h = _height - y;
    setAddrWindow(x, y, x + w - 1, y + h - 1);
    uint32_t count = (uint32_t)w * h;
    for (uint32_t i = 0; i < count; ++i)
    {
        _pio_write8(r);
        _pio_write8(g);
        _pio_write8(b);
    }
    _pio_flush();
    _cs_high();
}

void HX8357D::drawPixel(int16_t x, int16_t y, uint16_t colour)
{
    if (x < 0 || y < 0 || x >= _width || y >= _height)
        return;
    setAddrWindow(x, y, x, y);
    _pio_write8(colour >> 8);
    _pio_write8(colour & 0xFF);
    _pio_flush();
    _cs_high();
}

void HX8357D::drawHLine(int16_t x, int16_t y, int16_t w, uint16_t colour)
{
    if (y < 0 || y >= _height || x >= _width || w <= 0)
        return;
    if (x < 0)
    {
        w += x;
        x = 0;
    }
    if (x + w > _width)
        w = _width - x;
    setAddrWindow(x, y, x + w - 1, y);
    uint8_t hi = colour >> 8, lo = colour & 0xFF;
    for (int16_t i = 0; i < w; ++i)
    {
        _pio_write8(hi);
        _pio_write8(lo);
    }
    _pio_flush();
    _cs_high();
}

void HX8357D::drawVLine(int16_t x, int16_t y, int16_t h, uint16_t colour)
{
    if (x < 0 || x >= _width || y >= _height || h <= 0)
        return;
    if (y < 0)
    {
        h += y;
        y = 0;
    }
    if (y + h > _height)
        h = _height - y;
    setAddrWindow(x, y, x, y + h - 1);
    uint8_t hi = colour >> 8, lo = colour & 0xFF;
    for (int16_t i = 0; i < h; ++i)
    {
        _pio_write8(hi);
        _pio_write8(lo);
    }
    _pio_flush();
    _cs_high();
}

// FIX 2: single continuous burst — CS stays LOW for entire fill.
void HX8357D::fillRect(int16_t x, int16_t y, int16_t w, int16_t h, uint16_t colour)
{
    if (x >= _width || y >= _height || w <= 0 || h <= 0)
        return;
    if (x < 0)
    {
        w += x;
        x = 0;
    }
    if (y < 0)
    {
        h += y;
        y = 0;
    }
    if (x + w > _width)
        w = _width - x;
    if (y + h > _height)
        h = _height - y;
    setAddrWindow(x, y, x + w - 1, y + h - 1);
    uint32_t count = static_cast<uint32_t>(w) * h;
    uint8_t hi = colour >> 8, lo = colour & 0xFF;
    for (uint32_t i = 0; i < count; ++i)
    {
        _pio_write8(hi);
        _pio_write8(lo);
    }
    _pio_flush();
    _cs_high();
}

void HX8357D::drawRect(int16_t x, int16_t y, int16_t w, int16_t h, uint16_t colour)
{
    drawHLine(x, y, w, colour);
    drawHLine(x, y + h - 1, w, colour);
    drawVLine(x, y, h, colour);
    drawVLine(x + w - 1, y, h, colour);
}

void HX8357D::drawLine(int16_t x0, int16_t y0, int16_t x1, int16_t y1, uint16_t colour)
{
    bool steep = std::abs(y1 - y0) > std::abs(x1 - x0);
    if (steep)
    {
        std::swap(x0, y0);
        std::swap(x1, y1);
    }
    if (x0 > x1)
    {
        std::swap(x0, x1);
        std::swap(y0, y1);
    }
    int16_t dx = x1 - x0, dy = std::abs(y1 - y0);
    int16_t err = dx / 2, ystep = (y0 < y1) ? 1 : -1;
    for (; x0 <= x1; ++x0)
    {
        if (steep)
            drawPixel(y0, x0, colour);
        else
            drawPixel(x0, y0, colour);
        err -= dy;
        if (err < 0)
        {
            y0 += ystep;
            err += dx;
        }
    }
}

void HX8357D::_drawCircleHelper(int16_t cx, int16_t cy, int16_t r,
                                uint8_t corners, uint16_t colour)
{
    int16_t f = 1 - r, ddx = 1, ddy = -2 * r, x = 0, y = r;
    while (x < y)
    {
        if (f >= 0)
        {
            --y;
            ddy += 2;
            f += ddy;
        }
        ++x;
        ddx += 2;
        f += ddx;
        if (corners & 0x4)
        {
            drawPixel(cx + x, cy + y, colour);
            drawPixel(cx + y, cy + x, colour);
        }
        if (corners & 0x2)
        {
            drawPixel(cx + x, cy - y, colour);
            drawPixel(cx + y, cy - x, colour);
        }
        if (corners & 0x8)
        {
            drawPixel(cx - y, cy + x, colour);
            drawPixel(cx - x, cy + y, colour);
        }
        if (corners & 0x1)
        {
            drawPixel(cx - y, cy - x, colour);
            drawPixel(cx - x, cy - y, colour);
        }
    }
}

void HX8357D::drawCircle(int16_t cx, int16_t cy, int16_t r, uint16_t colour)
{
    drawPixel(cx, cy + r, colour);
    drawPixel(cx, cy - r, colour);
    drawPixel(cx + r, cy, colour);
    drawPixel(cx - r, cy, colour);
    _drawCircleHelper(cx, cy, r, 0xF, colour);
}

void HX8357D::_fillCircleHelper(int16_t cx, int16_t cy, int16_t r,
                                uint8_t sides, int16_t delta, uint16_t colour)
{
    int16_t f = 1 - r, ddx = 1, ddy = -2 * r, x = 0, y = r;
    while (x < y)
    {
        if (f >= 0)
        {
            --y;
            ddy += 2;
            f += ddy;
        }
        ++x;
        ddx += 2;
        f += ddx;
        if (sides & 0x1)
        {
            drawHLine(cx - x, cy + y, 2 * x + 1 + delta, colour);
            drawHLine(cx - y, cy + x, 2 * y + 1 + delta, colour);
        }
        if (sides & 0x2)
        {
            drawHLine(cx - x, cy - y, 2 * x + 1 + delta, colour);
            drawHLine(cx - y, cy - x, 2 * y + 1 + delta, colour);
        }
    }
}

void HX8357D::fillCircle(int16_t cx, int16_t cy, int16_t r, uint16_t colour)
{
    drawVLine(cx, cy - r, 2 * r + 1, colour);
    _fillCircleHelper(cx, cy, r, 0x3, 0, colour);
}

void HX8357D::drawTriangle(int16_t x0, int16_t y0,
                           int16_t x1, int16_t y1,
                           int16_t x2, int16_t y2, uint16_t colour)
{
    drawLine(x0, y0, x1, y1, colour);
    drawLine(x1, y1, x2, y2, colour);
    drawLine(x2, y2, x0, y0, colour);
}

void HX8357D::fillTriangle(int16_t x0, int16_t y0,
                           int16_t x1, int16_t y1,
                           int16_t x2, int16_t y2, uint16_t colour)
{
    if (y0 > y1)
    {
        std::swap(y0, y1);
        std::swap(x0, x1);
    }
    if (y1 > y2)
    {
        std::swap(y1, y2);
        std::swap(x1, x2);
    }
    if (y0 > y1)
    {
        std::swap(y0, y1);
        std::swap(x0, x1);
    }
    if (y0 == y2)
    {
        int16_t a = x0, b = x0;
        if (x1 < a)
            a = x1;
        else if (x1 > b)
            b = x1;
        if (x2 < a)
            a = x2;
        else if (x2 > b)
            b = x2;
        drawHLine(a, y0, b - a + 1, colour);
        return;
    }
    int32_t dx01 = x1 - x0, dy01 = y1 - y0, dx02 = x2 - x0, dy02 = y2 - y0;
    int32_t dx12 = x2 - x1, dy12 = y2 - y1, sa = 0, sb = 0;
    int16_t last = (y1 == y2) ? y1 : y1 - 1;
    for (int16_t y = y0; y <= last; ++y)
    {
        int16_t a = x0 + sa / dy01, b = x0 + sb / dy02;
        sa += dx01;
        sb += dx02;
        if (a > b)
            std::swap(a, b);
        drawHLine(a, y, b - a + 1, colour);
    }
    sa = dx12 * (y1 - y0);
    sb = dx02 * (y1 - y0);
    for (int16_t y = y1; y <= y2; ++y)
    {
        int16_t a = x1 + sa / dy12, b = x0 + sb / dy02;
        sa += dx12;
        sb += dx02;
        if (a > b)
            std::swap(a, b);
        drawHLine(a, y, b - a + 1, colour);
    }
}

void HX8357D::setCursor(int16_t x, int16_t y)
{
    _cursorX = x;
    _cursorY = y;
}
void HX8357D::setTextColor(uint16_t fg, uint16_t bg)
{
    _textFg = fg;
    _textBg = bg;
}
void HX8357D::setTextSize(uint8_t s) { _textSize = s ? s : 1; }

void HX8357D::drawChar(int16_t x, int16_t y, char c,
                       uint16_t fg, uint16_t bg, uint8_t size)
{
    if (c < 0x20 || c > 0x7E)
        c = '?';
    const uint8_t *g = FONT6X8[c - 0x20];

    // Draw 9 rows (8 glyph + 1 gap below)
    for (int8_t row = 0; row < 9; ++row)
    {
        int16_t px = x;
        int16_t py = (size == 1) ? y + row : y + row * size;

        setAddrWindow(px, py, px + 7 * size - 1, py + (size == 1 ? 0 : size - 1));

        for (int8_t col = 0; col < 7; ++col)
        {
            // 6 glyph columns + 1 gap column; row 8 is gap row
            uint16_t colour = bg;
            if (col < 6 && row < 8)
            {
                colour = (g[col] & (1 << row)) ? fg : bg;
            }
            uint8_t hi = colour >> 8, lo = colour & 0xFF;
            uint8_t cnt = (size == 1) ? 1 : size;
            for (uint8_t s = 0; s < cnt; ++s)
            {
                _pio_write8(hi);
                _pio_write8(lo);
            }
        }
        _pio_flush();
        _cs_high();

        if (size > 1)
        {
            for (uint8_t rep = 1; rep < size; ++rep)
            {
                py++;
                setAddrWindow(px, py, px + 7 * size - 1, py);
                for (int8_t col = 0; col < 7; ++col)
                {
                    uint16_t colour = bg;
                    if (col < 6 && row < 8)
                    {
                        colour = (g[col] & (1 << row)) ? fg : bg;
                    }
                    uint8_t hi = colour >> 8, lo = colour & 0xFF;
                    for (uint8_t s = 0; s < size; ++s)
                    {
                        _pio_write8(hi);
                        _pio_write8(lo);
                    }
                }
                _pio_flush();
                _cs_high();
            }
        }
    }
}

void HX8357D::print(const char *str)
{
    while (*str)
    {
        if (*str == '\n')
        {
            _cursorY += 8 * _textSize;
            _cursorX = 0;
        }
        else if (*str == '\r')
        {
            _cursorX = 0;
        }
        else
        {
            if (_cursorX + 6 * _textSize > _width)
            {
                _cursorX = 0;
                _cursorY += 8 * _textSize;
            }
            drawChar(_cursorX, _cursorY, *str, _textFg, _textBg, _textSize);
            _cursorX += 6 * _textSize;
        }
        ++str;
    }
}

void HX8357D::print(int16_t x, int16_t y, const char *str)
{
    setCursor(x, y);
    print(str);
}

void HX8357D::printSmooth(int16_t x, int16_t y, const char *str,
                          uint16_t fg, uint16_t bg, uint8_t size)
{
    _cursorX = x;
    _cursorY = y;
    _smoothFg = fg;
    _smoothBg = bg;
    _smoothSize = size;
    printSmooth(str);
}

void HX8357D::printSmooth(const char *str)
{
    const FontSize *fs = gfont_find(_smoothSize);
    int16_t lineH = fs->height + _smoothLineSpacing;
    while (*str)
    {
        char c = *str++;
        if (c == '\n')
        {
            _cursorY += lineH;
            _cursorX = 0;
            continue;
        }
        if (c == '\r')
        {
            _cursorX = 0;
            continue;
        }
        if (c < GFONT_FIRST || c > GFONT_LAST)
        {
            _cursorX += fs->height / 2;
            continue;
        }

        const GlyphInfo &gi = fs->glyphs[c - GFONT_FIRST];
        uint8_t gw = gi.width;
        uint16_t off = gi.offset;
        uint8_t stride = (gw + 1) / 2;

        if (_cursorX + gw > _width)
        {
            _cursorX = 0;
            _cursorY += lineH;
        }

        for (uint8_t row = 0; row < fs->height; ++row)
        {
            setAddrWindow(_cursorX, _cursorY + row, _cursorX + gw - 1, _cursorY + row);
            for (uint8_t col = 0; col < gw; ++col)
            {
                uint8_t byte = fs->data[off + row * stride + col / 2];
                uint8_t alpha = (col & 1) ? (byte & 0x0F) : (byte >> 4);
                uint16_t colour = gfont_blend(_smoothFg, _smoothBg, alpha);
                _pio_write8(colour >> 8);
                _pio_write8(colour & 0xFF);
            }
            _pio_flush();
            _cs_high();
        }
        _cursorX += gw;
        if (_cursorX >= _width)
        {
            _cursorX = 0;
            _cursorY += lineH;
        }
    }
}

int16_t HX8357D::smoothTextWidth(const char *str, uint8_t size)
{
    const FontSize *fs = gfont_find(size ? size : _smoothSize);
    int16_t w = 0;
    while (*str)
    {
        char c = *str++;
        if (c == '\n' || c == '\r')
            break;
        if (c < GFONT_FIRST || c > GFONT_LAST)
        {
            w += fs->height / 2;
            continue;
        }
        w += fs->glyphs[c - GFONT_FIRST].width;
    }
    return w;
}

int16_t HX8357D::smoothCharsFit(int16_t maxWidth, const char *str, uint8_t size)
{
    const FontSize *fs = gfont_find(size ? size : _smoothSize);
    int16_t w = 0;
    int16_t count = 0;
    while (*str)
    {
        char c = *str++;
        if (c == '\n' || c == '\r')
            break;
        int16_t gw = (c < GFONT_FIRST || c > GFONT_LAST)
                         ? fs->height / 2
                         : fs->glyphs[c - GFONT_FIRST].width;
        if (w + gw > maxWidth)
            break;
        w += gw;
        ++count;
    }
    return count;
}

bool HX8357D::smoothTextFits(int16_t maxWidth, int16_t maxHeight,
                             const char *str, uint8_t size)
{
    const FontSize *fs = gfont_find(size ? size : _smoothSize);
    int16_t lineH = fs->height + _smoothLineSpacing;
    int16_t x = 0, y = 0;
    while (*str)
    {
        char c = *str++;
        if (c == '\n')
        {
            x = 0;
            y += lineH;
        }
        else if (c == '\r')
        {
            x = 0;
        }
        else
        {
            int16_t gw = (c < GFONT_FIRST || c > GFONT_LAST)
                             ? fs->height / 2
                             : fs->glyphs[c - GFONT_FIRST].width;
            if (x + gw > maxWidth)
            {
                x = 0;
                y += lineH;
            } // pre-draw wrap
            x += gw;
            if (x >= maxWidth)
            {
                x = 0;
                y += lineH;
            } // post-draw wrap
        }
        if (y + lineH > maxHeight)
            return false;
    }
    return true;
}

uint8_t HX8357D::bestFitSize(int16_t maxWidth, int16_t maxHeight,
                             const char *str,
                             const uint8_t *sizes, uint8_t numSizes)
{
    for (uint8_t i = 0; i < numSizes; ++i)
    {
        if (smoothTextFits(maxWidth, maxHeight, str, sizes[i]))
            return sizes[i];
    }
    return sizes[numSizes - 1]; // return smallest as fallback
}