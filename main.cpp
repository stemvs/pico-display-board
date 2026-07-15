#include <string>
#include <stdio.h>
#include <stdlib.h>
#include <pico/multicore.h>
#include "pico/stdlib.h"
#include "pico/cyw43_arch.h"
#include "lwip/tcpip.h"
#include "lwip/tcp.h"
#include "lwip/sockets.h"
#include "lwip/inet.h"
#include "lwip/ip4_addr.h"
#include "lwip/pbuf.h"
#include "hardware/clocks.h"
#include "hardware/vreg.h"

// #include "lcd1602.h"
#include "server.h"
#include "demo.h"
#include "hx8357d.h"

// extern "C" lcd::lcd1602* lcd_ctrl;

static constexpr uint8_t PIN_D0 = 2; // WR = PIN_D0 + 8 = GP10 (automatic)
static constexpr uint8_t PIN_CS = 11;
static constexpr uint8_t PIN_DC = 12;
static constexpr uint8_t PIN_RD = 13;
static constexpr uint8_t PIN_RST = 14;
static constexpr uint8_t PIN_BL = 28; // GP15/16/17 reserved, skip to GP18

HX8357D tft(PIN_D0, PIN_CS, PIN_DC, PIN_RD, PIN_RST, PIN_BL, pio0, 0);

void ConnectToWifi()
{
    constexpr auto wifiSSID = "Wifi";
    constexpr auto wifiPw = "ax5892jdbez1784!!;8!39";

    while (true)
    {
        if (auto result = cyw43_arch_wifi_connect_timeout_ms(wifiSSID, wifiPw, CYW43_AUTH_WPA2_AES_PSK, 20000);
            result == PICO_ERROR_TIMEOUT)
        {
            printf("Connection timed out\n");
        }
        else if (result == PICO_ERROR_BADAUTH)
        {
            printf("Bad autorization provided\n");
        }
        else if (result == PICO_ERROR_CONNECT_FAILED)
        {
            printf("Some error prevented connecting to the access\n");
        }
        else
        {
            break;
        }
    }
}

// bool CheckWifi(repeating_timer_t *rt)
// {
//     auto linkStatus = cyw43_wifi_link_status(&cyw43_state, CYW43_ITF_STA);
//     if (linkStatus != CYW43_LINK_UP)
//     {
//         printf("link status: %d, reconnecting...\n", linkStatus);
//         ConnectToWifi();
//     }
//     return true;
// }

struct RGB888
{
    uint8_t r, g, b;
};

static RGB888 hsv_to_rgb888(uint16_t h, uint8_t s, uint8_t v)
{
    if (s == 0)
        return {v, v, v};
    uint8_t region = h / 60;
    uint8_t remainder = (h % 60) * 255 / 60;
    uint8_t p = (v * (255 - s)) >> 8;
    uint8_t q = (v * (255 - ((s * remainder) >> 8))) >> 8;
    uint8_t t = (v * (255 - ((s * (255 - remainder)) >> 8))) >> 8;
    switch (region)
    {
    case 0:
        return {v, t, p};
    case 1:
        return {q, v, p};
    case 2:
        return {p, v, t};
    case 3:
        return {p, q, v};
    case 4:
        return {t, p, v};
    default:
        return {v, p, q};
    }
}

void demo_colors_rgb888()
{
    int16_t w = tft.width();
    int16_t h = tft.height();

    tft.fillScreenRGB888(0, 0, 0);

    // 1. Hue wheel
    int16_t hue_h = h / 2 - 10;
    for (int16_t x = 0; x < w; ++x)
    {
        uint16_t hue = (uint32_t)x * 360 / w;
        for (int16_t y = 0; y < hue_h; ++y)
        {
            uint8_t val = 255 - (uint8_t)((uint32_t)y * 255 / hue_h);
            RGB888 c = hsv_to_rgb888(hue, 255, val);
            tft.drawPixelRGB888(x, y, c.r, c.g, c.b);
        }
    }

    // 2. Grayscale ramp
    int16_t gray_y = h / 2;
    int16_t gray_h = 30;
    for (int16_t x = 0; x < w; ++x)
    {
        uint8_t v = (uint8_t)((uint32_t)x * 255 / w);
        tft.drawVLineRGB888(x, gray_y, gray_h, v, v, v);
    }

    // 3. RGB ramps
    int16_t ramp_y = gray_y + gray_h + 5;
    int16_t ramp_h = (h - ramp_y - 10) / 3;

    for (int16_t x = 0; x < w; ++x)
    {
        uint8_t v = (uint8_t)((uint32_t)x * 255 / w);
        tft.drawVLineRGB888(x, ramp_y, ramp_h, v, 0, 0);
        tft.drawVLineRGB888(x, ramp_y + ramp_h + 2, ramp_h, 0, v, 0);
        tft.drawVLineRGB888(x, ramp_y + ramp_h * 2 + 4, ramp_h, 0, 0, v);
    }

    // 4. Swatches
    int16_t swatch_y = h - 22;
    int16_t swatch_w = w / 8;
    uint8_t swatches[][3] = {
        {255, 0, 0}, {0, 255, 0}, {0, 0, 255}, {255, 255, 0}, {0, 255, 255}, {255, 0, 255}, {255, 255, 255}, {0, 0, 0}};
    for (int i = 0; i < 8; ++i)
        tft.fillRectRGB888(i * swatch_w, swatch_y, swatch_w, 22,
                           swatches[i][0], swatches[i][1], swatches[i][2]);
}

static uint16_t hsv_to_rgb565(uint16_t h, uint8_t s, uint8_t v)
{
    if (s == 0)
    {
        uint8_t g = v >> 2;
        return Color::rgb(v, v >> 1, v); // not pure grey, just for reference
    }
    uint8_t region = h / 60;
    uint8_t remainder = (h % 60) * 255 / 60;
    uint8_t p = (v * (255 - s)) >> 8;
    uint8_t q = (v * (255 - ((s * remainder) >> 8))) >> 8;
    uint8_t t = (v * (255 - ((s * (255 - remainder)) >> 8))) >> 8;
    switch (region)
    {
    case 0:
        return Color::rgb(v, t, p);
    case 1:
        return Color::rgb(q, v, p);
    case 2:
        return Color::rgb(p, v, t);
    case 3:
        return Color::rgb(p, q, v);
    case 4:
        return Color::rgb(t, p, v);
    default:
        return Color::rgb(v, p, q);
    }
}

void demo_colors()
{
    int16_t w = tft.width();
    int16_t h = tft.height();

    tft.fillScreen(Color::BLACK);

    // ---------------------------------------------------------------
    // 1. Full hue wheel across the top half — hue on X, value on Y
    //    Top row = full brightness, bottom row = dark
    // ---------------------------------------------------------------
    int16_t hue_h = h / 2 - 10;
    for (int16_t x = 0; x < w; ++x)
    {
        uint16_t hue = (uint32_t)x * 360 / w;
        for (int16_t y = 0; y < hue_h; ++y)
        {
            uint8_t val = 255 - (uint8_t)((uint32_t)y * 255 / hue_h);
            tft.drawPixel(x, y, hsv_to_rgb565(hue, 255, val));
        }
    }

    // Label
    tft.printSmooth(4, 4, "Hue / Value", Color::BLACK, 0x0000, 12);

    // ---------------------------------------------------------------
    // 2. Grayscale ramp across the middle strip
    // ---------------------------------------------------------------
    int16_t gray_y = h / 2;
    int16_t gray_h = 30;
    for (int16_t x = 0; x < w; ++x)
    {
        uint8_t v = (uint8_t)((uint32_t)x * 255 / w);
        uint16_t col = Color::rgb(v, v, v);
        tft.drawVLine(x, gray_y, gray_h, col);
    }
    tft.printSmooth(4, gray_y + 8, "Grayscale", Color::WHITE, Color::BLACK, 12);

    // ---------------------------------------------------------------
    // 3. RGB channel ramps in the bottom section
    // ---------------------------------------------------------------
    int16_t ramp_y = gray_y + gray_h + 5;
    int16_t ramp_h = (h - ramp_y - 10) / 3;

    // Red ramp
    for (int16_t x = 0; x < w; ++x)
    {
        uint8_t v = (uint8_t)((uint32_t)x * 255 / w);
        tft.drawVLine(x, ramp_y, ramp_h, Color::rgb(v, 0, 0));
    }
    tft.printSmooth(4, ramp_y + ramp_h / 2 - 6, "R", Color::WHITE, Color::BLACK, 12);

    // Green ramp
    int16_t g_y = ramp_y + ramp_h + 2;
    for (int16_t x = 0; x < w; ++x)
    {
        uint8_t v = (uint8_t)((uint32_t)x * 255 / w);
        tft.drawVLine(x, g_y, ramp_h, Color::rgb(0, v, 0));
    }
    tft.printSmooth(4, g_y + ramp_h / 2 - 6, "G", Color::WHITE, Color::BLACK, 12);

    // Blue ramp
    int16_t b_y = g_y + ramp_h + 2;
    for (int16_t x = 0; x < w; ++x)
    {
        uint8_t v = (uint8_t)((uint32_t)x * 255 / w);
        tft.drawVLine(x, b_y, ramp_h, Color::rgb(0, 0, v));
    }
    tft.printSmooth(4, b_y + ramp_h / 2 - 6, "B", Color::WHITE, Color::BLACK, 12);

    // ---------------------------------------------------------------
    // 4. Common colour swatches along the bottom
    // ---------------------------------------------------------------
    int16_t swatch_y = h - 22;
    int16_t swatch_w = w / 8;
    uint16_t swatches[] = {
        Color::RED, Color::GREEN, Color::BLUE,
        Color::YELLOW, Color::CYAN, Color::MAGENTA,
        Color::WHITE, Color::BLACK};
    for (int i = 0; i < 8; ++i)
        tft.fillRect(i * swatch_w, swatch_y, swatch_w, 22, swatches[i]);
}

void buzzer_set_freq(uint pin, uint freq)
{
    uint slice = pwm_gpio_to_slice_num(pin);

    if (freq == 0)
    {
        pwm_set_enabled(slice, false);
        pwm_set_gpio_level(pin, 0);
        return;
    }

    // Pico system clock is 125 MHz by default
    uint32_t clock = clock_get_hz(clk_sys);

    // Divider: keep wrap around 1000–65535 for good resolution
    // wrap = clock / (divider * freq)
    // We'll fix wrap = 1000 and compute divider
    uint32_t wrap = 1000;
    uint32_t divider16 = clock / (freq * wrap); // 16x fixed-point

    if (divider16 < 16)
        divider16 = 16; // min divider = 1.0
    if (divider16 > 0xFF0)
        divider16 = 0xFF0; // max divider = 255.0

    pwm_config cfg = pwm_get_default_config();
    pwm_config_set_clkdiv_int_frac(&cfg, divider16 >> 4, divider16 & 0xF);
    pwm_config_set_wrap(&cfg, wrap - 1);
    pwm_init(slice, &cfg, true);

    // 50% duty cycle for loudest tone
    pwm_set_gpio_level(pin, wrap / 10);
}

void buzzer_init(uint pin)
{
    gpio_set_function(pin, GPIO_FUNC_PWM);
}

void beep(uint pin, uint freq_hz, uint duration_ms)
{
    uint slice = pwm_gpio_to_slice_num(pin);
    gpio_set_function(pin, GPIO_FUNC_PWM);
    pwm_set_enabled(slice, true);
    buzzer_set_freq(pin, freq_hz);
    sleep_ms(duration_ms);
    buzzer_set_freq(pin, 0); // silence
    gpio_set_function(pin, GPIO_FUNC_NULL);
}

volatile uint32_t last_interrupt_time = 0;
const uint32_t debounce_delay_ms = 50;
uint8_t brightness = 14;
bool set = false;

void brightness_button_callback(uint gpio, uint32_t events)
{
    uint32_t current_time = to_ms_since_boot(get_absolute_time());

    if ((current_time - last_interrupt_time) > debounce_delay_ms)
    {
        if (gpio == 17 && brightness > 0)
        {
            tft.setBacklight(--brightness);
        }
        else if (gpio == 16 && brightness < 127)
        {
            tft.setBacklight(++brightness);
        }

        last_interrupt_time = current_time;
    }
}
volatile uint32_t endBuzzingTime = 0;
volatile bool buzzing = false;

void beep_interrupt()
{
    multicore_fifo_pop_blocking();

    endBuzzingTime = to_ms_since_boot(get_absolute_time()) + 500;
    if (!buzzing)
    {
        uint slice = pwm_gpio_to_slice_num(15);
        gpio_set_function(15, GPIO_FUNC_PWM);
        pwm_set_enabled(slice, true);
        buzzer_set_freq(15, 262);
        buzzing = true;
    }
}

void core1()
{
    gpio_init(16);
    gpio_init(17);
    // gpio_init(25);
    // gpio_set_dir(25, GPIO_OUT);
    gpio_pull_down(16);
    gpio_pull_down(17);
    gpio_set_dir(16, GPIO_IN);
    gpio_set_dir(17, GPIO_IN);

    gpio_set_irq_enabled_with_callback(16, GPIO_IRQ_LEVEL_HIGH, true, brightness_button_callback);
    gpio_set_irq_enabled_with_callback(17, GPIO_IRQ_LEVEL_HIGH, true, brightness_button_callback);

    // irq_set_exclusive_handler(SIO_IRQ_PROC1, beep_interrupt);
    // irq_set_enabled(SIO_IRQ_PROC1, true);

    while (true)
    {
        constexpr uint32_t EventBeep = 1;
        if (multicore_fifo_rvalid())
        {
            uint32_t msg = multicore_fifo_pop_blocking();
            if (msg == EventBeep)
            {
                endBuzzingTime = to_ms_since_boot(get_absolute_time()) + 100;
                if (!buzzing)
                {
                    uint slice = pwm_gpio_to_slice_num(15);
                    gpio_set_function(15, GPIO_FUNC_PWM);
                    pwm_set_enabled(slice, true);
                    buzzer_set_freq(15, 262);
                    buzzing = true;
                }
            }
            tight_loop_contents();
        }

        if (buzzing && to_ms_since_boot(get_absolute_time()) >= endBuzzingTime)
        {
            // gpio_put(25, true);
            uint slice = pwm_gpio_to_slice_num(15);
            buzzer_set_freq(15, 0);
            pwm_set_enabled(slice, false); // ← add this
            gpio_set_function(15, GPIO_FUNC_NULL);
            buzzing = false;
        }
        tight_loop_contents();
    }
}

int main()
{
    stdio_init_all();
    // init backlight gpio
    gpio_init(PIN_BL);
    gpio_set_dir(PIN_BL, GPIO_OUT);
    gpio_put(PIN_BL, false);
    // init buzzer pin
    gpio_init(15);
    gpio_set_dir(15, GPIO_OUT);

    tft.begin();
    tft.setRotation(Rotation::Landscape_270);
    // tft.fillScreen(Color::rgb(255, 150, 180));
    // tft.fillScreenRGB888(50, 50, 50);
    // demo_colors_rgb888();
    tft.setBacklight(brightness);

    printf("calling dr sunshine\n");
    tft.fillScreenDMA(Color::RED);
    // demo_colors();
    //  buzzer_init(15);
    //  beep(15, 440, 100);

    // buzzer_init(15);
    // beep(15, 432, 2000);

    if (cyw43_arch_init_with_country(CYW43_COUNTRY_USA))
    {
        return -1;
    }

    cyw43_arch_enable_sta_mode();
    cyw43_wifi_pm(&cyw43_state, CYW43_AGGRESSIVE_PM);
    cyw43_arch_gpio_put(1, true);
    auto val = cyw43_arch_gpio_get(2);
    cyw43_arch_gpio_put(0, val);
    // cyw43_wifi_pm(&cyw43_state, CYW43_NO_POWERSAVE_MODE);

    //.cyw43_wifi_pm(&cyw43_state, cyw43_pm_value(CYW43_PM1_POWERSAVE_MODE, 2000, 1, 1, 10));

    // multicore_launch_core1(demo);

    // constexpr auto hwBlock = 0;
    // constexpr auto sdaPin = 16;
    // constexpr auto sclPin = 17;

    // auto* lcd = new lcd::lcd1602(hwBlock, sdaPin, sclPin);
    // lcd_ctrl = lcd;

    // lcd->dispFunc = LCD_4BITMODE  | LCD_2LINE    | LCD_5x8DOTS;
    // lcd->dispCtrl = LCD_DISPLAYON | LCD_BLINKOFF | LCD_CURSOROFF;
    // lcd->dispMode = LCD_ENTRYLEFT | LCD_ENTRYSHIFTDECREMENT;
    // lcd->bckLight = LCD_BACKLIGHT;

    // lcd->Init();

    // Read display power mode — should be 0x9C when working correctly
    // tft.readRegister(0x0A, buf, 2);
    // printf("Power mode: 0x%02X%02X\n", buf[0], buf[1]);

    // // Read MADCTL — verify rotation/colour order settings
    // tft.readRegister(0x0B, buf, 1);
    // printf("MADCTL:     0x%02X\n", buf[0]);

    // // Read pixel format — should be 0x55 for RGB565
    // tft.readRegister(0x0C, buf, 1);
    // printf("Pixel format: 0x%02X\n", buf[0]);

    // // Read display ID — should return manufacturer info
    // tft.readRegister(0x04, buf, 3);
    // printf("Manufacturer: 0x%02X%02X%02X\n", buf[0], buf[1], buf[2]);

    // tft.readRegister(0x0D, buf, 1);
    // printf("display image mode: 0x%02X\n", buf[0]);

    // tft.readRegister(0x0E, buf, 1);
    // printf("display signal mode: 0x%02X\n", buf[0]);

    // tft.readRegister(0x0F, buf, 1);
    // printf("diagnostic: 0x%02X\n", buf[0]);
    // Print results over USB serial
    // demo_colors();
    // tft.fillScreen(Color::rgb(255, 150, 180));
    // tft.printSmooth(0, 0, "Helloo", Color::BLACK, Color::rgb(255, 150, 180), 32);

    StartServer();

    tft.printSmooth(0, 0, "Server running...\n", Color::WHITE, Color::RED, 32);

    ConnectToWifi();

    tft.printSmooth("Connected to wifi...\n");

    {
        char buf[30];
        snprintf(buf, sizeof(buf), "clk: %uhz\n", clock_get_hz(clk_sys));
        tft.printSmooth(buf);
    }

    multicore_launch_core1(core1);

    beep(15, 362, 100);

    // repeating_timer_t wifiTimer;
    // add_repeating_timer_ms(10000, CheckWifi, nullptr, &wifiTimer);

    absolute_time_t nextWifiCheck = nil_time;

    while (true)
    {
        if (time_reached(nextWifiCheck))
        {
            auto linkStatus = cyw43_wifi_link_status(&cyw43_state, CYW43_ITF_STA);
            if (linkStatus != CYW43_LINK_UP)
            {
                printf("reconnecting...\n");
                ConnectToWifi();
            }
            nextWifiCheck = make_timeout_time_ms(10000);
        }

        // other non-blocking tasks here
        tight_loop_contents();
    }
}