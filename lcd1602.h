#pragma once

#include <cstdint>
#include <string>
#include <array>
#include "hardware/i2c.h"
#include "pico/stdlib.h"

// flags for display entry mode
#define LCD_ENTRYRIGHT 0x00
#define LCD_ENTRYLEFT 0x02
#define LCD_ENTRYSHIFTINCREMENT 0x01
#define LCD_ENTRYSHIFTDECREMENT 0x00

// flags for display on/off control
#define LCD_DISPLAYON 0x04
#define LCD_DISPLAYOFF 0x00
#define LCD_CURSORON 0x02
#define LCD_CURSOROFF 0x00
#define LCD_BLINKON 0x01
#define LCD_BLINKOFF 0x00

// flags for display/cursor shift
#define LCD_DISPLAYMOVE 0x08
#define LCD_CURSORMOVE 0x00
#define LCD_MOVERIGHT 0x04
#define LCD_MOVELEFT 0x00

// flags for function set
#define LCD_8BITMODE 0x10
#define LCD_4BITMODE 0x00
#define LCD_2LINE 0x08
#define LCD_1LINE 0x00
#define LCD_5x10DOTS 0x04
#define LCD_5x8DOTS 0x00

// flags for backlight control
#define LCD_BACKLIGHT 0x08
#define LCD_NOBACKLIGHT 0x00

#define En 0x04  // Enable bit
#define Rw 0x02  // Read/Write bit
#define Rs 0x01  // Register select bit
#define Cs 0x00  // Command

namespace lcd
{
	namespace commands
	{
		inline constexpr auto ClearDisplay   = 0x01;
		inline constexpr auto ReturnHome     = 0x02;
		inline constexpr auto EntryModeSet   = 0x04;
		inline constexpr auto DisplayControl = 0x08;
		inline constexpr auto CursorShift    = 0x10;
		inline constexpr auto FunctionSet    = 0x20;
		inline constexpr auto SetCGRamAddr   = 0x40;
		inline constexpr auto SetDDRamAddr   = 0x80;
	}

	class lcd1602
	{
		public:

		uint8_t dispFunc;
		uint8_t dispCtrl;
		uint8_t dispMode;
		uint8_t bckLight;

		lcd1602(int i2cHwBlock, int sdaPin, int sclPin)
			: m_hwBlock(HwBlock[i2cHwBlock])
		{
			gpio_set_function(sdaPin, GPIO_FUNC_I2C);
			gpio_set_function(sclPin, GPIO_FUNC_I2C);
			
			i2c_init(m_hwBlock, 400 * 1000);
		}

		void ExpanderWrite(uint8_t data);
		void PulseEnable(uint8_t data);
		void Write4Bits(uint8_t data);
		void Send(uint8_t data, uint8_t mode);
		void SendCommand(uint8_t data);
		void SendData(uint8_t data);
		void Print(std::string message);
		void Clear();
		void Home();
		void SetCursor(uint8_t row, uint8_t column);
		
		void Init();

		private:
		static inline std::array<i2c_inst_t*, 2> HwBlock = {&i2c0_inst, &i2c1_inst};
		static inline std::array<uint8_t, 4> rowOffsets = { 0x00, 0x40, 0x14, 0x54 };

		i2c_inst_t* const m_hwBlock;

		int m_x = 0;
		int m_y = 0;
	};
}