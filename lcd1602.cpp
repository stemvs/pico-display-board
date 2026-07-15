#include "lcd1602.h"

using namespace lcd;

void lcd1602::ExpanderWrite(uint8_t data)
{
	data |= bckLight;
	i2c_write_blocking(m_hwBlock, 0x27, &data, 1, 0);
}

void lcd1602::Write4Bits(uint8_t data)
{
	ExpanderWrite(data);
	ExpanderWrite(data | En);
	sleep_us(1);
	ExpanderWrite(data & ~En);
	sleep_us(40);
}

void lcd1602::Send(uint8_t data, uint8_t mode)
{
	uint8_t high = data & 0xf0;
	uint8_t low = (data << 4) & 0xf0;

	Write4Bits(high | mode);
	Write4Bits(low | mode);
}

void lcd1602::SendCommand(uint8_t data)
{
	Send(data, 0x00);
}

inline void lcd1602::SendData(uint8_t data)
{
	Send(data, Rs);
}

void lcd1602::Print(std::string message)
{
	for(auto character : message)
	{
		SendData(character);

		if(!(++m_x % 16))
		{
			SetCursor(!m_y, 0);
		}
	}
}

void lcd1602::Clear()
{
	SendCommand(commands::ClearDisplay);
	sleep_us(1650);
}

void lcd1602::Home()
{
	m_x = 0;
	m_y = 0;
	SendCommand(commands::ReturnHome);
	sleep_us(1650);
}

void lcd1602::SetCursor(uint8_t row, uint8_t column)
{
	m_x = column;
	m_y = row;
	SendCommand(commands::SetDDRamAddr | (column + rowOffsets[row]));
}

void lcd1602::Init() {
	Write4Bits(0x03 << 4);
	sleep_us(4500);
	Write4Bits(0x03 << 4);
	sleep_us(4500);
	Write4Bits(0x03 << 4);
	sleep_us(150);
	Write4Bits(0x02 << 4);

	SendCommand(commands::FunctionSet | dispFunc);
	SendCommand(commands::DisplayControl | dispCtrl);
	SendCommand(commands::EntryModeSet | dispMode);

	Clear();
	Home();
}