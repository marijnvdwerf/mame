// license:BSD-3-Clause

#ifndef MAME_CPU_H16_H16COMMON_H
#define MAME_CPU_H16_H16COMMON_H

#pragma once

#include <cstdint>

namespace h16 {

inline constexpr uint32_t address_mask = 0xffffff;
inline constexpr unsigned ea_prefix_limit = 32;

enum class bank : uint8_t { global, current, previous };

// The first EA byte supplies the accumulator bit. The last prefix selects the bank (Table 4-7).
template <typename NextByte>
bool read_ea_prefixes(uint8_t &code, bank &regs, NextByte next)
{
	for (unsigned prefixes = 0; (code & 0x7b) == 0x70; ++prefixes)
	{
		if (prefixes == ea_prefix_limit)
			return false;
		regs = (code & 4) ? bank::previous : bank::current;
		code = next();
	}
	return true;
}

constexpr unsigned control_size(uint8_t code)
{
	// Use the byte transfer for CCR specified by Table 16-10. Table 16-9 lists word.
	if (code == 0x20)
		return 1;
	const unsigned size = (code >> 5) & 3;
	return 1U << (size == 3 ? 2 : size);
}

constexpr bool valid_double_indirect(uint8_t extension)
{
	return (extension & 0x50) == 0x50;
}

constexpr uint32_t sign_extend(uint32_t value, unsigned bits)
{
	const uint32_t sign = uint32_t(1) << (bits - 1);
	return (value ^ sign) - sign;
}

} // namespace h16

#endif // MAME_CPU_H16_H16COMMON_H
