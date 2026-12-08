// license:BSD-3-Clause

#include "emu.h"
#include "hd641016.h"

namespace {

constexpr u16 MCR_MASK = 0xf1ff;
constexpr u16 PCR0_MASK = 0x1400;
constexpr u16 MCR_ASWC = 0x4000;
constexpr u16 MCR_REFE = 0x0080;
constexpr u16 AWCR_ALV = 0x40;

} // anonymous namespace

void hd641016_device::ram_map(address_map &map)
{
	map(0x000, 0x3ff).ram().share("ram");
}

void hd641016_device::io_map(address_map &map)
{
	map.unmap_value_low();
	map(0x128, 0x13f).rw(FUNC(hd641016_device::cs_r), FUNC(hd641016_device::cs_w));
	map(0x140, 0x147).lrw16(
			NAME([this](offs_t offset) { log_peripheral_access(0x140 + offset * 2, false); return u16(0); }),
			NAME([this](offs_t offset, u16 data) { log_peripheral_access(0x140 + offset * 2, true); }));
	map(0x14e, 0x14f).lrw16(NAME([this]() { return m_pcr0; }),
			NAME([this](offs_t, u16 data, u16 mem_mask) { COMBINE_DATA(&m_pcr0); m_pcr0 &= PCR0_MASK; }));
	map(0x158, 0x187).lrw16(
			NAME([this](offs_t offset) { log_peripheral_access(0x158 + offset * 2, false); return u16(0); }),
			NAME([this](offs_t offset, u16 data) { log_peripheral_access(0x158 + offset * 2, true); }));
	map(0x18e, 0x1a1).lrw16(
			NAME([this](offs_t offset) { log_peripheral_access(0x18e + offset * 2, false); return u16(0); }),
			NAME([this](offs_t offset, u16 data) { log_peripheral_access(0x18e + offset * 2, true); }));
	map(0x1b0, 0x1f1).lrw16(
			NAME([this](offs_t offset) { log_peripheral_access(0x1b0 + offset * 2, false); return u16(0); }),
			NAME([this](offs_t offset, u16 data) { log_peripheral_access(0x1b0 + offset * 2, true); }));
	map(0x1f8, 0x1f9).lrw16(NAME([this]() { return m_mcr; }),
			NAME([this](offs_t, u16 data, u16 mem_mask)
			{
				const bool refresh_was_enabled = m_mcr & MCR_REFE;
				COMBINE_DATA(&m_mcr);
				m_mcr &= MCR_MASK;
				if (!refresh_was_enabled && (m_mcr & MCR_REFE) && !machine().side_effects_disabled())
					logerror("H16: %06X enabled unimplemented DRAM refresh\n", m_ppc);
			}));
}

u16 hd641016_device::cs_r(offs_t offset)
{
	const unsigned select = offset / 3;
	switch (offset % 3)
	{
	case 0: return m_abr[select];
	case 1: return m_arr[select];
	default: return m_awcr[select];
	}
}

void hd641016_device::cs_w(offs_t offset, u16 data, u16 mem_mask)
{
	const unsigned select = offset / 3;
	if (ACCESSING_BITS_0_7)
		switch (offset % 3)
		{
		case 0: m_abr[select] = data; break;
		case 1: m_arr[select] = data; break;
		case 2: m_awcr[select] = data & 0xc7; break;
		}
}

void hd641016_device::log_peripheral_access(unsigned offset, bool write)
{
	if (machine().side_effects_disabled())
		return;
	const unsigned block = offset < 0x158 ? 0 : offset < 0x18e ? 1 : offset < 0x1b0 ? 2 : 3;
	const u8 bit = u8(1) << (block * 2 + write);
	if (!(m_peripheral_logged & bit))
	{
		const char *const blocks[] = { "interrupt controller", "ASCI", "timer", "DMA controller" };
		logerror("H16: %06X %s of unimplemented %s at %06X\n", m_ppc, write ? "write" : "read",
				blocks[block], m_ibr | 0xfe00 | offset);
		m_peripheral_logged |= bit;
	}
}

bool hd641016_device::ram_contains(u32 address) const
{
	return (m_bmr & BMR_RAM_ENABLE) && (address & 0xfffc00) == m_rbr;
}

bool hd641016_device::ram_bank_visible(u32 address) const
{
	return (m_bmr & BMR_BANK_PERMIT) || (address & 0x3ff) < 0x400 - 0x40 * (global_bank_mask() + 1);
}

hd641016_device::bus_target hd641016_device::bus_decode(u32 address, bus_space kind) const
{
	if (kind == bus_space::data && ram_contains(address))
		return { region::ram };
	if ((address & 0xfffe00) == (m_ibr | 0xfe00))
		return { region::io };
	for (unsigned i = 0; i < 4; ++i)
		if (!(((address >> 16) ^ m_abr[i]) & m_arr[i]))
			return { region::external, u8(i) };
	return { region::unmapped };
}

u32 hd641016_device::transfer(u32 address, unsigned size, bool write, u32 value, bus_space kind)
{
	const bool program = kind == bus_space::program;
	const bool wrap_ram = !program && ram_contains(address & h16::address_mask);
	u32 result = 0;
	for (unsigned remaining = size; remaining; )
	{
		const u32 physical = wrap_ram ? m_rbr | (address & 0x3ff) : address & h16::address_mask;
		const auto [type, select] = bus_decode(physical, kind);
		if (type == region::ram)
		{
			if (!supervisor() && (m_bmr & BMR_RAM_LEVEL))
			{
				const u16 access = wrap_ram ? (write ? 0x10 : 0x18) : (write ? 0x14 : 0x15);
				throw bus_fault{ 0x0c, access, 0 };
			}

			const unsigned bytes = std::min(remaining, 4 - (physical & 3));
			const unsigned shift = 8 * (4 - (physical & 3) - bytes);
			const u32 mask = size_mask(bytes);
			const u32 local = physical & 0x3fc;
			m_icount -= 2;
			if (ram_bank_visible(physical))
			{
				if (write)
					m_ram.write_dword(local, (value >> (8 * (remaining - bytes))) << shift, mask << shift);
				else
					result = u32(u64(result) << (8 * bytes)) | ((m_ram.read_dword(local, mask << shift) >> shift) & mask);
			}
			else
				result = u32(u64(result) << (8 * bytes));
			address += bytes;
			remaining -= bytes;
			continue;
		}

		const unsigned bytes = !(physical & 1) && remaining >= 2 ? 2 : 1;
		const unsigned shift = 8 * (remaining - bytes);
		const u16 access = 4 | (program ? 2 : 0) | (write ? 0 : 1);
		m_icount -= 3 + bool(m_mcr & MCR_ASWC);

		if (type == region::unmapped)
			throw bus_fault{ 0x02, access, program ? physical : 0 };

		if (type == region::io)
		{
			if (!supervisor())
				throw bus_fault{ 0x0c, access, program ? physical : 0 };
			const u32 local = physical & 0x1ff;
			if (write && bytes == 2)
				m_io.write_word(local, value >> shift);
			else if (write)
				m_io.write_byte(local, value >> shift);
			else
				result = (result << (8 * bytes)) | (bytes == 2 ? m_io.read_word(local) : m_io.read_byte(local));
		}
		else
		{
			m_icount -= m_awcr[select] & 7;
			if (!supervisor() && (m_awcr[select] & AWCR_ALV))
				throw bus_fault{ 0x0c, access, program ? physical : 0 };
			auto &space = program ? m_program : m_data;
			if (write && bytes == 2)
				space.write_word(physical, value >> shift);
			else if (write)
				space.write_byte(physical, value >> shift);
			else
				result = (result << (8 * bytes)) | (bytes == 2 ? space.read_word(physical) : space.read_byte(physical));
		}

		address += bytes;
		remaining -= bytes;
	}
	return result;
}

bool hd641016_device::memory_translate(int spacenum, int intention, offs_t &address, address_space *&target_space)
{
	if (spacenum != AS_PROGRAM && spacenum != AS_DATA)
		return device_memory_interface::memory_translate(spacenum, intention, address, target_space);

	address &= h16::address_mask;
	const auto target = bus_decode(address, spacenum == AS_PROGRAM ? bus_space::program : bus_space::data);
	switch (target.type)
	{
	case region::ram:
		if (!ram_bank_visible(address))
			return false;
		address &= 0x3ff;
		target_space = &space(AS_RAM);
		return true;
	case region::io:
		address &= 0x1ff;
		target_space = &space(AS_IO);
		return true;
	case region::external:
		target_space = &space(spacenum == AS_DATA && !has_configured_map(AS_DATA) ? AS_PROGRAM : spacenum);
		return true;
	case region::unmapped:
		return false;
	}
	return false;
}
