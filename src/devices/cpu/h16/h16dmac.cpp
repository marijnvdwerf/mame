// license:BSD-3-Clause

#include "emu.h"
#include "h16dmac.h"

#define LOG_UNSUPPORTED (1U << 1)
#define VERBOSE LOG_UNSUPPORTED
#include "logmacro.h"

namespace {

constexpr u16 MRC = 0x8000, MS1 = 0x4000, MS0 = 0x2000;
constexpr u16 DC = 0x1c00, DPS = 0x0200, RQS = 0x0080, BM = 0x0040, DIR = 0x0020;
constexpr u16 DC_ASCI = 0x1400;
constexpr u16 BIE = 0x0008, BTF = 0x0004, TIE = 0x0002, TF = 0x0001;
constexpr u16 DBER = 0x0800;
constexpr u16 DME = 0x0001;

constexpr u16 write_enable(unsigned channel) { return 0x8000 >> (4 * channel); }
constexpr u16 dma_enable(unsigned channel) { return write_enable(channel) >> 1; }

} // anonymous namespace

DEFINE_DEVICE_TYPE(H16_DMAC, h16_dmac_device, "h16_dmac", "Hitachi H16 DMA Controller")

h16_dmac_device::h16_dmac_device(const machine_config &mconfig, const char *tag, device_t *owner, u32 clock)
	: device_t(mconfig, H16_DMAC, tag, owner, clock)
	, m_write_cb(*this)
	, m_irq_cb(*this)
{
}

void h16_dmac_device::device_start()
{
	save_item(NAME(m_registers));
	save_item(NAME(m_flags_read));
	save_item(NAME(m_opcr));
	save_item(NAME(m_dreq));
}

void h16_dmac_device::device_reset()
{
	m_opcr = 0;
	for (unsigned channel = 0; channel < 4; ++channel)
	{
		auto &regs = m_registers[channel];
		std::fill(std::begin(regs) + CHCRA, std::end(regs), 0);
		m_flags_read[channel] = 0;
		update_irq(channel);
	}
}

void h16_dmac_device::map(address_map &map)
{
	map(0x00, 0x3f).rw(FUNC(h16_dmac_device::channel_r), FUNC(h16_dmac_device::channel_w));
	map(0x40, 0x41).rw(FUNC(h16_dmac_device::opcr_r), FUNC(h16_dmac_device::opcr_w));
}

u16 h16_dmac_device::channel_r(offs_t offset, u16 mem_mask)
{
	const unsigned channel = offset / 8;
	auto &regs = m_registers[channel];
	const unsigned reg = offset % 8;
	const u16 value = regs[reg];
	if (!machine().side_effects_disabled() && ACCESSING_BITS_0_7)
	{
		switch (reg)
		{
		case CHCRA:
			m_flags_read[channel] = value & (BTF | TF);
			break;
		case ETCR:
		case NTCR:
		{
			const u16 flag = reg == ETCR ? TF : BTF;
			regs[CHCRA] &= ~(m_flags_read[channel] & flag);
			m_flags_read[channel] &= ~flag;
			update_irq(channel);
			break;
		}
		}
	}
	return value;
}

void h16_dmac_device::channel_w(offs_t offset, u16 data, u16 mem_mask)
{
	const unsigned channel = offset / 8;
	auto &regs = m_registers[channel];
	const unsigned reg = offset % 8;
	switch (reg)
	{
	case MADRH:
	case DADRH:
		mem_mask &= 0x00ff;
		break;
	case NTCR:
		if (ACCESSING_BITS_0_7)
		{
			regs[CHCRA] &= ~(m_flags_read[channel] & BTF);
			m_flags_read[channel] &= ~BTF;
		}
		break;
	case CHCRA:
		if (m_opcr & dma_enable(channel))
			return;
		mem_mask &= ~(TF | BTF);
		break;
	case CHCRB:
		regs[CHCRB] &= ~(data & mem_mask & DBER);
		mem_mask &= 0xf000;
		break;
	}
	COMBINE_DATA(&regs[reg]);
	update_irq(channel);
}

u16 h16_dmac_device::opcr_r()
{
	return m_opcr;
}

void h16_dmac_device::opcr_w(offs_t offset, u16 data, u16 mem_mask)
{
	for (unsigned channel = 0; channel < 4; ++channel)
	{
		const u16 we = write_enable(channel);
		if (!(data & mem_mask & we))
			continue;

		const u16 de = dma_enable(channel);
		const bool was_enabled = m_opcr & de;
		const u16 mask = (de | (de >> 1)) & mem_mask;
		m_opcr = (m_opcr & ~mask) | (data & mask);
		if ((m_opcr & de) && !(m_registers[channel][CHCRB] & DBER))
			m_opcr |= DME;
		// CHCRA cannot be changed while DE is set.
		if (!was_enabled && (m_opcr & de) && !supported_mode(channel) && !machine().side_effects_disabled())
		{
			if ((m_registers[channel][CHCRA] & DC) == DC_ASCI)
			{
				if (!m_logged_asci)
					LOGMASKED(LOG_UNSUPPORTED, "%s: internal ASCI DMA requests are unimplemented\n", tag());
				m_logged_asci = true;
			}
			else
				LOGMASKED(LOG_UNSUPPORTED, "%s: unsupported DMA channel %u mode (CHCRA=%04X, CHCRB=%04X, OPCR=%04X)\n",
						machine().describe_context(), channel, m_registers[channel][CHCRA], m_registers[channel][CHCRB], m_opcr);
		}
	}
}

void h16_dmac_device::update_irq(unsigned channel)
{
	const u16 control = m_registers[channel][CHCRA];
	m_irq_cb[channel]((control & (BIE | BTF)) == (BIE | BTF) ? 1 :
			(control & (TIE | TF)) == (TIE | TF) ? 2 : 0);
}

void h16_dmac_device::dreq_w(unsigned channel, int state)
{
	if (channel >= std::size(m_registers))
		return;
	const u8 bit = 1U << channel;
	m_dreq = (m_dreq & ~bit) | (state != CLEAR_LINE ? bit : 0);
}

bool h16_dmac_device::supported_mode(unsigned channel) const
{
	return channel == 0 && !(m_registers[channel][CHCRA] & (DC | DPS | RQS | BM | DIR));
}

std::optional<unsigned> h16_dmac_device::pending_channel() const
{
	if (m_opcr & DME)
		for (unsigned channel = 0; channel < std::size(m_registers); ++channel)
			if ((m_opcr & dma_enable(channel)) && BIT(m_dreq, channel)
					&& !(m_registers[channel][CHCRB] & DBER) && supported_mode(channel))
				return channel;
	return std::nullopt;
}

h16_dmac_device::source h16_dmac_device::transfer_source(unsigned channel) const
{
	const auto &regs = m_registers[channel];
	return { (u32(regs[MADRH]) << 16) | (regs[MADRL] & 0xfffe), bool(regs[CHCRA] & MS0), bool(regs[CHCRA] & MS1) };
}

void h16_dmac_device::transfer_word(unsigned channel, u16 data)
{
	m_write_cb[channel](data);
	auto &regs = m_registers[channel];
	const u32 address = ((u32(regs[MADRH]) << 16) | regs[MADRL]) + ((regs[CHCRA] & MRC) ? -2 : 2);
	regs[MADRH] = (address >> 16) & 0xff;
	regs[MADRL] = address;
	if (--regs[ETCR] == 0)
	{
		regs[CHCRA] = (regs[CHCRA] & ~BTF) | TF;
		m_opcr &= ~dma_enable(channel);
		update_irq(channel);
	}
}

void h16_dmac_device::transfer_error(unsigned channel)
{
	m_registers[channel][CHCRB] |= DBER;
	stop();
}

void h16_dmac_device::stop()
{
	m_opcr &= ~DME;
}
