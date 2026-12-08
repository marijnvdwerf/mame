// license:BSD-3-Clause

#include "emu.h"
#include "h16intc.h"

DEFINE_DEVICE_TYPE(H16_INTC, h16_intc_device, "h16_intc", "Hitachi H16 Interrupt Controller")

h16_intc_device::h16_intc_device(const machine_config &mconfig, const char *tag, device_t *owner, u32 clock)
	: device_t(mconfig, H16_INTC, tag, owner, clock)
{
}

void h16_intc_device::device_start()
{
	save_item(NAME(m_registers));
	save_item(NAME(m_vectors));
	save_item(NAME(m_pins));
	save_item(NAME(m_edges));
}

void h16_intc_device::device_reset()
{
	std::fill(std::begin(m_registers), std::end(m_registers), 0);
	std::fill(std::begin(m_vectors), std::end(m_vectors), 0);
	m_edges = 0;
}

void h16_intc_device::map(address_map &map)
{
	map(0x00, 0x07).rw(FUNC(h16_intc_device::register_r), FUNC(h16_intc_device::register_w));
}

u16 h16_intc_device::register_r(offs_t offset)
{
	return m_registers[offset];
}

void h16_intc_device::register_w(offs_t offset, u16 data, u16 mem_mask)
{
	static constexpr u16 masks[] = { 0x3303, 0x3033, 0x3333, 0x00fc };
	const bool irq0_edge = edge_triggered(IRQ0);
	const bool irq1_edge = edge_triggered(IRQ1);
	mem_mask &= masks[offset];
	COMBINE_DATA(&m_registers[offset]);
	if (irq0_edge != edge_triggered(IRQ0))
		m_edges &= ~1;
	if (irq1_edge != edge_triggered(IRQ1))
		m_edges &= ~2;
}

bool h16_intc_device::edge_triggered(source id) const
{
	const u16 icr = m_registers[3];
	return id == NMI || (!BIT(icr, 7) && BIT(icr, 3 - (id - IRQ0)));
}

void h16_intc_device::set_pin(source id, bool asserted)
{
	const u8 bit = 1U << (id - IRQ0);
	if (asserted)
	{
		if (!(m_pins & bit) && edge_triggered(id))
			m_edges |= bit;
		m_pins |= bit;
	}
	else
		m_pins &= ~bit;
}

h16_intc_device::request h16_intc_device::highest_pending(u8 mask) const
{
	if (BIT(m_edges, NMI - IRQ0))
		return { NMI, 7, 0x1f };

	static constexpr u8 ipr[]   = {  0, 0, 0,  1, 1, 1,  2, 2, 2, 2 };
	static constexpr u8 shift[] = { 12, 8, 0, 12, 4, 0, 12, 8, 4, 0 };
	request best;
	for (unsigned id = ASCI0; id <= IRQ1; ++id)
	{
		const u8 level = BIT(m_registers[ipr[id]], shift[id], 2);
		if (level <= std::max(mask, best.level))
			continue;

		const source src = source(id);
		if (id < IRQ0)
		{
			if (m_vectors[id])
				best = { src, level, m_vectors[id] };
		}
		else
		{
			const u8 pins = edge_triggered(src) ? m_edges : m_pins;
			if (BIT(pins, id - IRQ0))
				best = { src, level, u8(0x1e - (id - IRQ0)) };
		}
	}
	return best;
}

unsigned h16_intc_device::acknowledge(request irq)
{
	if (irq.id < IRQ0)
		return 0;

	m_edges &= ~(1U << (irq.id - IRQ0));
	const u16 icr = m_registers[3];
	if (BIT(icr, 7))
		return irq.id == IRQ0 ? 2 : 0;
	return BIT(icr, irq.id == NMI ? 6 : 5 - (irq.id - IRQ0));
}
