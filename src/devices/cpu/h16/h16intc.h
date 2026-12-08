// license:BSD-3-Clause

#ifndef MAME_CPU_H16_H16INTC_H
#define MAME_CPU_H16_H16INTC_H

#pragma once

class h16_intc_device : public device_t
{
public:
	h16_intc_device(const machine_config &mconfig, const char *tag, device_t *owner, u32 clock);

	enum source : u8 { ASCI0, ASCI1, TMR1, TMR2, DMAC0, DMAC1, DMAC2, DMAC3, IRQ0, IRQ1, NMI };
	struct request
	{
		source id = ASCI0;
		u8 level = 0;
		u8 vector = 0;
	};

	void map(address_map &map) ATTR_COLD;
	void set_request(source id, u8 vector) { m_vectors[id] = vector; }
	void set_pin(source id, bool asserted);
	bool edge_triggered(source id) const;
	request highest_pending(u8 mask) const;
	unsigned acknowledge(request irq);

protected:
	virtual void device_start() override ATTR_COLD;
	virtual void device_reset() override ATTR_COLD;

private:
	u16 register_r(offs_t offset);
	void register_w(offs_t offset, u16 data, u16 mem_mask);
	u16 m_registers[4]{};
	u8 m_vectors[IRQ0]{};
	u8 m_pins = 0;
	u8 m_edges = 0;
};

DECLARE_DEVICE_TYPE(H16_INTC, h16_intc_device)

#endif // MAME_CPU_H16_H16INTC_H
