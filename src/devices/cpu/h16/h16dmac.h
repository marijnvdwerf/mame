// license:BSD-3-Clause

#ifndef MAME_CPU_H16_H16DMAC_H
#define MAME_CPU_H16_H16DMAC_H

#pragma once

#include <optional>

class h16_dmac_device : public device_t
{
public:
	h16_dmac_device(const machine_config &mconfig, const char *tag, device_t *owner, u32 clock);

	void map(address_map &map) ATTR_COLD;
	// Four register files and pin endpoints. Only channel 0 services
	// normal single-address memory-to-device words on a level DREQ.
	void dreq_w(unsigned channel, int state);
	template <unsigned Channel> auto dma_write_cb() { return m_write_cb[Channel].bind(); }
	template <unsigned Channel> auto irq_cb() { return m_irq_cb[Channel].bind(); }

	struct source
	{
		u32 address;
		bool program;
		bool supervisor;
	};
	std::optional<unsigned> pending_channel() const;
	source transfer_source(unsigned channel) const;
	void transfer_word(unsigned channel, u16 data);
	void transfer_error(unsigned channel);
	void stop();

protected:
	virtual void device_start() override ATTR_COLD;
	virtual void device_reset() override ATTR_COLD;

private:
	enum { MADRH, MADRL, DADRH, DADRL, ETCR, NTCR, CHCRA, CHCRB };

	u16 channel_r(offs_t offset, u16 mem_mask);
	void channel_w(offs_t offset, u16 data, u16 mem_mask);
	u16 opcr_r();
	void opcr_w(offs_t offset, u16 data, u16 mem_mask);
	bool supported_mode(unsigned channel) const;
	void update_irq(unsigned channel);

	devcb_write16::array<4> m_write_cb;
	devcb_write8::array<4> m_irq_cb; // 0 = inactive, 1 = block end, 2 = transfer end
	u16 m_registers[4][8]{};
	u16 m_flags_read[4]{};
	u16 m_opcr = 0;
	u8 m_dreq = 0;
	bool m_logged_asci = false;
};

DECLARE_DEVICE_TYPE(H16_DMAC, h16_dmac_device)

#endif // MAME_CPU_H16_H16DMAC_H
