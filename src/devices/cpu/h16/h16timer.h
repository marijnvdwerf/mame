// license:BSD-3-Clause

#ifndef MAME_CPU_H16_H16TIMER_H
#define MAME_CPU_H16_H16TIMER_H

#pragma once

class h16_timer_device : public device_t
{
public:
	h16_timer_device(const machine_config &mconfig, const char *tag, device_t *owner, u32 clock);

	void map(address_map &map) ATTR_COLD;
	auto irq_cb() { return m_irq_cb.bind(); } // 0 = inactive, 1 = compare, 2 = measurement, 3 = overflow

protected:
	virtual void device_start() override ATTR_COLD;
	virtual void device_reset() override ATTR_COLD;
	virtual void device_clock_changed() override;

private:
	enum { UCR, CCRA, CCRB, CNTR, STR };

	u16 register_r(offs_t offset, u16 mem_mask);
	void register_w(offs_t offset, u16 data, u16 mem_mask);
	unsigned divider() const;
	u32 next_event() const;
	u32 elapsed_ticks(attotime now, unsigned divisor) const;
	void update(attotime now);
	void schedule(attotime now);
	void update_irq();
	void clear_flag(u16 flag);
	TIMER_CALLBACK_MEMBER(expire);

	devcb_write8 m_irq_cb;
	emu_timer *m_timer = nullptr;
	attotime m_last_tick;
	attotime m_stopped_phase; // Fractional counter progress in input clocks, scaled to 1 Hz
	u32 m_tick_clock = 0;
	u16 m_registers[5]{};
	u16 m_flags_read = 0;
	u8 m_read_low = 0;
	u8 m_write_low = 0;
};

DECLARE_DEVICE_TYPE(H16_TIMER, h16_timer_device)

#endif // MAME_CPU_H16_H16TIMER_H
