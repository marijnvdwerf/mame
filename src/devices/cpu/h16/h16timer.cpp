// license:BSD-3-Clause

#include "emu.h"
#include "h16timer.h"

namespace {

constexpr u16 CIE = 0x0080, OIE = 0x0040, MIE = 0x0020;
constexpr u16 OLB = 0x0010, OLA = 0x0008, UCE = 0x0004, UCRC = 0x0002;
constexpr u16 CF = 0x0008, OF = 0x0004, MF = 0x0002, OLS = 0x0001;

u32 ticks_until(u16 count, u16 target)
{
	const u16 distance = target - count;
	return distance ? distance : 0x10000;
}

} // anonymous namespace

DEFINE_DEVICE_TYPE(H16_TIMER, h16_timer_device, "h16_timer", "Hitachi H16 Timer")

h16_timer_device::h16_timer_device(const machine_config &mconfig, const char *tag, device_t *owner, u32 clock)
	: device_t(mconfig, H16_TIMER, tag, owner, clock)
	, m_irq_cb(*this)
{
}

void h16_timer_device::device_start()
{
	m_timer = timer_alloc(FUNC(h16_timer_device::expire), this);
	m_tick_clock = clock();
	save_item(NAME(m_last_tick));
	save_item(NAME(m_stopped_phase));
	save_item(NAME(m_tick_clock));
	save_item(NAME(m_registers));
	save_item(NAME(m_flags_read));
	save_item(NAME(m_read_low));
	save_item(NAME(m_write_low));
}

void h16_timer_device::device_reset()
{
	std::fill(std::begin(m_registers), std::end(m_registers), 0);
	m_registers[CCRA] = m_registers[CCRB] = 0xffff;
	m_flags_read = 0;
	m_read_low = m_write_low = 0;
	m_last_tick = machine().time();
	m_stopped_phase = attotime::zero;
	m_timer->adjust(attotime::never);
	update_irq();
}

void h16_timer_device::device_clock_changed()
{
	const u32 new_clock = clock();
	if (new_clock == m_tick_clock)
		return;

	const attotime now = machine().time();
	// The framework has already changed clock(). Finish any whole counts at
	// the previous rate and express the prescaler's remainder in input clocks.
	update(now);
	if (m_tick_clock && divider())
		m_stopped_phase = (now - m_last_tick) * m_tick_clock;

	m_tick_clock = new_clock;
	if (m_tick_clock)
	{
		m_last_tick = now - m_stopped_phase / m_tick_clock;
		m_stopped_phase = attotime::zero;
	}
	schedule(now);
}

void h16_timer_device::map(address_map &map)
{
	map(0x00, 0x09).rw(FUNC(h16_timer_device::register_r), FUNC(h16_timer_device::register_w));
}

unsigned h16_timer_device::divider() const
{
	const u16 control = m_registers[CNTR];
	if ((control & (0xc000 | UCE | UCRC)) != (0x8000 | UCE))
		return 0;
	switch (BIT(control, 11, 3))
	{
	case 0: return 8;
	case 4: return 64;
	default: return 0;
	}
}

u32 h16_timer_device::next_event() const
{
	const u16 count = m_registers[UCR];
	return std::min({ ticks_until(count, m_registers[CCRA]), ticks_until(count, m_registers[CCRB]),
			ticks_until(count, 0) });
}

u32 h16_timer_device::elapsed_ticks(attotime now, unsigned divisor) const
{
	if (!m_tick_clock || now <= m_last_tick)
		return 0;
	const attotime elapsed = now - m_last_tick;
	const u32 ticks = elapsed.as_ticks(m_tick_clock) / divisor;
	// Correct for the truncated attosecond duration of one clock.
	return ticks + (elapsed >= attotime::from_ticks((ticks + 1) * divisor, m_tick_clock));
}

void h16_timer_device::update(attotime now)
{
	const unsigned divisor = divider();
	if (!divisor)
		return;

	u32 ticks = elapsed_ticks(now, divisor);
	if (!ticks)
		return;
	m_last_tick += attotime::from_ticks(ticks * divisor, m_tick_clock);
	u32 event = next_event();
	while (ticks >= event)
	{
		const u16 count = m_registers[UCR] + event;
		const bool match_a = count == m_registers[CCRA];
		const bool match_b = count == m_registers[CCRB];
		m_registers[UCR] = match_a ? 0 : count;
		if (!count)
			m_registers[STR] |= OF;
		if (match_a || match_b)
		{
			m_registers[STR] |= CF;
			const bool level_a = !match_a && m_registers[CCRA] > m_registers[CCRB];
			const u16 output = level_a ? OLA : OLB;
			m_registers[STR] = (m_registers[STR] & ~OLS) | bool(m_registers[CNTR] & output);
		}
		ticks -= event;
		event = next_event();
	}
	m_registers[UCR] += ticks;
	update_irq();
}

void h16_timer_device::schedule(attotime now)
{
	const unsigned divisor = divider();
	m_timer->adjust(divisor && m_tick_clock
			? m_last_tick + attotime::from_ticks(next_event() * divisor, m_tick_clock) - now
			: attotime::never);
}

TIMER_CALLBACK_MEMBER(h16_timer_device::expire)
{
	const attotime now = machine().time();
	update(now);
	schedule(now);
}

void h16_timer_device::update_irq()
{
	const u16 status = m_registers[STR];
	const u16 control = m_registers[CNTR];
	m_irq_cb((status & CF) && (control & CIE) ? 1 :
			(status & MF) && (control & MIE) ? 2 :
			(status & OF) && (control & OIE) ? 3 : 0);
}

void h16_timer_device::clear_flag(u16 flag)
{
	m_registers[STR] &= ~(m_flags_read & flag);
	m_flags_read &= ~flag;
	update_irq();
}

u16 h16_timer_device::register_r(offs_t offset, u16 mem_mask)
{
	const attotime now = machine().time();
	if (machine().side_effects_disabled())
	{
		const unsigned divisor = divider();
		if (offset == UCR && divisor)
			return m_registers[UCR] + std::min(elapsed_ticks(now, divisor), next_event() - 1);
		return m_registers[offset];
	}

	update(now);
	const u16 data = m_registers[offset];
	switch (offset)
	{
	case STR:
		if (ACCESSING_BITS_0_7)
			m_flags_read = data & (CF | OF | MF);
		break;
	case CNTR:
		clear_flag(CF);
		break;
	case UCR:
		if (ACCESSING_BITS_8_15)
			clear_flag(MF);
		[[fallthrough]];
	case CCRA:
	case CCRB:
		if (mem_mask == 0xff00)
			m_read_low = data;
		else if (mem_mask == 0x00ff)
			return m_read_low;
		break;
	}
	return data;
}

void h16_timer_device::register_w(offs_t offset, u16 data, u16 mem_mask)
{
	if (offset == STR)
		return;

	if (offset <= CCRB)
	{
		// The high-byte write commits the word using the buffered low byte.
		if (!ACCESSING_BITS_8_15)
		{
			m_write_low = data;
			return;
		}
		if (!ACCESSING_BITS_0_7)
			data = (data & 0xff00) | m_write_low;
		mem_mask = 0xffff;
	}

	const attotime now = machine().time();
	update(now);
	const unsigned old_divisor = divider();
	COMBINE_DATA(&m_registers[offset]);
	if (offset == CCRA)
		clear_flag(OF);
	if (m_registers[CNTR] & UCRC)
	{
		m_registers[UCR] = 0;
		m_registers[STR] = (m_registers[STR] & ~OLS) | bool(m_registers[CNTR] & OLB);
	}
	if (old_divisor != divider())
	{
		m_last_tick = now;
		m_stopped_phase = attotime::zero;
		if (divider() && !m_registers[UCR])
			m_registers[STR] = (m_registers[STR] & ~OLS) | bool(m_registers[CNTR] & OLB);
	}
	update_irq();
	schedule(now);
}
