// license:BSD-3-Clause
// copyright-holders:Marijn van der Werf

#include "emu.h"
#include "h16asci.h"

#include <bit>

#define LOG_UNSUPPORTED (1U << 1)
#define LOG_TX          (1U << 2)
#define VERBOSE LOG_UNSUPPORTED
#include "logmacro.h"

namespace {

constexpr u8 TXINT = 0x80, RXINT = 0x40, TXRDY = 0x02, RXRDY = 0x01;
constexpr u8 IDL = 0x40, CCTS = 0x08, CDCD = 0x04, BRKD = 0x02, BRKE = 0x01;
constexpr u8 PMP = 0x40, PE = 0x20, FRME = 0x10, OVRN = 0x08;
constexpr u8 AUTO = 0x10, STOP2 = 0x02;
constexpr u8 BRK = 0x08, RTS = 0x01;
constexpr u8 CLOCK_SOURCE = 0x70, BRG = 0x40;
constexpr u8 AUTO_ECHO = 1, LOCAL_LOOPBACK = 3;

} // anonymous namespace

DEFINE_DEVICE_TYPE(H16_ASCI, h16_asci_device, "h16_asci", "Hitachi H16 Asynchronous Serial Communication Interface")

h16_asci_device::h16_asci_device(const machine_config &mconfig, const char *tag, device_t *owner, u32 clock)
	: device_t(mconfig, H16_ASCI, tag, owner, clock)
	, m_irq_cb(*this)
	, m_txd_cb(*this)
	, m_rts_cb(*this)
{
}

void h16_asci_device::device_start()
{
	m_tx_timer = timer_alloc(FUNC(h16_asci_device::tx_expire), this);
	m_break_timer = timer_alloc(FUNC(h16_asci_device::tx_break_expire), this);
	m_rx_timer = timer_alloc(FUNC(h16_asci_device::rx_expire), this);
	m_phi = clock();

	save_item(NAME(m_phi));
	save_item(NAME(m_tx_remaining));
	save_item(NAME(m_break_remaining));
	save_item(NAME(m_rx_remaining));
	save_item(NAME(m_regs));
	save_item(NAME(m_tx_state));
	save_item(NAME(m_tx_enabled));
	save_item(NAME(m_tx_disable_pending));
	save_item(NAME(m_tx_full));
	save_item(NAME(m_tx_next_mp));
	save_item(NAME(m_tx_buffer_mp));
	save_item(NAME(m_tx_buffer));
	save_item(NAME(m_tx_character));
	save_item(NAME(m_tx_shift));
	save_item(NAME(m_tx_payload_bits));
	save_item(NAME(m_tx_position));
	save_item(NAME(m_tx_edges));
	save_item(NAME(m_rx_state));
	save_item(NAME(m_rx_enabled));
	save_item(NAME(m_rx_full));
	save_item(NAME(m_rx_search_mp));
	save_item(NAME(m_rx_buffer));
	save_item(NAME(m_rx_shift));
	save_item(NAME(m_rx_data_bits));
	save_item(NAME(m_rx_parity_mode));
	save_item(NAME(m_rx_position));
	save_item(NAME(m_rx_edges));
	save_item(NAME(m_rx_samples));
	save_item(NAME(m_rx_ones));
	save_item(NAME(m_txd));
	save_item(NAME(m_rts));
	save_item(NAME(m_tx_bit));
	save_item(NAME(m_rxd));
	save_item(NAME(m_cts));
	save_item(NAME(m_dcd));
	save_item(NAME(m_rxc));
	save_item(NAME(m_txc));
	// Peers save their input levels. Replaying a pin callback on load could
	// give a peer a second start edge. The scheduler saves both timers.
}

void h16_asci_device::device_reset()
{
	const bool txd = m_txd;
	const bool rts = m_rts;
	reset_channel();
	// Initialise attached peers even if the device's output already matches
	// the reset level. Channel reset only reports level changes.
	if (txd == m_txd)
		m_txd_cb(m_txd);
	if (rts == m_rts)
		m_rts_cb(m_rts);
}

void h16_asci_device::reset_channel()
{
	std::fill(std::begin(m_regs), std::end(m_regs), 0);
	m_regs[CTL] = RTS;
	m_regs[TMC] = 1;
	command_w(0x11);
	command_w(0x01);
	update_irq();
}

void h16_asci_device::device_clock_changed()
{
	if (!started() || clock() == m_phi)
		return;

	const u32 old_phi = m_phi;
	m_phi = clock();
	// Store stopped deadlines in units of phi periods, preserving fractional
	// progress if the parent clock is rescaled or stopped mid-character.
	auto rescale = [old_phi, this](emu_timer *timer, attotime &remaining)
	{
		if (old_phi)
			remaining = timer->remaining() * old_phi;
		timer->adjust(m_phi ? remaining / m_phi : attotime::never);
	};
	rescale(m_tx_timer, m_tx_remaining);
	rescale(m_break_timer, m_break_remaining);
	rescale(m_rx_timer, m_rx_remaining);
	if (!old_phi && m_phi)
	{
		if (m_tx_timer->expire().is_never() && m_break_timer->expire().is_never())
			schedule_tx();
		if (m_rx_timer->expire().is_never())
			schedule_rx();
	}
}

void h16_asci_device::map(address_map &map)
{
	map(0x00, 0x17).rw(FUNC(h16_asci_device::register_r), FUNC(h16_asci_device::register_w));
}

u16 h16_asci_device::register_r(offs_t offset, u16 mem_mask)
{
	// Table 10-1 only permits byte accesses.
	if (mem_mask != 0xff00 && mem_mask != 0x00ff)
		return 0;

	const unsigned reg = 2 * offset + (mem_mask == 0x00ff);
	u8 data;
	switch (reg)
	{
	case TRB:
		data = m_rx_buffer;
		if (m_rx_full && !machine().side_effects_disabled())
		{
			m_rx_full = false;
			update_irq();
		}
		break;
	case ST0: data = status(); break;
	case ST1:
		data = m_regs[ST1] | (tx_enabled() && m_tx_state == tx_state::idle ? IDL : 0);
		break;
	case ST3:
		data = (m_cts << 3) | (m_dcd << 2) | (tx_enabled() << 1) | m_rx_enabled;
		break;
	default:
		data = reg <= TXS ? m_regs[reg] : 0;
		break;
	}
	return mem_mask == 0xff00 ? u16(data) << 8 : data;
}

void h16_asci_device::register_w(offs_t offset, u16 data, u16 mem_mask)
{
	if (mem_mask != 0xff00 && mem_mask != 0x00ff)
		return;
	const unsigned reg = 2 * offset + (mem_mask == 0x00ff);
	const u8 value = mem_mask == 0xff00 ? data >> 8 : data;
	switch (reg)
	{
	case TRB:
		if (tx_ready())
		{
			m_tx_buffer = value;
			m_tx_buffer_mp = m_tx_next_mp;
			m_tx_next_mp = false;
			m_tx_full = true;
			schedule_tx();
		}
		break;
	case ST1: m_regs[ST1] &= ~(value & (CCTS | CDCD | BRKD | BRKE)); break;
	case ST2: m_regs[ST2] &= ~(value & (PMP | PE | FRME | OVRN)); break;
	case IE0: m_regs[IE0] = value & (TXINT | RXINT | TXRDY | RXRDY); break;
	case IE1: m_regs[IE1] = value & (IDL | CCTS | CDCD | BRKD | BRKE); break;
	case IE2: m_regs[IE2] = value & (PMP | PE | FRME | OVRN); break;
	case CMD: command_w(value & 0x3f); break;
	case MD0:
		m_regs[MD0] = value & 0xf3;
		if ((value & 0xe0) == 0xc0 && !m_logged_sync && !machine().side_effects_disabled())
		{
			LOGMASKED(LOG_UNSUPPORTED, "%s: synchronous ASCI mode is unimplemented\n", tag());
			m_logged_sync = true;
		}
		if (!asynchronous())
		{
			m_regs[ST1] &= ~(BRKD | BRKE);
			m_regs[ST2] &= ~FRME;
		}
		if (!rx_enabled())
			reset_rx_shift();
		update_outputs();
		schedule_tx();
		schedule_rx();
		break;
	case MD1: m_regs[MD1] = value; break;
	case MD2:
		m_regs[MD2] = value & 3;
		reset_rx_shift();
		update_outputs();
		schedule_tx();
		schedule_rx();
		break;
	case CTL:
		m_regs[CTL] = value & (BRK | RTS);
		update_outputs();
		schedule_tx();
		break;
	case TMC:
	case RXS:
	case TXS:
		m_regs[reg] = value & (reg == TMC ? 0xff : 0x7f);
		reset_rx_shift();
		schedule_rx();
		schedule_tx();
		break;
	}
	update_irq();
}

void h16_asci_device::command_w(u8 data)
{
	switch (data)
	{
	case 0x01: // TX reset
		m_tx_timer->adjust(attotime::never);
		m_break_timer->adjust(attotime::never);
		m_tx_remaining = attotime::never;
		m_break_remaining = attotime::never;
		m_tx_state = tx_state::idle;
		m_tx_enabled = m_tx_disable_pending = m_tx_full = m_tx_next_mp = m_tx_buffer_mp = false;
		m_tx_buffer = m_tx_character = m_tx_payload_bits = m_tx_position = m_tx_edges = 0;
		m_tx_shift = 0;
		m_regs[CTL] &= ~BRK;
		m_regs[ST1] &= ~CCTS;
		set_tx_bit(true);
		break;
	case 0x02: // TX enable
		m_tx_enabled = true;
		m_tx_disable_pending = false;
		schedule_tx();
		break;
	case 0x03: // TX disable once the shift register and buffer drain
		if (m_tx_enabled)
		{
			m_tx_disable_pending = m_tx_full || m_tx_state != tx_state::idle;
			m_tx_enabled = m_tx_disable_pending;
		}
		break;
	case 0x08: // MP bit on for the next byte written to TRB
		m_tx_next_mp = true;
		break;
	case 0x09: // TX buffer clear
		m_tx_full = false;
		m_tx_buffer = 0;
		if (m_tx_disable_pending && m_tx_state == tx_state::idle)
			m_tx_enabled = m_tx_disable_pending = false;
		schedule_tx();
		break;
	case 0x11: // RX reset
		m_regs[ST1] &= ~(CDCD | BRKD | BRKE);
		m_regs[ST2] = 0;
		m_rx_full = m_rx_search_mp = false;
		m_rx_buffer = 0;
		[[fallthrough]];
	case 0x13: // RX disable preserves unread data
		m_rx_enabled = false;
		reset_rx_shift();
		break;
	case 0x12: // RX enable
		m_rx_enabled = true;
		schedule_rx();
		break;
	case 0x16: // Search for an address character
		m_rx_search_mp = true;
		break;
	case 0x21: // Channel reset
		reset_channel();
		break;
	}
}

bool h16_asci_device::asynchronous() const
{
	return !(m_regs[MD0] & 0xe0);
}

bool h16_asci_device::auto_enable() const
{
	return m_regs[MD0] & AUTO;
}

bool h16_asci_device::tx_enabled() const
{
	return m_tx_enabled && m_regs[MD2] != AUTO_ECHO;
}

bool h16_asci_device::tx_ready() const
{
	return tx_enabled() && !m_tx_disable_pending && !m_tx_full;
}

bool h16_asci_device::tx_can_load() const
{
	return tx_enabled() && m_tx_full && !(auto_enable() && m_cts);
}

bool h16_asci_device::tx_break_requested() const
{
	return (m_regs[CTL] & BRK) && m_regs[MD2] != AUTO_ECHO;
}

bool h16_asci_device::rx_enabled() const
{
	return asynchronous() && m_rx_enabled && !(auto_enable() && m_dcd);
}

bool h16_asci_device::rx_bit() const
{
	return m_regs[MD2] == LOCAL_LOOPBACK ? m_tx_bit : m_rxd;
}

u8 h16_asci_device::status() const
{
	const bool tx_int = (m_regs[ST1] & m_regs[IE1] & CCTS) ||
			(tx_enabled() && m_tx_state == tx_state::idle && (m_regs[IE1] & IDL));
	const bool rx_int = (m_regs[ST1] & m_regs[IE1] & (CDCD | BRKD | BRKE)) ||
			(m_regs[ST2] & m_regs[IE2]);
	return (tx_int ? TXINT : 0) | (rx_int ? RXINT : 0) |
			(tx_ready() ? TXRDY : 0) | (m_rx_full ? RXRDY : 0);
}

void h16_asci_device::update_irq()
{
	const u8 pending = status() & m_regs[IE0];
	// Table 4-30 gives the order within either ASCI's INTC priority level.
	m_irq_cb(pending & RXRDY ? 1 : pending & TXRDY ? 2 : pending & RXINT ? 3 : pending & TXINT ? 4 : 0);
}

void h16_asci_device::update_outputs()
{
	const bool echo = m_regs[MD2] == AUTO_ECHO || m_regs[MD2] == LOCAL_LOOPBACK;
	const bool txd = echo ? m_rxd : m_tx_bit;
	const bool rts = (m_regs[CTL] & RTS) && !(auto_enable() && m_tx_state != tx_state::idle);
	if (m_rts != rts)
	{
		m_rts = rts;
		m_rts_cb(rts);
	}
	if (m_txd != txd)
	{
		m_txd = txd;
		m_txd_cb(txd);
	}
}

void h16_asci_device::set_tx_bit(bool bit)
{
	m_tx_bit = bit;
	update_outputs();
	if (m_regs[MD2] == LOCAL_LOOPBACK)
		schedule_rx();
}

void h16_asci_device::write_rxd(int state)
{
	m_rxd = bool(state);
	update_outputs();
	if (m_regs[MD2] != LOCAL_LOOPBACK)
		schedule_rx();
}

void h16_asci_device::write_cts(int state)
{
	if (m_cts != bool(state))
	{
		m_cts = bool(state);
		m_regs[ST1] |= CCTS;
		schedule_tx();
		update_irq();
	}
}

void h16_asci_device::write_dcd(int state)
{
	if (m_dcd != bool(state))
	{
		m_dcd = bool(state);
		m_regs[ST1] |= CDCD;
		if (!rx_enabled())
			reset_rx_shift();
		schedule_rx();
		update_irq();
	}
}

unsigned h16_asci_device::clock_divisor() const
{
	static constexpr unsigned divisors[] = { 1, 16, 32, 64 };
	return divisors[m_regs[MD1] >> 6];
}

unsigned h16_asci_device::brg_period() const
{
	const unsigned prescale = m_regs[TXS] & 0x0f;
	const unsigned reload = m_regs[TMC] ? m_regs[TMC] : 256;
	// TMC = 1 and TXBR = 0 gives a constant high output (§10.7.2).
	return (prescale <= 9 && (reload != 1 || prescale)) ? reload << prescale : 0;
}

attotime h16_asci_device::next_brg_edge(bool rising) const
{
	const unsigned period = brg_period();
	const unsigned phase = !rising ? 0 : (m_regs[TXS] & 0x0f) ? period / 2 : period - 1;
	const attotime now = machine().time();
	const u64 ticks = now.as_ticks(m_phi);
	const u64 edge = ((ticks + period - phase) / period) * period + phase;
	return attotime::from_ticks(edge, m_phi) - now;
}

void h16_asci_device::schedule_tx()
{
	if (!m_tx_timer)
		return;
	const unsigned period = brg_period();
	if (!asynchronous() || !m_phi || (m_regs[TXS] & CLOCK_SOURCE) != BRG || !period)
	{
		m_tx_timer->adjust(attotime::never);
		m_break_timer->adjust(attotime::never);
		return;
	}

	if (tx_break_requested() != (m_tx_state == tx_state::send_break))
		m_break_timer->adjust(next_brg_edge(false));
	else
		m_break_timer->adjust(attotime::never);

	if (m_tx_state == tx_state::idle && tx_can_load() && !tx_break_requested())
		m_tx_timer->adjust(next_brg_edge(false));
	else if (m_tx_state != tx_state::frame && m_tx_state != tx_state::mark)
		m_tx_timer->adjust(attotime::never);
}

void h16_asci_device::write_txc(int state)
{
	const bool falling = m_txc && !state;
	m_txc = bool(state);
	if (falling && asynchronous() && !(m_regs[TXS] & CLOCK_SOURCE))
	{
		if (tx_break_requested() != (m_tx_state == tx_state::send_break) || !m_tx_edges || !--m_tx_edges)
			tx_edge();
	}
}

TIMER_CALLBACK_MEMBER(h16_asci_device::tx_expire)
{
	tx_edge();
	if (m_tx_state == tx_state::frame || m_tx_state == tx_state::mark)
		m_tx_timer->adjust(clocks_to_attotime(brg_period() * m_tx_edges));
}

TIMER_CALLBACK_MEMBER(h16_asci_device::tx_break_expire)
{
	// BRK is sampled on the source clock, even between scheduled bit edges.
	// A second timer keeps a cancelled BRK write from advancing the data.
	if (tx_break_requested() != (m_tx_state == tx_state::send_break))
	{
		m_tx_timer->adjust(attotime::never);
		tx_edge();
		if (m_tx_state == tx_state::mark)
			m_tx_timer->adjust(clocks_to_attotime(brg_period() * m_tx_edges));
	}
}

void h16_asci_device::tx_edge()
{
	m_tx_edges = clock_divisor();
	if (tx_break_requested())
	{
		m_tx_state = tx_state::send_break;
		m_tx_shift = 0;
		set_tx_bit(false);
	}
	else if (m_tx_state == tx_state::send_break)
	{
		m_tx_state = tx_state::mark;
		set_tx_bit(true);
	}
	else
	{
		if (m_tx_state == tx_state::frame)
		{
			const unsigned frame_bits = m_tx_payload_bits + ((m_regs[MD0] & STOP2) ? 2 : 1);
			if (++m_tx_position < frame_bits)
			{
				set_tx_bit(m_tx_position >= m_tx_payload_bits || BIT(m_tx_shift, m_tx_position));
				return;
			}
			LOGMASKED(LOG_TX, "%s %s TX %02X\n", machine().time().to_string(), tag(), m_tx_character);
		}
		m_tx_state = tx_state::idle;
		if (tx_can_load())
			tx_load();
		else
		{
			m_tx_edges = 0;
			if (m_tx_disable_pending && !m_tx_full)
				m_tx_enabled = m_tx_disable_pending = false;
			set_tx_bit(true);
		}
	}
	update_irq();
}

void h16_asci_device::tx_load()
{
	const unsigned bits = BIT(m_regs[MD1], 4) ? 7 : 8;
	const unsigned parity = m_regs[MD1] & 3;
	m_tx_character = m_tx_buffer & ((1U << bits) - 1);
	bool extra = m_tx_buffer_mp;
	if (parity >= 2)
		extra ^= BIT(std::popcount(m_tx_character), 0) ^ BIT(parity, 0);

	// Bit 0 is the start bit. Stop bits are supplied by tx_edge because
	// MD0 can change the stop count during the current character (§10.2.1).
	m_tx_shift = (u16(m_tx_character) << 1) | (u16(extra) << (bits + 1));
	m_tx_payload_bits = 1 + bits + bool(parity);
	m_tx_position = 0;
	m_tx_full = false;
	m_tx_state = tx_state::frame;
	set_tx_bit(false);
}

void h16_asci_device::reset_rx_shift()
{
	if (m_rx_timer)
		m_rx_timer->adjust(attotime::never);
	m_rx_remaining = attotime::never;
	m_rx_state = rx_state::search;
	m_rx_shift = 0;
	m_rx_edges = 0;
	m_rx_samples = m_rx_ones = 0;
}

void h16_asci_device::schedule_rx()
{
	if (!m_rx_timer || !rx_enabled() || !m_phi || (m_regs[RXS] & CLOCK_SOURCE) != BRG || !brg_period())
		return;
	if (((m_rx_state == rx_state::search && !rx_bit()) ||
			(m_rx_state == rx_state::break_wait && rx_bit())) && m_rx_timer->expire().is_never())
	{
		m_rx_edges = 1;
		m_rx_timer->adjust(next_brg_edge(true));
	}
}

void h16_asci_device::write_rxc(int state)
{
	const bool rising = !m_rxc && state;
	m_rxc = bool(state);
	if (rising && rx_enabled() && !(m_regs[RXS] & CLOCK_SOURCE))
	{
		if (!m_rx_edges || !--m_rx_edges)
			rx_edge();
	}
}

TIMER_CALLBACK_MEMBER(h16_asci_device::rx_expire)
{
	rx_edge();
	if (m_rx_edges)
		m_rx_timer->adjust(clocks_to_attotime(brg_period() * m_rx_edges));
}

void h16_asci_device::rx_sample_after(unsigned edges)
{
	// In oversampled modes, take the three samples ending on the nominal
	// sample edge (Fig. 10-27). In 1/1 mode use only the next RXC edge.
	m_rx_samples = clock_divisor() == 1 ? 1 : 3;
	m_rx_ones = 0;
	m_rx_edges = edges - (m_rx_samples - 1);
}

void h16_asci_device::rx_edge()
{
	m_rx_edges = 0;
	switch (m_rx_state)
	{
	case rx_state::skip_stop:
		m_rx_state = rx_state::search;
		[[fallthrough]];
	case rx_state::search:
		if (!rx_bit())
		{
			m_rx_data_bits = BIT(m_regs[MD1], 2) ? 7 : 8;
			m_rx_parity_mode = m_regs[MD1] & 3;
			m_rx_shift = m_rx_position = 0;
			const unsigned divisor = clock_divisor();
			m_rx_state = divisor == 1 ? rx_state::data : rx_state::start;
			rx_sample_after(divisor == 1 ? 1 : divisor / 2);
		}
		break;
	case rx_state::start:
	case rx_state::data:
	case rx_state::break_check:
		rx_sample();
		break;
	case rx_state::break_wait:
		if (rx_bit())
		{
			if (clock_divisor() == 1)
			{
				m_regs[ST1] |= BRKE;
				m_rx_state = rx_state::search;
				update_irq();
			}
			else
			{
				m_rx_state = rx_state::break_check;
				rx_sample_after(clock_divisor() / 2);
			}
		}
		break;
	}
}

void h16_asci_device::rx_sample()
{
	m_rx_ones += rx_bit();
	if (--m_rx_samples)
	{
		m_rx_edges = 1;
		return;
	}
	const bool bit = m_rx_ones > (clock_divisor() == 1 ? 0 : 1);
	if (m_rx_state == rx_state::start)
	{
		m_rx_state = bit ? rx_state::search : rx_state::data;
		// If a line drops during the last two samples of a rejected start,
		// start searching again on the next RXC edge.
		if (!bit)
			rx_sample_after(clock_divisor());
		else if (!rx_bit())
			m_rx_edges = 1;
	}
	else if (m_rx_state == rx_state::break_check)
	{
		m_rx_state = bit ? rx_state::search : rx_state::break_wait;
		if (bit)
		{
			m_regs[ST1] |= BRKE;
			update_irq();
		}
		if (bit != rx_bit())
			m_rx_edges = 1;
	}
	else if (m_rx_position < m_rx_data_bits + bool(m_rx_parity_mode))
	{
		m_rx_shift |= u16(bit) << m_rx_position++;
		rx_sample_after(clock_divisor());
	}
	else
		rx_assemble(bit);
}

void h16_asci_device::rx_assemble(bool stop)
{
	if (!stop && !m_rx_shift)
	{
		// A break is reported by ST1 and does not enqueue a NUL or set FRME.
		m_regs[ST1] |= BRKD;
		m_rx_state = rx_state::break_wait;
		if (rx_bit())
			m_rx_edges = 1;
	}
	else
	{
		m_rx_state = stop ? rx_state::search : rx_state::skip_stop;
		if (!stop)
		{
			m_regs[ST2] |= FRME;
			m_rx_edges = std::max(1U, clock_divisor() / 2);
		}
		else if (!rx_bit())
			m_rx_edges = 1;

		const bool pmp = BIT(m_rx_shift, m_rx_data_bits - !m_rx_parity_mode);
		if (m_rx_parity_mode >= 2 && BIT(std::popcount(m_rx_shift), 0) != BIT(m_rx_parity_mode, 0))
			m_regs[ST2] |= PE;

		if (!(m_rx_parity_mode == 1 && m_rx_search_mp && !pmp))
		{
			if (m_rx_parity_mode == 1 && pmp)
				m_rx_search_mp = false;
			m_regs[ST2] = (m_regs[ST2] & ~PMP) | (pmp ? PMP : 0);
			if (m_rx_full)
				m_regs[ST2] |= OVRN;
			m_rx_buffer = m_rx_shift & ((1U << m_rx_data_bits) - 1);
			m_rx_full = true;
		}
	}
	update_irq();
}
