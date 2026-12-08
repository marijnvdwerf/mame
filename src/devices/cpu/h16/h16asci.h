// license:BSD-3-Clause
// copyright-holders:Marijn van der Werf

#ifndef MAME_CPU_H16_H16ASCI_H
#define MAME_CPU_H16_H16ASCI_H

#pragma once

class h16_asci_device : public device_t
{
public:
	h16_asci_device(const machine_config &mconfig, const char *tag, device_t *owner, u32 clock);

	void map(address_map &map) ATTR_COLD;
	auto irq_cb() { return m_irq_cb.bind(); } // 0 = inactive, 1–4 in table 4-30 priority order
	auto txd_cb() { return m_txd_cb.bind(); }
	auto rts_cb() { return m_rts_cb.bind(); }

	// The modem lines use pin levels (0 = asserted).
	void write_rxd(int state);
	void write_cts(int state);
	void write_dcd(int state);
	void write_rxc(int state);
	void write_txc(int state);

protected:
	virtual void device_start() override ATTR_COLD;
	virtual void device_reset() override ATTR_COLD;
	virtual void device_clock_changed() override;

private:
	enum { TRB, ST0, ST1, ST2, ST3, IE0 = 6, IE1, IE2, CMD = 10, MD0, MD1, MD2, CTL, TMC = 18, RXS, TXS };
	struct tx_state { enum : u8 { idle, frame, send_break, mark }; };
	struct rx_state { enum : u8 { search, start, data, skip_stop, break_wait, break_check }; };

	u16 register_r(offs_t offset, u16 mem_mask);
	void register_w(offs_t offset, u16 data, u16 mem_mask);
	void command_w(u8 data);
	void reset_channel();
	u8 status() const;
	void update_irq();
	void update_outputs();
	void set_tx_bit(bool bit);

	bool asynchronous() const;
	bool auto_enable() const;
	bool tx_enabled() const;
	bool tx_ready() const;
	bool tx_can_load() const;
	bool tx_break_requested() const;
	bool rx_enabled() const;
	bool rx_bit() const;
	unsigned clock_divisor() const;
	unsigned brg_period() const;
	attotime next_brg_edge(bool rising) const;

	void schedule_tx();
	void tx_edge();
	void tx_load();
	TIMER_CALLBACK_MEMBER(tx_expire);
	TIMER_CALLBACK_MEMBER(tx_break_expire);

	void reset_rx_shift();
	void schedule_rx();
	void rx_edge();
	void rx_sample();
	void rx_assemble(bool stop);
	void rx_sample_after(unsigned edges);
	TIMER_CALLBACK_MEMBER(rx_expire);

	devcb_write8 m_irq_cb;
	devcb_write_line m_txd_cb;
	devcb_write_line m_rts_cb;
	emu_timer *m_tx_timer = nullptr;
	emu_timer *m_break_timer = nullptr;
	emu_timer *m_rx_timer = nullptr;
	u32 m_phi = 0;
	attotime m_tx_remaining;
	attotime m_break_remaining;
	attotime m_rx_remaining;
	u8 m_regs[TXS + 1]{};

	u8 m_tx_state = tx_state::idle;
	bool m_tx_enabled = false;
	bool m_tx_disable_pending = false;
	bool m_tx_full = false;
	bool m_tx_next_mp = false;
	bool m_tx_buffer_mp = false;
	u8 m_tx_buffer = 0;
	u8 m_tx_character = 0;
	u16 m_tx_shift = 0;
	u8 m_tx_payload_bits = 0;
	u8 m_tx_position = 0;
	u8 m_tx_edges = 0;

	u8 m_rx_state = rx_state::search;
	bool m_rx_enabled = false;
	bool m_rx_full = false;
	bool m_rx_search_mp = false;
	u8 m_rx_buffer = 0;
	u16 m_rx_shift = 0;
	u8 m_rx_data_bits = 0;
	u8 m_rx_parity_mode = 0;
	u8 m_rx_position = 0;
	u8 m_rx_edges = 0;
	u8 m_rx_samples = 0;
	u8 m_rx_ones = 0;

	bool m_txd = true;
	bool m_rts = true;
	bool m_tx_bit = true;
	bool m_rxd = true;
	bool m_cts = false;
	bool m_dcd = false;
	bool m_rxc = false;
	bool m_txc = false;
	bool m_logged_sync = false;
};

DECLARE_DEVICE_TYPE(H16_ASCI, h16_asci_device)

#endif // MAME_CPU_H16_H16ASCI_H
