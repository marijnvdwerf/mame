// license:BSD-3-Clause
// copyright-holders:Marijn van der Werf

#ifndef MAME_SIGMA_SIGMAB88_BILL_H
#define MAME_SIGMA_SIGMAB88_BILL_H

#pragma once

#include "bus/rs232/rs232.h"

class b88_parallel_bill_device : public device_t
{
public:
	b88_parallel_bill_device(const machine_config &mconfig, const char *tag, device_t *owner, u32 clock);

	DECLARE_INPUT_CHANGED_MEMBER(insert_bill);
	ioport_value status_r() const;
	void reset_w(int state);
	void enable_w(int state) { m_enabled = state; }
	void return_w(int state);
	void stack_w(int state);

protected:
	virtual ioport_constructor device_input_ports() const override ATTR_COLD;
	virtual void device_start() override ATTR_COLD;
	virtual void device_reset() override ATTR_COLD;

private:
	enum phase : u8 { IDLE, INTAKE, ESCROW, STACK, COMPLETE, RETURN };
	TIMER_CALLBACK_MEMBER(transport_tick);
	void idle();

	emu_timer *m_transport_timer = nullptr;
	u8 m_phase = phase::IDLE;
	u8 m_note = 0;
	bool m_enabled = false;
};

DECLARE_DEVICE_TYPE(B88_CBV, device_rs232_port_interface)
DECLARE_DEVICE_TYPE(B88_PARALLEL_BILL, b88_parallel_bill_device)

#endif // MAME_SIGMA_SIGMAB88_BILL_H
