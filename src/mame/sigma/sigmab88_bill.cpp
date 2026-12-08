// license:BSD-3-Clause
// copyright-holders:Marijn van der Werf

#include "emu.h"
#include "sigmab88_bill.h"

namespace {

class b88_cbv_device : public buffered_rs232_device<32>
{
public:
	b88_cbv_device(const machine_config &mconfig, const char *tag, device_t *owner, u32 clock);
	DECLARE_INPUT_CHANGED_MEMBER(insert_bill);

protected:
	virtual ioport_constructor device_input_ports() const override ATTR_COLD;
	virtual void device_start() override ATTR_COLD;
	virtual void device_reset() override ATTR_COLD;

private:
	enum phase : u8 { IDLE, INTAKE, ESCROW, STACK, RETURN };

	virtual void received_byte(u8 data) override;
	TIMER_CALLBACK_MEMBER(transport_tick);
	void finish_transport();

	emu_timer *m_transport_timer = nullptr;
	attotime m_quiet_until = attotime::zero;
	u8 m_phase = phase::IDLE;
	u8 m_note = 0;
	bool m_enabled = false;
	bool m_reject = false;
	u16 m_counts[8]{};
};

b88_cbv_device::b88_cbv_device(const machine_config &mconfig, const char *tag, device_t *owner, u32 clock)
	: buffered_rs232_device(mconfig, B88_CBV, tag, owner, clock)
{
}

static INPUT_PORTS_START(b88_cbv)
	// Denominations are in the firmware's accounting units. The currency is unknown.
	PORT_START("BILL")
	PORT_BIT(0x01, IP_ACTIVE_HIGH, IPT_OTHER) PORT_NAME("Insert Bill (100 units)") PORT_CHANGED_MEMBER(DEVICE_SELF, FUNC(b88_cbv_device::insert_bill), 0x01)
	PORT_BIT(0x02, IP_ACTIVE_HIGH, IPT_OTHER) PORT_NAME("Insert Bill (500 units)") PORT_CHANGED_MEMBER(DEVICE_SELF, FUNC(b88_cbv_device::insert_bill), 0x05)
	PORT_BIT(0x04, IP_ACTIVE_HIGH, IPT_OTHER) PORT_NAME("Insert Bill (1000 units)") PORT_CHANGED_MEMBER(DEVICE_SELF, FUNC(b88_cbv_device::insert_bill), 0x0a)
	PORT_BIT(0x08, IP_ACTIVE_HIGH, IPT_OTHER) PORT_NAME("Insert Bill (2000 units)") PORT_CHANGED_MEMBER(DEVICE_SELF, FUNC(b88_cbv_device::insert_bill), 0x14)
	PORT_BIT(0x10, IP_ACTIVE_HIGH, IPT_OTHER) PORT_NAME("Insert Bill (5000 units)") PORT_CHANGED_MEMBER(DEVICE_SELF, FUNC(b88_cbv_device::insert_bill), 0x32)
	PORT_BIT(0x20, IP_ACTIVE_HIGH, IPT_OTHER) PORT_NAME("Insert Bill (10000 units)") PORT_CHANGED_MEMBER(DEVICE_SELF, FUNC(b88_cbv_device::insert_bill), 0x64)
	PORT_BIT(0x40, IP_ACTIVE_HIGH, IPT_OTHER) PORT_NAME("Insert Bill (20000 units)") PORT_CHANGED_MEMBER(DEVICE_SELF, FUNC(b88_cbv_device::insert_bill), 0xc8)
	PORT_BIT(0x80, IP_ACTIVE_HIGH, IPT_OTHER) PORT_NAME("Insert Rejected Bill") PORT_CHANGED_MEMBER(DEVICE_SELF, FUNC(b88_cbv_device::insert_bill), 0)
INPUT_PORTS_END

ioport_constructor b88_cbv_device::device_input_ports() const
{
	return INPUT_PORTS_NAME(b88_cbv);
}

void b88_cbv_device::device_start()
{
	m_transport_timer = timer_alloc(FUNC(b88_cbv_device::transport_tick), this);
	save_item(NAME(m_quiet_until));
	save_item(NAME(m_phase));
	save_item(NAME(m_note));
	save_item(NAME(m_enabled));
	save_item(NAME(m_reject));
	save_item(NAME(m_counts));
}

void b88_cbv_device::device_reset()
{
	set_data_frame(1, 8, PARITY_EVEN, STOP_BITS_1);
	set_rate(9600);
	clear_fifo();
	output_rxd(1);
	m_enabled = false;
	m_quiet_until = attotime::zero;
	finish_transport();
}

INPUT_CHANGED_MEMBER(b88_cbv_device::insert_bill)
{
	if (newval && m_enabled && m_phase == phase::IDLE)
	{
		m_note = param ? param : 0x01;
		m_reject = !param;
		m_phase = phase::INTAKE;
		m_transport_timer->adjust(attotime::from_msec(100));
	}
}

void b88_cbv_device::finish_transport()
{
	m_transport_timer->adjust(attotime::never);
	m_phase = phase::IDLE;
	m_note = 0;
	m_reject = false;
}

TIMER_CALLBACK_MEMBER(b88_cbv_device::transport_tick)
{
	switch (m_phase)
	{
	case phase::INTAKE:
		// Allow the host to consume the solicited reply before sending an event.
		if (machine().time() < m_quiet_until)
			m_transport_timer->adjust(m_quiet_until - machine().time());
		else if (is_receive_register_synchronized())
			m_transport_timer->adjust(attotime::from_msec(2));
		else
		{
			m_phase = phase::ESCROW;
			transmit_byte(m_note);
		}
		break;

	case phase::STACK:
	{
		// CA's word order follows the firmware's counter import at 005BE7.
		static constexpr u8 counter_notes[] = { 0x64, 0, 0x32, 0x14, 0x0a, 0x05, 0x01, 0xc8 };
		for (unsigned i = 0; i < std::size(counter_notes); ++i)
			if (m_note == counter_notes[i])
				++m_counts[i];
		transmit_byte(0x80);
		finish_transport();
		break;
	}

	case phase::RETURN:
		transmit_byte(0x81);
		finish_transport();
		break;

	default:
		break;
	}
}

void b88_cbv_device::received_byte(u8 data)
{
	if (is_receive_framing_error() || is_receive_parity_error())
		return;

	// The driver delays reading CC/CA/CE longer than regular replies.
	m_quiet_until = machine().time() + attotime::from_msec((data == 0xca || data == 0xcc || data == 0xce) ? 900 : 120);
	switch (data)
	{
	case 0xc0:
		transmit_byte(data);
		transmit_byte(0x40); // Healthy, counter data available.
		break;

	case 0xcc:
		transmit_byte(data);
		for (char ch : std::string_view("EMU00001"))
			transmit_byte(ch);
		break;

	case 0xca:
		transmit_byte(data);
		for (u16 count : m_counts)
		{
			transmit_byte(count >> 8);
			transmit_byte(count & 0xff);
		}
		break;

	case 0xce:
		transmit_byte(data);
		for (unsigned i = 0; i < 5; ++i)
			transmit_byte(0);
		break;

	case 0xea:
	case 0xf2:
	case 0xf0:
		m_enabled = false;
		finish_transport();
		transmit_byte(data);
		break;

	case 0xf1:
		m_enabled = true;
		transmit_byte(data);
		break;

	case 0xe7:
	case 0xfd:
	case 0xf9:
	case 0x82:
		transmit_byte(data);
		break;

	case 0x80:
		if (m_phase == phase::ESCROW)
		{
			m_phase = m_enabled && !m_reject ? phase::STACK : phase::RETURN;
			m_transport_timer->adjust(attotime::from_msec(200));
		}
		else if (m_phase == phase::IDLE)
			transmit_byte(0x81);
		break;

	case 0x81:
		m_phase = phase::RETURN;
		m_transport_timer->adjust(attotime::from_msec(200));
		break;

	default:
		break;
	}
}

} // anonymous namespace

DEFINE_DEVICE_TYPE_PRIVATE(B88_CBV, device_rs232_port_interface, b88_cbv_device, "b88_cbv", "CBV Serial Bill Validator (HLE)")

DEFINE_DEVICE_TYPE(B88_PARALLEL_BILL, b88_parallel_bill_device,
		"b88_parallel_bill", "B-88 Parallel Bill Validator (HLE)")

b88_parallel_bill_device::b88_parallel_bill_device(const machine_config &mconfig, const char *tag, device_t *owner, u32 clock)
	: device_t(mconfig, B88_PARALLEL_BILL, tag, owner, clock)
{
}

static INPUT_PORTS_START(b88_parallel_bill)
	PORT_START("BILL")
	PORT_BIT(0x01, IP_ACTIVE_HIGH, IPT_OTHER) PORT_NAME("Insert Bill (100 units)") PORT_CHANGED_MEMBER(DEVICE_SELF, FUNC(b88_parallel_bill_device::insert_bill), 6)
	PORT_BIT(0x02, IP_ACTIVE_HIGH, IPT_OTHER) PORT_NAME("Insert Bill (500 units)") PORT_CHANGED_MEMBER(DEVICE_SELF, FUNC(b88_parallel_bill_device::insert_bill), 5)
	PORT_BIT(0x04, IP_ACTIVE_HIGH, IPT_OTHER) PORT_NAME("Insert Bill (1000 units)") PORT_CHANGED_MEMBER(DEVICE_SELF, FUNC(b88_parallel_bill_device::insert_bill), 4)
	PORT_BIT(0x08, IP_ACTIVE_HIGH, IPT_OTHER) PORT_NAME("Insert Bill (2000 units)") PORT_CHANGED_MEMBER(DEVICE_SELF, FUNC(b88_parallel_bill_device::insert_bill), 3)
INPUT_PORTS_END

ioport_constructor b88_parallel_bill_device::device_input_ports() const
{
	return INPUT_PORTS_NAME(b88_parallel_bill);
}

void b88_parallel_bill_device::device_start()
{
	m_transport_timer = timer_alloc(FUNC(b88_parallel_bill_device::transport_tick), this);
	save_item(NAME(m_phase));
	save_item(NAME(m_note));
	save_item(NAME(m_enabled));
}

void b88_parallel_bill_device::device_reset()
{
	m_enabled = false;
	idle();
}

void b88_parallel_bill_device::idle()
{
	m_transport_timer->adjust(attotime::never);
	m_phase = phase::IDLE;
	m_note = 0;
}

INPUT_CHANGED_MEMBER(b88_parallel_bill_device::insert_bill)
{
	if (newval && m_enabled && m_phase == phase::IDLE)
	{
		m_note = param;
		m_phase = phase::INTAKE;
		m_transport_timer->adjust(attotime::from_msec(100));
	}
}

ioport_value b88_parallel_bill_device::status_r() const
{
	// Bits 0, 1 and 5 indicate a healthy device. Bits 2-4 carry the transport code.
	switch (m_phase)
	{
	case phase::INTAKE:
	case phase::STACK:
		return 0x23;

	case phase::ESCROW:
	case phase::COMPLETE:
		return 0x23 | (m_note << 2);

	default:
		return 0x3f;
	}
}

void b88_parallel_bill_device::reset_w(int state)
{
	if (state)
		idle();
}

void b88_parallel_bill_device::return_w(int state)
{
	if (state && (m_phase == phase::INTAKE || m_phase == phase::ESCROW))
	{
		m_phase = phase::RETURN;
		m_transport_timer->adjust(attotime::from_msec(100));
	}
}

void b88_parallel_bill_device::stack_w(int state)
{
	if (state && m_phase == phase::ESCROW)
	{
		m_phase = phase::STACK;
		m_transport_timer->adjust(attotime::from_msec(200));
	}
}

TIMER_CALLBACK_MEMBER(b88_parallel_bill_device::transport_tick)
{
	switch (m_phase)
	{
	case phase::INTAKE:
		m_phase = phase::ESCROW;
		break;

	case phase::STACK:
		m_phase = phase::COMPLETE;
		m_transport_timer->adjust(attotime::from_msec(100));
		break;

	default:
		idle();
		break;
	}
}
