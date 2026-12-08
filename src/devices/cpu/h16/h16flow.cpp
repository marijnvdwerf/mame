// license:BSD-3-Clause

#include "emu.h"
#include "hd641016.h"

bool hd641016_device::condition(unsigned code) const
{
	const bool c = m_sr & FLAG_C;
	const bool v = m_sr & FLAG_V;
	const bool z = m_sr & FLAG_Z;
	const bool n = m_sr & FLAG_N;
	switch (code)
	{
	case 0:  return true;           // T
	case 1:  return false;          // F
	case 2:  return !c && !z;        // HI
	case 3:  return c || z;          // LS
	case 4:  return !c;             // CC
	case 5:  return c;               // CS
	case 6:  return !z;             // NE
	case 7:  return z;               // EQ
	case 8:  return !v;             // VC
	case 9:  return v;               // VS
	case 10: return !n;              // PL
	case 11: return n;               // MI
	case 12: return n == v;          // GE
	case 13: return n != v;          // LT
	case 14: return !z && n == v;    // GT
	case 15: return z || n != v;     // LE
	}
	return false;
}

void hd641016_device::push(unsigned size, u32 value)
{
	u32 &stack = sp();
	stack -= size == 1 ? 2 : size;
	write_data(stack, size, value);
}

u32 hd641016_device::pull(unsigned size)
{
	u32 &stack = sp();
	const u32 address = stack;
	stack += size == 1 ? 2 : size;
	return read_data(address, size);
}

void hd641016_device::take_exception(u8 vector, u32 stacked_pc, const bus_fault *fault, h16_intc_device::request irq)
{
	const u16 old_sr = m_sr;
	m_sr = (m_sr & ~SR_T) | SR_S;
	if (irq.level)
	{
		m_sr = (m_sr & ~0x0700) | (irq.level << 8) | SR_IF;
		vector = acknowledge_interrupt(irq);
	}

	m_exception_taken = true;
	m_sleeping = false;
	m_icount -= 8;
	u32 frame = m_ssp - 4;
	try
	{
		write_data(frame, 4, stacked_pc);
		frame -= 2;
		write_data(frame, 2, old_sr);
		if (fault)
		{
			frame -= 4;
			write_data(frame, 4, fault->fetch_address);
			frame -= 2;
			write_data(frame, 2, fault->access);
		}
		m_ssp = frame;
		branch(read_data(m_ebr + 4 * vector, 4));
	}
	catch (const bus_fault &nested)
	{
		if (fault)
		{
			logerror("H16: fault %02X during exception %02X at %06X\n", nested.vector, vector, m_ppc);
			m_halted = true;
		}
		else
			handle_bus_fault(nested);
	}
}

void hd641016_device::handle_bus_fault(const bus_fault &fault)
{
	take_exception(fault.vector, m_pc, &fault);
}

u8 hd641016_device::acknowledge_interrupt(h16_intc_device::request irq)
{
	if (irq.id == h16_intc_device::NMI)
		m_dmac->stop();
	const unsigned cycles = m_intc->acknowledge(irq);
	if (irq.id < h16_intc_device::IRQ0)
		return irq.vector;

	const int line = irq.id == h16_intc_device::NMI ? INPUT_LINE_NMI : irq.id - h16_intc_device::IRQ0;
	const int default_vector = standard_irq_callback(line, m_pc);
	if (!cycles)
		return irq.vector;

	const unsigned pin = irq.id == h16_intc_device::NMI ? 7 : 6 - line;
	if (m_iack.isunset())
	{
		m_icount -= cycles * (7 + BIT(m_mcr, 12, 2));
		return unsigned(default_vector) <= 0xff ? default_vector : 0x18;
	}

	u16 vector = 0;
	for (unsigned cycle = 0; cycle < cycles; ++cycle)
	{
		m_icount -= 7 + BIT(m_mcr, 12, 2);
		vector = m_iack(pin * 2 + cycle);
		if (vector > 0xff)
			return 0x18;
	}
	return vector;
}

TIMER_CALLBACK_MEMBER(hd641016_device::release_reset)
{
	m_reset_out(0);
}

void hd641016_device::execute_flow(const h16::decoded_instruction &insn)
{
	using op = h16::operation;
	const op action = insn.desc.op;
	switch (action)
	{
	case op::branch:
		if (condition(insn.condition))
		{
			branch(m_pc + insn.displacement);
			m_icount -= 2;
		}
		break;
	case op::bsr:
		push(4, m_pc);
		branch(m_pc + insn.displacement);
		break;
	case op::jmp:
	case op::jsr:
	{
		const u32 target = resolve(insn.dst).value;
		if (action == op::jsr)
			push(4, m_pc);
		branch(target);
		break;
	}
	case op::scb:
		if (!condition(insn.condition))
		{
			u32 &counter = reg(insn.reg);
			const u16 next = u16(counter) - 1;
			counter = (counter & 0xffff0000) | next;
			if (next != 0xffff)
				branch(m_pc + insn.displacement);
			m_icount -= 2;
		}
		break;
	case op::set:
		write_operand(resolve(insn.dst), condition(insn.condition) ? 0xff : 0);
		break;
	case op::rtd:
	case op::rts:
		branch(pull(4));
		sp() += insn.displacement;
		break;
	case op::link:
		push(4, reg(insn.reg));
		reg(insn.reg) = sp();
		sp() += insn.displacement;
		break;
	case op::unlk:
		sp() = reg(insn.reg);
		reg(insn.reg) = pull(4);
		break;
	case op::trapa:
		take_exception(0x20 + insn.condition, m_pc);
		break;
	case op::trap:
		if (condition(insn.condition))
			take_exception(0x07, m_pc);
		break;
	case op::rtr:
	{
		const u16 ccr = pull(2);
		branch(pull(4));
		m_sr = (m_sr & ~0x1f) | (ccr & 0x1f);
		break;
	}
	case op::rte:
	case op::reset:
	case op::sleep:
		if (!supervisor())
			take_exception(0x08, insn.start);
		else if (action == op::rte)
		{
			const u16 status = read_data(m_ssp, 2);
			const u32 target = read_data(m_ssp + 2, 4);
			m_ssp += 6;
			m_sr = status & SR_MASK;
			branch(target);
		}
		else if (action == op::reset)
		{
			m_reset_out(1);
			m_reset_timer->adjust(cycles_to_attotime(256));
		}
		else
			m_sleeping = true;
		break;
	default:
		fatalerror("H16: invalid control flow dispatch at %06X\n", m_ppc);
	}
}

u32 hd641016_device::control_read(u8 selector)
{
	switch (selector)
	{
	case 0x01: return m_vbnr;
	case 0x20: return m_sr & 0x1f;
	case 0x40: return m_cbnr;
	case 0x41: return m_bsp;
	case 0x80: return m_bmr;
	case 0x81: return m_gbnr;
	case 0xa0: return m_sr;
	case 0xc0: return m_ebr;
	case 0xc1: return m_rbr;
	case 0xc2: return bank_reg(global_bank(), 15);
	case 0xc3: return m_ibr;
	default: return 0;
	}
}

void hd641016_device::control_write(u8 selector, u32 value)
{
	value &= h16::control_register(selector).mask;
	switch (selector)
	{
	case 0x01: m_vbnr = value; break;
	case 0x20: m_sr = (m_sr & ~0x1f) | value; break;
	case 0x40: m_cbnr = value; break;
	case 0x41: m_bsp = value; break;
	case 0x80:
		if (value & BMR_BANK_MODE)
			stop_unimplemented("ring bank mode");
		m_bmr = value;
		break;
	case 0x81: m_gbnr = value; break;
	case 0xa0: m_sr = value; break;
	case 0xc0: m_ebr = value; break;
	case 0xc1: m_rbr = value; break;
	case 0xc2: bank_reg(global_bank(), 15) = value; break;
	case 0xc3: m_ibr = value; break;
	}
}

void hd641016_device::execute_control(const h16::decoded_instruction &insn)
{
	using op = h16::operation;
	const auto cr = h16::control_register(insn.selector);
	if (cr.supervisor && !supervisor())
	{
		take_exception(0x08, insn.start);
		return;
	}

	m_irq_inhibit = true;
	const op action = insn.desc.op;
	if (action == op::stc)
	{
		const u32 value = control_read(cr.code);
		write_operand(resolve(insn.dst), value);
		return;
	}

	u32 value = read_ea(insn.src);
	switch (action)
	{
	case op::andc: value &= control_read(cr.code); break;
	case op::orc: value |= control_read(cr.code); break;
	case op::xorc: value ^= control_read(cr.code); break;
	default: break;
	}
	control_write(cr.code, value);
	if (cr.code != 0xa0 && cr.code != 0x20 && (action != op::ldc || !cr.mask))
		flags_nzvc(value, cr.size);
}
