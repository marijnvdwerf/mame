// license:BSD-3-Clause

#include "emu.h"
#include "hd641016.h"
#include "h16decode.h"

void hd641016_device::execute_multiple(const h16::decoded_instruction &insn)
{
	using mode = h16::ea_mode;
	const bool load = insn.desc.op == h16::operation::ldm;
	const auto &ea = load ? insn.src : insn.dst;
	const bool decrement = ea.mode == mode::predecrement;
	const bool update = decrement || ea.mode == mode::postincrement;
	const unsigned step = update && ea.base == 15 && ea.size == 1 ? 2 : ea.size;
	const u32 base = update ? reg(ea.base) : resolve(ea).value;
	u32 address = base;

	try
	{
		// The lowest selected register occupies the low address, including on the stack.
		for (unsigned i = 0; i < 16; ++i)
		{
			const unsigned n = decrement ? 15 - i : i;
			if (!BIT(insn.list, n))
				continue;

			if (decrement)
				address -= step;
			if (load)
				write_operand({ mode::reg, ea.size, n }, read_data(address, ea.size));
			else
				write_data(address, ea.size, reg(n));
			if (!decrement)
				address += step;
		}
	}
	catch (const bus_fault &)
	{
		if (update)
			reg(ea.base) = decrement ? base - step : base + step;
		throw;
	}

	if (update)
		reg(ea.base) = address;
}

void hd641016_device::start_string(const h16::decoded_instruction &insn)
{
	// Table C-11 gives a fixed setup cost plus a cost per completed element.
	m_icount -= BIT(insn.selector, 7) ? 17 : 12;
	if (!u16(reg(insn.selector & 15)))
		return;

	m_string_selector = insn.selector;
	m_string_registers = BIT(insn.selector, 7) ? insn.list : insn.list << 8;
	m_string_size = insn.desc.size;
	// An interrupt stacks the opcode PC and can discard the decoded state.
	branch(insn.start);
	string_element();
}

void hd641016_device::string_element()
{
	const bool compare = BIT(m_string_selector, 7);
	const bool backward = BIT(m_string_selector, 6);
	// For SSTR and SSCH the source is a register. Errata #24 assigns SSCH/B TYP=100.
	const bool memory_source = (m_string_selector & 0x30) != 0;
	const unsigned size = m_string_size;
	u32 &count = reg(m_string_selector & 15);
	u32 &src = reg(m_string_registers >> 12);
	u32 &dst = reg(BIT(m_string_registers, 8, 4));
	const u32 src_address = src - (backward ? size : 0);
	const u32 dst_address = dst - (backward ? size : 0);
	const u32 value = memory_source ? read_data(src_address, size) : src;
	bool matched = false;

	if (compare)
	{
		const u32 destination = read_data(dst_address, size);
		const u16 old_sr = m_sr;
		arithmetic(destination, value, size, true, false, true, true);
		matched = condition(m_string_registers & 15);
		m_sr = old_sr;
	}
	else
		write_data(dst_address, size, value);

	// The bus already charged the real operand accesses. Subtract the nominal
	// three clocks per operand included in the Appendix C figures.
	m_icount -= compare ? 6 : (memory_source ? 2 : 1);
	if (memory_source)
		src += backward ? -size : size;
	dst += backward ? -size : size;
	const u16 remaining = u16(count) - 1;
	count = (count & 0xffff0000) | remaining;
	if (remaining && !matched)
		return;

	if (compare)
	{
		write_operand({ h16::ea_mode::reg, 2, BIT(m_string_registers, 4, 4) }, remaining);
		m_sr = (m_sr & ~FLAG_Z) | (matched ? 0 : FLAG_Z);
	}
	m_string_size = 0;
	branch(m_pc + (compare ? 4 : 3));
}

void hd641016_device::execute_bank(const h16::decoded_instruction &insn)
{
	if (!supervisor())
	{
		take_exception(0x08, insn.start);
		return;
	}

	const unsigned old_bank = global_bank();
	if (insn.desc.op == h16::operation::cgbn)
	{
		const u8 next = insn.dynamic ? reg(insn.reg) : insn.displacement;
		push(1, m_gbnr);
		m_gbnr = next & global_bank_mask();
	}
	else
		m_gbnr = pull(1);

	for (unsigned i = 0; i < 16; ++i)
		if (BIT(insn.list, i))
			bank_reg(global_bank(), i) = bank_reg(old_bank, i);
}

void hd641016_device::execute_port_move(const h16::decoded_instruction &insn)
{
	const unsigned size = insn.src.size;
	if (insn.desc.op == h16::operation::movtp)
	{
		const u32 value = read_ea(insn.src);
		const u32 address = resolve(insn.dst).value;
		for (unsigned i = size; i > 0; --i)
			write_data(address + (i - 1) * 2, 1, value >> (8 * (size - i)));
	}
	else
	{
		const u32 address = resolve(insn.src).value;
		u32 value = 0;
		for (unsigned i = 0; i < size; ++i)
			value = (value << 8) | read_data(address + i * 2, 1);
		write_operand(resolve(insn.dst), value);
	}
}
