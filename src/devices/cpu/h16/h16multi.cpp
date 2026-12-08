// license:BSD-3-Clause

#include "emu.h"
#include "hd641016.h"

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
		m_gbnr = pull(1) & 0x0f;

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
