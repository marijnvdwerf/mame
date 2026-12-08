// license:BSD-3-Clause

#include "emu.h"
#include "hd641016.h"
#include "h16decode.h"

hd641016_device::operand hd641016_device::resolve(const h16::ea_spec &ea)
{
	using mode = h16::ea_mode;
	u32 value = ea.displacement;
	switch (ea.mode)
	{
	case mode::reg:
		value = ea.base;
		break;
	case mode::immediate:
	case mode::absolute:
		break;
	case mode::indirect:
		value += reg(ea.base);
		break;
	case mode::postincrement:
	case mode::predecrement:
	{
		u32 &base = reg(ea.base);
		const unsigned step = ea.base == 15 && ea.size == 1 ? 2 : ea.size;
		if (ea.mode == mode::predecrement)
			base -= step;
		value = base;
		if (ea.mode == mode::postincrement)
			base += step;
		break;
	}
	case mode::scaled:
		value += reg(ea.base) * ea.scale;
		break;
	case mode::indexed:
	case mode::pc_indexed:
		value += u32(signed_value(reg(ea.index) & size_mask(ea.index_size), ea.index_size)) * ea.scale;
		value += ea.mode == mode::indexed ? reg(ea.base) : ea.pc_end;
		break;
	case mode::pc_relative:
		value += ea.pc_end;
		break;
	case mode::double_indirect:
		value = read_data(reg(ea.base) + value, 4) + ea.outer;
		break;
	case mode::none:
		fatalerror("H16: missing operand at %06X\n", m_ppc);
	}
	return { ea.mode, ea.size, value };
}

u32 hd641016_device::read_operand(const operand &op)
{
	switch (op.mode)
	{
	case h16::ea_mode::reg: return reg(op.value) & size_mask(op.size);
	case h16::ea_mode::immediate: return op.value & size_mask(op.size);
	default: return read_data(op.value, op.size);
	}
}

void hd641016_device::write_operand(const operand &op, u32 value)
{
	if (op.mode == h16::ea_mode::reg)
	{
		u32 &dest = reg(op.value);
		const u32 mask = size_mask(op.size);
		dest = (dest & ~mask) | (value & mask);
	}
	else
		write_data(op.value, op.size, value);
}

void hd641016_device::flags_nzvc(u32 result, unsigned size, bool overflow, bool carry)
{
	result &= size_mask(size);
	m_sr = (m_sr & ~(FLAG_N | FLAG_Z | FLAG_V | FLAG_C))
			| (BIT(result, size * 8 - 1) ? FLAG_N : 0)
			| (result == 0 ? FLAG_Z : 0)
			| (overflow ? FLAG_V : 0)
			| (carry ? FLAG_C : 0);
}

u32 hd641016_device::arithmetic(u32 lhs, u32 rhs, unsigned size, bool subtract, bool extend, bool compare, bool set_flags)
{
	const u32 mask = size_mask(size);
	const u32 sign = (mask >> 1) + 1;
	lhs &= mask;
	rhs &= mask;
	const bool input = extend && (m_sr & FLAG_X);
	const u64 wide_rhs = u64(rhs) + input;
	const u64 wide_result = subtract ? u64(lhs) - wide_rhs : u64(lhs) + wide_rhs;
	const u32 result = wide_result & mask;
	if (set_flags)
	{
		const bool old_zero = m_sr & FLAG_Z;
		const bool carry = subtract ? lhs < wide_rhs : wide_result > mask;
		const bool overflow = (lhs ^ result) & (subtract ? lhs ^ rhs : ~(lhs ^ rhs)) & sign;
		flags_nzvc(result, size, overflow, carry);
		if (!compare)
			m_sr = (m_sr & ~FLAG_X) | (carry ? FLAG_X : 0);
		if (extend && !old_zero)
			m_sr &= ~FLAG_Z;
	}
	return result;
}

void hd641016_device::execute_alu(const h16::decoded_instruction &insn)
{
	using op = h16::operation;
	const op action = insn.desc.op;
	if (action == op::tst)
	{
		flags_nzvc(read_ea(insn.src), insn.src.size);
		return;
	}

	u32 source = 0;
	if (action == op::mova)
		source = resolve(insn.src).value;
	else if (action == op::movf)
		source = reg(0);
	else if (insn.src.mode != h16::ea_mode::none)
		source = read_ea(insn.src);

	const bool widen = action == op::movs || action == op::adds || action == op::subs
			|| action == op::cmps || action == op::exts;
	if (widen)
		source = signed_value(source, insn.src.size);
	const operand dest = resolve(insn.dst);
	const unsigned size = dest.size;

	switch (action)
	{
	case op::mova:
	case op::movs:
		write_operand(dest, source);
		return;
	case op::mov:
	case op::movf:
	case op::clr:
	case op::exts:
	case op::extu:
		write_operand(dest, source);
		flags_nzvc(source, size);
		return;
	default:
		break;
	}

	const u32 old = read_operand(dest);
	u32 result;
	switch (action)
	{
	case op::add:
	case op::addx:
	case op::adds:
		result = arithmetic(old, source, size, false, action == op::addx, false, action != op::adds);
		break;
	case op::sub:
	case op::subx:
	case op::subs:
		result = arithmetic(old, source, size, true, action == op::subx, false, action != op::subs);
		break;
	case op::cmp:
		arithmetic(old, source, size, true, false, true, true);
		return;
	case op::cmps:
		arithmetic(signed_value(old, size), source, 4, true, false, true, true);
		return;
	case op::neg:
	case op::negx:
		result = arithmetic(0, old, size, true, action == op::negx, false, true);
		break;
	case op::dadd:
	case op::dsub:
	case op::dneg:
	{
		const bool subtract = action != op::dadd;
		const int direction = subtract ? -1 : 1;
		const u32 lhs = action == op::dneg ? 0 : old;
		const u32 rhs = action == op::dneg ? old : source;
		int low = int(lhs & 15) + direction * (int(rhs & 15) + bool(m_sr & FLAG_X));
		const bool low_carry = subtract ? low < 0 : low > 9;
		low -= direction * 10 * low_carry;
		int high = int(lhs >> 4) + direction * (int(rhs >> 4) + low_carry);
		const bool carry = subtract ? high < 0 : high > 9;
		high -= direction * 10 * carry;
		result = ((high & 15) << 4) | (low & 15);
		m_sr = (m_sr & ~(FLAG_X | FLAG_C)) | (carry ? FLAG_X | FLAG_C : 0);
		if (result)
			m_sr &= ~FLAG_Z;
		break;
	}
	case op::and_:
		result = old & source;
		flags_nzvc(result, size);
		break;
	case op::xor_:
		result = old ^ source;
		flags_nzvc(result, size);
		break;
	case op::or_:
		result = old | source;
		flags_nzvc(result, size);
		break;
	case op::not_:
		result = ~old;
		flags_nzvc(result, size);
		break;
	case op::swap:
		result = (old << (size * 4)) | (old >> (size * 4));
		flags_nzvc(result, size);
		break;
	case op::tas:
		result = old | 0x80;
		flags_nzvc(old, size);
		break;
	case op::xch:
		write_operand(resolve(insn.src), old);
		result = source;
		break;
	default:
		fatalerror("H16: invalid ALU dispatch at %06X\n", m_ppc);
	}
	write_operand(dest, result);
}

void hd641016_device::execute_shift(const h16::decoded_instruction &insn)
{
	const unsigned count = insn.dynamic ? reg(insn.reg) & 0xff : insn.displacement;
	const bool left = BIT(insn.selector, 2);
	const bool rotate = BIT(insn.selector, 1);
	const bool through_extend = rotate && BIT(insn.selector, 0);
	const bool arithmetic_shift = (insn.selector & 3) == 0;
	const operand dest = resolve(insn.dst);
	const u32 mask = size_mask(dest.size);
	const u32 high = (mask >> 1) + 1;
	u32 result = read_operand(dest);
	bool carry = through_extend && (m_sr & FLAG_X);
	bool overflow = false;

	for (unsigned i = 0; i < count; ++i)
	{
		const bool sign = result & high;
		const bool shifted_out = left ? sign : bool(result & 1);
		const bool shifted_in = through_extend ? carry : rotate ? shifted_out : !left && arithmetic_shift && sign;
		result = left ? ((result << 1) | shifted_in) & mask : (result >> 1) | (shifted_in ? high : 0);
		if (left && arithmetic_shift && sign != bool(result & high))
			overflow = true;
		carry = shifted_out;
	}

	flags_nzvc(result, dest.size, overflow, carry);
	if (count && (!rotate || through_extend))
		m_sr = (m_sr & ~FLAG_X) | (carry ? FLAG_X : 0);
	write_operand(dest, result);
	m_icount -= count;
}

void hd641016_device::execute_bit(const h16::decoded_instruction &insn)
{
	const unsigned number = insn.dynamic ? reg(insn.reg) : insn.displacement;
	const operand dest = resolve(insn.dst);
	const u32 bit = u32(1) << (number & (dest.size * 8 - 1));
	const u32 old = read_operand(dest);
	m_sr = (m_sr & ~FLAG_Z) | ((old & bit) ? 0 : FLAG_Z);

	switch (insn.selector)
	{
	case 0: write_operand(dest, old | bit); break;
	case 1: write_operand(dest, old ^ bit); break;
	case 2: write_operand(dest, old & ~bit); break;
	case 3: break;
	}
}

void hd641016_device::execute_muldiv(const h16::decoded_instruction &insn)
{
	const bool is_signed = !BIT(insn.selector, 6);
	const unsigned size = insn.src.size;
	const u32 mask = size_mask(size);
	const u32 source = read_ea(insn.src);
	const operand dest = resolve(insn.dst);
	const u32 old = read_operand(dest);
	const auto number = [is_signed](u32 value, unsigned width) -> s64
	{
		return is_signed ? s64(signed_value(value, width)) : s64(value);
	};
	const s64 rhs = number(source, size);
	if (insn.desc.op == h16::operation::mul)
	{
		const u32 result = number(old & mask, size) * rhs;
		write_operand(dest, result);
		flags_nzvc(result, dest.size);
		return;
	}

	if (rhs == 0)
	{
		flags_nzvc(0, size);
		take_exception(0x05, m_pc);
		return;
	}

	const s64 lhs = number(old, dest.size);
	const s64 quotient = lhs / rhs;
	const s64 minimum = is_signed ? -(s64(1) << (8 * size - 1)) : 0;
	const s64 maximum = is_signed ? (mask >> 1) : mask;
	if (quotient < minimum || quotient > maximum)
	{
		m_sr = (m_sr & ~FLAG_C) | FLAG_V;
		return;
	}

	const u32 remainder = u32(lhs % rhs) & mask;
	write_operand(dest, (remainder << (8 * size)) | (u32(quotient) & mask));
	flags_nzvc(quotient, size);
}

void hd641016_device::execute_instruction(const h16::decoded_instruction &insn)
{
	using op = h16::operation;
	if (insn.desc.format == h16::encoding::control && h16::control_register(insn.selector).supervisor && !supervisor()
			&& (insn.error == h16::decode_error::none || insn.error == h16::decode_error::prefix_limit))
	{
		take_exception(0x08, insn.start);
		return;
	}
	if (insn.error == h16::decode_error::prefix_limit)
	{
		take_exception(0x0d, insn.error_pc);
		return;
	}
	if (insn.error != h16::decode_error::none)
	{
		const u32 pc = insn.error_pc + (insn.error == h16::decode_error::operand);
		take_exception(0x04, pc & h16::address_mask);
		return;
	}

	if (m_bmr & BMR_BANK_MODE)
		stop_unimplemented("ring bank mode");
	if (insn.src.regs != h16::bank::global || insn.dst.regs != h16::bank::global)
	{
		const auto &ea = insn.src.regs != h16::bank::global ? insn.src : insn.dst;
		take_exception(0x0d, ea.field_pc);
		return;
	}

	switch (insn.desc.op)
	{
	case op::add: case op::sub: case op::cmp: case op::mov: case op::clr:
	case op::adds: case op::subs: case op::cmps: case op::movs:
	case op::addx: case op::subx: case op::tst: case op::movf: case op::and_: case op::xor_: case op::or_:
	case op::neg: case op::not_: case op::negx: case op::extu: case op::exts:
	case op::dadd: case op::dsub: case op::dneg:
	case op::xch: case op::mova: case op::swap: case op::tas:
		execute_alu(insn);
		break;

	case op::shift: execute_shift(insn); break;
	case op::bit: execute_bit(insn); break;
	case op::mul: case op::div: execute_muldiv(insn); break;

	case op::branch: case op::jmp: case op::bsr: case op::jsr: case op::scb: case op::set:
	case op::rtd: case op::rts: case op::link: case op::unlk: case op::reset: case op::rte:
	case op::trapa: case op::trap: case op::rtr: case op::sleep:
		execute_flow(insn);
		break;

	case op::andc: case op::orc: case op::xorc: case op::ldc: case op::stc:
		execute_control(insn);
		break;

	case op::stm: case op::ldm: execute_multiple(insn); break;
	case op::cgbn: case op::pgbn: execute_bank(insn); break;
	case op::movtp: case op::movfp: execute_port_move(insn); break;

	case op::undefined_0a: take_exception(0x0a, insn.start); break;
	case op::undefined_0b: take_exception(0x0b, insn.start); break;
	case op::icbn: case op::dcbn: take_exception(0x0d, insn.end); break;
	case op::nop: break;

	case op::movtpe: case op::movfpe: stop_unimplemented("E-clock peripheral move");
	case op::string: start_string(insn); break;
	case op::bfext: case op::bfins: case op::bfsch: case op::bfmov: stop_unimplemented("bit field instruction");
	case op::illegal: fatalerror("H16: invalid decode dispatch at %06X\n", m_ppc);
	}
}
