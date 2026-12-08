// license:BSD-3-Clause

#ifndef MAME_CPU_H16_H16DECODE_H
#define MAME_CPU_H16_H16DECODE_H

#pragma once

#include <array>
#include <cstdint>

namespace h16 {

inline constexpr uint32_t address_mask = 0xffffff;

enum class operation : uint8_t
{
	illegal, undefined_0a, undefined_0b,
	add, sub, cmp, mov, clr, adds, subs, cmps, movs, addx, subx, tst, movf,
	shift, bit, stm, ldm, movtpe, movfpe, and_, xor_, or_, neg, not_, string, negx,
	branch, jmp, dadd, dsub, bsr, jsr, extu, exts, dneg, xch, scb, set, rtd, rts, mova,
	link, unlk, bfext, bfins, bfsch, bfmov, movtp, movfp, cgbn, pgbn, swap, tas, mul, div,
	reset, rte, trapa, trap, rtr, sleep, andc, orc, xorc, ldc, stc, icbn, dcbn, nop
};

enum class encoding : uint8_t
{
	none, two_ea, quick, reg_reg, reg_quick, ea_source, ea_dest, ea_address, counted, multiple,
	string, relative, conditional, scb, extend, reg, set, displacement, link, field, bfmov,
	bank_change, bank_pop, multiply, selector, control
};

enum class ea_mode : uint8_t
{
	none, reg, immediate, absolute, indirect, postincrement, predecrement,
	scaled, indexed, pc_relative, pc_indexed, double_indirect
};

enum class bank : uint8_t { global, current, previous };
enum class flow : uint8_t { next, branch, conditional, call, conditional_call, return_ };
enum class decode_error : uint8_t { none, primary, secondary, operand, prefix_limit };

struct ea_spec
{
	ea_mode mode = ea_mode::none;
	bank regs = bank::global;
	uint8_t size = 0;
	uint8_t base = 0;
	uint8_t index = 0;
	uint8_t index_size = 0;
	uint8_t scale = 1;
	uint8_t literal_size = 0;
	uint8_t displacement_size = 0;
	uint8_t outer_size = 0;
	uint32_t displacement = 0;
	uint32_t outer = 0;
	uint32_t pc_end = 0;
	uint32_t field_pc = 0;
	bool accumulator = false;
};

struct opcode_desc
{
	operation op = operation::illegal;
	encoding format = encoding::none;
	uint8_t size = 0;
	uint8_t cycles = 2;
	flow control = flow::next;
};

struct decoded_instruction
{
	opcode_desc desc;
	ea_spec src, dst;
	uint32_t start = 0, end = 0, error_pc = 0;
	uint32_t displacement = 0;
	uint16_t list = 0;
	uint8_t selector = 0, condition = 0, reg = 0;
	uint8_t primary = 0;
	bool dynamic = false;
	decode_error error = decode_error::none;
};

struct control_reg
{
	uint8_t code;
	uint8_t size;
	uint32_t mask;
	bool supervisor;
};

// Errata #11: tables 16-9 and 16-10 disagree. Use the byte transfer pending hardware evidence.
inline constexpr uint8_t ccr_transfer_size = 1;
inline constexpr unsigned ea_prefix_limit = 32;

inline constexpr control_reg control_registers[] = {
	{ 0x01, 1, 0x07,       false }, // VBNR
	{ 0x20, ccr_transfer_size, 0x1f, false }, // CCR
	{ 0x40, 4, 0xffffffff, false }, // CBNR
	{ 0x41, 4, 0xffffffff, false }, // BSP
	{ 0x80, 1, 0xff,       true  }, // BMR
	{ 0x81, 1, 0xff,       true  }, // GBNR
	{ 0xa0, 2, 0xb71f,     true  }, // SR
	{ 0xc0, 4, 0xffffff,   true  }, // EBR
	{ 0xc1, 4, 0xfffc00,   true  }, // RBR
	{ 0xc2, 4, 0xffffffff, true  }, // USP
	{ 0xc3, 4, 0xff0000,   true  }  // IBR
};

constexpr control_reg control_register(uint8_t code)
{
	for (const auto &reg : control_registers)
		if (reg.code == code)
			return reg;

	const unsigned size = (code >> 5) & 3;
	return { code, uint8_t(1U << (size == 3 ? 2 : size)), 0, false };
}

constexpr uint32_t sign_extend(uint32_t value, unsigned bits)
{
	const uint32_t sign = uint32_t(1) << (bits - 1);
	return (value ^ sign) - sign;
}

inline constexpr auto primary_opcodes = [] {
	using op = operation;
	using enc = encoding;
	std::array<opcode_desc, 256> table{};
	const auto put = [&table](unsigned byte, op action, enc format = enc::none, unsigned size = 0,
			unsigned cycles = 2, flow control = flow::next)
	{
		table[byte] = { action, format, uint8_t(size), uint8_t(cycles), control };
	};
	const auto sized = [&put](unsigned byte, op action, enc format, unsigned cycles = 2, flow control = flow::next)
	{
		for (unsigned size = 0; size < 3; ++size)
			put(byte + size, action, format, 1U << size, cycles, control);
	};

	const op basic[] = { op::add, op::sub, op::cmp, op::mov };
	const op signed_ops[] = { op::adds, op::subs, op::cmps, op::movs };
	for (unsigned i = 0; i < 4; ++i)
	{
		sized(0x00 + i * 4, basic[i], enc::two_ea, 4);
		sized(0x10 + i * 4, i == 1 ? op::clr : basic[i], i == 1 ? enc::ea_dest : enc::quick);
		sized(0x20 + i * 4, basic[i], enc::reg_reg);
		sized(0x30 + i * 4, basic[i], enc::reg_quick);
		sized(0x40 + i * 4, signed_ops[i], enc::two_ea, 4);
	}
	sized(0x50, op::addx, enc::two_ea, 4);
	sized(0x54, op::subx, enc::two_ea, 4);
	sized(0x58, op::tst, enc::ea_source);
	sized(0x5c, op::movf, enc::ea_dest);
	sized(0x60, op::shift, enc::counted, 3);
	sized(0x64, op::shift, enc::counted, 3);
	sized(0x68, op::bit, enc::counted, 3);
	sized(0x6c, op::bit, enc::counted, 3);
	sized(0x70, op::stm, enc::multiple, 4);
	sized(0x74, op::ldm, enc::multiple, 4);
	sized(0x78, op::movtpe, enc::two_ea);
	sized(0x7c, op::movfpe, enc::two_ea);
	sized(0x80, op::and_, enc::two_ea, 4);
	sized(0x84, op::xor_, enc::two_ea, 4);
	sized(0x88, op::or_, enc::two_ea, 4);
	sized(0x8c, op::neg, enc::ea_dest);
	sized(0x90, op::not_, enc::ea_dest);
	put(0x94, op::string, enc::string, 1, 0);
	put(0x95, op::string, enc::string, 2, 0);
	sized(0x98, op::branch, enc::relative, 2, flow::branch);
	put(0x9b, op::jmp, enc::ea_address, 4, 3, flow::branch);
	sized(0x9c, op::negx, enc::ea_dest);
	sized(0xa0, op::branch, enc::relative, 2, flow::conditional);
	put(0xa3, op::dadd, enc::two_ea, 1, 5);
	sized(0xa4, op::branch, enc::conditional, 3, flow::conditional);
	put(0xa7, op::dsub, enc::two_ea, 1, 5);
	sized(0xa8, op::bsr, enc::relative, 4, flow::call);
	put(0xab, op::jsr, enc::ea_address, 4, 4, flow::call);
	sized(0xac, op::extu, enc::extend);
	put(0xaf, op::dneg, enc::ea_dest, 1, 4);
	sized(0xb0, op::branch, enc::relative, 2, flow::conditional);
	put(0xb3, op::xch, enc::reg_reg, 4);
	sized(0xb4, op::scb, enc::scb, 3, flow::conditional);
	put(0xb7, op::set, enc::set, 1);
	sized(0xb8, op::rtd, enc::displacement, 4, flow::return_);
	put(0xbb, op::rts, enc::none, 0, 3, flow::return_);
	sized(0xbc, op::exts, enc::extend);
	put(0xbf, op::mova, enc::two_ea, 4, 3);
	for (unsigned byte = 0xc0; byte < 0xd0; ++byte)
		put(byte, byte < 0xc8 ? op::undefined_0a : op::undefined_0b);
	sized(0xd0, op::link, enc::link, 4);
	put(0xd3, op::unlk, enc::reg, 4, 3);
	put(0xd4, op::bfext, enc::field, 4);
	put(0xd5, op::bfins, enc::field, 4);
	put(0xd6, op::bfsch, enc::field, 4);
	put(0xd7, op::bfmov, enc::bfmov);
	for (unsigned i = 0; i < 2; ++i)
	{
		put(0xe0 + i, op::movtp, enc::two_ea, 2U << i);
		put(0xe2 + i, op::movfp, enc::two_ea, 2U << i);
		put(0xea + i, op::swap, enc::ea_dest, 2U << i);
	}
	for (unsigned i = 0; i < 4; ++i)
		put(0xe4 + i, op::cgbn, enc::bank_change, 1, 4);
	put(0xe8, op::pgbn, enc::bank_pop, 1, 4);
	put(0xe9, op::pgbn, enc::bank_pop, 1, 4);
	put(0xec, op::tas, enc::ea_dest, 1);
	put(0xee, op::mul, enc::multiply, 0, 12);
	put(0xef, op::div, enc::multiply, 0, 24);
	put(0xf0, op::reset, enc::none, 0, 0);
	put(0xf1, op::rte, enc::none, 0, 5, flow::return_);
	put(0xf2, op::trapa, enc::selector, 0, 4, flow::call);
	put(0xf3, op::trap, enc::selector, 0, 4, flow::conditional_call);
	put(0xf4, op::rtr, enc::none, 0, 5, flow::return_);
	put(0xf5, op::sleep);
	const op cr_ops[] = { op::andc, op::orc, op::xorc, op::ldc, op::stc };
	for (unsigned i = 0; i < 5; ++i)
		put(0xf8 + i, cr_ops[i], enc::control, 0, 4);
	put(0xfd, op::icbn);
	put(0xfe, op::dcbn);
	put(0xff, op::nop);
	return table;
}();

namespace detail {

enum class ea_use { read, write, address, plain_memory, field };

template <typename Reader>
class decoder
{
public:
	decoder(Reader &reader, uint32_t start) : m_reader(reader)
	{
		m_insn.start = m_insn.end = start & address_mask;
	}

	decoded_instruction decode()
	{
		using op = operation;
		using enc = encoding;

		m_insn.primary = next();
		m_insn.desc = primary_opcodes[m_insn.primary];
		const auto &desc = m_insn.desc;
		const op action = desc.op;
		const unsigned size = desc.size;
		uint8_t field;
		switch (desc.format)
		{
		case enc::none:
			if (action == op::illegal)
				fail(decode_error::primary, m_insn.start);
			break;
		case enc::two_ea:
		{
			const bool compare = action == op::cmp || action == op::cmps;
			const bool widen = action == op::adds || action == op::subs || action == op::movs;
			const bool to_port = action == op::movtp || action == op::movtpe;
			const bool from_port = action == op::movfp || action == op::movfpe;
			const ea_use src_use = action == op::mova ? ea_use::address : from_port ? ea_use::plain_memory : ea_use::read;
			const ea_use dst_use = compare ? ea_use::read : to_port ? ea_use::plain_memory : ea_use::write;
			two_ea(size, widen ? 4 : size, src_use, dst_use);
			break;
		}
		case enc::quick:
			m_insn.src = immediate(next(), 8, size);
			m_insn.dst = ea(size, action == op::cmp ? ea_use::read : ea_use::write);
			break;
		case enc::reg_reg:
			field = next();
			m_insn.src = reg(field >> 4, size);
			m_insn.dst = reg(field & 15, size);
			break;
		case enc::reg_quick:
			field = next();
			m_insn.src = immediate(field & 15, (action == op::add || action == op::sub) ? 0 : 4, size);
			m_insn.dst = reg(field >> 4, size);
			break;
		case enc::ea_source:
			m_insn.src = ea(size, ea_use::read);
			break;
		case enc::ea_dest:
			m_insn.dst = ea(size, ea_use::write);
			break;
		case enc::ea_address:
			m_insn.dst = ea(size, ea_use::address);
			break;
		case enc::counted:
			field = next();
			m_insn.dynamic = !(m_insn.primary & 4);
			m_insn.reg = field & 15;
			m_insn.selector = action == op::shift ? field >> 5 : (field >> 5) & 3;
			m_insn.displacement = field & 31;
			m_insn.dst = ea(size, action == op::bit && m_insn.selector == 3 ? ea_use::read : ea_use::write);
			break;
		case enc::multiple:
			(action == op::ldm ? m_insn.src : m_insn.dst) = ea(size, ea_use::address);
			if (m_insn.error == decode_error::none)
				m_insn.list = literal(2);
			break;
		case enc::string:
			field = next();
			if ((field & 0x30) && (field & 0x70) != 0x20 && (field & 0x70) != 0x50)
				fail(decode_error::secondary, previous());
			else
			{
				m_insn.selector = field;
				m_insn.list = literal((field & 0x80) ? 2 : 1);
			}
			break;
		case enc::relative:
			m_insn.condition = (m_insn.primary & 0xfc) == 0xa0 ? 7 : (m_insn.primary & 0xfc) == 0xb0 ? 6 : 0;
			m_insn.displacement = signed_literal(size);
			break;
		case enc::conditional:
		case enc::scb:
			field = next();
			m_insn.condition = field & 15;
			m_insn.reg = field >> 4;
			m_insn.displacement = signed_literal(size);
			break;
		case enc::extend:
			field = next() & 15;
			m_insn.src = reg(field, size == 2 ? 2 : 1);
			m_insn.dst = reg(field, size == 1 ? 2 : 4);
			break;
		case enc::reg:
			m_insn.reg = next() & 15;
			break;
		case enc::set:
			m_insn.condition = next() & 15;
			m_insn.dst = ea(size, ea_use::write);
			break;
		case enc::link:
			m_insn.reg = next() & 15;
			[[fallthrough]];
		case enc::displacement:
			m_insn.displacement = signed_literal(size);
			break;
		case enc::field:
			m_insn.selector = next();
			two_ea(action == op::bfins ? 2 : 4, action == op::bfins ? 4 : 2, ea_use::field, ea_use::field);
			break;
		case enc::bfmov:
			m_insn.selector = next();
			m_insn.list = literal(2);
			break;
		case enc::bank_change:
			field = next();
			m_insn.dynamic = !(m_insn.primary & 2);
			m_insn.reg = field & 15;
			m_insn.displacement = field;
			[[fallthrough]];
		case enc::bank_pop:
			if (m_insn.primary & 1)
				m_insn.list = literal(2);
			break;
		case enc::multiply:
			field = next();
			if (field & 0xa0)
				fail(decode_error::secondary, previous());
			else
			{
				m_insn.selector = field;
				const unsigned narrow = (field & 0x10) ? 2 : 1;
				two_ea(narrow, narrow * 2, ea_use::read, ea_use::write);
			}
			break;
		case enc::selector:
			m_insn.condition = next() & 15;
			break;
		case enc::control:
			m_insn.selector = next();
			field = control_register(m_insn.selector).size;
			if (action == op::stc)
				m_insn.dst = ea(field, ea_use::write);
			else
				m_insn.src = ea(field, ea_use::read);
			break;
		}
		return m_insn;
	}

private:
	uint32_t previous() const { return (m_insn.end - 1) & address_mask; }
	uint8_t next()
	{
		const uint8_t data = m_reader.next_u8();
		m_insn.end = (m_insn.end + 1) & address_mask;
		return data;
	}

	void fail(decode_error error, uint32_t pc)
	{
		m_insn.error = error;
		m_insn.error_pc = pc;
	}

	uint32_t literal(unsigned bytes)
	{
		uint32_t value = 0;
		for (unsigned i = 0; i < bytes; ++i)
			value = (value << 8) | next();
		return value;
	}

	uint32_t signed_literal(unsigned bytes)
	{
		return bytes ? sign_extend(literal(bytes), bytes * 8) : 0;
	}

	static constexpr unsigned displacement_size(unsigned code)
	{
		return code ? 1U << (code - 1) : 0;
	}

	ea_spec reg(unsigned number, unsigned size)
	{
		ea_spec result;
		result.mode = ea_mode::reg;
		result.size = size;
		result.base = number;
		result.field_pc = previous();
		result.pc_end = m_insn.end;
		return result;
	}

	ea_spec immediate(uint32_t value, unsigned bits, unsigned size)
	{
		ea_spec result;
		result.mode = ea_mode::immediate;
		result.size = size;
		result.literal_size = bits == 4 || !bits ? 1 : bits / 8;
		result.displacement = bits ? sign_extend(value, bits) : value;
		result.field_pc = previous();
		result.pc_end = m_insn.end;
		return result;
	}

	static bool legal(ea_mode mode, ea_use use)
	{
		if (mode == ea_mode::immediate)
			return use == ea_use::read;
		if (mode == ea_mode::reg)
			return use != ea_use::address && use != ea_use::plain_memory;
		if (mode == ea_mode::postincrement || mode == ea_mode::predecrement)
			return use != ea_use::plain_memory && use != ea_use::field;
		return mode != ea_mode::none;
	}

	void two_ea(unsigned src_size, unsigned dst_size, ea_use src_use, ea_use dst_use)
	{
		m_insn.src = ea(src_size, src_use);
		if (m_insn.error != decode_error::none)
			return;

		if (m_insn.src.accumulator)
		{
			m_insn.dst = reg(0, dst_size);
			if (!legal(ea_mode::reg, dst_use))
				fail(decode_error::operand, m_insn.src.field_pc);
		}
		else
			m_insn.dst = ea(dst_size, dst_use);
	}

	ea_spec ea(unsigned size, ea_use use)
	{
		ea_spec result;
		result.size = size;
		unsigned code = next();
		result.accumulator = bool(code & 0x80);
		code &= 0x7f;
		for (unsigned prefixes = 0; code == 0x70 || code == 0x74; ++prefixes)
		{
			if (prefixes == ea_prefix_limit)
			{
				fail(decode_error::prefix_limit, previous());
				return result;
			}
			result.regs = code == 0x70 ? bank::current : bank::previous;
			code = next() & 0x7f;
		}
		result.field_pc = previous();
		result.base = code & 15;

		if (code < 0x40)
		{
			result.mode = ea_mode::indirect;
			result.displacement_size = displacement_size(code >> 4);
		}
		else if (code < 0x70)
		{
			const ea_mode modes[] = { ea_mode::reg, ea_mode::postincrement, ea_mode::predecrement };
			result.mode = modes[(code >> 4) - 4];
		}
		else if (code < 0x74)
		{
			result.mode = ea_mode::immediate;
			result.literal_size = displacement_size(code & 3);
			result.displacement_size = result.literal_size;
		}
		else if (code < 0x78)
		{
			result.mode = ea_mode::absolute;
			result.displacement_size = displacement_size(code & 3);
		}
		else if (code < 0x7c)
		{
			const unsigned ext = next();
			result.mode = ea_mode::scaled;
			result.base = ext & 15;
			result.scale = 1U << ((ext >> 4) & 3);
			result.displacement_size = displacement_size(code & 3);
		}
		else if (code == 0x7c || code == 0x7d)
		{
			const unsigned ext = next();
			result.displacement_size = displacement_size((ext >> 4) & 3);
			if (ext < 0x80)
			{
				result.mode = code == 0x7c ? ea_mode::indexed : ea_mode::pc_indexed;
				result.base = ext & 15;
				result.index_size = (ext & 0x40) ? 4 : 2;
				const unsigned index = next();
				result.index = index & 15;
				result.scale = 1U << ((index >> 4) & 3);
			}
			else if (code == 0x7d && ext < 0xc0)
				result.mode = ea_mode::pc_relative;
			else
				result.field_pc = previous();
		}
		else if (code == 0x7e)
		{
			const unsigned ext = next();
			if ((ext & 0x50) == 0x50)
			{
				result.mode = ea_mode::double_indirect;
				result.base = ext & 15;
				result.displacement_size = (ext & 0x20) ? 4 : 1;
				result.outer_size = (ext & 0x80) ? 4 : 1;
			}
			else
				result.field_pc = previous();
		}

		if (legal(result.mode, use))
		{
			result.displacement = signed_literal(result.displacement_size);
			result.outer = signed_literal(result.outer_size);
		}
		else
			fail(decode_error::operand, result.field_pc);
		result.pc_end = m_insn.end;
		return result;
	}

	Reader &m_reader;
	decoded_instruction m_insn;
};

} // namespace detail

// Reader supplies next_u8() at successive byte addresses, wrapping at 24 bits.
template <typename Reader>
decoded_instruction decode(Reader &reader, uint32_t pc)
{
	return detail::decoder<Reader>(reader, pc).decode();
}

} // namespace h16

#endif // MAME_CPU_H16_H16DECODE_H
