// license:BSD-3-Clause
// copyright-holders:AJR
/***************************************************************************

    Hitachi HD641016 16-bit MPU

***************************************************************************/

#include "emu.h"
#include "hd641016.h"
#include "h16dasm.h"
#include "h16decode.h"

DEFINE_DEVICE_TYPE(HD641016, hd641016_device, "hd641016", "Hitachi HD641016")

hd641016_device::hd641016_device(const machine_config &mconfig, const char *tag, device_t *owner, u32 clock)
	: cpu_device(mconfig, HD641016, tag, owner, clock)
	, m_program_config("program", ENDIANNESS_BIG, 16, 24, 0)
	, m_data_config("data", ENDIANNESS_BIG, 16, 24, 0)
	, m_io_config("io", ENDIANNESS_BIG, 16, 9, 0, address_map_constructor(FUNC(hd641016_device::io_map), this))
	, m_ram_config("internal_ram", ENDIANNESS_BIG, 32, 10, 0, address_map_constructor(FUNC(hd641016_device::ram_map), this))
	, m_ram_words(*this, "ram")
	, m_intc(*this, "intc")
	, m_asci(*this, "asci%u", 0U)
	, m_timers(*this, "timer%u", 1U)
	, m_dmac(*this, "dmac")
	, m_reset_out(*this)
	, m_iack(*this, 0xffff)
{
}

void hd641016_device::device_add_mconfig(machine_config &config)
{
	H16_INTC(config, m_intc, 0);
	H16_ASCI(config, m_asci[0], DERIVED_CLOCK(1, 2));
	H16_ASCI(config, m_asci[1], DERIVED_CLOCK(1, 2));
	m_asci[0]->irq_cb().set([this](u8 code) { m_intc->set_request(h16_intc_device::ASCI0, code ? 0x52 + code : 0); });
	m_asci[1]->irq_cb().set([this](u8 code) { m_intc->set_request(h16_intc_device::ASCI1, code ? 0x56 + code : 0); });
	H16_TIMER(config, m_timers[0], DERIVED_CLOCK(1, 2));
	H16_TIMER(config, m_timers[1], DERIVED_CLOCK(1, 2));
	m_timers[0]->irq_cb().set([this](u8 code) { m_intc->set_request(h16_intc_device::TMR1, code ? 0x41 + code : 0); });
	m_timers[1]->irq_cb().set([this](u8 code) { m_intc->set_request(h16_intc_device::TMR2, code ? 0x44 + code : 0); });
	H16_DMAC(config, m_dmac, 0);
	m_dmac->irq_cb<0>().set([this](u8 code) { m_intc->set_request(h16_intc_device::DMAC0, code ? 0x4a + code : 0); });
	m_dmac->irq_cb<1>().set([this](u8 code) { m_intc->set_request(h16_intc_device::DMAC1, code ? 0x4c + code : 0); });
	m_dmac->irq_cb<2>().set([this](u8 code) { m_intc->set_request(h16_intc_device::DMAC2, code ? 0x4e + code : 0); });
	m_dmac->irq_cb<3>().set([this](u8 code) { m_intc->set_request(h16_intc_device::DMAC3, code ? 0x50 + code : 0); });
}

void hd641016_device::execute_set_input(int line, int state)
{
	switch (line)
	{
	case IRQ0_LINE: m_intc->set_pin(h16_intc_device::IRQ0, state != CLEAR_LINE); break;
	case IRQ1_LINE: m_intc->set_pin(h16_intc_device::IRQ1, state != CLEAR_LINE); break;
	case INPUT_LINE_NMI: m_intc->set_pin(h16_intc_device::NMI, state != CLEAR_LINE); break;
	}
}

bool hd641016_device::execute_input_edge_triggered(int line) const noexcept
{
	return line == INPUT_LINE_NMI ||
			((line == IRQ0_LINE || line == IRQ1_LINE) && started() &&
				m_intc->edge_triggered(line == IRQ0_LINE ? h16_intc_device::IRQ0 : h16_intc_device::IRQ1));
}

device_memory_interface::space_config_vector hd641016_device::memory_space_config() const
{
	return {
		{ AS_PROGRAM, &m_program_config },
		{ AS_DATA, &m_data_config },
		{ AS_IO, &m_io_config },
		{ AS_RAM, &m_ram_config }
	};
}

std::unique_ptr<util::disasm_interface> hd641016_device::create_disassembler()
{
	return std::make_unique<h16_disassembler>();
}

void hd641016_device::device_start()
{
	space(AS_PROGRAM).specific(m_program);
	space(has_configured_map(AS_DATA) ? AS_DATA : AS_PROGRAM).specific(m_data);
	space(AS_IO).specific(m_io);
	space(AS_RAM).specific(m_ram);
	m_reset_timer = timer_alloc(FUNC(hd641016_device::release_reset), this);
	set_icountptr(m_icount);

	const auto get_pc = [this]() { return m_pc; };
	const auto set_pc = [this](u32 pc) { branch(pc); m_string_size = 0; };
	state_add<u32>(H16_PC, "PC", get_pc, set_pc).mask(h16::address_mask);
	state_add<u32>(STATE_GENPC, "GENPC", get_pc, set_pc).mask(h16::address_mask).noshow();
	state_add(STATE_GENPCBASE, "CURPC", m_ppc).mask(h16::address_mask).noshow();
	state_add<u32>(H16_SP, "SP", [this]() { return sp(); }, [this](u32 data) { sp() = data; });
	state_add(H16_SSP, "SSP", m_ssp);
	state_add(H16_BSP, "BSP", m_bsp);
	state_add(H16_EBR, "EBR", m_ebr).mask(0xffffff);
	state_add(H16_RBR, "RBR", m_rbr).mask(0xfffc00);
	state_add(H16_IBR, "IBR", m_ibr).mask(0xff0000);
	state_add(H16_CBNR, "CBNR", m_cbnr);
	state_add(H16_SR, "SR", m_sr).mask(SR_MASK);
	state_add<u16>(H16_CCR, "CCR",
			[this]() { return m_sr & 0x1f; },
			[this](u16 data) { m_sr = (m_sr & 0xb700) | data; }).mask(0x1f);
	state_add(STATE_GENFLAGS, "FLAGS", m_sr).mask(SR_MASK).formatstr("%14s").noshow();
	state_add(H16_BMR, "BMR", m_bmr);
	state_add(H16_GBNR, "GBNR", m_gbnr);
	state_add(H16_VBNR, "VBNR", m_vbnr).mask(0x07);
	for (int n = 0; n < 16; n++)
		state_add<u32>(H16_R0 + n, string_format("R%d", n),
				[this, n]() { return reg(n); },
				[this, n](u32 data) { reg(n) = data; });

	state_add<u32>(H16_USP, "USP", [this]() { return bank_reg(global_bank(), 15); },
			[this](u32 data) { bank_reg(global_bank(), 15) = data; });
	for (int n = 0; n < 4; n++)
	{
		state_add(H16_ABR0 + n, string_format("ABR%d", n), m_abr[n]);
		state_add(H16_ARR0 + n, string_format("ARR%d", n), m_arr[n]);
		state_add(H16_AWCR0 + n, string_format("AWCR%d", n), m_awcr[n]).mask(0xc7);
	}
	state_add(H16_MCR, "MCR", m_mcr).mask(0xf1ff);
	state_add(H16_PCR0, "PCR0", m_pcr0).mask(0x1400);

	save_item(NAME(m_pc));
	save_item(NAME(m_ppc));
	save_item(NAME(m_ssp));
	save_item(NAME(m_bsp));
	save_item(NAME(m_ebr));
	save_item(NAME(m_rbr));
	save_item(NAME(m_ibr));
	save_item(NAME(m_cbnr));
	save_item(NAME(m_sr));
	save_item(NAME(m_bmr));
	save_item(NAME(m_gbnr));
	save_item(NAME(m_vbnr));
	save_item(NAME(m_abr));
	save_item(NAME(m_arr));
	save_item(NAME(m_awcr));
	save_item(NAME(m_mcr));
	save_item(NAME(m_pcr0));
	save_item(NAME(m_reset_pending));
	save_item(NAME(m_irq_inhibit));
	save_item(NAME(m_sleeping));
	save_item(NAME(m_halted));
	save_item(NAME(m_string_registers));
	save_item(NAME(m_string_selector));
	save_item(NAME(m_string_size));
}

void hd641016_device::device_reset()
{
	m_ebr = 0;
	m_rbr = 0xfff800;
	m_ibr = 0xff0000;
	m_cbnr = 0;
	m_sr = 0x2700 | (m_sr & 0x1f);
	m_bmr = 0xa4;
	m_gbnr = 0;
	m_vbnr = 0;
	std::fill(std::begin(m_abr), std::end(m_abr), 0);
	std::fill(std::begin(m_arr), std::end(m_arr), 0);
	std::fill(std::begin(m_awcr), std::end(m_awcr), 0x47);
	m_mcr = 0xf0e0;
	m_pcr0 = 0;
	m_reset_pending = true;
	m_irq_inhibit = false;
	m_sleeping = false;
	m_halted = false;
	m_string_size = 0;
	m_reset_timer->adjust(attotime::never);
	m_reset_out(0);
}

void hd641016_device::execute_run()
{
	struct instruction_reader
	{
		hd641016_device &cpu;
		u8 next_u8()
		{
			const u8 value = cpu.transfer(cpu.m_pc, 1, false, 0, bus_space::program);
			cpu.branch(cpu.m_pc + 1);
			return value;
		}
	};

	if (m_reset_pending)
	{
		m_reset_pending = false;
		try
		{
			m_ssp = transfer(0, 4, false, 0, bus_space::program);
			branch(transfer(4, 4, false, 0, bus_space::program));
			m_ppc = m_pc;
		}
		catch (const bus_fault &fault)
		{
			logerror("H16: reset vector fetch failed at %06X (vector %02X)\n", fault.fetch_address, fault.vector);
			m_halted = true;
		}
	}

	while (m_icount > 0)
	{
		if (m_halted)
		{
			debugger_wait_hook();
			m_icount = 0;
			break;
		}

		const auto irq = m_irq_inhibit ? h16_intc_device::request{} : m_intc->highest_pending(BIT(m_sr, 8, 3));
		if (const auto channel = irq.level != 7 ? m_dmac->pending_channel() : std::nullopt)
		{
			dma_transfer(*channel);
			continue;
		}
		m_irq_inhibit = false;
		if (irq.level)
		{
			m_string_size = 0;
			take_exception(irq.vector, m_pc, nullptr, irq);
			continue;
		}
		if (m_sleeping)
		{
			debugger_wait_hook();
			m_icount = 0;
			break;
		}

		m_exception_taken = false;
		bool trace = m_sr & SR_T;
		try
		{
			if (m_string_size)
				string_element();
			else
			{
				m_ppc = m_pc;
				debugger_instruction_hook(m_pc);
				m_ppc = m_pc;
				trace = m_sr & SR_T;
				instruction_reader reader{ *this };
				const auto insn = h16::decode(reader, m_pc);
				m_icount -= insn.desc.cycles;
				execute_instruction(insn);
			}
			if (trace && !m_string_size && !m_exception_taken)
				take_exception(0x09, m_pc);
		}
		catch (const bus_fault &fault)
		{
			m_string_size = 0;
			handle_bus_fault(fault);
		}
	}
}

void hd641016_device::dma_transfer(unsigned channel)
{
	const auto [address, program, privileged] = m_dmac->transfer_source(channel);
	try
	{
		m_dmac->transfer_word(channel, transfer(address, 2, false, 0,
				program ? bus_space::program : bus_space::data, privileged, true));
	}
	catch (const bus_fault &fault)
	{
		m_dmac->transfer_error(channel);
		m_string_size = 0;
		take_exception(fault.vector == 0x0c ? 0x13 : 0x12, m_pc);
	}
}

void hd641016_device::stop_unimplemented(const char *feature)
{
	// The instruction has been decoded and the PC is at its end.
	auto guard = machine().disable_side_effects();
	std::string bytes;
	for (u32 pc = m_ppc; pc != m_pc; pc = (pc + 1) & h16::address_mask)
	{
		offs_t address = pc;
		address_space *target;
		if (memory_translate(AS_PROGRAM, TR_FETCH, address, target))
			bytes += string_format(" %02X", target->read_byte(address));
		else
			bytes += " ??";
	}
	fatalerror("H16: %s at %06X (%s)\n", feature, m_ppc, bytes.empty() ? "" : bytes.c_str() + 1);
}

void hd641016_device::state_string_export(const device_state_entry &entry, std::string &str) const
{
	if (entry.index() == STATE_GENFLAGS)
		str = string_format("%c-%c%c-<%d> %c%c%c%c%c",
				BIT(m_sr, 15) ? 'T' : '.',
				supervisor() ? 'S' : 'U',
				BIT(m_sr, 12) ? 'I' : '.',
				BIT(m_sr, 8, 3),
				m_sr & FLAG_X ? 'X' : '.',
				m_sr & FLAG_N ? 'N' : '.',
				m_sr & FLAG_Z ? 'Z' : '.',
				m_sr & FLAG_V ? 'V' : '.',
				m_sr & FLAG_C ? 'C' : '.');
}
