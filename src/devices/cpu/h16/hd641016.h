// license:BSD-3-Clause
// copyright-holders:AJR
/****************************************************************************
                                     Vss
     A11/D10 -----------------------+ | +---------------------- A10/D9
     A12/D11 ---------------------+ | | | +-------------------- A9/D8
     A13/D12 -------------------+ | | | | | +------------------ A8/D7
     A14/D13 -----------------+ | | | | | | | +---------------- A7/D6
     A15/D14 ---------------+ | | | | | | | | | +-------------- A6/D5
     A16/D15 -------------+ | | | | | | | | | | | +------------ A5/D4
         A17 -----------+ | | | | | | | | | | | | | +---------- A4/D3
         A18 ---------+ | | | | | | | | | | | | | | | +-------- A3/D2
         A19 -------+ | | | | | | | | | | | | | | | | | +------ A2/D1
         A20 -----+ | | | | | | | | | | | | | | | | | | | +---- A1/D0
                 _1_1_|_|_|_|_|_|_|_|_|_8_8_8_8_8_7_7_7_7_7_
                / 1 0 9 8 7 6 5 4 3 2 1 4 3 2 1 0 9 8 7 6 5 \
               /--------------------------------------------|
         A21 --| 12                   *                  74 |-- _IRQ1
         A22 --| 13                                      73 |-- _IRQ0
         A23 --| 14                                      72 |-- _NMI
         Vss --| 15                                      71 |-- _BRTRY
         _AS --| 16                                      70 |-- _RES
       _WAIT --| 17                                      69 |-- Vss
         Vcc --| 18                                      68 |-- EXTAL
        _HDS --| 19                                      67 |-- (NC)
        _LDS --| 20                                      66 |-- XTAL
        R/_W --| 21                                      65 |-- _BREQ
        S/_U --| 22               HD641016CP             64 |-- (NC)
         Vss --| 23                                      63 |-- Vcc
          PF --| 24                                      62 |-- E
        (NC) --| 25                                      61 |-- ϕ
        (NC) --| 26                                      60 |-- _BACK
       TIOB2 --| 27                                      59 |-- _IACK
       TIOA2 --| 28                                      58 |-- PCS1
       TIOB1 --| 29                                      57 |-- PCS0
       TIOA1 --| 30                                      56 |-- ST2
        (NC) --| 31                                      55 |-- ST1
        RXD0 --| 32                                      54 |-- ST0
               |--------------------------------------------|
               \  3 3 3 3 3 3 3 4 4 4 4 4 4 4 4 4 4 5 5 5 5 /
                --3-4-5-6-7-8-9-0-1-2-3-4-5-6-7-8-9-0-1-2-3-
        TXD0 -----+ | | | | | | | | | | | | | | | | | | | +---- _DONE
        RXC0 -------+ | | | | | | | | | | | | | | | | | +------ _DACK0
        TXC0 ---------+ | | | | | | | | | | | | | | | +-------- _DREQ0
       _CTS0 -----------+ | | | | | | | | | | | | | +---------- _DACK1
       _DCD0 -------------+ | | | | | | | | | | | +------------ _DREQ1
       _RTS0 ---------------+ | | | | | | | | | +-------------- _DACK2
        RXD1 -----------------+ | | | | | | | +---------------- _DREQ2
        TXD1 -------------------+ | | | | | +------------------ _RTS1/_DACK3
        RXC1 ---------------------+ | | | +-------------------- _DCD1/_DREQ3
        TXC1 -----------------------+ | +---------------------- Vss
                                    _CTS1

    Timing uses byte-at-a-time demand fetches and approximate instruction
    costs. The hardware word-fetch FIFO and fetch overlap are unimplemented.
    Programmed chip-select and address-strobe waits are charged, but external
    WAIT stretching, bus retries and refresh arbitration are unimplemented.

    Ring register banks, the E-clock moves MOVTPE/MOVFPE and the bit-field
    instructions BFEXT/BFINS/BFSCH/BFMOV are unimplemented. Legal uses stop
    emulation with a diagnostic.

****************************************************************************/

#ifndef MAME_CPU_H16_HD641016_H
#define MAME_CPU_H16_HD641016_H

#pragma once

#include "h16common.h"
#include "h16asci.h"
#include "h16dmac.h"
#include "h16intc.h"
#include "h16timer.h"

namespace h16 {
enum class ea_mode : uint8_t;
struct ea_spec;
struct decoded_instruction;
}

class hd641016_device : public cpu_device
{
public:
	hd641016_device(const machine_config &mconfig, const char *tag, device_t *owner, u32 clock);

	static constexpr feature_type imperfect_features() { return feature::TIMING; }

	enum { IRQ0_LINE, IRQ1_LINE };
	auto reset_out_cb() { return m_reset_out.bind(); }
	// Offset is (pin code * 2) + (cycle - 1). A result above 0xff signals a bus error.
	auto iack_cb() { return m_iack.bind(); }
	// DMA transfers currently support only channel 0, normal single-address
	// memory-to-device words, with level-sensitive DREQ (ASSERT_LINE = requested).
	void dreq_w(unsigned channel, int state) { m_dmac->dreq_w(channel, state); }
	template <unsigned Channel> auto dma_write_cb() { return m_dmac.lookup()->dma_write_cb<Channel>(); }
	template <unsigned Channel> auto asci_txd_cb() { return m_asci[Channel].lookup()->txd_cb(); }
	template <unsigned Channel> auto asci_rts_cb() { return m_asci[Channel].lookup()->rts_cb(); }
	template <unsigned Channel> void asci_rxd_w(int state) { m_asci[Channel]->write_rxd(state); }
	template <unsigned Channel> void asci_cts_w(int state) { m_asci[Channel]->write_cts(state); }
	template <unsigned Channel> void asci_dcd_w(int state) { m_asci[Channel]->write_dcd(state); }
	template <unsigned Channel> void asci_rxc_w(int state) { m_asci[Channel]->write_rxc(state); }
	template <unsigned Channel> void asci_txc_w(int state) { m_asci[Channel]->write_txc(state); }

protected:
	virtual void device_add_mconfig(machine_config &config) override ATTR_COLD;
	virtual void device_start() override ATTR_COLD;
	virtual void device_reset() override ATTR_COLD;

	// A DMA word from on-chip RAM can take two system clocks. Bound each
	// instruction, string element or DMA beat independently, including waits.
	// The upper bound allows for 32 prefixes per EA, a 16-register transfer,
	// up to 255 shift steps or a RESET pulse, and exception entry.
	virtual u32 execute_min_cycles() const noexcept override { return 2; }
	virtual u32 execute_max_cycles() const noexcept override { return 1536; }
	virtual u64 execute_clocks_to_cycles(u64 clocks) const noexcept override { return (clocks + 1) / 2; }
	virtual u64 execute_cycles_to_clocks(u64 cycles) const noexcept override { return cycles * 2; }
	virtual void execute_run() override;
	virtual void execute_set_input(int line, int state) override;
	virtual u32 execute_default_irq_vector(int line) const noexcept override { return 0x100; }
	virtual bool execute_input_edge_triggered(int line) const noexcept override;

	virtual std::unique_ptr<util::disasm_interface> create_disassembler() override;

	virtual space_config_vector memory_space_config() const override;
	virtual bool memory_translate(int spacenum, int intention, offs_t &address, address_space *&target_space) override;

	virtual void state_string_export(const device_state_entry &entry, std::string &str) const override;

private:
	enum
	{
		H16_PC, H16_SP, H16_SSP, H16_BSP, H16_EBR, H16_RBR, H16_IBR, H16_CBNR,
		H16_SR, H16_CCR, H16_BMR, H16_GBNR, H16_VBNR, H16_R0, H16_USP = H16_R0 + 16,
		H16_ABR0, H16_ABR3 = H16_ABR0 + 3, H16_ARR0, H16_ARR3 = H16_ARR0 + 3,
		H16_AWCR0, H16_AWCR3 = H16_AWCR0 + 3, H16_MCR, H16_PCR0
	};

	static constexpr int AS_RAM = 4;
	static constexpr u16 FLAG_C = 0x01, FLAG_V = 0x02, FLAG_Z = 0x04, FLAG_N = 0x08, FLAG_X = 0x10;
	static constexpr u16 SR_IF = 0x1000, SR_S = 0x2000, SR_T = 0x8000, SR_MASK = 0xb71f;
	static constexpr u8 BMR_BANK_MODE = 0x10, BMR_RAM_LEVEL = 0x20, BMR_BANK_PERMIT = 0x40, BMR_RAM_ENABLE = 0x80;

	static constexpr u32 size_mask(unsigned size) { return 0xffffffffU >> (32 - size * 8); }
	static constexpr s32 signed_value(u32 value, unsigned size) { return s32(h16::sign_extend(value, size * 8)); }

	struct bus_fault
	{
		u8 vector;
		u16 access;
		u32 fetch_address;
	};

	enum class bus_space { program, data };
	enum class region { ram, io, external, unmapped };
	struct bus_target
	{
		region type;
		u8 select = 0;
	};

	struct operand
	{
		h16::ea_mode mode;
		u8 size;
		u32 value; // Register number, literal, or latched memory address
	};

	bool supervisor() const { return bool(m_sr & SR_S); }
	u8 global_bank_mask() const { return (2U << (m_bmr & 3)) - 1; }
	u8 global_bank() const { return m_gbnr & global_bank_mask(); }
	u32 &bank_reg(unsigned bank, unsigned reg) { return m_ram_words[0xf0 - bank * 16 + reg]; }
	u32 &reg(unsigned n) { return n == 15 && supervisor() ? m_ssp : bank_reg(global_bank(), n); }
	u32 &sp() { return reg(15); }

	void ram_map(address_map &map) ATTR_COLD;
	void io_map(address_map &map) ATTR_COLD;
	u16 cs_r(offs_t offset);
	void cs_w(offs_t offset, u16 data, u16 mem_mask);
	bool ram_contains(u32 address) const;
	bool ram_bank_visible(u32 address) const;
	bus_target bus_decode(u32 address, bus_space kind) const;
	u32 transfer(u32 address, unsigned size, bool write, u32 value, bus_space kind, bool privileged, bool dma = false);
	u32 transfer(u32 address, unsigned size, bool write, u32 value, bus_space kind)
	{
		return transfer(address, size, write, value, kind, supervisor());
	}
	u32 read_data(u32 address, unsigned size) { return transfer(address, size, false, 0, bus_space::data); }
	void write_data(u32 address, unsigned size, u32 value) { transfer(address, size, true, value, bus_space::data); }

	void branch(u32 target) { m_pc = target & h16::address_mask; }
	void push(unsigned size, u32 value);
	u32 pull(unsigned size);
	void take_exception(u8 vector, u32 stacked_pc, const bus_fault *fault = nullptr, h16_intc_device::request irq = {});
	void handle_bus_fault(const bus_fault &fault);
	u8 acknowledge_interrupt(h16_intc_device::request irq);
	void dma_transfer(unsigned channel);
	TIMER_CALLBACK_MEMBER(release_reset);
	[[noreturn]] void stop_unimplemented(const char *feature);

	operand resolve(const h16::ea_spec &ea);
	u32 read_operand(const operand &op);
	void write_operand(const operand &op, u32 value);
	u32 read_ea(const h16::ea_spec &ea) { return read_operand(resolve(ea)); }
	bool condition(unsigned code) const;
	void flags_nzvc(u32 result, unsigned size, bool overflow = false, bool carry = false);
	u32 arithmetic(u32 lhs, u32 rhs, unsigned size, bool subtract, bool extend, bool compare, bool set_flags);
	void execute_alu(const h16::decoded_instruction &insn);
	void execute_shift(const h16::decoded_instruction &insn);
	void execute_bit(const h16::decoded_instruction &insn);
	void execute_muldiv(const h16::decoded_instruction &insn);
	void execute_flow(const h16::decoded_instruction &insn);
	void execute_multiple(const h16::decoded_instruction &insn);
	void start_string(const h16::decoded_instruction &insn);
	void string_element();
	void execute_bank(const h16::decoded_instruction &insn);
	void execute_port_move(const h16::decoded_instruction &insn);
	void execute_control(const h16::decoded_instruction &insn);
	void execute_instruction(const h16::decoded_instruction &insn);
	u32 control_read(u8 selector);
	void control_write(u8 selector, u32 value);

	const address_space_config m_program_config;
	const address_space_config m_data_config;
	const address_space_config m_io_config;
	const address_space_config m_ram_config;
	memory_access<24, 1, 0, ENDIANNESS_BIG>::specific m_program;
	memory_access<24, 1, 0, ENDIANNESS_BIG>::specific m_data;
	memory_access<9, 1, 0, ENDIANNESS_BIG>::specific m_io;
	memory_access<10, 2, 0, ENDIANNESS_BIG>::specific m_ram;
	required_shared_ptr<u32> m_ram_words;
	required_device<h16_intc_device> m_intc;
	required_device_array<h16_asci_device, 2> m_asci;
	required_device_array<h16_timer_device, 2> m_timers;
	required_device<h16_dmac_device> m_dmac;
	devcb_write_line m_reset_out;
	devcb_read16 m_iack;
	emu_timer *m_reset_timer = nullptr;

	u32 m_pc = 0, m_ppc = 0;
	u32 m_ssp = 0, m_bsp = 0, m_ebr = 0, m_rbr = 0, m_ibr = 0, m_cbnr = 0;
	u16 m_sr = 0;
	u8 m_bmr = 0, m_gbnr = 0, m_vbnr = 0;
	u8 m_abr[4]{}, m_arr[4]{}, m_awcr[4]{};
	u16 m_mcr = 0, m_pcr0 = 0;
	bool m_reset_pending = false;
	bool m_irq_inhibit = false;
	bool m_exception_taken = false;
	bool m_sleeping = false;
	bool m_halted = false;
	int m_icount = 0;
	u16 m_string_registers = 0;
	u8 m_string_selector = 0;
	u8 m_string_size = 0;
};

DECLARE_DEVICE_TYPE(HD641016, hd641016_device)

#endif // MAME_CPU_H16_HD641016_H
