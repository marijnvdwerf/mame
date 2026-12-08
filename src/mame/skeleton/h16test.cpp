// license:BSD-3-Clause
// Local HD641016 validation machine. See validation/h16/README.md.

#include "emu.h"
#include "cpu/h16/hd641016.h"

namespace {

class h16test_state : public driver_device
{
public:
	h16test_state(const machine_config &mconfig, device_type type, const char *tag)
		: driver_device(mconfig, type, tag)
		, m_cpu(*this, "maincpu")
	{
	}

	void h16test(machine_config &config);

private:
	virtual void machine_start() override ATTR_COLD;
	virtual void machine_reset() override ATTR_COLD;

	void common_map(address_map &map) ATTR_COLD;
	void program_map(address_map &map) ATTR_COLD;
	void data_map(address_map &map) ATTR_COLD;

	void lane_w(offs_t offset, u16 data, u16 mem_mask);
	u16 lane_trace_r(offs_t offset);
	void cycle_marker_w(offs_t offset, u16 data, u16 mem_mask);
	u16 cycle_delta_r();
	void reset_out_w(int state);

	required_device<hd641016_device> m_cpu;
	std::array<u16, 8> m_lane_trace{};
	std::array<u64, 3> m_cycle_marks{};
	u64 m_reset_start = 0;
	u16 m_reset_clocks = 0;
	bool m_reset_asserted = false;
	bool m_reset_at_marker = false;
};

void h16test_state::machine_start()
{
	save_item(NAME(m_lane_trace));
	save_item(NAME(m_cycle_marks));
	save_item(NAME(m_reset_start));
	save_item(NAME(m_reset_clocks));
	save_item(NAME(m_reset_asserted));
	save_item(NAME(m_reset_at_marker));
}

void h16test_state::machine_reset()
{
	m_lane_trace.fill(0);
	m_cycle_marks.fill(0);
	m_reset_start = m_reset_clocks = 0;
	m_reset_asserted = m_reset_at_marker = false;
}

void h16test_state::lane_w(offs_t offset, u16 data, u16 mem_mask)
{
	const unsigned entry = m_lane_trace[0]++;
	if (entry < 3)
	{
		m_lane_trace[1 + entry * 2] = (offset << 2) | (BIT(mem_mask, 15) << 1) | BIT(mem_mask, 7);
		m_lane_trace[2 + entry * 2] = data & mem_mask;
	}
}

u16 h16test_state::lane_trace_r(offs_t offset)
{
	return m_lane_trace[offset];
}

void h16test_state::cycle_marker_w(offs_t offset, u16 data, u16 mem_mask)
{
	m_cycle_marks[offset] = m_cpu->total_cycles();
	if (offset == 2)
		m_reset_at_marker = m_reset_asserted;
}

u16 h16test_state::cycle_delta_r()
{
	return (m_cycle_marks[2] - m_cycle_marks[1]) - (m_cycle_marks[1] - m_cycle_marks[0]);
}

void h16test_state::reset_out_w(int state)
{
	const u64 now = machine().time().as_ticks(m_cpu->clock() / 2);
	if (state)
		m_reset_start = now;
	else if (m_reset_asserted)
		m_reset_clocks = now - m_reset_start;
	m_reset_asserted = state;
}

void h16test_state::common_map(address_map &map)
{
	map(0x000600, 0x0006ff).ram().share("abs16");
	map(0x000800, 0x00ffff).rom().region("maincpu", 0x800);
	map(0x080000, 0x1fffff).ram().share("work");
	map(0x200000, 0x200007).w(FUNC(h16test_state::lane_w));
	map(0x200010, 0x20001f).r(FUNC(h16test_state::lane_trace_r));
	map(0x200020, 0x200025).w(FUNC(h16test_state::cycle_marker_w));
	map(0x200026, 0x200027).r(FUNC(h16test_state::cycle_delta_r));
	map(0x200028, 0x200029).lr16(NAME([this]() { return m_reset_clocks; }));
	map(0x20002a, 0x20002b).lr16(NAME([this]() { return u16(m_reset_at_marker); }));
	map(0x300000, 0x4fffff).ram().share("exhaustive");
}

void h16test_state::program_map(address_map &map)
{
	map(0x000000, 0x0003ff).rom().region("maincpu", 0);
	common_map(map);
}

void h16test_state::data_map(address_map &map)
{
	map(0x000000, 0x000007).rom().region("maincpu", 0x400); // Reject reset from AS_DATA.
	map(0x000060, 0x00007f).ram();
	map(0x040000, 0x0403ff).rom().region("maincpu", 0x400); // fixture_ebr in layout.inc
	common_map(map);
	map(0xfff7fe, 0xfff7ff).ram();
}

void h16test_state::h16test(machine_config &config)
{
	HD641016(config, m_cpu, XTAL(20'000'000));
	m_cpu->set_addrmap(AS_PROGRAM, &h16test_state::program_map);
	m_cpu->set_addrmap(AS_DATA, &h16test_state::data_map);
	m_cpu->reset_out_cb().set(FUNC(h16test_state::reset_out_w));
}

ROM_START(h16test)
	ROM_REGION16_BE(0x10000, "maincpu", 0)
	ROM_LOAD("h16test.bin", 0, 0x10000, NO_DUMP)
ROM_END

} // anonymous namespace

COMP(2026, h16test, 0, 0, h16test, 0, h16test_state, empty_init, "Local", "HD641016 Instruction Validation", MACHINE_NO_SOUND_HW)
