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
	void common_map(address_map &map) ATTR_COLD;
	void program_map(address_map &map) ATTR_COLD;
	void data_map(address_map &map) ATTR_COLD;

	void lane_w(offs_t offset, u16 data, u16 mem_mask);
	u16 lane_trace_r(offs_t offset);

	required_device<hd641016_device> m_cpu;
	std::array<u16, 8> m_lane_trace{};
};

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

void h16test_state::common_map(address_map &map)
{
	map(0x000800, 0x00ffff).rom().region("maincpu", 0x800);
	map(0x080000, 0x1fffff).ram().share("work");
	map(0x200000, 0x200007).w(FUNC(h16test_state::lane_w));
	map(0x200010, 0x20001f).r(FUNC(h16test_state::lane_trace_r));
}

void h16test_state::program_map(address_map &map)
{
	map(0x000000, 0x0003ff).rom().region("maincpu", 0);
	common_map(map);
}

void h16test_state::data_map(address_map &map)
{
	map(0x000000, 0x0003ff).rom().region("maincpu", 0x400);
	common_map(map);
}

void h16test_state::h16test(machine_config &config)
{
	HD641016(config, m_cpu, XTAL(20'000'000));
	m_cpu->set_addrmap(AS_PROGRAM, &h16test_state::program_map);
	m_cpu->set_addrmap(AS_DATA, &h16test_state::data_map);
}

ROM_START(h16test)
	ROM_REGION16_BE(0x10000, "maincpu", 0)
	ROM_LOAD("h16test.bin", 0, 0x10000, NO_DUMP)
ROM_END

} // anonymous namespace

COMP(2026, h16test, 0, 0, h16test, 0, h16test_state, empty_init, "Local", "HD641016 Instruction Validation", MACHINE_NO_SOUND_HW)
