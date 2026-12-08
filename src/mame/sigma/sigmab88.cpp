// license:BSD-3-Clause
// copyright-holders:David Haywood

// HD641016 + HD63484 + YM3812
// seems very much like B52, but reworked to use a newer CPU so the skeleton hookups are copy+pasted from there

#include "emu.h"

#include "cpu/h16/hd641016.h"
#include "machine/i2cmem.h"
#include "sound/ymopl.h"
#include "video/hd63484.h"

#include "emupal.h"
#include "screen.h"
#include "speaker.h"

namespace {

class sigmab88_state : public driver_device
{
public:
	sigmab88_state(const machine_config &mconfig, device_type type, const char *tag)
		: driver_device(mconfig, type, tag)
		, m_maincpu(*this, "maincpu")
		, m_palette(*this, "palette")
		, m_eeprom(*this, "eeprom")
		, m_dsw(*this, "DSW%u", 0U)
	{
	}

	void sigmab88(machine_config &config);
	void init_cool104();
	int sda_r();

private:
	virtual void machine_start() override ATTR_COLD;
	virtual void machine_reset() override ATTR_COLD;

	void h16_map(address_map &map) ATTR_COLD;
	void hd63484_map(address_map &map) ATTR_COLD;
	template <u32 Base> void cabinet_w(offs_t offset, u16 data, u16 mem_mask);
	void sda_w(u8 data);
	void sda_release_w(u8 data);
	void scl_w(u8 data);
	void dip_load_w(u16 data);
	void dip_clock_w(u8 data);
	u16 dip_serial_r();
	u16 game_id_r(offs_t offset);

	required_device<hd641016_device> m_maincpu;
	required_device<palette_device> m_palette;
	required_device<i2c_24c02_device> m_eeprom;
	required_ioport_array<2> m_dsw;
	bool m_sda = true;
	bool m_sda_released = true;
	bool m_dip_load = false;
	u32 m_dip_shift = 0xffffffff;
	u32 m_game_id = 0;
};

void sigmab88_state::machine_start()
{
	save_item(NAME(m_sda));
	save_item(NAME(m_sda_released));
	save_item(NAME(m_dip_load));
	save_item(NAME(m_dip_shift));
}

void sigmab88_state::machine_reset()
{
	m_sda = m_sda_released = true;
	m_eeprom->write_sda(1);
	m_eeprom->write_scl(1);
	m_dip_load = false;
	m_dip_shift = 0xffffffff;
}

template <u32 Base>
void sigmab88_state::cabinet_w(offs_t offset, u16 data, u16 mem_mask)
{
	logerror("%s: cabinet write %06X = %04X (mask %04X)\n", machine().describe_context(), Base + 2 * offset, data, mem_mask);
}

void sigmab88_state::sda_w(u8 data)
{
	m_sda = BIT(data, 0);
	m_eeprom->write_sda(m_sda_released || m_sda);
}

void sigmab88_state::sda_release_w(u8 data)
{
	m_sda_released = BIT(data, 0);
	m_eeprom->write_sda(m_sda_released || m_sda);
}

void sigmab88_state::scl_w(u8 data)
{
	m_eeprom->write_scl(BIT(data, 0));
}

int sigmab88_state::sda_r()
{
	return (m_sda_released || m_sda) && m_eeprom->read_sda();
}

void sigmab88_state::dip_load_w(u16 data)
{
	m_dip_load = !BIT(data, 0);
	if (m_dip_load)
		m_dip_shift = (m_dsw[1]->read() << 16) | m_dsw[0]->read();
}

void sigmab88_state::dip_clock_w(u8 data)
{
	if (!m_dip_load)
		m_dip_shift = (m_dip_shift >> 1) | 0x80000000;
}

u16 sigmab88_state::dip_serial_r()
{
	return 0xfffe | BIT(m_dip_shift, 0);
}

u16 sigmab88_state::game_id_r(offs_t offset)
{
	return u16(u8(m_game_id >> ((3 - offset) * 8))) << 8;
}

void sigmab88_state::init_cool104()
{
	// The production firmware derives this number and compares it with the game ID port.
	m_game_id = 0x60359684;
}

void sigmab88_state::h16_map(address_map &map)
{
	map(0x000000, 0x07ffff).rom().region("maincpu", 0);
	map(0x0c0000, 0x0fffff).ram();
	map(0x100000, 0x10001f).unmaprw(); // Unpopulated parallel RTC
	map(0x103000, 0x103003).rw("acrtc", FUNC(hd63484_device::read16), FUNC(hd63484_device::write16));
	// Switch.Drv reads the first word. Coin.Drv reads the second word of a long at the same port.
	map(0x104000, 0x104001).mirror(0x000002).portr("IN0");
	map(0x104200, 0x104201).portr("IN1");
	map(0x104400, 0x104401).portr("IN2");
	map(0x104402, 0x104403).r(FUNC(sigmab88_state::dip_serial_r));
	map(0x104600, 0x104601).portr("IN3");
	map(0x104610, 0x104611).portr("IN4");
	map(0x104800, 0x104801).portr("DSW0");
	map(0x104800, 0x104801).w(FUNC(sigmab88_state::dip_clock_w)).umask16(0xff00);
	map(0x104a00, 0x104a01).portr("DSW1");
	map(0x104c00, 0x104c07).r(FUNC(sigmab88_state::game_id_r));
	// Provisional board ID values for the B-88 path.
	for (u32 address : { 0x104e00, 0x104e80, 0x104f00, 0x104f80 })
		map(address, address + 1).lr16(NAME([]() { return u16(0); }));
	map(0x105000, 0x105003).w("ymsnd", FUNC(ym3812_device::write)).umask16(0xff00);
	map(0x106000, 0x106001).unmapw(); // PCM sample
	map(0x107000, 0x10700f).w(FUNC(sigmab88_state::cabinet_w<0x107000>));
	map(0x107200, 0x10720f).w(FUNC(sigmab88_state::cabinet_w<0x107200>));
	map(0x107400, 0x10740f).w(FUNC(sigmab88_state::cabinet_w<0x107400>));
	map(0x107600, 0x10760f).w(FUNC(sigmab88_state::cabinet_w<0x107600>));
	map(0x107800, 0x10780f).w(FUNC(sigmab88_state::cabinet_w<0x107800>));
	map(0x107880, 0x10788f).w(FUNC(sigmab88_state::cabinet_w<0x107880>));
	map(0x107900, 0x10790d).w(FUNC(sigmab88_state::cabinet_w<0x107900>));
	map(0x10790e, 0x10790f).w(FUNC(sigmab88_state::sda_release_w)).umask16(0x00ff);
	map(0x107a00, 0x107a09).w(FUNC(sigmab88_state::cabinet_w<0x107a00>));
	map(0x107a0a, 0x107a0b).w(FUNC(sigmab88_state::sda_w)).umask16(0x00ff);
	map(0x107a0c, 0x107a0d).w(FUNC(sigmab88_state::dip_load_w));
	map(0x107a0e, 0x107a0f).w(FUNC(sigmab88_state::scl_w)).umask16(0x00ff);
	map(0x107c00, 0x107c0f).w(FUNC(sigmab88_state::cabinet_w<0x107c00>));
	map(0x108000, 0x10bfff).ram().w(m_palette, FUNC(palette_device::write16)).share("palette");
	map(0x200000, 0x2fffff).rom().region("data", 0);
	map(0xc00000, 0xc7ffff).rom().region("maincpu", 0);
}

void sigmab88_state::hd63484_map(address_map &map)
{
	map(0x00000, 0x3ffff).ram();
}

static INPUT_PORTS_START(sigmab88)
	PORT_START("IN0")
	PORT_BIT(0x0004, IP_ACTIVE_LOW, IPT_MEMORY_RESET) PORT_NAME("Stock Reset")
	PORT_BIT(0x0010, IP_ACTIVE_HIGH, IPT_DOOR) PORT_NAME("Machine Door")
	PORT_BIT(0x0200, IP_ACTIVE_LOW, IPT_COIN1)
	PORT_BIT(0x0400, IP_ACTIVE_LOW, IPT_COIN2)
	PORT_BIT(0x0800, IP_ACTIVE_LOW, IPT_COIN3)
	PORT_BIT(0x2000, IP_ACTIVE_LOW, IPT_COIN4)
	PORT_BIT(0xd1eb, IP_ACTIVE_LOW, IPT_UNKNOWN)

	PORT_START("IN1")
	PORT_BIT(0x0004, IP_ACTIVE_HIGH, IPT_DOOR) PORT_NAME("Cash Box Door")
	PORT_BIT(0xfffb, IP_ACTIVE_LOW, IPT_UNKNOWN)

	PORT_START("IN2")
	PORT_BIT(0x0004, IP_ACTIVE_HIGH, IPT_CUSTOM) PORT_READ_LINE_MEMBER(FUNC(sigmab88_state::sda_r))
	PORT_BIT(0xfffb, IP_ACTIVE_LOW, IPT_UNKNOWN)

	PORT_START("IN3")
	PORT_BIT(0xffff, IP_ACTIVE_LOW, IPT_UNKNOWN)

	PORT_START("IN4")
	PORT_BIT(0xffff, IP_ACTIVE_LOW, IPT_UNKNOWN)

	PORT_START("DSW0")
	PORT_BIT(0xffff, IP_ACTIVE_LOW, IPT_UNKNOWN)

	PORT_START("DSW1")
	PORT_DIPNAME(0x0008, 0x0008, "Bill Validator")
	PORT_DIPSETTING(0x0008, DEF_STR(Off))
	PORT_DIPSETTING(0x0000, DEF_STR(On))
	PORT_BIT(0xfff7, IP_ACTIVE_LOW, IPT_UNKNOWN)
INPUT_PORTS_END

void sigmab88_state::sigmab88(machine_config &config)
{
	HD641016(config, m_maincpu, XTAL(20'000'000));
	m_maincpu->set_addrmap(AS_PROGRAM, &sigmab88_state::h16_map);
	I2C_24C02(config, m_eeprom);

	screen_device &screen(SCREEN(config, "screen"));
	screen.set_raw(XTAL(18'000'000), 680, 112, 656, 461, 19, 455);
	screen.set_screen_update("acrtc", FUNC(hd63484_device::update_screen));
	screen.set_palette(m_palette);

	// X1 divided by two gives the programmed 57.42 Hz raster.
	auto &acrtc(HD63484(config, "acrtc", XTAL(18'000'000) / 2));
	acrtc.set_addrmap(0, &sigmab88_state::hd63484_map);
	acrtc.irq_cb().set_inputline(m_maincpu, hd641016_device::IRQ0_LINE);
	acrtc.cud2_cb().set_inputline(m_maincpu, hd641016_device::IRQ1_LINE);
	acrtc.drq_cb().set([this](int state) { m_maincpu->dreq_w(0, state); });
	m_maincpu->dma_write_cb<0>().set(acrtc, FUNC(hd63484_device::dma_w));

	// Firmware writes RRRGGGBB values on the upper byte lane.
	PALETTE(config, m_palette).set_format(2, &raw_to_rgb_converter::standard_rgb_decoder<3, 3, 2, 13, 10, 8>, 0x2000);

	YM3812(config, "ymsnd", XTAL(3'579'545)).add_route(ALL_OUTPUTS, "mono", 1.0);

	SPEAKER(config, "mono").front_center();
}

ROM_START( cool104 )
	ROM_REGION(0x80000, "maincpu", 0)
	ROM_LOAD16_BYTE("wwp2080-7213-1.bin", 0x00000, 0x40000, CRC(95b4b518) SHA1(1ac64131508999a5206a5b3e3efbc965419eb247))
	ROM_LOAD16_BYTE("wwp2080-7213-2.bin", 0x00001, 0x40000, CRC(3489277d) SHA1(c51e165d6382f9b709f4b0070a5a43aa519cb0d6))

	ROM_REGION16_BE(0x100000, "data", 0)
	ROM_LOAD16_BYTE("grp0301-010-1.bin", 0x00000, 0x80000, CRC(fc00a817) SHA1(30f9d6ce9091e35e341cc6e57765f97453aa863f))
	ROM_LOAD16_BYTE("grp0301-010-2.bin", 0x00001, 0x80000, CRC(a5b19862) SHA1(6552bcd481ba807c66c1b20f6809dbd4d886183a))
ROM_END

ROM_START( freedeal )
	ROM_REGION(0x80000, "maincpu", 0)
	ROM_LOAD16_BYTE("wwp2047-1712-1.bin", 0x00000, 0x40000, CRC(da552ce7) SHA1(d09902d8fcb8cbd908df97d3a265ea8b185e4963))
	ROM_LOAD16_BYTE("wwp2047-1712-2.bin", 0x00001, 0x40000, CRC(322020e7) SHA1(640c0d24e17424cad68f00a5df293d8bbbc30309))

	ROM_REGION16_BE(0x100000, "data", 0)
	ROM_LOAD16_BYTE("grp8001-010-1.bin", 0x00000, 0x80000, CRC(5071d33d) SHA1(3adf92cfc322e3636ce3587ca86c7848f2cb49ca))
	ROM_LOAD16_BYTE("grp8001-010-2.bin", 0x00001, 0x80000, CRC(09913d97) SHA1(ab77d220a477be9b677bc1c101876b0e7d3596f9))
ROM_END

} // anonymous namespace

GAME( 1997, cool104,  0,        sigmab88, sigmab88, sigmab88_state, init_cool104, ROT0, "Sigma", "Cool 104", MACHINE_NO_SOUND | MACHINE_NOT_WORKING )
GAME( 1997, freedeal, 0,        sigmab88, sigmab88, sigmab88_state, empty_init, ROT0, "Sigma", "Free Deal Twin Jokers Progressive", MACHINE_NO_SOUND | MACHINE_NOT_WORKING )
