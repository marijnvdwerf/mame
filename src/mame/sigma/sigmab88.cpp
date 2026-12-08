// license:BSD-3-Clause
// copyright-holders:David Haywood

// Sigma B-88, with HD641016, HD63484 and YM3812

#include "emu.h"

#include "cpu/h16/hd641016.h"
#include "machine/i2cmem.h"
#include "machine/ticket.h"
#include "sound/dac.h"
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
		, m_screen(*this, "screen")
		, m_eeprom(*this, "eeprom")
		, m_hopper(*this, "hopper")
		, m_dac(*this, "dac")
		, m_dsw(*this, "DSW%u", 0U)
		, m_button_lamps{
			{ *this, "lamp_deal" }, { *this, "lamp_repeat_bet" }, { *this, "lamp_bet" },
			{ *this, "lamp_double" }, { *this, "lamp_credit_play" },
			{ *this, "lamp_card1" }, { *this, "lamp_card2" }, { *this, "lamp_card3" },
			{ *this, "lamp_card4" }, { *this, "lamp_card5" }
		}
		, m_lamps(*this, "lamp%u", 14U)
		, m_tower_lamps(*this, "tower_lamp%u", 1U)
		, m_payout_lamp(*this, "lamp_payout")
		, m_meters(*this, "meter%u", 1U)
		, m_prog_signals(*this, "prog_signal%u", 1U)
		, m_coin_lockout(*this, "coin_lockout")
		, m_coin_divider(*this, "coin_divider")
		, m_handle_release(*this, "handle_release")
		, m_hopper_motor(*this, "hopper_motor")
		, m_hopper_brake(*this, "hopper_brake")
		, m_volume_up(*this, "volume_up")
		, m_volume_down(*this, "volume_down")
	{
	}

	void sigmab88(machine_config &config);
	void init_cool104();
	void init_freedeal();
	int sda_r();
	ioport_value coin_sensors_r();
	DECLARE_INPUT_CHANGED_MEMBER(coin_inserted);

private:
	virtual void machine_start() override ATTR_COLD;
	virtual void machine_reset() override ATTR_COLD;

	void h16_map(address_map &map) ATTR_COLD;
	void hd63484_map(address_map &map) ATTR_COLD;
	template <u32 Base> void cabinet_w(offs_t offset, u16 data, u16 mem_mask);
	TIMER_CALLBACK_MEMBER(coin_sensor_tick);
	void sda_w(u8 data);
	void sda_release_w(u8 data);
	void scl_w(u8 data);
	void volume_up_w(u8 data);
	void dip_load_w(offs_t offset, u16 data, u16 mem_mask);
	void dip_clock_w(u8 data);
	template <unsigned Bit> void palette_bank_w(offs_t offset, u16 data, u16 mem_mask);
	void display_pixel(bitmap_ind16 &bitmap, const rectangle &cliprect, int y, int x, u16 pixel, int layer);
	u16 dip_serial_r();
	u16 game_id_r(offs_t offset);

	required_device<hd641016_device> m_maincpu;
	required_device<palette_device> m_palette;
	required_device<screen_device> m_screen;
	required_device<i2c_24c02_device> m_eeprom;
	required_device<hopper_device> m_hopper;
	required_device<dac_8bit_r2r_device> m_dac;
	required_ioport_array<2> m_dsw;
	output_finder<> m_button_lamps[10];
	output_finder<27> m_lamps;
	output_finder<3> m_tower_lamps;
	output_finder<> m_payout_lamp;
	output_finder<5> m_meters;
	output_finder<3> m_prog_signals;
	output_finder<> m_coin_lockout;
	output_finder<> m_coin_divider;
	output_finder<> m_handle_release;
	output_finder<> m_hopper_motor;
	output_finder<> m_hopper_brake;
	output_finder<> m_volume_up;
	output_finder<> m_volume_down;
	emu_timer *m_coin_timer = nullptr;
	u8 m_coin_phase = 0;
	u8 m_coins_pending = 0;
	u8 m_palette_bank = 0;
	bool m_sda = true;
	bool m_sda_released = true;
	bool m_dip_load = false;
	u32 m_dip_shift = 0xffffffff;
	u32 m_game_id = 0;
};

void sigmab88_state::machine_start()
{
	m_coin_timer = timer_alloc(FUNC(sigmab88_state::coin_sensor_tick), this);
	save_item(NAME(m_coin_phase));
	save_item(NAME(m_coins_pending));
	save_item(NAME(m_palette_bank));
	save_item(NAME(m_sda));
	save_item(NAME(m_sda_released));
	save_item(NAME(m_dip_load));
	save_item(NAME(m_dip_shift));
}

void sigmab88_state::machine_reset()
{
	m_coin_timer->adjust(attotime::never);
	m_coin_phase = m_coins_pending = 0;
	m_palette_bank = 0;
	m_hopper->motor_w(0);
	m_dac->write(0x80);
	m_hopper_motor = 0;
	m_hopper_brake = 1;
	m_volume_up = m_volume_down = 0;
	m_sda = m_sda_released = true;
	m_eeprom->write_sda(1);
	m_eeprom->write_scl(1);
	m_dip_load = false;
	m_dip_shift = 0xffffffff;
}

template <u32 Base>
void sigmab88_state::cabinet_w(offs_t offset, u16 data, u16 mem_mask)
{
	if (!ACCESSING_BITS_0_7)
		return;

	// Lamp.Dsp slots are one-based. The tower test supplies their cabinet order.
	static constexpr u32 lamp_address[] = {
		0x10700a, 0x107008, 0x107006, 0x10700c, 0x107004, 0x10700e, 0x107200, 0x107202, 0x107204, 0x107206,
		0x10740c, 0x107600, 0x10740e, 0,        0x107800, 0x107802, 0x107804, 0x107806, 0x107808, 0x10780a,
		0x10780c, 0x10780e, 0,        0,        0x107880, 0x107882, 0x107884, 0x107886, 0x107888, 0x10788a,
		0x10788c, 0x10788e, 0x107900, 0x107902, 0,        0x107c0a, 0,        0x107208, 0x107406, 0
	};
	static constexpr u32 meter_address[] = { 0x107402, 0x10720a, 0x10720e, 0x10720c, 0x107400 };
	static constexpr unsigned tower_order[] = { 1, 2, 0 };
	const u32 address = Base + 2 * offset;
	const bool state = BIT(data, 0);
	const auto lamp = std::find(std::begin(lamp_address), std::end(lamp_address), address);
	if (lamp != std::end(lamp_address))
	{
		const unsigned index = lamp - std::begin(lamp_address);
		if (index < 10)
			m_button_lamps[index] = state;
		else if (index < 13)
			m_tower_lamps[tower_order[index - 10]] = state;
		else if (index == 37)
			m_payout_lamp = state;
		else
			m_lamps[index - 13] = state;
		return;
	}

	const auto meter = std::find(std::begin(meter_address), std::end(meter_address), address);
	if (meter != std::end(meter_address))
	{
		const unsigned index = meter - std::begin(meter_address);
		m_meters[index] = state;
		machine().bookkeeping().coin_counter_w(index, state);
		return;
	}

	switch (address)
	{
	case 0x107000: m_coin_lockout = state; break;
	case 0x107002: m_coin_divider = state; break;
	case 0x107404: m_handle_release = state; break;
	case 0x107408: m_hopper_brake = state; break;
	case 0x10740a:
		m_hopper_motor = state;
		m_hopper->motor_w(state);
		break;
	case 0x107602:
	case 0x107604:
	case 0x107606: m_prog_signals[(address - 0x107602) / 2] = state; break;
	}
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

void sigmab88_state::volume_up_w(u8 data)
{
	m_volume_up = BIT(data, 0);
}

void sigmab88_state::dip_load_w(offs_t offset, u16 data, u16 mem_mask)
{
	if (!ACCESSING_BITS_0_7)
		return;

	// The sound driver pulses this line with 0001. Dip_Get releases the shift register with FFFF.
	m_volume_down = data == 1;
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

template <unsigned Bit>
void sigmab88_state::palette_bank_w(offs_t offset, u16 data, u16 mem_mask)
{
	if (ACCESSING_BITS_0_7 && BIT(m_palette_bank, Bit) != BIT(data, 0))
	{
		m_screen->update_partial(m_screen->vpos());
		m_palette_bank ^= 1 << Bit;
	}
}

void sigmab88_state::display_pixel(bitmap_ind16 &bitmap, const rectangle &cliprect, int y, int x, u16 pixel, int layer)
{
	// The select lines choose a display mode. With both high, Crtc uploads
	// the power-up colours at pen 0 and mirrors them at 0x1000.
	static constexpr u16 palette_base[] = { 0x000, 0x100, 0x200, 0x000 };
	if (cliprect.contains(x, y))
		bitmap.pix(y, x) = palette_base[m_palette_bank] | u8(pixel);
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

void sigmab88_state::init_freedeal()
{
	m_game_id = 0x55670805;
}

INPUT_CHANGED_MEMBER(sigmab88_state::coin_inserted)
{
	if (newval && m_coins_pending < 0xff)
	{
		++m_coins_pending;
		if (!m_coin_phase)
			coin_sensor_tick(0);
	}
}

TIMER_CALLBACK_MEMBER(sigmab88_state::coin_sensor_tick)
{
	m_coin_phase = (m_coin_phase + 1) % 6;
	if (!m_coin_phase && m_coins_pending)
		m_coin_phase = 1;
	if (m_coin_phase == 1)
		--m_coins_pending;
	if (m_coin_phase)
		m_coin_timer->adjust(attotime::from_msec(40));
}

ioport_value sigmab88_state::coin_sensors_r()
{
	// Optical sequence: first beam, both beams, second beam with drop, drop alone, clear.
	static constexpr u8 sensors[] = { 0, 1, 3, 6, 4, 0 };
	return sensors[m_coin_phase];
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
	map(0x106000, 0x106001).w(m_dac, FUNC(dac_8bit_r2r_device::write)).umask16(0x00ff);
	map(0x107000, 0x10700f).w(FUNC(sigmab88_state::cabinet_w<0x107000>));
	map(0x107200, 0x10720f).w(FUNC(sigmab88_state::cabinet_w<0x107200>));
	map(0x107400, 0x10740f).w(FUNC(sigmab88_state::cabinet_w<0x107400>));
	map(0x107600, 0x10760f).w(FUNC(sigmab88_state::cabinet_w<0x107600>));
	map(0x107800, 0x10780f).w(FUNC(sigmab88_state::cabinet_w<0x107800>));
	map(0x107880, 0x10788f).w(FUNC(sigmab88_state::cabinet_w<0x107880>));
	map(0x107900, 0x10790d).w(FUNC(sigmab88_state::cabinet_w<0x107900>));
	map(0x10790e, 0x10790f).w(FUNC(sigmab88_state::sda_release_w)).umask16(0x00ff);
	map(0x107a00, 0x107a01).unmapw(); // Kernel heartbeat
	// Crtc writes the high byte of its palette selector to 107A05 and the low byte to 107A07.
	map(0x107a04, 0x107a05).w(FUNC(sigmab88_state::palette_bank_w<1>));
	map(0x107a06, 0x107a07).w(FUNC(sigmab88_state::palette_bank_w<0>));
	map(0x107a08, 0x107a09).w(FUNC(sigmab88_state::volume_up_w)).umask16(0x00ff);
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
	PORT_BIT(0x0001, IP_ACTIVE_LOW, IPT_OTHER) PORT_NAME("Handle Switch")
	PORT_BIT(0x0002, IP_ACTIVE_LOW, IPT_GAMBLE_BOOK) PORT_NAME("Meter Key")
	PORT_BIT(0x0004, IP_ACTIVE_LOW, IPT_MEMORY_RESET) PORT_NAME("Reset Key (Stock Reset)")
	PORT_BIT(0x0008, IP_ACTIVE_LOW, IPT_GAMBLE_KEYIN) PORT_NAME("Refill Key")
	PORT_BIT(0x0010, IP_ACTIVE_HIGH, IPT_DOOR) PORT_NAME("Machine Door") PORT_TOGGLE
	PORT_BIT(0x0020, IP_ACTIVE_LOW, IPT_SERVICE) PORT_NAME("System Switch")
	PORT_BIT(0x0040, IP_ACTIVE_HIGH, IPT_OTHER) PORT_NAME("Hopper Limiter")
	PORT_BIT(0x0100, IP_ACTIVE_HIGH, IPT_CUSTOM) PORT_READ_LINE_DEVICE_MEMBER("hopper", FUNC(hopper_device::line_r))
	PORT_BIT(0x0e00, IP_ACTIVE_LOW, IPT_CUSTOM) PORT_CUSTOM_MEMBER(FUNC(sigmab88_state::coin_sensors_r))
	PORT_BIT(0x2000, IP_ACTIVE_HIGH, IPT_OTHER) PORT_NAME("CC16 Coin Sensor")
	PORT_BIT(0xd080, IP_ACTIVE_LOW, IPT_UNKNOWN)

	PORT_START("COIN")
	PORT_BIT(0x01, IP_ACTIVE_HIGH, IPT_COIN1) PORT_CHANGED_MEMBER(DEVICE_SELF, FUNC(sigmab88_state::coin_inserted), 0)

	PORT_START("IN1")
	PORT_BIT(0x0001, IP_ACTIVE_LOW, IPT_GAMBLE_PAYOUT) PORT_NAME("Pay Out Coins")
	PORT_BIT(0x0004, IP_ACTIVE_HIGH, IPT_DOOR) PORT_NAME("Cash Box Door") PORT_CODE(KEYCODE_I) PORT_TOGGLE
	PORT_BIT(0x0020, IP_ACTIVE_LOW, IPT_GAMBLE_TAKE) PORT_NAME("Collect / Credit Play Select")
	PORT_BIT(0x0040, IP_ACTIVE_LOW, IPT_GAMBLE_BET) PORT_NAME("1 Bet")
	PORT_BIT(0x0080, IP_ACTIVE_LOW, IPT_OTHER) PORT_NAME("Mechanical Meter Wire (Disconnected)")
	PORT_BIT(0x0100, IP_ACTIVE_LOW, IPT_BUTTON2) PORT_NAME("Repeat Bet (Max Bet)")
	PORT_BIT(0x0200, IP_ACTIVE_LOW, IPT_GAMBLE_DEAL) PORT_NAME("Start / Double")
	PORT_BIT(0x0400, IP_ACTIVE_LOW, IPT_GAMBLE_HALF) PORT_NAME("Double / Half Double")
	PORT_BIT(0x0800, IP_ACTIVE_LOW, IPT_POKER_HOLD1) PORT_NAME("Select 1")
	PORT_BIT(0x1000, IP_ACTIVE_LOW, IPT_POKER_HOLD2) PORT_NAME("Select 2")
	PORT_BIT(0x2000, IP_ACTIVE_LOW, IPT_POKER_HOLD3) PORT_NAME("Select 3")
	PORT_BIT(0x4000, IP_ACTIVE_LOW, IPT_POKER_HOLD4) PORT_NAME("Select 4")
	PORT_BIT(0x8000, IP_ACTIVE_LOW, IPT_POKER_HOLD5) PORT_NAME("Select 5")
	PORT_BIT(0x001a, IP_ACTIVE_LOW, IPT_UNKNOWN)

	PORT_START("IN2")
	PORT_BIT(0x0004, IP_ACTIVE_HIGH, IPT_CUSTOM) PORT_READ_LINE_MEMBER(FUNC(sigmab88_state::sda_r))
	PORT_BIT(0xfffb, IP_ACTIVE_LOW, IPT_UNKNOWN)

	PORT_START("IN3")
	PORT_BIT(0xffff, IP_ACTIVE_LOW, IPT_UNKNOWN)

	PORT_START("IN4")
	PORT_BIT(0x0040, IP_ACTIVE_HIGH, IPT_DOOR) PORT_NAME("Logic Door") PORT_CODE(KEYCODE_L) PORT_TOGGLE
	PORT_BIT(0xffbf, IP_ACTIVE_LOW, IPT_UNKNOWN)

	PORT_START("DSW0")
	PORT_DIPUNKNOWN_DIPLOC(0x0001, 0x0001, "SW1:1")
	PORT_DIPNAME(0x0006, 0x0006, "Play Coin and Credit Range") PORT_DIPLOCATION("SW1:2,3")
	PORT_DIPSETTING(0x0006, "1 to 10")
	PORT_DIPSETTING(0x0002, "2 to 20")
	PORT_DIPSETTING(0x0004, "3 to 30")
	PORT_DIPSETTING(0x0000, "5 to 50")
	PORT_DIPNAME(0x0018, 0x0018, "Play Mode") PORT_DIPLOCATION("SW1:4,5")
	PORT_DIPSETTING(0x0018, "Selectable 1")
	PORT_DIPSETTING(0x0008, "Selectable 2")
	PORT_DIPSETTING(0x0010, "Selectable 3")
	PORT_DIPSETTING(0x0000, "Credit Only")
	PORT_DIPUNKNOWN_DIPLOC(0x0020, 0x0020, "SW1:6")
	PORT_DIPUNKNOWN_DIPLOC(0x0040, 0x0040, "SW1:7")
	PORT_DIPNAME(0x0080, 0x0080, "Progressive") PORT_DIPLOCATION("SW1:8")
	PORT_DIPSETTING(0x0080, DEF_STR(Off))
	PORT_DIPSETTING(0x0000, DEF_STR(On))
	PORT_DIPUNKNOWN_DIPLOC(0x0100, 0x0100, "SW1:9")
	PORT_DIPUNKNOWN_DIPLOC(0x0200, 0x0200, "SW1:10")
	PORT_DIPNAME(0x0c00, 0x0c00, "Double Down Kind") PORT_DIPLOCATION("SW2:1,2")
	PORT_DIPSETTING(0x0c00, DEF_STR(Standard))
	PORT_DIPSETTING(0x0400, "High and Low")
	PORT_DIPSETTING(0x0800, "Red and Black")
	PORT_DIPSETTING(0x0000, "Selectable")
	PORT_DIPNAME(0x3000, 0x3000, "Double Down Limit") PORT_DIPLOCATION("SW2:3,4")
	PORT_DIPSETTING(0x3000, "Up to 10000 Credits")
	PORT_DIPSETTING(0x1000, "With Half Double")
	PORT_DIPSETTING(0x2000, "One Time")
	PORT_DIPSETTING(0x0000, DEF_STR(Off))
	PORT_DIPUNKNOWN_DIPLOC(0x4000, 0x4000, "SW2:5")
	PORT_DIPNAME(0x8000, 0x8000, "Setting Protect") PORT_DIPLOCATION("SW2:6")
	PORT_DIPSETTING(0x8000, DEF_STR(Off))
	PORT_DIPSETTING(0x0000, DEF_STR(On))

	PORT_START("DSW1")
	PORT_DIPUNKNOWN_DIPLOC(0x0001, 0x0001, "SW2:7")
	PORT_DIPUNKNOWN_DIPLOC(0x0002, 0x0002, "SW2:8")
	PORT_DIPUNKNOWN_DIPLOC(0x0004, 0x0004, "SW2:9")
	PORT_DIPNAME(0x0008, 0x0008, "Bill Validator") PORT_DIPLOCATION("SW2:10")
	PORT_DIPSETTING(0x0008, DEF_STR(Off))
	PORT_DIPSETTING(0x0000, DEF_STR(On))
	PORT_BIT(0xfff0, IP_ACTIVE_LOW, IPT_UNKNOWN)
INPUT_PORTS_END

static INPUT_PORTS_START(freedeal)
	PORT_INCLUDE(sigmab88)

	PORT_MODIFY("IN1")
	PORT_BIT(0x0200, IP_ACTIVE_LOW, IPT_GAMBLE_DEAL) PORT_NAME("Deal / Draw")
	PORT_BIT(0x0400, IP_ACTIVE_LOW, IPT_GAMBLE_D_UP)
	PORT_BIT(0x0800, IP_ACTIVE_LOW, IPT_POKER_HOLD1)
	PORT_BIT(0x1000, IP_ACTIVE_LOW, IPT_POKER_HOLD2)
	PORT_BIT(0x2000, IP_ACTIVE_LOW, IPT_POKER_HOLD3)
	PORT_BIT(0x4000, IP_ACTIVE_LOW, IPT_POKER_HOLD4)
	PORT_BIT(0x8000, IP_ACTIVE_LOW, IPT_POKER_HOLD5)

	PORT_MODIFY("DSW0")
	PORT_DIPNAME(0x0001, 0x0001, "Coin Acceptor") PORT_DIPLOCATION("SW1:1")
	PORT_DIPSETTING(0x0001, "Mechanical")
	PORT_DIPSETTING(0x0000, "CC16")
	PORT_DIPUNKNOWN_DIPLOC(0x0002, 0x0002, "SW1:2")
	PORT_DIPUNKNOWN_DIPLOC(0x0004, 0x0004, "SW1:3")
	PORT_DIPNAME(0x4000, 0x4000, "Arrange Cards") PORT_DIPLOCATION("SW2:5")
	PORT_DIPSETTING(0x4000, DEF_STR(Yes))
	PORT_DIPSETTING(0x0000, DEF_STR(No))

	PORT_MODIFY("DSW1")
	PORT_DIPNAME(0x0002, 0x0002, "Colouring") PORT_DIPLOCATION("SW2:8")
	PORT_DIPSETTING(0x0002, "IM")
	PORT_DIPSETTING(0x0000, "Wide")
	PORT_DIPUNKNOWN_DIPLOC(0x0008, 0x0008, "SW2:10")
INPUT_PORTS_END

void sigmab88_state::sigmab88(machine_config &config)
{
	HD641016(config, m_maincpu, XTAL(20'000'000));
	m_maincpu->set_addrmap(AS_PROGRAM, &sigmab88_state::h16_map);
	I2C_24C02(config, m_eeprom);

	screen_device &screen(SCREEN(config, m_screen));
	screen.set_raw(XTAL(18'000'000), 680, 112, 656, 461, 19, 455);
	screen.set_screen_update("acrtc", FUNC(hd63484_device::update_screen));
	screen.set_palette(m_palette);

	// X1 divided by two gives the programmed 57.42 Hz raster.
	auto &acrtc(HD63484(config, "acrtc", XTAL(18'000'000) / 2));
	acrtc.set_addrmap(0, &sigmab88_state::hd63484_map);
	acrtc.irq_cb().set_inputline(m_maincpu, hd641016_device::IRQ0_LINE);
	acrtc.cud2_cb().set_inputline(m_maincpu, hd641016_device::IRQ1_LINE);
	acrtc.drq_cb().set([this](int state) { m_maincpu->dreq_w(0, state); });
	acrtc.set_display_callback(FUNC(sigmab88_state::display_pixel));
	m_maincpu->dma_write_cb<0>().set(acrtc, FUNC(hd63484_device::dma_w));

	// Firmware writes RRRGGGBB values on the upper byte lane.
	PALETTE(config, m_palette).set_format(2, &raw_to_rgb_converter::standard_rgb_decoder<3, 3, 2, 13, 10, 8>, 0x2000);

	// The firmware's F-number table is tuned for 4 MHz. X3's marking is unverified.
	YM3812(config, "ymsnd", XTAL(4'000'000)).add_route(ALL_OUTPUTS, "mono", 1.0);
	DAC_8BIT_R2R(config, m_dac, 0).add_route(ALL_OUTPUTS, "mono", 0.35);
	HOPPER(config, m_hopper, attotime::from_msec(75));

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

GAME( 1997, cool104,  0,        sigmab88, sigmab88, sigmab88_state, init_cool104,  ROT0, "Sigma", "Cool 104", MACHINE_NOT_WORKING | MACHINE_IMPERFECT_SOUND )
GAME( 1997, freedeal, 0,        sigmab88, freedeal, sigmab88_state, init_freedeal, ROT0, "Sigma", "Free Deal Twin Jokers Progressive", MACHINE_NOT_WORKING )
