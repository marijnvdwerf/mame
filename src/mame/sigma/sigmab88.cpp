// license:BSD-3-Clause
// copyright-holders:David Haywood

/*
    Sigma MAIN PCB B88-1D

    IC32 HD641016CP10 CPU, X2 20 MHz (10 MHz internal clock)
    IC30 HD63484P8 ACRTC, X1 18 MHz video oscillator
    IC51/70/82/92 TC518128CPL-80 video RAM (512 KiB total)
    IC42 CY7C185-15 SRAM, presumed colour lookup RAM
    IC73/74 TC551001BPL-85L work RAM (256 KiB total)
    IC86/87 program EPROMs, IC96/97 data EPROMs
    IC88 YM3812, IC48 Y3014B DAC, IC47 HA17458, IC36 MB3730A
    X3 4 MHz for the YM3812 (inferred from the partly legible marking
       and the firmware's note frequencies)
    IC16 24C02 EEPROM
    IC3/4/11/14/15/18 74HC259 latches, IC58 74LS259
    IC1/2/68 M54522 and IC5/6/7/8/9/12 M54532 output drivers
    IC66 PALCE16V8, undumped

    The photographed B88-1D (serial 9010-00649) has WWP2047-1712 and
    GRP8001-010 ROMs (Free Deal). The B88-8 board in the SP position
    near IC65/67 carries an undumped PAL marked P2047. Its function is
    unverified. The game-ID reads return the values expected by each ROM
    set. The four board-revision reads return provisional zero nibbles.
    BAT1 is empty and neither optional RTC has been identified on this PCB.

    At the stock reset prompt on a cold boot, operate the Reset Key.
    The EEPROM retains settings. Work RAM is volatile in the driver until
    the cabinet's stock backup circuit and retained extent are known.
    For service, operate the Meter Key after boot, press Repeat Bet three
    times to highlight TEST, then press Start / Double (Deal / Draw on
    Free Deal). The System Switch enables the hopper test.

    The ROM accesses identify the cabinet output roles. The exact latch
    socket assignments and PAL decode are untraced. ACRTC IRQ0, CUD2 to
    IRQ1 and DRQ to DMA0 are inferred from the firmware's initialization
    and working display transfers. The ACRTC clock divider and PCM resistor
    DAC are also inferred. Coin and hopper sensor timings are provisional.

    Bill acceptance requires SW1:10 and SW2:10. Cool 104 also needs
    the CBV device in its bill validator slot. Free Deal uses parallel I/O.

    Cool 104: starting with blank EEPROM and both bill switches on can
    leave the firmware's credit limits at zero even after CBV identification.
    Initialize the operator settings with the bill switches off before
    enabling them.

    Free Deal: Progressive defaults to off. With SW1:8 on and the factory
    link settings, the game reaches attract but shows "Please Set PROG. Type"
    and disables pay-in. The ASCI1 link controller is unemulated.
*/

#include "emu.h"

#include "sigmab88_bill.h"

#include "cpu/h16/hd641016.h"
#include "machine/74259.h"
#include "machine/i2cmem.h"
#include "machine/ticket.h"
#include "sound/dac.h"
#include "sound/ymopl.h"
#include "video/hd63484.h"

#include "emupal.h"
#include "screen.h"
#include "speaker.h"

#include "sigmab88.lh"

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
		, m_output_latch(*this, "latch%u", 0U)
		, m_deal_lamp(*this, "lamp_deal")
		, m_repeat_bet_lamp(*this, "lamp_repeat_bet")
		, m_bet_lamp(*this, "lamp_bet")
		, m_double_lamp(*this, "lamp_double")
		, m_collect_lamp(*this, "lamp_credit_play")
		, m_card_lamps(*this, "lamp_card%u", 1U)
		, m_lamps15_22(*this, "lamp%u", 15U)
		, m_lamps25_34(*this, "lamp%u", 25U)
		, m_lamp36(*this, "lamp36")
		, m_lamp39(*this, "lamp39")
		, m_tower_lamps(*this, "tower_lamp%u", 1U)
		, m_payout_lamp(*this, "lamp_payout")
		, m_meters(*this, "meter%u", 1U)
		, m_prog_signals(*this, "prog_signal%u", 1U)
		, m_coin_lockout(*this, "coin_lockout")
		, m_coin_divider(*this, "coin_divider")
		, m_handle_release(*this, "handle_release")
		, m_hopper_motor(*this, "hopper_motor")
		, m_hopper_brake(*this, "hopper_brake")
	{
	}

	void sigmab88(machine_config &config);
	void cool104(machine_config &config);
	void freedeal(machine_config &config);
	void init_cool104();
	void init_freedeal();
	int sda_r();
	ioport_value coin_sensors_r();
	int cc16_coin_r();
	DECLARE_INPUT_CHANGED_MEMBER(coin_inserted);

private:
	virtual void machine_start() override ATTR_COLD;
	virtual void machine_reset() override ATTR_COLD;

	void h16_map(address_map &map) ATTR_COLD;
	void hd63484_map(address_map &map) ATTR_COLD;
	void coin_lockout_w(int state);
	template <unsigned Index> void meter_w(int state);
	void hopper_motor_w(int state);
	TIMER_CALLBACK_MEMBER(coin_sensor_tick);
	void sda_w(u8 data);
	void sda_release_w(u8 data);
	void scl_w(u8 data);
	void dip_load_w(u8 data);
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
	required_device_array<hc259_device, 8> m_output_latch;
	output_finder<> m_deal_lamp;
	output_finder<> m_repeat_bet_lamp;
	output_finder<> m_bet_lamp;
	output_finder<> m_double_lamp;
	output_finder<> m_collect_lamp;
	output_finder<5> m_card_lamps;
	output_finder<8> m_lamps15_22;
	output_finder<10> m_lamps25_34;
	output_finder<> m_lamp36;
	output_finder<> m_lamp39;
	output_finder<3> m_tower_lamps;
	output_finder<> m_payout_lamp;
	output_finder<5> m_meters;
	output_finder<3> m_prog_signals;
	output_finder<> m_coin_lockout;
	output_finder<> m_coin_divider;
	output_finder<> m_handle_release;
	output_finder<> m_hopper_motor;
	output_finder<> m_hopper_brake;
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
	m_dac->write(0x80);
	m_sda = m_sda_released = true;
	m_eeprom->write_sda(1);
	m_eeprom->write_scl(1);
	m_dip_load = false;
	m_dip_shift = 0xffffffff;
}

void sigmab88_state::coin_lockout_w(int state)
{
	// Coin.Drv drives Q0 low while the chute is closed and high to accept coins.
	m_coin_lockout = state;
	machine().bookkeeping().coin_lockout_w(0, !state);
}

template <unsigned Index>
void sigmab88_state::meter_w(int state)
{
	m_meters[Index] = state;
	machine().bookkeeping().coin_counter_w(Index, state);
}

void sigmab88_state::hopper_motor_w(int state)
{
	m_hopper_motor = state;
	m_hopper->motor_w(state);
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

void sigmab88_state::dip_load_w(u8 data)
{
	// Dip_Get asserts parallel load with D0 low, then releases it before clocking.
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
	// In mode 11 the startup pens 01/02/06 are blue/red/yellow in the uploads
	// at 0x0000 and 0x1000. The untouched page at 0x0300 gives all blue.
	// Gameplay mode 10 needs the distinct pens 09/0a/0b/0d absent from page 0.
	// The 0x0100 and 0x0200 copies match there, so the exact page for mode 10
	// is inferred, as are the 00 and 01 selections.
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

int sigmab88_state::cc16_coin_r()
{
	// In CC16 mode Coin.Drv pairs a rising edge with the completed optical
	// sequence. Pulse for one sensor step while both beams are interrupted.
	return m_coin_phase == 2 && !BIT(m_dsw[0]->read(), 0);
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
	// Provisional revision nibbles keep Cool 104 on the B-88 firmware path.
	for (u32 address : { 0x104e00, 0x104e80, 0x104f00, 0x104f80 })
		map(address, address + 1).lr16(NAME([]() { return u16(0); }));
	map(0x105000, 0x105003).w("ymsnd", FUNC(ym3812_device::write)).umask16(0xff00);
	map(0x106000, 0x106001).w(m_dac, FUNC(dac_8bit_r2r_device::write)).umask16(0x00ff);
	// A1-A3 address the Q outputs and the low byte provides D0.
	map(0x107000, 0x10700f).w(m_output_latch[0], FUNC(hc259_device::write_d0)).umask16(0x00ff);
	map(0x107200, 0x10720f).w(m_output_latch[1], FUNC(hc259_device::write_d0)).umask16(0x00ff);
	map(0x107400, 0x10740f).w(m_output_latch[2], FUNC(hc259_device::write_d0)).umask16(0x00ff);
	map(0x107600, 0x10760f).w(m_output_latch[3], FUNC(hc259_device::write_d0)).umask16(0x00ff);
	// Cool 104's Lamp.Dsp describes these extension outputs. Physical
	// latch population, sharing and mirrors in the extension area are unknown.
	map(0x107800, 0x10780f).w(m_output_latch[4], FUNC(hc259_device::write_d0)).umask16(0x00ff);
	map(0x107880, 0x10788f).w(m_output_latch[5], FUNC(hc259_device::write_d0)).umask16(0x00ff);
	map(0x107900, 0x107903).w(m_output_latch[6], FUNC(hc259_device::write_d0)).umask16(0x00ff);
	// 107904-0b belong to the SG88 RTC fallback. B-88 decode is unknown.
	map(0x10790e, 0x10790f).w(FUNC(sigmab88_state::sda_release_w)).umask16(0x00ff);
	map(0x107a00, 0x107a01).unmapw(); // Kernel heartbeat
	// Crtc writes the high byte of its palette selector to 107A05 and the low byte to 107A07.
	map(0x107a04, 0x107a05).w(FUNC(sigmab88_state::palette_bank_w<1>));
	map(0x107a06, 0x107a07).w(FUNC(sigmab88_state::palette_bank_w<0>));
	map(0x107a08, 0x107a09).unmapw(); // Provisional volume-up control
	map(0x107a0a, 0x107a0b).w(FUNC(sigmab88_state::sda_w)).umask16(0x00ff);
	map(0x107a0c, 0x107a0d).w(FUNC(sigmab88_state::dip_load_w)).umask16(0x00ff);
	map(0x107a0e, 0x107a0f).w(FUNC(sigmab88_state::scl_w)).umask16(0x00ff);
	// Logical selects for the bill-validator controls and Lamp 36.
	map(0x107c00, 0x107c0f).w(m_output_latch[7], FUNC(hc259_device::write_d0)).umask16(0x00ff);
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
	PORT_BIT(0x2000, IP_ACTIVE_HIGH, IPT_CUSTOM) PORT_READ_LINE_MEMBER(FUNC(sigmab88_state::cc16_coin_r))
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
	PORT_DIPNAME(0x0001, 0x0001, "Coin Acceptor") PORT_DIPLOCATION("SW1:1")
	PORT_DIPSETTING(0x0001, "Mechanical")
	PORT_DIPSETTING(0x0000, "CC16")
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
	PORT_DIPNAME(0x0200, 0x0200, "Bill Acceptance") PORT_DIPLOCATION("SW1:10")
	PORT_DIPSETTING(0x0200, DEF_STR(Off))
	PORT_DIPSETTING(0x0000, DEF_STR(On))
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

	PORT_MODIFY("IN3")
	PORT_BIT(0x003f, IP_ACTIVE_HIGH, IPT_CUSTOM) PORT_CUSTOM_DEVICE_MEMBER("billvalidator", FUNC(b88_parallel_bill_device::status_r))
	PORT_BIT(0xffc0, IP_ACTIVE_LOW, IPT_UNKNOWN)

	PORT_MODIFY("IN4")
	PORT_BIT(0x003f, IP_ACTIVE_HIGH, IPT_CUSTOM) PORT_CUSTOM_DEVICE_MEMBER("billvalidator", FUNC(b88_parallel_bill_device::status_r))
	PORT_BIT(0xff80, IP_ACTIVE_LOW, IPT_UNKNOWN)

	PORT_MODIFY("DSW0")
	PORT_DIPUNKNOWN_DIPLOC(0x0002, 0x0002, "SW1:2")
	PORT_DIPUNKNOWN_DIPLOC(0x0004, 0x0004, "SW1:3")
	PORT_DIPNAME(0x4000, 0x4000, "Arrange Cards") PORT_DIPLOCATION("SW2:5")
	PORT_DIPSETTING(0x4000, DEF_STR(Yes))
	PORT_DIPSETTING(0x0000, DEF_STR(No))

	PORT_MODIFY("DSW1")
	PORT_DIPNAME(0x0002, 0x0002, "Colouring") PORT_DIPLOCATION("SW2:8")
	PORT_DIPSETTING(0x0002, "IM")
	PORT_DIPSETTING(0x0000, "Wide")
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
	// TODO: Trace the volume strobes at 107A08/0C and the attenuation circuit.
	// 107A0C is also used for DIP load. Use fixed gains in the meantime.
	YM3812(config, "ymsnd", XTAL(4'000'000)).add_route(ALL_OUTPUTS, "mono", 1.0);
	DAC_8BIT_R2R(config, m_dac, 0).add_route(ALL_OUTPUTS, "mono", 0.35);
	HOPPER(config, m_hopper, attotime::from_msec(75));

	HC259(config, m_output_latch[0]);
	m_output_latch[0]->q_out_cb<0>().set(FUNC(sigmab88_state::coin_lockout_w));
	m_output_latch[0]->q_out_cb<1>().set([this](int state) { m_coin_divider = state; });
	m_output_latch[0]->q_out_cb<2>().set([this](int state) { m_collect_lamp = state; });
	m_output_latch[0]->q_out_cb<3>().set([this](int state) { m_bet_lamp = state; });
	m_output_latch[0]->q_out_cb<4>().set([this](int state) { m_repeat_bet_lamp = state; });
	m_output_latch[0]->q_out_cb<5>().set([this](int state) { m_deal_lamp = state; });
	m_output_latch[0]->q_out_cb<6>().set([this](int state) { m_double_lamp = state; });
	m_output_latch[0]->q_out_cb<7>().set([this](int state) { m_card_lamps[0] = state; });

	HC259(config, m_output_latch[1]);
	m_output_latch[1]->q_out_cb<0>().set([this](int state) { m_card_lamps[1] = state; });
	m_output_latch[1]->q_out_cb<1>().set([this](int state) { m_card_lamps[2] = state; });
	m_output_latch[1]->q_out_cb<2>().set([this](int state) { m_card_lamps[3] = state; });
	m_output_latch[1]->q_out_cb<3>().set([this](int state) { m_card_lamps[4] = state; });
	m_output_latch[1]->q_out_cb<4>().set([this](int state) { m_payout_lamp = state; });
	m_output_latch[1]->q_out_cb<5>().set(FUNC(sigmab88_state::meter_w<1>));
	m_output_latch[1]->q_out_cb<6>().set(FUNC(sigmab88_state::meter_w<3>));
	m_output_latch[1]->q_out_cb<7>().set(FUNC(sigmab88_state::meter_w<2>));

	HC259(config, m_output_latch[2]);
	m_output_latch[2]->q_out_cb<0>().set(FUNC(sigmab88_state::meter_w<4>));
	m_output_latch[2]->q_out_cb<1>().set(FUNC(sigmab88_state::meter_w<0>));
	m_output_latch[2]->q_out_cb<2>().set([this](int state) { m_handle_release = state; });
	m_output_latch[2]->q_out_cb<3>().set([this](int state) { m_lamp39 = state; });
	m_output_latch[2]->q_out_cb<4>().set([this](int state) { m_hopper_brake = state; });
	m_output_latch[2]->q_out_cb<5>().set(FUNC(sigmab88_state::hopper_motor_w));
	m_output_latch[2]->q_out_cb<6>().set([this](int state) { m_tower_lamps[1] = state; });
	m_output_latch[2]->q_out_cb<7>().set([this](int state) { m_tower_lamps[0] = state; });

	HC259(config, m_output_latch[3]);
	m_output_latch[3]->q_out_cb<0>().set([this](int state) { m_tower_lamps[2] = state; });
	m_output_latch[3]->q_out_cb<1>().set([this](int state) { m_prog_signals[0] = state; });
	m_output_latch[3]->q_out_cb<2>().set([this](int state) { m_prog_signals[1] = state; });
	m_output_latch[3]->q_out_cb<3>().set([this](int state) { m_prog_signals[2] = state; });
	// Signal.Dsp also lists Q4/Q5, and Sds.Drv uses Q6/Q7. Their loads are unknown.

	// Only the firmware's logical selects are known for these extensions.
	HC259(config, m_output_latch[4]).parallel_out_cb().set([this](u8 data)
	{
		for (unsigned bit = 0; bit < 8; ++bit)
			m_lamps15_22[bit] = BIT(data, bit);
	});
	HC259(config, m_output_latch[5]).parallel_out_cb().set([this](u8 data)
	{
		for (unsigned bit = 0; bit < 8; ++bit)
			m_lamps25_34[bit] = BIT(data, bit);
	});
	HC259(config, m_output_latch[6]);
	m_output_latch[6]->q_out_cb<0>().set([this](int state) { m_lamps25_34[8] = state; });
	m_output_latch[6]->q_out_cb<1>().set([this](int state) { m_lamps25_34[9] = state; });
	HC259(config, m_output_latch[7]).q_out_cb<5>().set([this](int state) { m_lamp36 = state; });

	SPEAKER(config, "mono").front_center();
}

void sigmab88_state::cool104(machine_config &config)
{
	sigmab88(config);

	// Only TXD and RXD have been identified for the CBV link.
	auto &validator(RS232_PORT(config, "billvalidator",
			[](device_slot_interface &slot) { slot.option_add("cbv", B88_CBV); }, nullptr));
	m_maincpu->asci_txd_cb<0>().set(validator, FUNC(rs232_port_device::write_txd));
	validator.rxd_handler().set(m_maincpu, FUNC(hd641016_device::asci_rxd_w<0>));
}

void sigmab88_state::freedeal(machine_config &config)
{
	sigmab88(config);

	auto &validator(B88_PARALLEL_BILL(config, "billvalidator", 0));
	// Normally the firmware reads 104610. Its alternate 104600 read path
	// strobes Q6/Q7. Both selects see the same validator lines here.
	m_output_latch[7]->q_out_cb<0>().set(validator, FUNC(b88_parallel_bill_device::reset_w));
	m_output_latch[7]->q_out_cb<1>().set(validator, FUNC(b88_parallel_bill_device::enable_w));
	m_output_latch[7]->q_out_cb<2>().set(validator, FUNC(b88_parallel_bill_device::return_w));
	m_output_latch[7]->q_out_cb<3>().set(validator, FUNC(b88_parallel_bill_device::stack_w));
}

ROM_START( cool104 )
	ROM_REGION(0x80000, "maincpu", 0)
	ROM_LOAD16_BYTE("wwp2080-7213-1.bin", 0x00000, 0x40000, CRC(95b4b518) SHA1(1ac64131508999a5206a5b3e3efbc965419eb247)) // IC86
	ROM_LOAD16_BYTE("wwp2080-7213-2.bin", 0x00001, 0x40000, CRC(3489277d) SHA1(c51e165d6382f9b709f4b0070a5a43aa519cb0d6)) // IC87

	ROM_REGION16_BE(0x100000, "data", 0)
	ROM_LOAD16_BYTE("grp0301-010-1.bin", 0x00000, 0x80000, CRC(fc00a817) SHA1(30f9d6ce9091e35e341cc6e57765f97453aa863f)) // IC96
	ROM_LOAD16_BYTE("grp0301-010-2.bin", 0x00001, 0x80000, CRC(a5b19862) SHA1(6552bcd481ba807c66c1b20f6809dbd4d886183a)) // IC97

	ROM_REGION(0x117, "plds", 0)
	ROM_LOAD( "palce16v8.ic66", 0x000, 0x117, NO_DUMP )
ROM_END

ROM_START( freedeal )
	ROM_REGION(0x80000, "maincpu", 0)
	ROM_LOAD16_BYTE("wwp2047-1712-1.bin", 0x00000, 0x40000, CRC(da552ce7) SHA1(d09902d8fcb8cbd908df97d3a265ea8b185e4963)) // IC86
	ROM_LOAD16_BYTE("wwp2047-1712-2.bin", 0x00001, 0x40000, CRC(322020e7) SHA1(640c0d24e17424cad68f00a5df293d8bbbc30309)) // IC87

	ROM_REGION16_BE(0x100000, "data", 0)
	ROM_LOAD16_BYTE("grp8001-010-1.bin", 0x00000, 0x80000, CRC(5071d33d) SHA1(3adf92cfc322e3636ce3587ca86c7848f2cb49ca)) // IC96
	ROM_LOAD16_BYTE("grp8001-010-2.bin", 0x00001, 0x80000, CRC(09913d97) SHA1(ab77d220a477be9b677bc1c101876b0e7d3596f9)) // IC97

	ROM_REGION(0x117, "plds", 0)
	ROM_LOAD( "palce16v8.ic66", 0x000, 0x117, NO_DUMP )
ROM_END

} // anonymous namespace

GAMEL( 1997, cool104,  0,        cool104,  sigmab88, sigmab88_state, init_cool104,  ROT0, "Sigma", "Cool 104", MACHINE_NOT_WORKING | MACHINE_IMPERFECT_SOUND, layout_sigmab88 )
GAMEL( 1997, freedeal, 0,        freedeal, freedeal, sigmab88_state, init_freedeal, ROT0, "Sigma", "Free Deal Twin Jokers Progressive", MACHINE_NOT_WORKING, layout_sigmab88 )
