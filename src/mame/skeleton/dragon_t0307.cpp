// license:BSD-3-Clause
// copyright-holders:

/*
Dragon video slot medal games on the T0307-B PCB

Furaijin (風雷神), Ninja Shot

Main components:
IC1        Toshiba TMP92CM22FG (TLCS-900/H1, 32 KB internal RAM)
IC2-1      29LV800 program ROM
IC6        M24C01 serial EEPROM
IC22       LaboProject "SAMURAI FORCE" IT5412 video chip
IC23, IC24 2x Micron MT48LC16M16A2-75 SDRAM (for the IT5412)
IC25-IC32  8x MSP55LV128 graphics ROMs (IC29-IC31 not populated on Ninja Shot)
IC65       potted WE300 security module (marked "WE 300B 1J2" on Furaijin, "1K2" on Ninja Shot)
IC66       27C010 EPROM with the WE300 program (encrypted)
IC67       32 KB SRAM (for the WE300)
IC72       TI TL16C554A quad UART
IC79, IC80 2x AX31102 sound chips (marked "AS-1")
IC81, IC82 2x 26L6420 sample ROMs
SW1-SW3    3x 8-DIP banks
J2         jumper, selects VGA or SVGA video clock
T0204-A    plug-in board with battery-backed NEC D442000 SRAM (not present on the Ninja Shot PCB)

XTALs:
X1  9.8304 MHz (main CPU)
X2 20.0000 MHz (IT5412?)
X3 31.5000 MHz (VGA pixel clock)
X4 40.0000 MHz (SVGA pixel clock)
X5 12.2880 MHz (WE300)
X6 33.8688 MHz (AX31102)

The program talks to the WE300 through UART channel 3 at 9600 baud, 8N1. At boot it sends
F0 'S' '1' plus two check bytes and expects F0 'S' '2', a 32-byte string starting with
"HENOHENOMOHEJI" and two check bytes. Without that it stops with "ROM TYPE IS UN-MATCH".

TODO:
- add a TMP92CM22 core. The TMP94C241 used in its place shares the CPU family and the vector
  location, but has different on-chip peripherals and interrupt vectors.
- everything else: IT5412 video, AX31102 sound, UART, RTC, WE300 simulation, inputs and outputs
*/

#include "emu.h"

#include "cpu/tlcs900/tmp94c241.h"

#include "screen.h"
#include "speaker.h"


namespace {

class dragon_t0307_state : public driver_device
{
public:
	dragon_t0307_state(const machine_config &mconfig, device_type type, const char *tag)
		: driver_device(mconfig, type, tag)
		, m_maincpu(*this, "maincpu")
		, m_screen(*this, "screen")
	{ }

	void furaijin(machine_config &config) ATTR_COLD;
	void ninjashot(machine_config &config) ATTR_COLD;

private:
	required_device<cpu_device> m_maincpu;
	required_device<screen_device> m_screen;

	uint32_t screen_update(screen_device &screen, bitmap_rgb32 &bitmap, const rectangle &cliprect);

	void program_map(address_map &map) ATTR_COLD;
};


uint32_t dragon_t0307_state::screen_update(screen_device &screen, bitmap_rgb32 &bitmap, const rectangle &cliprect)
{
	bitmap.fill(rgb_t::black(), cliprect);

	return 0;
}


/*
Not mapped yet:
200000-20003f  TL16C554A, four channels 16 bytes apart
200200-20020f  RTC (MSM6242 style)
200300-20030f  output latches (writes)
400000-41ffff  IT5412, registers at 41fc00
*/
void dragon_t0307_state::program_map(address_map &map)
{
	map(0x0010e8, 0x0010e8).lr8(NAME([] () -> uint8_t { return 0x20; })); // TMP92CM22 PLL control, bit 5 = locked
	map(0x002000, 0x009fff).ram(); // TMP92CM22 internal RAM
	map(0x200300, 0x200301).umask16(0x00ff).portr("IN0");
	map(0x200300, 0x200301).umask16(0xff00).portr("IN1");
	map(0x200302, 0x200303).umask16(0x00ff).portr("IN2");
	map(0x200302, 0x200303).umask16(0xff00).portr("IN3");
	map(0x200304, 0x200305).umask16(0x00ff).portr("IN4");
	map(0x200304, 0x200305).umask16(0xff00).portr("IN5");
	map(0x200308, 0x200309).umask16(0x00ff).portr("SW1");
	map(0x200308, 0x200309).umask16(0xff00).portr("SW2");
	map(0x20030a, 0x20030b).umask16(0x00ff).portr("SW3");
	map(0x500000, 0x53ffff).ram(); // TODO: battery-backed on Furaijin, location of the RAM on Ninja Shot unknown
	map(0xf00000, 0xffffff).rom().region("maincpu", 0);
}


static INPUT_PORTS_START( dragon_t0307 )
	PORT_START("IN0")
	PORT_BIT( 0xff, IP_ACTIVE_LOW, IPT_UNKNOWN )

	PORT_START("IN1")
	PORT_BIT( 0xff, IP_ACTIVE_LOW, IPT_UNKNOWN )

	PORT_START("IN2")
	PORT_BIT( 0xff, IP_ACTIVE_LOW, IPT_UNKNOWN )

	PORT_START("IN3")
	PORT_BIT( 0xff, IP_ACTIVE_LOW, IPT_UNKNOWN )

	PORT_START("IN4")
	PORT_BIT( 0xff, IP_ACTIVE_LOW, IPT_UNKNOWN )

	PORT_START("IN5")
	PORT_BIT( 0xff, IP_ACTIVE_LOW, IPT_UNKNOWN )

	PORT_START("SW1")
	PORT_DIPUNKNOWN_DIPLOC( 0x01, 0x01, "SW1:1" )
	PORT_DIPUNKNOWN_DIPLOC( 0x02, 0x02, "SW1:2" )
	PORT_DIPUNKNOWN_DIPLOC( 0x04, 0x04, "SW1:3" )
	PORT_DIPUNKNOWN_DIPLOC( 0x08, 0x08, "SW1:4" )
	PORT_DIPUNKNOWN_DIPLOC( 0x10, 0x10, "SW1:5" )
	PORT_DIPUNKNOWN_DIPLOC( 0x20, 0x20, "SW1:6" )
	PORT_DIPUNKNOWN_DIPLOC( 0x40, 0x40, "SW1:7" )
	PORT_DIPUNKNOWN_DIPLOC( 0x80, 0x80, "SW1:8" )

	PORT_START("SW2")
	PORT_DIPUNKNOWN_DIPLOC( 0x01, 0x01, "SW2:1" )
	PORT_DIPUNKNOWN_DIPLOC( 0x02, 0x02, "SW2:2" )
	PORT_DIPUNKNOWN_DIPLOC( 0x04, 0x04, "SW2:3" )
	PORT_DIPUNKNOWN_DIPLOC( 0x08, 0x08, "SW2:4" )
	PORT_DIPUNKNOWN_DIPLOC( 0x10, 0x10, "SW2:5" )
	PORT_DIPUNKNOWN_DIPLOC( 0x20, 0x20, "SW2:6" )
	PORT_DIPUNKNOWN_DIPLOC( 0x40, 0x40, "SW2:7" )
	PORT_DIPUNKNOWN_DIPLOC( 0x80, 0x80, "SW2:8" )

	PORT_START("SW3")
	PORT_DIPUNKNOWN_DIPLOC( 0x01, 0x01, "SW3:1" )
	PORT_DIPUNKNOWN_DIPLOC( 0x02, 0x02, "SW3:2" )
	PORT_DIPUNKNOWN_DIPLOC( 0x04, 0x04, "SW3:3" )
	PORT_DIPUNKNOWN_DIPLOC( 0x08, 0x08, "SW3:4" )
	PORT_DIPUNKNOWN_DIPLOC( 0x10, 0x10, "SW3:5" )
	PORT_DIPUNKNOWN_DIPLOC( 0x20, 0x20, "SW3:6" )
	PORT_DIPUNKNOWN_DIPLOC( 0x40, 0x40, "SW3:7" )
	PORT_DIPUNKNOWN_DIPLOC( 0x80, 0x80, "SW3:8" )
INPUT_PORTS_END


void dragon_t0307_state::furaijin(machine_config &config)
{
	TMP94C241(config, m_maincpu, 9.8304_MHz_XTAL * 2); // actually TMP92CM22FG, clock multiplied by the internal PLL
	m_maincpu->set_addrmap(AS_PROGRAM, &dragon_t0307_state::program_map);

	SCREEN(config, m_screen);
	m_screen->set_refresh_hz(60); // TODO: timing is programmed through the IT5412
	m_screen->set_size(640, 480);
	m_screen->set_visarea_full();
	m_screen->set_screen_update(FUNC(dragon_t0307_state::screen_update));

	SPEAKER(config, "speaker", 2).front(); // TODO: 2x AX31102 (33.8688 MHz XTAL), actual channel count unknown
}

void dragon_t0307_state::ninjashot(machine_config &config)
{
	furaijin(config);

	m_screen->set_size(800, 600);
	m_screen->set_visarea_full();
}


ROM_START( furaijin )
	ROM_REGION( 0x100000, "maincpu", 0 )
	ROM_LOAD( "furaijin_r05_jpn-am_bank_v9_03_9199.ic2-1", 0x000000, 0x100000, CRC(ab09b7bd) SHA1(d1814eab567b13ef4dc87484c3998f08288e4b43) )

	ROM_REGION( 0x8000000, "cgrom", 0 )
	ROM_LOAD( "furaijin_r5_jpn_chr-01_f2c2.ic25",          0x0000000, 0x1000000, CRC(67bc8e4c) SHA1(17c5013597159ef517304a14c31cf2362d55390e) )
	ROM_LOAD( "furaijin_r5_jpn_chr-02_07a2.ic26",          0x1000000, 0x1000000, CRC(10d32bfc) SHA1(24e6c11c9c3a2bc6b8ef6805594ad1ce6ed2a021) )
	ROM_LOAD( "furaijin_r5_jpn_chr-03_e8f9.ic27",          0x2000000, 0x1000000, BAD_DUMP CRC(5fe2aedb) SHA1(9d88d0385aa93bdbe305ce61246f519e7cc4432e) ) // byte sum is 0xe979, label says 0xe8f9, probably one bad bit
	ROM_LOAD( "furaijin_r5_jpn_chr-04_25a8.ic28",          0x3000000, 0x1000000, CRC(2682da52) SHA1(a8005caf0da716fec72afdb46f4dd1863b5ea415) )
	ROM_LOAD( "furaijin_r5_jpn_chr-05_d22f.ic29",          0x4000000, 0x1000000, CRC(0372178c) SHA1(e12cd6be7a28fd616333d5f33689dd6942779eac) )
	ROM_LOAD( "furaijin_r5_jpn_chr-06_9451.ic30",          0x5000000, 0x1000000, CRC(1439bea0) SHA1(929665ff754822d62e3ad028dededb8ddcb4f728) )
	ROM_LOAD( "dragon_reel_jpn_d-up_com_chr-07_9788.ic31", 0x6000000, 0x1000000, CRC(57663d14) SHA1(1f5ec084dff9d966b603aad4bbc5b9df197e1dd1) )
	ROM_LOAD( "dragon_ascii_jpn_chr-08_4858.ic32",         0x7000000, 0x1000000, CRC(4666975d) SHA1(9d3c8ddb4f57b6b868a7bc0c87450365a34999da) )

	ROM_REGION( 0x800000, "sound1", 0 )
	ROM_LOAD( "furaijin-5_15_jpn_sound-1_9385.ic81", 0x000000, 0x800000, CRC(955ad455) SHA1(ed89336b25bd81c2d607faaf5c1e3227407096d2) )

	ROM_REGION( 0x800000, "sound2", 0 )
	ROM_LOAD( "dragon_reel_jpn_d-up_com_sound-2_9491.ic82", 0x000000, 0x800000, CRC(3749e378) SHA1(67a9df5305c8ea208d1b827c51505d96f0e7a5f3) )

	ROM_REGION( 0x20000, "we300", 0 ) // encrypted
	ROM_LOAD( "eps_bank_ver_1_00_a928.ic66", 0x00000, 0x20000, CRC(32300499) SHA1(a84a2195ab720d7852b7e4c52cb0d77c25b6a723) ) // 32 KB repeated four times

	ROM_REGION( 0x80, "eeprom", 0 )
	ROM_LOAD( "m24c01.ic6", 0x00, 0x80, CRC(652d544c) SHA1(cd5bd20e9a0f22d7367cc169e2844a02751c7c91) ) // blank
ROM_END

ROM_START( ninjashot )
	ROM_REGION( 0x100000, "maincpu", 0 )
	ROM_LOAD( "ninja_shot_jpn-am_bank_v_9_02_c442.ic2-1", 0x000000, 0x100000, CRC(ce6bd9c2) SHA1(7722ab471b13dc83c38fa96fe1a859d79eab4692) )

	ROM_REGION( 0x8000000, "cgrom", ROMREGION_ERASEFF )
	ROM_LOAD( "ninja_shot_jpn_chr-01_83e4.ic25",   0x0000000, 0x1000000, CRC(708f8c5e) SHA1(b177ab68418fb142643e6671efe8556b495eb11d) )
	ROM_LOAD( "ninja_shot_jpn_chr-02_1fc4.ic26",   0x1000000, 0x1000000, CRC(5e70709e) SHA1(1c32b4af39885c69de338be693dccbda60f25b32) )
	ROM_LOAD( "ninja_shot_jpn_chr-03_86b1.ic27",   0x2000000, 0x1000000, CRC(5b24acec) SHA1(a860adbf4dbeb1cf3269b59a1869e2f1a6dda45c) )
	ROM_LOAD( "ninja_shot_jpn_chr-04_9159.ic28",   0x3000000, 0x1000000, CRC(d4d9c6c5) SHA1(e17d476d05db1c096e4e70e0db374c4696ff2d84) )
	// IC29-IC31 not populated, the CG ROM test expects them to read as 0xffff
	ROM_LOAD( "dragon_ascii_jpn_chr-08_4858.ic32", 0x7000000, 0x1000000, CRC(4666975d) SHA1(9d3c8ddb4f57b6b868a7bc0c87450365a34999da) )

	ROM_REGION( 0x800000, "sound1", 0 )
	ROM_LOAD( "ninja_shot_jpn_sound_da3c.ic81", 0x000000, 0x800000, CRC(6aa5cd71) SHA1(47a9f2d286343f06a74bfc70424b4dcbb95942a6) )

	ROM_REGION( 0x800000, "sound2", 0 )
	ROM_LOAD( "ninja_shot_jpn_sound_da3c.ic82", 0x000000, 0x800000, CRC(6aa5cd71) SHA1(47a9f2d286343f06a74bfc70424b4dcbb95942a6) ) // same contents as IC81

	ROM_REGION( 0x20000, "we300", 0 ) // encrypted
	ROM_LOAD( "eps_bank_ver_1_00_a928.ic66", 0x00000, 0x20000, CRC(32300499) SHA1(a84a2195ab720d7852b7e4c52cb0d77c25b6a723) ) // 32 KB repeated four times

	ROM_REGION( 0x80, "eeprom", 0 )
	ROM_LOAD( "m24c01.ic6", 0x00, 0x80, CRC(652d544c) SHA1(cd5bd20e9a0f22d7367cc169e2844a02751c7c91) ) // blank
ROM_END

} // anonymous namespace


GAME( 200?, furaijin,  0, furaijin,  dragon_t0307, dragon_t0307_state, empty_init, ROT0, "Dragon", "Furaijin (Japan, R05, Ver. 9.03)", MACHINE_NO_SOUND | MACHINE_NOT_WORKING )
GAME( 200?, ninjashot, 0, ninjashot, dragon_t0307, dragon_t0307_state, empty_init, ROT0, "Dragon", "Ninja Shot (Japan, Ver. 9.02)",    MACHINE_NO_SOUND | MACHINE_NOT_WORKING )
