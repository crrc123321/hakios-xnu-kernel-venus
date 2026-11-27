
#include "venus_cs35_power.h"
#ifndef REDWOOD_VENUS_BENCH_POWER_BUILD
#define REDWOOD_VENUS_BENCH_POWER_BUILD 1
#endif
static struct {
	bool owned, reset_asserted;
	volatile bool cancelled;
	unsigned prepared, released, running;
	uint32_t state[2], pll[2];
} venus_digital;

#define speaker_i2c_bus i2c_gpio
#define i2c_start       i2c_gpio_start
#define i2c_write       i2c_gpio_write
#define i2c_read        i2c_gpio_read
#define i2c_stop        i2c_gpio_stop
#define level           i2c_gpio_level
#define bus_take        i2c_gpio_take
#define bus_give_back   i2c_gpio_give_back
#define us              hakios_us

static bool
venus_cs35_bus_finish(struct speaker_i2c_bus *bus)
{
	i2c_stop(bus);
	bus_give_back(bus);
	if (rd(GPIO_CFG(bus->sda)) != bus->found_cfg[0] || rd(GPIO_CFG(bus->scl)) != bus->found_cfg[1] ||
	    (rd(GPIO_IO(bus->sda)) & 2) != (bus->found_io[0] & 2) || (rd(GPIO_IO(bus->scl)) & 2) != (bus->found_io[1] & 2)) {
		say("venus cs35: I2C pins did not restore\n");
		return false;
	}
	return true;
}

/* CS35L41 uses a four-byte, big-endian register pointer followed by a repeated START. */
static bool
venus_cs35_read_once(uint8_t address, uint32_t reg, uint8_t *data, uint32_t length, bool *bus_busy)
{
	struct speaker_i2c_bus bus = { .sda = 36, .scl = 37 };
	bool answered;

	*bus_busy = false;
	if (!bus_take(&bus)) {
		*bus_busy = true;
		return false;
	}
	i2c_start(&bus);
	answered = i2c_write(&bus, (uint8_t)(address << 1));
	for (int shift = 24; shift >= 0 && answered; shift -= 8) {
		answered = i2c_write(&bus, (uint8_t)(reg >> shift));
	}
	if (answered) {
		i2c_start(&bus);
		answered = i2c_write(&bus, (uint8_t)(address << 1 | 1));
	}
	if (answered) {
		for (uint32_t i = 0; i < length; i++) {
			data[i] = i2c_read(&bus, i + 1 != length);
		}
	}
	if (!venus_cs35_bus_finish(&bus)) {
		return false;
	}
	return answered;
}

static bool
venus_cs35_read(uint8_t address, uint32_t reg, uint8_t *data, uint32_t length)
{
	bool bus_busy = false;

	for (int attempt = 0; attempt < 3; attempt++) {
		if (venus_cs35_read_once(address, reg, data, length, &bus_busy)) {
			return true;
		}
		if (attempt + 1 < 3) {
			spin_us(100);
		}
	}
	if (bus_busy) {
		say("venus cs35: GPIO36/37 bus did not idle high\n");
	} else {
		say("venus cs35: 0x%02x I2C NACK reading %#x\n", address, reg);
	}
	return false;
}

static bool
venus_cs35_register_read(uint8_t address, uint32_t reg, uint32_t *value)
{
	uint8_t bytes[4];

	if (!venus_cs35_read(address, reg, bytes, sizeof(bytes))) {
		return false;
	}
	*value = (uint32_t)bytes[0] << 24 | (uint32_t)bytes[1] << 16 | (uint32_t)bytes[2] << 8 | bytes[3];
	return true;
}

/* Only the boost ceiling and a HALO stop can be written by this diagnostic. */
#define VENUS_CS35_HALO_CORE_CTRL 0x02bc1000u
#define VENUS_CS35_BOOST_PEAK_REG 0x3808u
#define VENUS_CS35_BOOST_PEAK_MASK 0x7fu
#define VENUS_CS35_BOOST_PEAK_STOCK 0x40u /* Venus DT: 4000 mA inductor peak setting */

static bool
venus_cs35_write(uint8_t address, uint32_t reg, const uint8_t *data, uint32_t length)
{
	struct speaker_i2c_bus bus = { .sda = 36, .scl = 37 };

	if (!bus_take(&bus)) {
		return false;
	}
	i2c_start(&bus);
	bool answered = i2c_write(&bus, (uint8_t)(address << 1));
	for (int shift = 24; shift >= 0 && answered; shift -= 8) {
		answered = i2c_write(&bus, (uint8_t)(reg >> shift));
	}
	for (uint32_t i = 0; i < length && answered; i++) {
		answered = i2c_write(&bus, data[i]);
	}
	return venus_cs35_bus_finish(&bus) && answered;
}

static bool
venus_cs35_control_write(uint8_t address, uint32_t reg, uint32_t value)
{
	uint8_t bytes[] = { value >> 24, value >> 16, value >> 8, value };

	return (reg == VENUS_CS35_BOOST_PEAK_REG || (reg == VENUS_CS35_HALO_CORE_CTRL && value == 0)) &&
	       venus_cs35_write(address, reg, bytes, sizeof(bytes));
}

/* The stock Venus probe checks OTP_BOOT_DONE and OTP_BOOT_ERR in these IRQ registers. */
#define VENUS_CS35_IRQ_STATUS1 0x10010u
#define VENUS_CS35_IRQ_STATUS3 0x10018u
#define VENUS_CS35_IRQ_STATUS4 0x1001cu
#define VENUS_CS35_OTP_BOOT_DONE 0x2u
#define VENUS_CS35_OTP_BOOT_ERR 0x80000000u

static bool
venus_cs35_check_otp(uint8_t address)
{
	uint32_t irq1, irq3, irq4, core;

	if (!venus_cs35_register_read(address, VENUS_CS35_IRQ_STATUS3, &irq3) ||
	    !venus_cs35_register_read(address, VENUS_CS35_IRQ_STATUS4, &irq4) ||
	    !venus_cs35_register_read(address, VENUS_CS35_IRQ_STATUS1, &irq1) ||
	    !venus_cs35_register_read(address, VENUS_CS35_HALO_CORE_CTRL, &core)) {
		return false;
	}
	bool ready = (irq4 & VENUS_CS35_OTP_BOOT_DONE) != 0 && (irq3 & VENUS_CS35_OTP_BOOT_ERR) == 0;

	say("venus cs35: 0x%02x OTP %s irq1=%#x irq3=%#x irq4=%#x HALO core=%#x\n",
	    address, ready ? "ready" : "unavailable", irq1, irq3, irq4, core);
	return ready;
}

/* Snapshot boost settings without changing the converter or clearing faults. */
static bool
venus_cs35_check_boost(uint8_t address, bool cap_boost)
{
	uint32_t peak, ramp, coeff, slope;

	if (!venus_cs35_register_read(address, VENUS_CS35_BOOST_PEAK_REG, &peak) ||
	    !venus_cs35_register_read(address, 0x380c, &ramp) ||
	    !venus_cs35_register_read(address, 0x3810, &coeff) ||
	    !venus_cs35_register_read(address, 0x3814, &slope)) {
		return false;
	}
	say("venus cs35: 0x%02x boost peak=%#x ramp=%#x coeff=%#x slope=%#x\n",
	    address, peak, ramp, coeff, slope);
	if (!cap_boost) {
		return true;
	}
	uint32_t power, readback;
	uint32_t expected = peak;

	if (!venus_cs35_register_read(address, 0x2014, &power) || (power & 1) != 0) {
		return false;
	}
	if ((peak & VENUS_CS35_BOOST_PEAK_MASK) > VENUS_CS35_BOOST_PEAK_STOCK) {
		expected = (peak & ~VENUS_CS35_BOOST_PEAK_MASK) | VENUS_CS35_BOOST_PEAK_STOCK;
		if (!venus_cs35_control_write(address, VENUS_CS35_BOOST_PEAK_REG, expected)) {
			return false;
		}
	}
	if (!venus_cs35_register_read(address, VENUS_CS35_BOOST_PEAK_REG, &readback) ||
	    readback != expected ||
	    !venus_cs35_register_read(address, 0x2014, &power) || (power & 1) != 0) {
		return false;
	}
	say("venus cs35: 0x%02x boost peak %#x -> %#x, GLOBAL_EN clear\n", address, peak, readback);
	return true;
}

/* Check the firmware memory apertures with HALO stopped and the output disabled. */
static bool
venus_cs35_halo_preflight(uint8_t address)
{
	uint32_t power, core, xm, ym, pm, coeff;
	uint32_t coeff_reg = address == 0x40 ? 0x03401480u : 0x034014d0u;

	if (!venus_cs35_register_read(address, 0x2014, &power) || (power & 1) != 0 ||
	    !venus_cs35_control_write(address, VENUS_CS35_HALO_CORE_CTRL, 0) ||
	    !venus_cs35_register_read(address, VENUS_CS35_HALO_CORE_CTRL, &core) || core != 0 ||
	    !venus_cs35_register_read(address, 0x02000000u, &xm) ||
	    !venus_cs35_register_read(address, 0x02c00000u, &ym) ||
	    !venus_cs35_register_read(address, 0x03800000u, &pm) ||
	    !venus_cs35_register_read(address, coeff_reg, &coeff) ||
	    !venus_cs35_register_read(address, 0x2014, &power) || (power & 1) != 0) {
		say("venus cs35: 0x%02x HALO stop or memory aperture check failed\n", address);
		return false;
	}
	say("venus cs35: 0x%02x HALO stopped, memory XM=%#x YM=%#x PM=%#x coeff=%#x GLOBAL_EN clear\n",
	    address, xm, ym, pm, coeff);
	return true;
}

static bool
venus_cs35_halo_stopped(uint8_t address)
{
	uint32_t power, core;

	return venus_cs35_register_read(address, 0x2014, &power) && (power & 1) == 0 &&
	       venus_cs35_register_read(address, VENUS_CS35_HALO_CORE_CTRL, &core) && core == 0;
}

static bool
venus_cs35_write_word_verified(uint8_t address, uint32_t reg, uint32_t word)
{
	uint8_t bytes[] = { word >> 24, word >> 16, word >> 8, word };
	uint32_t value = 0;
	bool wrote = venus_cs35_write(address, reg, bytes, sizeof(bytes));
	bool read = wrote && venus_cs35_register_read(address, reg, &value);
	if (!read || value != word)
		say("venus cs35: 0x%02x register verify reg=%#x expected=%#x actual=%#x wrote=%u read=%u\n",
		    address,reg,word,value,wrote,read);
	return read && value == word;
}

static bool
venus_cs35_stage_rates(uint8_t address)
{
	static const uint32_t first[] = { 0x02b80080u, 0x02b80280u };

	for (unsigned block = 0; block < sizeof(first) / sizeof(first[0]); block++) {
		for (unsigned slot = 0; slot < 8; slot++) {
			uint32_t reg = first[block] + 8 * slot;
			uint32_t rate;

			if (!venus_cs35_register_read(address, reg, &rate) ||
			    !venus_cs35_write_word_verified(address, reg, (rate & ~0x1fu) | 1u)) {
				say("venus cs35: 0x%02x HALO rate readback failed at reg=%#x\n", address, reg);
				return false;
			}
		}
	}
	say("venus cs35: 0x%02x HALO eight RX and eight TX rate fields verified\n", address);
	return venus_cs35_halo_stopped(address);
}

static bool
venus_cs35_stage_calibration(uint8_t address)
{
	/* The stock HALO ID and CSPL algorithm table are in unpacked XM. */
	static const struct {
		uint32_t reg, value;
	} identity[] = {
		{ 0x0280000cu, 0x400a4u },
		{ 0x02800010u, 0x0d00u },
		{ 0x02800024u, 1 },
		{ 0x02800028u, 0xcdu },
		{ 0x0280002cu, 0x1d2100u },
		{ 0x02800030u, 0x94u },
	};
	/* This unit has no per-device persist calibration. Use its Android defaults. */
	static const struct {
		uint32_t reg, value;
	} calibration[] = {
		{ 0x0280026cu, 0x20c8u }, /* CAL_R */
		{ 0x02800274u, 1 },      /* CAL_STATUS */
		{ 0x02800278u, 0x20c9u }, /* CAL_CHECKSUM */
	};
	uint32_t value;

	if (!venus_cs35_halo_stopped(address)) {
		return false;
	}
	for (unsigned i = 0; i < sizeof(identity) / sizeof(identity[0]); i++) {
		if (!venus_cs35_register_read(address, identity[i].reg, &value)) {
			return false;
		}
		if (value != identity[i].value) {
			say("venus cs35: 0x%02x HALO identity reg=%#x got=%#x expected=%#x\n",
			    address, identity[i].reg, value, identity[i].value);
			return false;
		}
	}
	for (unsigned i = 0; i < sizeof(calibration) / sizeof(calibration[0]); i++) {
		if (!venus_cs35_write_word_verified(address, calibration[i].reg, calibration[i].value)) {
			say("venus cs35: 0x%02x HALO calibration readback failed at reg=%#x\n",
			    address, calibration[i].reg);
			return false;
		}
	}
	if (!venus_cs35_halo_stopped(address)) {
		return false;
	}
	say("venus cs35: 0x%02x HALO FW 0x400a4 v0.13.0, CSPL 0xcd, default calibration verified\n", address);
	return true;
}

static bool
venus_cs35_stage_image(uint8_t address, const struct hakios_cs35_image *image)
{
	/* End addresses are exclusive. Keep packed transfers aligned to complete groups. */
	static const struct {
		uint32_t start, end, alignment;
	} windows[] = {
		{ 0x02000000u, 0x02002ff4u, 12 },
		{ 0x02c00000u, 0x02c017f4u, 12 },
		{ 0x03400000u, 0x03401ff8u, 4 },
		{ 0x03800000u, 0x03804fecu, 20 },
	};
	uint8_t readback[60]; /* Multiple of every window's transfer alignment. */

	if (image->count != sizeof(image->regions) / sizeof(image->regions[0])) {
		return false;
	}
	for (unsigned i = 0; i < image->count; i++) {
		const struct hakios_cs35_region *region = &image->regions[i];
		bool bounded = false;

		for (unsigned j = 0; j < sizeof(windows) / sizeof(windows[0]); j++) {
			if (region->reg >= windows[j].start && region->reg < windows[j].end &&
			    region->length <= windows[j].end - region->reg &&
			    (region->reg - windows[j].start) % windows[j].alignment == 0 &&
			    region->length % windows[j].alignment == 0) {
				bounded = true;
				break;
			}
		}
		if (!bounded || region->data == NULL || region->length == 0 || !venus_cs35_halo_stopped(address)) {
			return false;
		}
		for (uint32_t offset = 0; offset < region->length; ) {
			if (venus_digital.owned && venus_digital.cancelled) return false;
			uint32_t length = MIN((uint32_t)sizeof(readback), region->length - offset);
			uint32_t reg = region->reg + offset;
			const uint8_t *data = region->data + offset;

			if (!venus_cs35_write(address, reg, data, length) ||
			    !venus_cs35_read(address, reg, readback, length) ||
			    memcmp(data, readback, length) != 0) {
				say("venus cs35: 0x%02x HALO write/readback failed at reg=%#x bytes=%u\n", address, reg, length);
				return false;
			}
			offset += length;
		}
		say("venus cs35: 0x%02x HALO staged reg=%#x bytes=%u, readback matched\n",
		    address, region->reg, region->length);
	}
	return venus_cs35_halo_stopped(address);
}

/* Match the Venus driver's SRAM-bank layout and restrict HALO's register windows. */
static bool
venus_cs35_halo_mpu(uint8_t address)
{
	static const uint32_t closed_windows[] = {
		0x43008, 0x4300c, 0x43014, 0x43018, 0x4301c,
		0x43020, 0x43024, 0x4302c, 0x43030, 0x43034,
		0x43038, 0x4303c, 0x43044, 0x43048, 0x4304c,
		0x43050, 0x43054, 0x4305c,
	};
	const uint32_t base = 0x02b80000u, lock = base + 0x43140u;
	const uint8_t key1[] = { 0, 0, 0x55, 0x55 }, key2[] = { 0, 0, 0xaa, 0xaa }, zero[4] = { 0 };
	uint32_t xm, ym, xbank, ybank;

	if (!venus_cs35_register_read(address, 0x025e0010u, &xm) || xm != 0x1000 ||
	    !venus_cs35_register_read(address, 0x025e0018u, &ym) || ym != 0x800 ||
	    !venus_cs35_register_read(address, 0x025e0038u, &xbank) || xbank != 0x800 ||
	    !venus_cs35_register_read(address, 0x025e003cu, &ybank) || ybank != 0x800) {
		say("venus cs35: 0x%02x HALO SRAM layout check failed\n", address);
		return false;
	}
	bool ready = venus_cs35_write(address, lock, key1, sizeof(key1)) &&
	    venus_cs35_write(address, lock, key2, sizeof(key2)) &&
	    venus_cs35_write_word_verified(address, base + 0x43000u, 3) &&
	    venus_cs35_write_word_verified(address, base + 0x43004u, 1);
	for (unsigned i = 0; ready && i < sizeof(closed_windows) / sizeof(closed_windows[0]); i++) {
		ready = venus_cs35_write_word_verified(address, base + closed_windows[i], 0);
	}
	/* The key register is distinct from the bank masks. Always attempt to relock. */
	return venus_cs35_write(address, lock, zero, sizeof(zero)) && ready;
}

static bool
venus_cs35_halo_outputs_off(uint8_t address)
{
	uint32_t power, blocks, irq;

	return venus_cs35_register_read(address, 0x2014, &power) && (power & 1) == 0 &&
	       venus_cs35_register_read(address, 0x2018, &blocks) && (blocks & 0x31u) == 0 &&
	       venus_cs35_register_read(address, VENUS_CS35_IRQ_STATUS1, &irq) && (irq & 0x800281c0u) == 0;
}

enum venus_cs35_cspl_command {
	VENUS_CS35_CSPL_PAUSE = 1,
	VENUS_CS35_CSPL_RESUME = 2,
};

static bool venus_output_command_allowed(uint8_t address);

/* Use the vendor's IRQ2 mailbox route and require a fresh IRQ1 acknowledgement. */
static bool
venus_cs35_cspl_command(uint8_t address, enum venus_cs35_cspl_command command)
{
	const uint32_t irq1_status2 = 0x10014u, irq2_status2 = 0x10814u, irq2_mask2 = 0x10914u;
	const uint32_t ack_bit = 0x00200000u, route_bit = 0x00100000u;
	const uint8_t ack_bytes[4] = { 0, 0x20, 0, 0 }, route_bytes[4] = { 0, 0x10, 0, 0 };
	const uint8_t request[4] = { 0, 0, 0, command };
	uint32_t expected = command == VENUS_CS35_CSPL_PAUSE ? 1u : 0u;
	uint32_t mask, irq = 0, mailbox = UINT32_MAX;
	bool acknowledged = false;

	if (!venus_output_command_allowed(address) ||
	    !venus_cs35_register_read(address, irq2_mask2, &mask)) {
		return false;
	}
	if (venus_cs35_write(address, irq2_status2, route_bytes, sizeof(route_bytes)) &&
	    venus_cs35_write(address, irq1_status2, ack_bytes, sizeof(ack_bytes)) &&
	    venus_cs35_register_read(address, irq1_status2, &irq) && (irq & ack_bit) == 0 &&
	    venus_cs35_write_word_verified(address, irq2_mask2, mask & ~route_bit) &&
	    venus_cs35_write(address, 0x13020u, request, sizeof(request))) {
		for (unsigned attempt = 0; attempt < 5; attempt++) {
			spin_us(1000);
			if (!venus_output_command_allowed(address) ||
			    !venus_cs35_register_read(address, irq1_status2, &irq)) {
				break;
			}
			if ((irq & ack_bit) != 0) {
				acknowledged = venus_cs35_register_read(address, 0x13004u, &mailbox) && mailbox == expected;
				break;
			}
		}
	}
	bool cleared = venus_cs35_write(address, irq1_status2, ack_bytes, sizeof(ack_bytes));
	bool restored = venus_cs35_write_word_verified(address, irq2_mask2, mask);

	say("venus cs35: 0x%02x CSPL %s ack=%#x mailbox=%#x mask %s\n",
	    address, command == VENUS_CS35_CSPL_PAUSE ? "PAUSE" : "RESUME",
	    irq & ack_bit, mailbox, restored ? "restored" : "not restored");
	return acknowledged && cleared && restored && venus_output_command_allowed(address);
}

static bool venus_cs35_restore_reset(unsigned reset);
static bool venus_cs35_bench_reset_attempted;

static bool
venus_cs35_bench_power_requested(void)
{
	uint32_t enable = 0;

	return PE_parse_boot_argn("adsp_venus_afe_bench_power", &enable, sizeof(enable)) && enable == 1;
}

static bool venus_cs35_tdm_pll(uint8_t address, uint32_t state_reg, const struct hakios_cs35_live_pcm *live);

/* Stock wm_halo_clear_stream_arb (vendor module fbf8..fd18), before core EN.
 * Clear boot-ROM stream descriptors so firmware can construct its 96k multirate graph. */
/* Vendor writes FC; this silicon reads TX/RX descriptor reset as 3C.
 * Check the implemented low six bits instead of reserved upper bits. */
static bool
venus_cs35_arb_disable_stream(uint8_t address, uint32_t reg)
{
    const uint8_t bytes[4]={0,0,0,0xfc};
    uint32_t value=0;
    bool ready=venus_cs35_write(address,reg,bytes,sizeof(bytes)) &&
        venus_cs35_register_read(address,reg,&value) && (value&0x3fu)==0x3cu;
    if (!ready) say("venus cs35: 0x%02x arbiter disable reg=%#x got=%#x failed\n",address,reg,value);
    return ready;
}

/* INTPCTL_IRQ_FLUSH is an action register: vendor writes24 ones, readback is zero. */
static bool
venus_cs35_arb_flush_irq(uint8_t address)
{
    const uint8_t flush[4]={0,0xff,0xff,0xff};
    uint32_t value;
    return venus_cs35_write(address,0x02bc6020u,flush,sizeof(flush)) &&
        venus_cs35_register_read(address,0x02bc6020u,&value) && value==0;
}

static bool
venus_cs35_halo_clear_stream_arb(uint8_t address)
{
    if (!venus_cs35_halo_stopped(address) || !venus_cs35_halo_outputs_off(address)) return false;
    for (unsigned i=0; i<6; i++) {
        uint32_t reg=0x02bc5000u+16*i, value;
        if (!venus_cs35_register_read(address,reg,&value) ||
            !venus_cs35_write_word_verified(address,reg,value&~1u)) return false;
    }
    for (unsigned i=0; i<6; i++) {
        for (unsigned word=0; word<3; word++)
            if (!venus_cs35_write_word_verified(address,0x02bc5000u+16*i+4*word,0)) return false;
    }
    for (unsigned i=0; i<8; i++) {
        if (!venus_cs35_arb_disable_stream(address,0x02bc5200u+8*i) ||
            !venus_cs35_arb_disable_stream(address,0x02bc5400u+8*i) ||
            !venus_cs35_arb_disable_stream(address,0x02bc5600u+16*i) ||
            !venus_cs35_write_word_verified(address,0x02bc5604u+16*i,0)) return false;
    }
    bool ready=venus_cs35_arb_flush_irq(address) &&
        venus_cs35_halo_stopped(address) && venus_cs35_halo_outputs_off(address);
    say("venus cs35: 0x%02x stock stream arbiter clear %s\n",address,ready?"verified":"failed");
    return ready;
}

static bool venus_cs35_tdm_receive(uint8_t address);

/* The firmware latches GLOBAL_FS at its first boot, not on a later PLL handoff. */
static bool
venus_cs35_halo_rate_verified(uint8_t address, uint32_t state_reg)
{
    uint32_t fs=0, frames=0, rate=0, bands=0;
    bool ready=venus_cs35_register_read(address,0x2c0cu,&fs) && (fs&0x1fu)==4 &&
        venus_cs35_register_read(address,state_reg+8,&frames) && frames==64 &&
        venus_cs35_register_read(address,state_reg+28,&rate) && rate==96000 &&
        venus_cs35_register_read(address,state_reg+32,&bands) && bands==2;
    say("venus cs35: 0x%02x HALO sample clock global=%u, firmware=%u, block=%u, bands=%u %s\n",
        address,fs&0x1fu,rate,frames,bands,ready?"verified":"failed");
    return ready;
}

/* Run only the DSP, with both output enables and the boost mode cleared. */
static bool
venus_cs35_halo_run_test(uint8_t address, bool check_tdm, const struct hakios_cs35_live_pcm *live)
{
	uint32_t blocks, xm_base, state = 0, heartbeat = 0, mailbox = 0, error = 0;
	bool ready = false;

	if (!venus_cs35_halo_stopped(address) ||
	    !venus_cs35_register_read(address, 0x2018, &blocks) ||
	    !venus_cs35_write_word_verified(address, 0x2018, blocks & ~0x31u) ||
	    !venus_cs35_halo_outputs_off(address) ||
	    !venus_cs35_register_read(address, 0x02800014u, &xm_base) ||
	    xm_base < 0x11 || xm_base >= 0x1000 - 1 ||
	    !venus_cs35_halo_clear_stream_arb(address) ||
	    !venus_cs35_halo_mpu(address) ||
	    (check_tdm && !venus_cs35_tdm_receive(address))) {
		say("venus cs35: 0x%02x HALO execution prerequisites failed\n", address);
		return false;
	}
	uint32_t state_reg = 0x02800000u + 4 * xm_base;

	if (venus_cs35_register_read(address, state_reg, &state) && state != 2 &&
	    venus_cs35_write_word_verified(address, VENUS_CS35_HALO_CORE_CTRL, 1)) {
		for (unsigned attempt = 0; attempt < 8; attempt++) {
			if (!venus_cs35_halo_outputs_off(address) ||
			    !venus_cs35_register_read(address, state_reg, &state)) {
				break;
			}
			if (state == 2) {
				ready = venus_cs35_register_read(address, state_reg + 4, &heartbeat) &&
				    venus_cs35_register_read(address, 0x00013004u, &mailbox) && mailbox <= 1 &&
				    venus_cs35_register_read(address, 0x0280025cu, &error) && error == 0 &&
				    (!check_tdm || venus_cs35_halo_rate_verified(address,state_reg)) &&
				    venus_cs35_cspl_command(address, VENUS_CS35_CSPL_PAUSE);
				break;
			}
			spin_us(2000);
		}
	}
	if (ready && check_tdm) {
		ready = venus_cs35_tdm_pll(address, state_reg, live);
	}
	if (ready && venus_digital.owned && !venus_digital.cancelled) {
		unsigned index = address == 0x40 ? 0 : 1;
		venus_digital.state[index] = state_reg;
		venus_digital.prepared |= 1u << index;
		say("venus cs35: 0x%02x digital HALO retained paused, state reg=%#x\n", address, state_reg);
		return true;
	}
	if (address == 0x40 && venus_cs35_bench_power_requested() && venus_cs35_bench_reset_attempted) {
		return false; /* No I2C cleanup after an emergency reset, even if its readback failed. */
	}
	bool stopped = venus_cs35_control_write(address, VENUS_CS35_HALO_CORE_CTRL, 0) &&
	    venus_cs35_halo_stopped(address) && venus_cs35_halo_outputs_off(address);

	say("venus cs35: 0x%02x HALO state=%#x heartbeat=%#x mailbox=%#x error=%#x, execution %s, stop %s\n",
	    address, state, heartbeat, mailbox, error, ready ? "verified" : "unconfirmed",
	    stopped ? "verified" : "unconfirmed");
	return ready && stopped;
}

#define VENUS_CS35_DIG_VOL 0x6000u
#define VENUS_CS35_DIG_VOL_MASK (0x7ffu << 3)
#define VENUS_CS35_DIG_VOL_MUTE (0x4cfu << 3)
#define VENUS_CS35_GAIN 0x6c04u
#define VENUS_CS35_PCM_GAIN_MASK 0x3e0u

static bool
venus_cs35_mute_verified(uint8_t address)
{
	uint32_t volume, gain;

	return venus_cs35_register_read(address, VENUS_CS35_DIG_VOL, &volume) &&
	       (volume & VENUS_CS35_DIG_VOL_MASK) == VENUS_CS35_DIG_VOL_MUTE &&
	       venus_cs35_register_read(address, VENUS_CS35_GAIN, &gain) &&
	       (gain & VENUS_CS35_PCM_GAIN_MASK) == 0;
}

/* Configure the codec's TDM receive side. Feedback transmitters stay disabled. */
static bool
venus_cs35_tdm_receive(uint8_t address)
{
	uint32_t slot = address == 0x40 ? 1 : 0;
    uint32_t stock_routes = 1;
    PE_parse_boot_argn("venus_output_stock_routes",&stock_routes,sizeof(stock_routes));
	const struct {
		uint32_t reg, mask, value;
	} fields[] = {
		{ VENUS_CS35_DIG_VOL, VENUS_CS35_DIG_VOL_MASK, VENUS_CS35_DIG_VOL_MUTE },
		{ VENUS_CS35_GAIN, VENUS_CS35_PCM_GAIN_MASK, 0 },
		{ 0x2c0c, 0x1f, 4 },                              /* global sample rate: 96 kHz */
		{ 0x4808, 0xffff0755u, 0x20200000u },              /* 32-bit slots, DSP_A, clock consumer */
		{ 0x4840, 0x3f, 24 },                             /* receive sample width */
		{ 0x4820, 0x3f3f, slot | ((slot ^ 1u) << 8) },    /* RX1 = this amp's slot */
		{ 0x4c00, 0x7f, 0x32 },                          /* protected DSP feeds DAC */
		{ 0x4c40, 0x7f, 8 },                             /* ASP RX1 feeds DSP */
		{ 0x4c44, 0x7f, 8 },
		{ 0x4800, 0x3000f, 0x10000 },                     /* RX1 only */
	};
	if (!venus_cs35_halo_outputs_off(address)) {
		return false;
	}
	for (unsigned i = 0; i < sizeof(fields) / sizeof(fields[0]); i++) {
		uint32_t value;
		if (!venus_cs35_register_read(address, fields[i].reg, &value) ||
		    !venus_cs35_write_word_verified(address, fields[i].reg,
		        (value & ~fields[i].mask) | fields[i].value)) {
			say("venus cs35: 0x%02x TDM RX setup failed at reg=%#x\n", address, fields[i].reg);
			return false;
		}
	}
    if (stock_routes==1) {
        /* Active Android readback; unused slots tri-state, TX1/2 occupy separate slots0/1. */
        const struct {uint32_t reg,mask,value;} stock[] = {
            {0x480cu,3u,3u},
            {0x4810u,0x3f3fu,0x0100u},
            {0x4820u,0x3f3fu,slot | ((address==0x40?4u:2u)<<8)},
            {0x4c20u,0x7fu,address==0x40?0u:0x32u},
            {0x4c24u,0x7fu,address==0x40?0x32u:0u},
            {0x4c44u,0x7fu,address==0x40?8u:0u},
            {0x4c50u,0x7fu,0x28u},
            {0x6404u,0xffffffffu,0x0200530eu},
            {0x4800u,0x3000fu,address==0x40?0x10002u:0x10001u},
        };
        for(unsigned i=0;i<sizeof(stock)/sizeof(stock[0]);i++) {
            uint32_t value;
            if (!venus_cs35_register_read(address,stock[i].reg,&value) ||
                !venus_cs35_write_word_verified(address,stock[i].reg,
                    (value&~stock[i].mask)|stock[i].value)) return false;
        }
        if (address==0x42 && !venus_cs35_write_word_verified(address,0x028006a8u,1)) return false;
        say("venus cs35: 0x%02x Android signal routes verified, separate TX slots and VP monitor enabled\n",address);
    }
	if (!venus_cs35_mute_verified(address) || !venus_cs35_halo_outputs_off(address)) {
		return false;
	}
	say("venus cs35: 0x%02x TDM RX slot %u, 96 kHz 24-in-32 verified, PCM mute and minimum gain confirmed\n",
	    address, slot);
	return true;
}

/* During the paused handoff, any lost prerequisite ends the probe immediately. */
static bool
venus_cs35_watch_paused(uint8_t address, uint32_t state_reg)
{
	uint32_t inject = 0;
	PE_parse_boot_argn("adsp_venus_afe_test_clock_loss", &inject, sizeof(inject));
	for (unsigned i = 0; i < 4; i++) {
		uint32_t state, error, mailbox, irq, peak;

		if (!venus_cs35_halo_outputs_off(address) || !venus_cs35_mute_verified(address) ||
		    !venus_cs35_register_read(address, 0x10098u, &irq) ||
		    !venus_cs35_register_read(address, state_reg, &state) || state != 2 ||
		    !venus_cs35_register_read(address, 0x0280025cu, &error) || error != 0 ||
		    !venus_cs35_register_read(address, 0x13004u, &mailbox) || mailbox != 1 ||
		    !venus_cs35_register_read(address, VENUS_CS35_BOOST_PEAK_REG, &peak) ||
		    (peak & VENUS_CS35_BOOST_PEAK_MASK) > VENUS_CS35_BOOST_PEAK_STOCK) {
			say("venus cs35: 0x%02x paused safety check failed at poll %u\n", address, i + 1);
			return false;
		}
		if (inject == 1 && address == 0x42 && i == 1) {
			irq &= ~2u;
			say("venus cs35: 0x42 injected PLL unlock observation\n");
		}
		if ((irq & 2u) == 0) {
			say("venus cs35: 0x%02x paused safety check lost PLL lock at poll %u\n", address, i + 1);
			return false;
		}
		spin_us(2000);
	}
	say("venus cs35: 0x%02x paused safety check passed (4 polls)\n", address);
	return true;
}

static bool
venus_cs35_runtime_safe(uint8_t address, uint32_t state_reg, uint32_t expected_mailbox)
{
	uint32_t irq, state, error, mailbox, peak;

	return tlmm != 0 && (address == 0x40 || address == 0x42) &&
	       state_reg >= 0x02800044u && state_reg < 0x02803ffcu && (state_reg & 3u) == 0 &&
	       venus_cs35_halo_outputs_off(address) && venus_cs35_mute_verified(address) &&
	       venus_cs35_register_read(address, 0x10098u, &irq) && (irq & 2u) != 0 &&
	       venus_cs35_register_read(address, state_reg, &state) && state == 2 &&
	       venus_cs35_register_read(address, 0x0280025cu, &error) && error == 0 &&
	       venus_cs35_register_read(address, 0x13004u, &mailbox) && mailbox == expected_mailbox &&
	       venus_cs35_register_read(address, VENUS_CS35_BOOST_PEAK_REG, &peak) &&
	       (peak & VENUS_CS35_BOOST_PEAK_MASK) <= VENUS_CS35_BOOST_PEAK_STOCK;
}

bool
hakios_speaker_cs35_live_safe(uint8_t address, uint32_t state_reg)
{
	return venus_cs35_runtime_safe(address, state_reg, 0);
}

/* Exercise the digital protection mailbox while the output and boost remain inhibited. */
static bool
venus_cs35_test_cspl_cycle(uint8_t address, uint32_t state_reg, const struct hakios_cs35_live_pcm *live)
{
	uint32_t enable = 0;

	if (live == NULL && (!PE_parse_boot_argn("adsp_venus_afe_test_cspl_cycle", &enable, sizeof(enable)) || enable != 1)) {
		return true;
	}
	bool resumed = venus_cs35_cspl_command(address, VENUS_CS35_CSPL_RESUME) &&
	    hakios_speaker_cs35_live_safe(address, state_reg);
	bool transferred = resumed && (live == NULL || live->transfer(live->context, address, state_reg));
	if (transferred && live != NULL) {
		transferred = hakios_speaker_cs35_live_safe(address, state_reg);
	}
	/* Send PAUSE even if a RESUME acknowledgement was missed. The caller also stops HALO. */
	bool paused = venus_cs35_cspl_command(address, VENUS_CS35_CSPL_PAUSE);
	say("venus cs35: 0x%02x output-inhibited CSPL cycle %s\n", address, transferred && paused ? "passed" : "failed");
	return transferred && paused;
}

/* Clear stale power-transition events before handing a muted path to a bench test. */
static bool
venus_cs35_bench_preflight(uint8_t address)
{
	const uint32_t power_events = 0x01800000u; /* PUP_DONE and PDN_DONE, W1C */
	const uint8_t clear_events[] = { 0x01, 0x80, 0, 0 };
	uint32_t requested = 0, before, after;

	if (!PE_parse_boot_argn("adsp_venus_afe_bench_preflight", &requested, sizeof(requested)) || requested != 1) {
		return true;
	}
	if (!venus_cs35_halo_outputs_off(address) ||
	    !venus_cs35_register_read(address, VENUS_CS35_IRQ_STATUS1, &before) ||
	    !venus_cs35_write(address, VENUS_CS35_IRQ_STATUS1, clear_events, sizeof(clear_events)) ||
	    !venus_cs35_register_read(address, VENUS_CS35_IRQ_STATUS1, &after) ||
	    (after & power_events) != 0 || !venus_cs35_halo_outputs_off(address)) {
		say("venus cs35: 0x%02x muted bench preflight failed\n", address);
		return false;
	}
	say("venus cs35: 0x%02x muted bench preflight passed, PUP/PDN flags %#x -> %#x\n",
	    address, before & power_events, after & power_events);
	return true;
}

/* The actual Venus DT/module and Android readback: 1 uH, 15 uF,
 * 4000 mA inductor peak, class-H selected. No converter/gain increase. */
static bool
venus_cs35_stock_boost_verified(uint8_t address)
{
	static const struct { uint32_t reg, mask, value; } stock[] = {
		{ 0x3800u, 0xffu, 0 }, { 0x3804u, 3u, 1 },
		{ 0x3808u, 0x7fu, 0x40u }, { 0x380cu, 0xffffffffu, 3 },
		{ 0x3810u, 0xffffu, 0x2424u }, { 0x3814u, 0xffffu, 0x7500u },
	};
	for (unsigned i = 0; i < sizeof(stock) / sizeof(stock[0]); i++) {
		uint32_t value;
		if (!venus_cs35_register_read(address, stock[i].reg, &value) ||
		    (value & stock[i].mask) != stock[i].value) {
			say("venus cs35: 0x%02x stock boost mismatch at %#x\n", address, stock[i].reg);
			return false;
		}
	}
	return true;
}

struct venus_cs35_bench_context {
	uint32_t state_reg;
};

static bool
venus_cs35_bench_read(__unused void *context, uint32_t reg, uint32_t *value)
{
	return venus_cs35_register_read(0x40, reg, value);
}

static bool
venus_cs35_bench_write(__unused void *context, uint32_t reg, uint32_t value)
{
	uint8_t bytes[] = { value >> 24, value >> 16, value >> 8, value };

	return venus_cs35_write(0x40, reg, bytes, sizeof(bytes));
}

static bool
venus_cs35_bench_guard(void *context)
{
	const struct venus_cs35_bench_context *bench = context;
	uint32_t irq, state, mailbox, error, peak;

	return level(15) && !level(42) && venus_cs35_mute_verified(0x40) &&
	       venus_cs35_register_read(0x40, VENUS_CS35_IRQ_STATUS1, &irq) &&
	       (irq & VENUS_CS35_POWER_FAULTS) == 0 &&
	       venus_cs35_register_read(0x40, 0x10098u, &irq) && (irq & 2u) != 0 &&
	       venus_cs35_register_read(0x40, bench->state_reg, &state) && state == 2 &&
	       venus_cs35_register_read(0x40, 0x13004u, &mailbox) && mailbox == 1 &&
	       venus_cs35_register_read(0x40, 0x0280025cu, &error) && error == 0 &&
	       venus_cs35_register_read(0x40, VENUS_CS35_BOOST_PEAK_REG, &peak) &&
	       (peak & VENUS_CS35_BOOST_PEAK_MASK) <= VENUS_CS35_BOOST_PEAK_STOCK;
}

static bool
venus_cs35_bench_reset(__unused void *context)
{
	venus_cs35_bench_reset_attempted = true;
	return venus_cs35_restore_reset(15);
}

static uint64_t
venus_cs35_bench_now(__unused void *context)
{
	uint64_t ns;

	absolutetime_to_nanoseconds(mach_absolute_time(), &ns);
	return ns / 1000;
}

static void
venus_cs35_bench_delay(__unused void *context)
{
	spin_us(1000);
}

static enum venus_cs35_power_result
venus_cs35_bench_cycle(uint32_t state_reg)
{
	uint32_t threshold;
	if (!venus_cs35_stock_boost_verified(0x40) ||
	    !venus_cs35_register_read(0x40, 0x4220u, &threshold) ||
	    !venus_cs35_write_word_verified(0x40, 0x4220u, (threshold & ~3u) | 3u)) {
		say("venus cs35: stock muted power prerequisites refused\n");
		return VENUS_CS35_POWER_REFUSED;
	}
	say("venus cs35: stock boost and temperature threshold verified before muted power cycle\n");
	struct venus_cs35_bench_context bench = { .state_reg = state_reg };
	const struct venus_cs35_power_io io = {
		.context = &bench, .read = venus_cs35_bench_read, .write = venus_cs35_bench_write,
		.guard = venus_cs35_bench_guard, .reset = venus_cs35_bench_reset,
		.now_us = venus_cs35_bench_now, .delay_ms = venus_cs35_bench_delay,
	};

	return venus_cs35_muted_power_cycle(&io);
}

/* Check the real TERT TDM BCLK at each amp, with output and boost disabled. */
static bool
venus_cs35_tdm_pll(uint8_t address, uint32_t state_reg, const struct hakios_cs35_live_pcm *live)
{
	const uint32_t pll = 0x2c04u, fields = 0x10fffu;
	static const uint32_t clock_steps[] = { 0xf70u, 0xf60u, 0x760u, 0x770u, 0x10770u };
	uint32_t blocks, saved, irq = 0;
	bool locked = false;

	if (state_reg == 0 &&
	    (!venus_cs35_control_write(address, VENUS_CS35_HALO_CORE_CTRL, 0) || !venus_cs35_halo_stopped(address))) {
		return false;
	}
	if (!venus_cs35_register_read(address, 0x2018u, &blocks) ||
	    !venus_cs35_write_word_verified(address, 0x2018u, blocks & ~0x31u) ||
	    !venus_cs35_halo_outputs_off(address) ||
	    !venus_cs35_register_read(address, pll, &saved)) {
		return false;
	}
	bool ready = state_reg == 0 || venus_cs35_tdm_receive(address);
	for (unsigned i = 0; ready && i < sizeof(clock_steps) / sizeof(clock_steps[0]); i++) {
		ready = venus_cs35_write_word_verified(address, pll, (saved & ~fields) | clock_steps[i]);
	}
	for (unsigned attempt = 0; ready && attempt < 8; attempt++) {
		if (!venus_cs35_halo_outputs_off(address) ||
		    !venus_cs35_register_read(address, 0x10098u, &irq)) {
			break;
		}
		if ((irq & 2) != 0) {
			locked = true;
			break;
		}
		spin_us(2000);
	}
	uint32_t state, error;
	bool verified = locked && (state_reg == 0 ||
	    (venus_cs35_register_read(address, state_reg, &state) && state == 2 &&
	     venus_cs35_register_read(address, 0x0280025cu, &error) && error == 0 &&
	     venus_cs35_cspl_command(address, VENUS_CS35_CSPL_PAUSE) && venus_cs35_test_cspl_cycle(address, state_reg, live) &&
	     venus_cs35_watch_paused(address, state_reg) && venus_cs35_bench_preflight(address)));
	if (state_reg != 0) {
		say("venus cs35: 0x%02x CSPL external clock handoff %s\n", address, verified ? "verified" : "failed");
	}
	if (verified && state_reg != 0 && address == 0x40 && venus_cs35_bench_power_requested()) {
		enum venus_cs35_power_result result = venus_cs35_bench_cycle(state_reg);
		say("venus cs35: 0x40 muted bench power result %u\n", result);
		if (result == VENUS_CS35_POWER_RESET || result == VENUS_CS35_POWER_RESET_FAILED) {
			return false;
		}
		verified = result == VENUS_CS35_POWER_OK;
	}
	if (verified && venus_digital.owned && !venus_digital.cancelled) {
		venus_digital.pll[address == 0x40 ? 0 : 1] = saved;
		return venus_cs35_halo_outputs_off(address);
	}
	bool restored = venus_cs35_write_word_verified(address, pll, saved);
	say("venus cs35: 0x%02x TDM BCLK PLL %s, raw IRQ3=%#x, PLL restore %s\n",
	    address, locked ? "locked" : "unconfirmed", irq, restored ? "verified" : "failed");
	return verified && restored && venus_cs35_halo_outputs_off(address);
}

/* OTP ID 8 uses the stock map 1, starting at word 2 bit 16. */
static bool
venus_cs35_apply_otp8(uint8_t address)
{
	static const struct {
		uint32_t reg;
		uint8_t shift, width;
	} trim[] = {
		{ 0x2030, 0, 4 },
		{ 0x2030, 7, 1 },
		{ 0x208c, 24, 6 },
		{ 0x2090, 14, 4 },
		{ 0x2090, 10, 4 },
		{ 0x300c, 11, 4 },
		{ 0x394c, 23, 2 },
		{ 0x3950, 0, 7 },
		{ 0x3950, 8, 7 },
		{ 0x3950, 16, 8 },
		{ 0x3950, 24, 8 },
		{ 0x3954, 0, 7 },
		{ 0x3954, 8, 7 },
		{ 0x3954, 16, 8 },
		{ 0x3954, 24, 8 },
		{ 0x3958, 0, 7 },
		{ 0x3958, 8, 7 },
		{ 0x3958, 16, 8 },
		{ 0x3958, 24, 8 },
		{ 0x395c, 0, 7 },
		{ 0x395c, 8, 7 },
		{ 0x395c, 16, 8 },
		{ 0x395c, 24, 8 },
		{ 0x416c, 0, 8 },
		{ 0x4160, 0, 7 },
		{ 0x416c, 8, 8 },
		{ 0x4160, 16, 10 },
		{ 0x416c, 16, 12 },
		{ 0x416c, 28, 1 },
		{ 0x4170, 0, 6 },
		{ 0x4170, 6, 1 },
		{ 0x4170, 8, 6 },
		{ 0x4170, 14, 1 },
		{ 0x4170, 16, 9 },
		{ 0x4360, 0, 5 },
		{ 0x4360, 6, 9 },
		{ 0x4448, 0, 8 },
		{ 0x4448, 8, 8 },
		{ 0x4448, 16, 8 },
		{ 0x4448, 24, 8 },
		{ 0x444c, 0, 3 },
		{ 0x6e30, 0, 5 },
		{ 0x6e30, 8, 5 },
		{ 0x6e30, 16, 5 },
		{ 0x6e30, 24, 5 },
		{ 0x6e34, 0, 5 },
		{ 0x6e34, 8, 5 },
		{ 0x6e34, 16, 5 },
		{ 0x6e34, 24, 5 },
		{ 0x6e38, 0, 5 },
		{ 0x6e38, 8, 5 },
		{ 0x6e38, 16, 5 },
		{ 0x6e38, 24, 5 },
		{ 0x6e3c, 0, 5 },
		{ 0x6e3c, 8, 5 },
		{ 0x6e3c, 16, 5 },
		{ 0x6e3c, 24, 5 },
		{ 0x6e40, 0, 5 },
		{ 0x6e40, 8, 5 },
		{ 0x6e40, 16, 5 },
		{ 0x6e40, 24, 5 },
		{ 0x6e44, 0, 5 },
		{ 0x6e48, 0, 10 },
		{ 0x6e48, 10, 10 },
		{ 0x6e48, 20, 10 },
		{ 0x6e4c, 0, 10 },
		{ 0x6e4c, 10, 10 },
		{ 0x6e4c, 20, 10 },
		{ 0x6e50, 0, 10 },
		{ 0x6e50, 10, 10 },
		{ 0x6e50, 20, 10 },
		{ 0x6e54, 0, 10 },
		{ 0x6e54, 10, 10 },
		{ 0x6e54, 20, 10 },
		{ 0x6e58, 0, 10 },
		{ 0x6e58, 10, 10 },
		{ 0x6e58, 20, 10 },
		{ 0x6e5c, 0, 10 },
		{ 0x6e5c, 10, 10 },
		{ 0x6e5c, 20, 10 },
		{ 0x6e60, 0, 10 },
		{ 0x6e60, 10, 10 },
		{ 0x6e60, 20, 10 },
		{ 0x6e64, 0, 10 },
		{ 0x7418, 7, 5 },
		{ 0x741c, 0, 5 },
		{ 0x741c, 11, 4 },
		{ 0x741c, 19, 4 },
		{ 0x7434, 17, 1 },
		{ 0x7434, 18, 7 },
		{ 0x7068, 0, 9 },
		{ 0x410c, 7, 1 },
		{ 0x400c, 0, 7 },
		{ 0x0000, 0, 1 },
		{ 0x17040, 0, 8 },
		{ 0x17040, 8, 8 },
		{ 0x17040, 16, 8 },
		{ 0x17040, 24, 8 },
		{ 0x17044, 0, 24 },
	};
	uint32_t words[32];
	uint32_t bit = 2 * 32 + 16;

	for (unsigned i = 0; i < sizeof(words) / sizeof(words[0]); i += 4) {
		uint8_t raw[16];
		if (!venus_cs35_read(address, 0x400u + 4 * i, raw, sizeof(raw))) {
			return false;
		}
		for (unsigned j = 0; j < 4; j++) {
			const uint8_t *b = raw + 4 * j;
			words[i + j] = (uint32_t)b[0] << 24 | (uint32_t)b[1] << 16 | (uint32_t)b[2] << 8 | b[3];
		}
	}
	unsigned applied = 0;
	for (unsigned i = 0; i < sizeof(trim) / sizeof(trim[0]); i++) {
		const uint32_t word = bit / 32, shift = bit % 32;
		const uint32_t mask = (1u << trim[i].width) - 1;
		uint64_t source = words[word];
		if (shift + trim[i].width > 32) {
			source |= (uint64_t)words[word + 1] << 32;
		}
		bit += trim[i].width;
		if (trim[i].reg == 0) {
			continue;
		}
		uint32_t old, value = ((uint32_t)(source >> shift) & mask) << trim[i].shift;
		uint32_t reg_mask = mask << trim[i].shift;
		if (!venus_cs35_register_read(address, trim[i].reg, &old) ||
		    !venus_cs35_write_word_verified(address, trim[i].reg, (old & ~reg_mask) | value)) {
			say("venus cs35: 0x%02x OTP trim readback failed at reg=%#x field %u\n",
			    address, trim[i].reg, i);
			return false;
		}
		applied++;
	}
	say("venus cs35: 0x%02x OTP ID 8 verified, %u volatile trim fields applied\n", address, applied);
	return true;
}

/* The B2 errata sequence extracted from the matching Venus Android module. */
static bool
venus_cs35_apply_b2_errata(uint8_t address)
{
	static const struct {
		uint32_t reg, value;
	} patch[] = {
		{ 0x4100, 0 }, { 0x4310, 0 }, { 0x4400, 0 }, { 0x381c, 0x51 },
		{ 0x02bc20e0, 0 }, { 0x02bc2020, 0 }, { 0x4854, 0x01010000 },
	};
	const uint32_t key_reg = 0x40;
	const uint8_t key1[4] = { 0, 0, 0x55, 0x55 }, key2[4] = { 0, 0, 0xaa, 0xaa };
	const uint8_t lock1[4] = { 0, 0, 0xcc, 0xcc }, lock2[4] = { 0, 0, 0x33, 0x33 };
	uint32_t blocks, otp_id;

	if (!venus_cs35_control_write(address, VENUS_CS35_HALO_CORE_CTRL, 0) ||
	    !venus_cs35_halo_stopped(address) ||
	    !venus_cs35_register_read(address, 0x2018u, &blocks) ||
	    !venus_cs35_write_word_verified(address, 0x2018u, blocks & ~0x31u) ||
	    !venus_cs35_halo_outputs_off(address) ||
	    !venus_cs35_register_read(address, 0x10u, &otp_id)) {
		return false;
	}
	bool ready = venus_cs35_write(address, key_reg, key1, sizeof(key1)) &&
	    venus_cs35_write(address, key_reg, key2, sizeof(key2));
	for (unsigned i = 0; ready && i < sizeof(patch) / sizeof(patch[0]); i++) {
		ready = venus_cs35_write_word_verified(address, patch[i].reg, patch[i].value);
		if (!ready) {
			say("venus cs35: 0x%02x B2 errata readback failed at reg=%#x\n", address, patch[i].reg);
		}
	}
	uint32_t apply_otp = 0;
	PE_parse_boot_argn("adsp_venus_afe_otp_trim", &apply_otp, sizeof(apply_otp));
	if (ready && (apply_otp == 1 || venus_digital.owned)) {
		ready = otp_id == 8 && venus_cs35_halo_outputs_off(address) && venus_cs35_apply_otp8(address);
	}
	/* Always attempt the complete lock sequence, even when a previous transfer failed. */
	bool first_lock = venus_cs35_write(address, key_reg, lock1, sizeof(lock1));
	bool second_lock = venus_cs35_write(address, key_reg, lock2, sizeof(lock2));

	ready = ready && first_lock && second_lock && venus_cs35_halo_stopped(address) &&
	    venus_cs35_halo_outputs_off(address);
	say("venus cs35: 0x%02x B2 errata %s, OTP ID=%#x, test key lock %s\n",
	    address, ready ? "verified" : "incomplete", otp_id, first_lock && second_lock ? "sent" : "failed");
	return ready;
}

/* The opt-in reset probe accepts only the bootloader's GPIO input with pull-down. */
#define VENUS_RESET_BOOT_CFG 1u

static bool
venus_cs35_restore_reset(unsigned reset)
{
	wr(GPIO_IO(reset), 0);
	wr(GPIO_CFG(reset), VENUS_RESET_BOOT_CFG);
	if (rd(GPIO_CFG(reset)) != VENUS_RESET_BOOT_CFG || (rd(GPIO_IO(reset)) & 3) != 0) {
		say("venus cs35: reset GPIO%u did not restore\n", reset);
		return false;
	}
	say("venus cs35: reset GPIO%u restored low\n", reset);
	return true;
}

/* Called only from the Venus boot diagnostic, before any audio path starts. */
static bool
venus_cs35_probe(bool release_reset, bool keep_primary, bool cap_boost, bool halo_preflight,
    const struct hakios_cs35_image *images, bool run_halo, bool check_tdm,
    const struct hakios_cs35_live_pcm *live)
{
	static const struct {
		uint8_t address;
		unsigned reset;
	} amps[] = { { 0x40, 15 }, { 0x42, 42 } };
	bool ready = true;
	bool primary_held_high = false;
	uint32_t b2_preflight = 0;
	PE_parse_boot_argn("adsp_venus_afe_b2_preflight", &b2_preflight, sizeof(b2_preflight));

	uint32_t apply_otp = 0;
	PE_parse_boot_argn("adsp_venus_afe_otp_trim", &apply_otp, sizeof(apply_otp));
	uint32_t bench_preflight = 0;
	PE_parse_boot_argn("adsp_venus_afe_bench_preflight", &bench_preflight, sizeof(bench_preflight));

	bool bench_power = venus_cs35_bench_power_requested();
	if (bench_power && (!REDWOOD_VENUS_BENCH_POWER_BUILD || bench_preflight != 1 || live == NULL)) {
		say("venus cs35: muted bench power refused before GPIO access\n");
		return false;
	}
	if ((bench_preflight == 1 && (apply_otp != 1 || !check_tdm || !run_halo)) ||
	    (apply_otp == 1 && b2_preflight != 1) || (b2_preflight == 1 && images == NULL) || tlmm != 0 || (keep_primary && !release_reset) || (cap_boost && !keep_primary) ||
	    (halo_preflight && !cap_boost) || (images != NULL && !halo_preflight) ||
	    (run_halo && images == NULL)) {
		return false;
	}
	venus_cs35_bench_reset_attempted = false;
	tlmm = ml_io_map_unmappable(TLMM_PHYS, TLMM_SIZE, VM_WIMG_IO);
	if (tlmm == 0) {
		return false;
	}
	say("venus cs35: GPIO36 cfg=%#x io=%#x, GPIO37 cfg=%#x io=%#x\n",
	    rd(GPIO_CFG(36)), rd(GPIO_IO(36)), rd(GPIO_CFG(37)), rd(GPIO_IO(37)));
	for (unsigned i = 0; i < sizeof(amps) / sizeof(amps[0]); i++) {
		uint8_t address = amps[i].address;
		unsigned reset = amps[i].reset;
		uint32_t cfg = rd(GPIO_CFG(reset)), io = rd(GPIO_IO(reset));
		uint32_t id, rev, power, power2;
		bool held = (io & 1) == 0;

		say("venus cs35: 0x%02x reset GPIO%u cfg=%#x io=%#x\n", address, reset, cfg, io);
		if (release_reset && (cfg != VENUS_RESET_BOOT_CFG || io != 0 ||
		    level(amps[1 - i].reset) != primary_held_high)) {
			say("venus cs35: unexpected reset pin state; stopped\n");
			ready = false;
			break;
		}
		if (held && !release_reset) {
			say("venus cs35: 0x%02x reset asserted; transaction skipped\n", address);
			ready = false;
			continue;
		}
		if (release_reset) {
			/* Both rails use dummy regulator handles in the Venus Android driver. */
			wr(GPIO_IO(reset), 0);
			wr(GPIO_CFG(reset), cfg | CFG_OUTPUT);
			spin_us(2000);
			wr(GPIO_IO(reset), 2);
			spin_us(20000);
		}
		bool reset_high = level(reset);
		if (!reset_high) {
			say("venus cs35: GPIO%u stayed low\n", reset);
		}
		bool valid = reset_high && venus_cs35_register_read(address, 0x2014, &power) &&
		    venus_cs35_register_read(address, 0x2018, &power2);
		if (valid) {
			say("venus cs35: 0x%02x pwr_ctrl1=%#x pwr_ctrl2=%#x\n", address, power, power2);
			/* PWR_CTRL2 can select blocks while PWR_CTRL1.GLOBAL_EN is clear. */
			valid = (power & 1) == 0 &&
			    venus_cs35_register_read(address, 0, &id) && venus_cs35_register_read(address, 4, &rev);
		}
		if (valid) {
			say("venus cs35: 0x%02x id=%#x rev=%#x global_en=%u pwr_ctrl2=%#x\n",
			    address, id, rev, power & 1, power2);
			valid = id == 0x35a40 && (rev & 0xff) == 0xb2 && venus_cs35_check_otp(address) &&
			    venus_cs35_check_boost(address, cap_boost) &&
			    (!halo_preflight || venus_cs35_halo_preflight(address)) &&
			    (b2_preflight != 1 || venus_cs35_apply_b2_errata(address)) &&
			    (images == NULL || (venus_cs35_stage_image(address, &images[i]) &&
			    venus_cs35_stage_calibration(address) && venus_cs35_stage_rates(address))) &&
			    (run_halo ? venus_cs35_halo_run_test(address, check_tdm, live) : (!check_tdm || venus_cs35_tdm_pll(address, 0, NULL)));
		}
		if (bench_power) {
			ready = venus_cs35_restore_reset(reset) && valid;
			break; /* First bench cycle is limited to the main speaker. */
		}
		if (release_reset) {
			if (i == 0 && keep_primary && valid) {
				primary_held_high = true;
				say("venus cs35: keeping 0x40 out of reset with GLOBAL_EN clear for 0x42 read\n");
			} else if (!venus_cs35_restore_reset(reset)) {
				ready = false;
				break;
			}
		}
		if (!valid) {
			say("venus cs35: 0x%02x identification or disabled-power check failed\n", address);
			ready = false;
			if (release_reset) {
				break;
			}
		}
	}
	if (primary_held_high) {
		uint32_t power;
		if (ready) {
			ready = venus_cs35_register_read(amps[0].address, 0x2014, &power) && (power & 1) == 0;
			say("venus cs35: 0x40 final GLOBAL_EN check %s\n", ready ? "passed" : "failed");
		}
		ready = venus_cs35_restore_reset(amps[0].reset) && ready;
	}
	ml_io_unmap(tlmm, TLMM_SIZE);
	tlmm = 0;
	return ready;
}

bool
hakios_speaker_cs35_identify(bool release_reset, bool keep_primary, bool cap_boost, bool halo_preflight,
    const struct hakios_cs35_image *images, bool run_halo)
{
	return venus_cs35_probe(release_reset, keep_primary, cap_boost, halo_preflight, images, run_halo, false, NULL);
}

bool
hakios_speaker_cs35_clock_probe(const struct hakios_cs35_image *images,
    const struct hakios_cs35_live_pcm *live)
{
	bool protected = images != NULL;

	return venus_cs35_probe(true, true, true, protected, images, protected, true, live);
}

/* Both HALOs stay loaded across stream pauses. Output and boost always remain off. */
static const uint8_t venus_digital_addresses[] = { 0x40, 0x42 };
static const unsigned venus_digital_resets[] = { 15, 42 };

static bool
venus_digital_reset_all(void)
{
	bool restored = true;

	venus_digital.reset_asserted = true;
	for (int i = 1; i >= 0; i--) {
		if (venus_digital.released & (1u << i)) {
			bool low = venus_cs35_restore_reset(venus_digital_resets[i]);
			restored = low && restored;
		}
	}
	venus_digital.running = 0;
	return restored;
}

#include "venus_cs35_output.inc"

void
hakios_speaker_cs35_digital_cancel(void)
{
	venus_digital.cancelled = true;
}

bool
hakios_speaker_cs35_digital_safe(void)
{
	if (!venus_digital.owned || venus_digital.reset_asserted) return false;
	if (venus_digital.cancelled ||
	    venus_digital.prepared != 3 || !level(15) || !level(42)) {
		venus_digital.cancelled = true;
		venus_digital_reset_all();
		return false;
	}
	for (unsigned i = 0; i < 2; i++) {
		if ((venus_output.configured & (1u << i)) ? !venus_output_chip_safe(i) :
		    !venus_cs35_runtime_safe(venus_digital_addresses[i], venus_digital.state[i],
		    (venus_digital.running & (1u << i)) ? 0 : 1)) {
			venus_digital.cancelled = true;
			venus_digital_reset_all();
			return false;
		}
	}
	return true;
}

bool
hakios_speaker_cs35_digital_running(bool run)
{
	if (venus_output.mask) return venus_output_run(run);
	if (!hakios_speaker_cs35_digital_safe()) {
		return false;
	}
	for (unsigned i = 0; i < 2; i++) {
		const unsigned bit = 1u << i;

		if (((venus_digital.running & bit) != 0) == run) {
			continue;
		}
		if (!venus_cs35_cspl_command(venus_digital_addresses[i],
		    run ? VENUS_CS35_CSPL_RESUME : VENUS_CS35_CSPL_PAUSE)) {
			venus_digital.cancelled = true;
			venus_digital_reset_all();
			return false;
		}
		if (run) venus_digital.running |= bit;
		else venus_digital.running &= ~bit;
	}
	bool safe = hakios_speaker_cs35_digital_safe();
	say("venus cs35: dual digital %s %s, power output inhibited\n",
	    run ? "RESUME" : "PAUSE", safe ? "verified" : "failed");
	return safe;
}

bool
hakios_speaker_cs35_digital_close(void)
{
	if (!venus_digital.owned) return true;
	bool alive;
	(void)hakios_speaker_cs35_output_status(&alive);
	bool closed = true;
	if (alive) {
		say("venus cs35: output worker still owns amplifier I2C at close; forcing reset only\n");
		venus_digital.cancelled = true;
		closed = false;
	} else if (!venus_digital.reset_asserted) {
		for (int i = 1; i >= 0; i--) {
			if (!(venus_digital.prepared & (1u << i))) continue;
			const uint8_t address = venus_digital_addresses[i];
			bool stopped = venus_cs35_cspl_command(address, VENUS_CS35_CSPL_PAUSE) &&
			    venus_cs35_write_word_verified(address, 0x2c04u, venus_digital.pll[i]) &&
			    venus_cs35_control_write(address, VENUS_CS35_HALO_CORE_CTRL, 0) &&
			    venus_cs35_halo_stopped(address) && venus_cs35_halo_outputs_off(address);
			closed = stopped && closed;
			if (!stopped) break;
		}
	}
	closed = venus_digital_reset_all() && closed;
	vm_offset_t mapping = tlmm;
	tlmm = 0;
	venus_digital.owned = false;
	ml_io_unmap(mapping, TLMM_SIZE);
	say("venus cs35: dual digital close %s\n", closed ? "verified" : "failed");
	return closed;
}

bool
hakios_speaker_cs35_digital_open(const struct hakios_cs35_image *images)
{
	if (tlmm != 0 || images == NULL || images[0].count != 8 || images[1].count != 8 ||
	    venus_cs35_bench_power_requested() ||
	    !hakios_board_has(HAKIOS_HAS_SPEAKER_CS35L41)) {
		return false;
	}
	/* cancelled may already be set by a simultaneous shutdown request. */
	if (venus_digital.cancelled || !venus_output_options()) return false;
	venus_digital.prepared = venus_digital.released = venus_digital.running = 0;
	venus_digital.reset_asserted = false;
	tlmm = ml_io_map_unmappable(TLMM_PHYS, TLMM_SIZE, VM_WIMG_IO);
	if (tlmm == 0) return false;
	venus_digital.owned = true;
	for (unsigned i = 0; i < 2; i++) {
		if (rd(GPIO_CFG(venus_digital_resets[i])) != VENUS_RESET_BOOT_CFG ||
		    rd(GPIO_IO(venus_digital_resets[i])) != 0) {
			hakios_speaker_cs35_digital_close();
			return false;
		}
	}
	for (unsigned i = 0; i < 2; i++) {
		const unsigned reset = venus_digital_resets[i];
		const uint8_t address = venus_digital_addresses[i];
		uint32_t id, revision, power;

		if (venus_digital.cancelled) break;
		venus_digital.released |= 1u << i;
		wr(GPIO_IO(reset), 0);
		wr(GPIO_CFG(reset), VENUS_RESET_BOOT_CFG | CFG_OUTPUT);
		spin_us(2000);
		wr(GPIO_IO(reset), 2);
		spin_us(20000);
		bool ready = level(reset) && venus_cs35_register_read(address, 0x2014u, &power) && (power & 1) == 0 &&
		    venus_cs35_register_read(address, 0, &id) && id == 0x35a40 &&
		    venus_cs35_register_read(address, 4, &revision) && (revision & 0xff) == 0xb2 &&
		    venus_cs35_check_otp(address) && venus_cs35_check_boost(address, true) &&
		    venus_cs35_halo_preflight(address) && venus_cs35_apply_b2_errata(address) &&
		    venus_cs35_stage_image(address, &images[i]) && venus_cs35_stage_calibration(address) &&
		    venus_cs35_stage_rates(address) && venus_cs35_halo_run_test(address, true, NULL);
		if (!ready) break;
	}
	if (!hakios_speaker_cs35_digital_safe()) {
		hakios_speaker_cs35_digital_close();
		return false;
	}
	if (venus_output.mask && (!venus_output_prepare() || !hakios_speaker_cs35_digital_safe())) {
		hakios_speaker_cs35_digital_close();
		return false;
	}
	say("venus cs35: dual digital session prepared, both HALOs paused, power output inhibited\n");
	return true;
}
