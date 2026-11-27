/*
 * STMicroelectronics FTS (FTM5, chip ID 0x36 0x39) SPI touch protocol for boards with "touch-st-fts"
 * (such as Xiaomi Mi 11 / venus on QUPv3 SE11).
 *
 * Included by drivers/board/goodix.c, reusing its TLMM, RPMh, GCC, GENI SPI, bitbang fallback,
 * power_on/power_down and quiesce infrastructure.
 */

#define ST_CMD_W          0xfa          /* write an address */
#define ST_CMD_R          0xfb          /* read an address */
#define ST_CMD_FIFO       0x87          /* read queued touch events */
#define ST_CMD_SCAN_MODE  0xa0          /* set scan mode: [0xA0][mode][settings] */
#define ST_SCAN_ACTIVE    0x00
#define ST_SCAN_MT_ON     0x01          /* ACTIVE_MULTI_TOUCH */
#define ST_ADDR_CHIP_ID   0x20000000u
#define ST_ADDR_RESET     0x20000024u
#define ST_ADDR_ICR       0x2000002du
#define ST_ADDR_GPIO_DIR  0x20000032u
#define ST_ADDR_GPIO_PU   0x20000034u
#define ST_ADDR_GPIO_CFG0 0x2000003du
#define ST_ADDR_GPIO_CFG2 0x2000003fu
#define ST_EVENT_SIZE     8
#define ST_EVENTS_MAX     32
#define ST_EVT_ENTER      0x13
#define ST_EVT_MOTION     0x23
#define ST_EVT_LEAVE      0x33
#define ST_TYPE_FINGER    0x01
#define ST_TYPE_GLOVE     0x02
#define ST_ID_HIGH        0x36
#define ST_ID_LOW         0x39

static uint8_t st_tx[1 + 4 + 1 + ST_EVENT_SIZE * ST_EVENTS_MAX];
static uint8_t st_rx[1 + 4 + 1 + ST_EVENT_SIZE * ST_EVENTS_MAX];

static bool
st_engine_transfer(const uint8_t *cmd, uint32_t cmdlen, uint8_t *data, uint32_t datalen)
{
	uint32_t total = cmdlen + datalen;

	if (total > sizeof(st_tx)) {
		return false;
	}
	memcpy(st_tx, cmd, cmdlen);
	if (datalen > 0) {
		memset(st_tx + cmdlen, 0, datalen);
	}
	if (!spi_transfer(st_tx, st_rx, total)) {
		return false;
	}
	if (datalen > 0) {
		memcpy(data, st_rx + cmdlen, datalen);
	}
	sleep_us(10);
	return true;
}

static bool
st_bitbang_transfer(const uint8_t *cmd, uint32_t cmdlen, uint8_t *data, uint32_t datalen)
{
	uint32_t i;

	gpio_set(PIN_CS, false);
	for (i = 0; i < cmdlen; i++) {
		uint8_t byte = cmd[i];

		for (int bit = 7; bit >= 0; bit--) {
			gpio_set(bitbang_out, (byte >> bit) & 1);
			gpio_set(PIN_CLK, true);
			sleep_us(1);
			gpio_set(PIN_CLK, false);
			sleep_us(1);
		}
	}
	sleep_us(10);
	for (i = 0; i < datalen; i++) {
		uint8_t byte = 0;

		for (int bit = 7; bit >= 0; bit--) {
			gpio_set(bitbang_out, false);
			gpio_set(PIN_CLK, true);
			sleep_us(1);
			byte = (uint8_t)((byte << 1) | (gpio_get(bitbang_in) ? 1 : 0));
			gpio_set(PIN_CLK, false);
			sleep_us(1);
		}
		data[i] = byte;
	}
	gpio_set(PIN_CS, true);
	return true;
}

static bool
st_xfer(const uint8_t *cmd, uint32_t cmdlen, uint8_t *data, uint32_t datalen)
{
	if (spi_transfer == bitbang_transfer) {
		return st_bitbang_transfer(cmd, cmdlen, data, datalen);
	}
	return st_engine_transfer(cmd, cmdlen, data, datalen);
}

static bool
st_read32(uint32_t address, uint8_t *buf, uint32_t length)
{
	uint8_t cmd[5] = {
		ST_CMD_R,
		(uint8_t)(address >> 24),
		(uint8_t)(address >> 16),
		(uint8_t)(address >> 8),
		(uint8_t)address,
	};

	if (length + 1 > sizeof(st_rx)) {
		return false;
	}
	if (!st_xfer(cmd, sizeof(cmd), st_rx, length + 1)) {
		return false;
	}
	memcpy(buf, st_rx + 1, length);
	return true;
}

static bool
st_write_reg(uint32_t address, uint8_t value)
{
	uint8_t cmd[6] = {
		ST_CMD_W,
		(uint8_t)(address >> 24),
		(uint8_t)(address >> 16),
		(uint8_t)(address >> 8),
		(uint8_t)address,
		value,
	};

	return st_xfer(cmd, sizeof(cmd), st_rx, 0);
}

static bool
st_raw_write(const uint8_t *cmd, uint32_t len)
{
	return st_xfer(cmd, len, st_rx, 0);
}

static void
st_switch_to_spi4(void)
{
	printf("st_fts: switching chip to 4-wire SPI\n");
	st_write_reg(ST_ADDR_RESET, 0x01);
	st_write_reg(ST_ADDR_GPIO_DIR, 0x10);
	st_write_reg(ST_ADDR_GPIO_PU, 0x02);
	st_write_reg(ST_ADDR_GPIO_CFG2, 0x07);
	st_write_reg(ST_ADDR_GPIO_CFG0, 0x30);
	st_write_reg(ST_ADDR_ICR, 0x02);
	sleep_ms(1);
}

static bool
st_chip_id(uint8_t *id)
{
	if (!st_read32(ST_ADDR_CHIP_ID, id, 2)) {
		return false;
	}
	return id[0] == ST_ID_HIGH && id[1] == ST_ID_LOW;
}

static bool
st_fifo_events(uint8_t *events, unsigned *count)
{
	const uint8_t cmd = ST_CMD_FIFO;
	unsigned remaining;

	if (!st_xfer(&cmd, 1, st_rx, 1 + ST_EVENT_SIZE)) {
		return false;
	}
	memcpy(events, st_rx + 1, ST_EVENT_SIZE);
	remaining = events[7] & 0x1f;
	if (remaining > ST_EVENTS_MAX - 1) {
		remaining = ST_EVENTS_MAX - 1;
	}
	if (remaining) {
		if (!st_xfer(&cmd, 1, st_rx, 1 + ST_EVENT_SIZE * remaining)) {
			remaining = 0;
		} else {
			memcpy(events + ST_EVENT_SIZE, st_rx + 1, ST_EVENT_SIZE * remaining);
		}
	}
	*count = remaining + 1;
	return true;
}

static void
st_post(unsigned type, unsigned id, unsigned x, unsigned y)
{
	unsigned px_max = max_x > 1 ? max_x : 1440;
	unsigned py_max = max_y > 1 ? max_y : 3200;

	if (id >= 10) {
		return;
	}
	if (x >= px_max) {
		x = px_max - 1;
	}
	if (y >= py_max) {
		y = py_max - 1;
	}
	x = (unsigned)((uint64_t)x * 65535 / (px_max - 1));
	y = (unsigned)((uint64_t)y * 65535 / (py_max - 1));
	if (flip & 1) {
		x = 65535 - x;
	}
	if (flip & 2) {
		y = 65535 - y;
	}
	hakios_touch_post(type, id, x, y);
	seen.touches++;
	seen.last_x = x;
	seen.last_y = y;
}

static void
st_event(const uint8_t *e)
{
	unsigned id = (e[1] & 0xf0) >> 4;
	unsigned kind = e[1] & 0x0f;
	unsigned x = ((unsigned)(e[3] & 0x0f) << 8) | e[2];
	unsigned y = ((unsigned)e[4] << 4) | ((e[3] & 0xf0) >> 4);

	if (kind != ST_TYPE_FINGER && kind != ST_TYPE_GLOVE) {
		return;
	}
	switch (e[0]) {
	case ST_EVT_ENTER:
		st_post(HAKIOS_TOUCH_DOWN, id, x, y);
		break;
	case ST_EVT_MOTION:
		st_post(HAKIOS_TOUCH_MOVE, id, x, y);
		break;
	case ST_EVT_LEAVE:
		st_post(HAKIOS_TOUCH_UP, id, x, y);
		break;
	default:
		break;
	}
}

static void
st_fts_poll(void)
{
	uint8_t events[ST_EVENT_SIZE * ST_EVENTS_MAX];
	unsigned count = 0;

	seen.polls++;
	if (!st_fifo_events(events, &count)) {
		seen.bad++;
		return;
	}
	seen.reports++;
	for (unsigned i = 0; i < count; i++) {
		st_event(events + i * ST_EVENT_SIZE);
	}
}

static bool
st_fts_start(void)
{
	uint8_t events[ST_EVENT_SIZE * ST_EVENTS_MAX];
	unsigned count;
	bool ready = false;
	const uint8_t scan[3] = { ST_CMD_SCAN_MODE, ST_SCAN_ACTIVE, ST_SCAN_MT_ON };

	gpio_set(PIN_RESET, false);
	sleep_ms(10);
	gpio_set(PIN_RESET, true);
	for (unsigned tries = 0; tries < 60 && !ready; tries++) {
		if (!st_fifo_events(events, &count)) {
			break;
		}
		for (unsigned i = 0; i < count; i++) {
			if (events[i * ST_EVENT_SIZE] == 0x03) {
				ready = true;
				break;
			}
		}
		if (!ready) {
			sleep_ms(50);
		}
	}
	printf("st_fts: controller %s\n", ready ? "ready" : "never said ready");
	st_raw_write(scan, 2);
	sleep_ms(30);
	st_raw_write(scan, sizeof(scan));
	printf("st_fts: active multi-touch scan enabled\n");
	return ready;
}

static bool
st_fts_probe(bool verbose)
{
	uint8_t id[2] = { 0, 0 };

	for (unsigned tries = 0; tries < 8; tries++) {
		if (st_chip_id(id)) {
			printf("st_fts: chip answered, id %02x %02x (try %u)\n", id[0], id[1], tries);
			return st_fts_start();
		}
		if (verbose && tries == 0) {
			printf("st_fts: id read %02x %02x\n", id[0], id[1]);
		}
		sleep_ms(50);
	}
	return false;
}
