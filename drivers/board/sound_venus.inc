
static bool venus_playback_muted;
static uint32_t venus_playback_secs;
static volatile bool venus_system_running, venus_pcm_running;
static struct hakios_cs35_image venus_system_images[2];

static bool
venus_stream_on(uint16_t port, uint32_t backend_rate, __unused bool watch_underflows)
{
	struct {
		uint16_t pool, regions;
		uint32_t property;
		uint32_t low, high, size;
	} __attribute__((packed)) map = { ASM_SHMEM_4K_POOL, 1, 0, (uint32_t)buffer_address, (uint32_t)(buffer_address >> 32),
		                          BUFFER_BYTES };
	struct {
		uint16_t flags, mode, endpoint1, endpoint2;
		uint32_t topology;
		uint16_t channels, bits;
		uint32_t rate;
		uint8_t map[8];
	} __attribute__((packed)) open = { 0, ADM_PATH_PLAYBACK, port, 0xffff, ADM_TOPOLOGY_NONE, 2, ADM_BITS, backend_rate,
		                           { PCM_CHANNEL_FL, PCM_CHANNEL_FR } };
	struct {
		uint32_t matrix, sessions;
		uint16_t session, copps;
		uint16_t copp[2];
	} __attribute__((packed)) route = { ADM_MATRIX_AUDIO_RX, 1, SESSION, 1, { 0, 0 } };
	struct {
		uint32_t flags;
		uint16_t sink, bits;
		uint32_t topology, format;
	} __attribute__((packed)) write = { 0, 0, 16, ASM_TOPOLOGY_NONE, ASM_MEDIA_FMT_MULTI_CHANNEL_PCM_V2 };
	struct {
		uint32_t size;
		uint16_t channels, bits;
		uint32_t rate;
		uint16_t is_signed, reserved;
		uint8_t map[8];
	} __attribute__((packed)) format = { 20, 2, 16, RATE, 1, 0, { PCM_CHANNEL_FL, PCM_CHANNEL_FR } };
	uint32_t run[3] = { 0, 0, 0 };
	struct hakios_apr_answer answer;

	if (!command("our periods, mapped for the DSP", APR_SVC_ASM, 0, ASM_CMD_SHARED_MEM_MAP_REGIONS, &map, sizeof(map),
	    ASM_CMDRSP_SHARED_MEM_MAP_REGIONS, &answer)) {
		return false;
	}
	mapped = true;
	map_handle = answer.words[0];
	if (!command("a device path to the port", APR_SVC_ADM, port,
	    ADM_CMD_DEVICE_OPEN_V5, &open, sizeof(open), ADM_CMDRSP_DEVICE_OPEN_V5, &answer)) {
		return false;
	}
	if (answer.words[0] != 0) {
		say("sound: the device path: REFUSED: %s\n", hakios_apr_status_name(answer.words[0]));
		return false;
	}
	copp_open = true;
	copp = answer.words[1] & 0xffff;
	route.copp[0] = (uint16_t)copp;
	if (!command("the stream, opened for writing: 16-bit linear PCM, no processing", APR_SVC_ASM, STREAM_PORT,
	    ASM_STREAM_CMD_OPEN_WRITE_V3, &write, sizeof(write), 0, NULL)) {
		return false;
	}
	stream_open = true;
	return command("session 1 routed to the device path", APR_SVC_ADM, 0, ADM_CMD_MATRIX_MAP_ROUTINGS_V5, &route, sizeof(route),
	           0, NULL) &&
	       command("the stream's format: 2 channels of 16 bits at 48 kHz, left and right", APR_SVC_ASM, STREAM_PORT,
	           ASM_DATA_CMD_MEDIA_FMT_UPDATE_V2, &format, sizeof(format), 0, NULL) &&
	       command("the session, run", APR_SVC_ASM, STREAM_PORT, ASM_SESSION_CMD_RUN_V2, run, sizeof(run), 0, NULL);
}

static bool
venus_stream_off(void)
{
	stream_off();
	return true;
}

struct afe_slot_mapping_v2 {
	uint32_t version;
	uint16_t channels, bits;
	uint32_t align;
	uint16_t offsets[32];
} __attribute__((packed));

static bool
venus_afe_port_param(const char *what, uint16_t port, uint32_t module, uint32_t param, const void *data, uint16_t size)
{
	uint8_t packet[16 + sizeof(struct afe_param) + sizeof(struct afe_slot_mapping_v2)];
	struct afe_param *p = (struct afe_param *)(packet + 16);

	bzero(packet, sizeof(packet));
	*(uint16_t *)packet = port;
	*(uint16_t *)(packet + 2) = (uint16_t)(sizeof(*p) + size);
	p->module = module;
	p->param = param;
	p->size = size;
	memcpy(p + 1, data, size);
	return command(what, APR_SVC_AFE, 0, AFE_PORT_CMD_SET_PARAM_V2, packet, (uint32_t)(16 + sizeof(*p) + size), 0, NULL);
}

static bool venus_silent_pcm(uint16_t port, uint32_t backend_rate, uint8_t address, uint32_t state_reg);

struct venus_live_pcm {
	uint16_t port;
	uint32_t rate;
};

static bool
venus_live_silent_pcm(void *context, uint8_t address, uint32_t state_reg)
{
	const struct venus_live_pcm *route = context;
	say("sound: Venus 0x%02x live protected PCM begins, power output inhibited\n", address);
	bool ready = venus_silent_pcm(route->port, route->rate, address, state_reg);
	say("sound: Venus 0x%02x live protected PCM %s\n", address, ready ? "passed" : "failed");
	return ready;
}

/* Venus DTBO's TERT TDM active states, with mux selectors from SM8350 pinctrl. */
static const struct {
	unsigned gpio, function;
	bool output_high;
} venus_tdm_pins[] = {
	{ 120, 1, true }, { 122, 1, true }, { 121, 1, false }, { 124, 3, false },
};

static volatile uint32_t *
venus_tdm_pin(vm_offset_t tlmm, unsigned index)
{
	return (volatile uint32_t *)(tlmm + 0x1000u * venus_tdm_pins[index].gpio);
}

static bool venus_system_pcm(uint16_t port, uint32_t backend_rate);

static bool
venus_afe_path(bool run, bool pcm, const struct hakios_cs35_image *images, bool system)
{
	enum { port = 0x9020, group_id = 0x9120, slots = 8, rate = 96000, bits = 24 };
	const struct afe_group_tdm group = {
		.version = 1, .group = group_id,
		.ports = { port, 0x9022, PORT_INVALID, PORT_INVALID, PORT_INVALID,
		           PORT_INVALID, PORT_INVALID, PORT_INVALID },
		.channels = slots, .rate = rate, .bits = SLOT_BITS, .slots = slots, .slot_bits = SLOT_BITS,
		.slot_mask = (1u << slots) - 1,
	};
	const struct afe_tdm tdm = {
		.version = 1, .channels = 2, .rate = rate, .bits = bits, .sync_source = 1,
		.slots = slots, .invert_sync = 1, .data_delay = 1, .slot_bits = SLOT_BITS,
		.slot_mask = (1u << slots) - 1,
	};
	struct afe_slot_mapping_v2 mapping = { .version = 2, .channels = 2, .bits = bits, .offsets = { 0, 4 } };
	struct afe_clock_set clock = { 1, 0x204, rate * slots * SLOT_BITS, CLOCK_INVERT_COUPLE_NO, 0, 1 };
	struct afe_group_enable enable = { group_id, 1 };
	const uint16_t device[2] = { port, 0 };
	bool stopped = false, group_off = false;

	uint32_t pin_probe = 0, live_pcm = 0;
	struct venus_live_pcm route = { .port = port, .rate = rate };
	const struct hakios_cs35_live_pcm live = { .transfer = venus_live_silent_pcm, .context = &route };
	vm_offset_t pin_map = 0;
	uint32_t saved_cfg[sizeof(venus_tdm_pins) / sizeof(venus_tdm_pins[0])];
	uint32_t saved_out[sizeof(venus_tdm_pins) / sizeof(venus_tdm_pins[0])];

	PE_parse_boot_argn("adsp_venus_afe_clock_probe", &pin_probe, sizeof(pin_probe));
	PE_parse_boot_argn("adsp_venus_afe_live_pcm", &live_pcm, sizeof(live_pcm));
	if (system) pin_probe = 1;
	if ((images != NULL && pin_probe != 1) || (live_pcm == 1 && (!pcm || images == NULL))) {
		return false;
	}
	if (pin_probe == 1) {
		if (!run || (pin_map = ml_io_map_unmappable(tlmm.phys, 0x100000u, VM_WIMG_IO)) == 0) {
			return false;
		}
		for (unsigned i = 0; i < sizeof(venus_tdm_pins) / sizeof(venus_tdm_pins[0]); i++) {
			volatile uint32_t *pin = venus_tdm_pin(pin_map, i);
			saved_cfg[i] = pin[0];
			saved_out[i] = pin[1] & 2;
			if (venus_tdm_pins[i].output_high) {
				pin[1] = 2;
			}
			pin[0] = (3u << 6) | (venus_tdm_pins[i].function << 2) |
			    (venus_tdm_pins[i].output_high ? 1u << 9 : 0);
		}
	}

	for (unsigned i = 2; i < sizeof(mapping.offsets) / sizeof(mapping.offsets[0]); i++) {
		mapping.offsets[i] = PORT_INVALID;
	}

	/* Stock order: clock, group configuration and enable, then port parameters. */
	bool clock_on = run && afe_service_param("Venus TERT TDM 24.576 MHz clock, on", AFE_MODULE_CLOCK_SET,
	    AFE_PARAM_ID_CLOCK_SET, &clock, sizeof(clock));
	bool group_configured = (!run || clock_on) && afe_service_param("Venus TERT TDM RX group 0x9120, 96 kHz",
	    AFE_MODULE_GROUP_DEVICE, AFE_PARAM_ID_GROUP_DEVICE_TDM_CONFIG, &group, sizeof(group));
	bool group_on = run && group_configured && afe_service_param("Venus TERT TDM group, on", AFE_MODULE_GROUP_DEVICE,
	    AFE_PARAM_ID_GROUP_DEVICE_ENABLE, &enable, sizeof(enable));
	bool configured = (!run ? group_configured : group_on) &&
	    venus_afe_port_param("Venus TERT TDM port 0x9020, stereo 24-bit", port, AFE_MODULE_AUDIO_DEV_INTERFACE,
	        AFE_PARAM_ID_TDM_CONFIG, &tdm, sizeof(tdm)) &&
	    venus_afe_port_param("Venus TERT TDM slots 0 and 1 (v2)", port, AFE_MODULE_TDM,
	        AFE_PARAM_ID_PORT_SLOT_MAPPING_CONFIG, &mapping, sizeof(mapping));
	if (!run) {
		return configured;
	}
	bool started = configured && command("Venus TERT TDM port, start", APR_SVC_AFE, 0,
	    AFE_PORT_CMD_DEVICE_START, device, sizeof(device), 0, NULL);

	bool clock_verified = system ? (!stopping && started && hakios_speaker_cs35_digital_open(images)) :
	    (pin_probe != 1 || (started && hakios_speaker_cs35_clock_probe(images, live_pcm == 1 ? &live : NULL)));
	bool transferred = started && clock_verified && (system ? (!stopping && venus_system_pcm(port, rate)) :
	    (!pcm || live_pcm == 1 || venus_silent_pcm(port, rate, 0, 0)));
	bool amplifiers_closed = !system || hakios_speaker_cs35_digital_close();

	if (group_on) {
		stopped = command("Venus TERT TDM port, stop", APR_SVC_AFE, 0,
		    AFE_PORT_CMD_DEVICE_STOP, device, sizeof(device), 0, NULL);
	}
	if (clock_on) {
		enable.enable = 0;
		group_off = afe_service_param("Venus TERT TDM group, off", AFE_MODULE_GROUP_DEVICE,
		    AFE_PARAM_ID_GROUP_DEVICE_ENABLE, &enable, sizeof(enable));
	}
	clock.enable = 0;
	bool clock_off = afe_service_param("Venus TERT TDM clock, off", AFE_MODULE_CLOCK_SET,
	    AFE_PARAM_ID_CLOCK_SET, &clock, sizeof(clock));
	bool pins_restored = true;
	if (pin_map != 0) {
		for (unsigned i = 0; i < sizeof(venus_tdm_pins) / sizeof(venus_tdm_pins[0]); i++) {
			volatile uint32_t *pin = venus_tdm_pin(pin_map, i);
			pin[1] = saved_out[i];
			pin[0] = saved_cfg[i];
			pins_restored &= pin[0] == saved_cfg[i] && (pin[1] & 2) == saved_out[i];
		}
		ml_io_unmap(pin_map, 0x100000u);
		say("venus sound: TDM pin restore %s\n", pins_restored ? "verified" : "failed");
	}
	return transferred && amplifiers_closed && stopped && group_off && clock_off && pins_restored;
}

bool
hakios_sound_cs35_afe_probe(bool run, bool pcm, const struct hakios_cs35_image *images)
{
	return venus_afe_path(run, pcm, images, false);
}



static const uint32_t venus_dma_offsets[] = {
	SMMU_CB_TCR2, SMMU_CB_TCR, SMMU_CB_TTBR0, SMMU_CB_TTBR0 + 4,
	SMMU_CB_TTBR1, SMMU_CB_TTBR1 + 4, SMMU_CB_MAIR0, SMMU_CB_MAIR1,
};

struct venus_dma_snapshot {
	uint32_t cbar, cba2r, regs[sizeof(venus_dma_offsets) / sizeof(venus_dma_offsets[0])];
};

/* Restore even if space_on() failed after writing the context. */
static bool
venus_dma_restore(const struct venus_dma_snapshot *saved)
{
	bool restored = true;
	uint32_t cbar = SMMU_CBAR(space.context), cba2r = SMMU_CBA2R(space.context);
	uint32_t fsr = rd(apps_smmu_context.base + SMMU_CB_FSR);

	put(&apps_smmu, "smr", SMMU_SMR(space.match), space.old_smr);
	put(&apps_smmu, "s2cr", SMMU_S2CR(space.match), space.old_s2cr);
	__asm__ volatile ("dsb sy" ::: "memory");
	put(&apps_smmu_context, "sctlr", SMMU_CB_SCTLR, 0);
	if (fsr & SMMU_FSR_ALL) {
		put(&apps_smmu_context, "fsr", SMMU_CB_FSR, fsr & SMMU_FSR_ALL);
	}
	/* Invalidate our ASID while the bank still has its AArch64 format. */
	put(&apps_smmu_context, "tlbiasid", SMMU_CB_TLBIASID, space.context);
	put(&apps_smmu_context, "tlbsync", SMMU_CB_TLBSYNC, 1);
	for (unsigned ms = 0; rd(apps_smmu_context.base + SMMU_CB_TLBSTATUS) & 1; ms++) {
		if (ms == 100) {
			restored = false;
			break;
		}
		sleep_ms(1);
	}
	/* Restore the original register interpretation before writing its saved values. */
	put(&apps_smmu_second, "saved cba2r", cba2r, saved->cba2r);
	put(&apps_smmu_second, "saved cbar", cbar, saved->cbar);
	for (unsigned i = 0; i < sizeof(venus_dma_offsets) / sizeof(venus_dma_offsets[0]); i++) {
		put(&apps_smmu_context, "saved context register", venus_dma_offsets[i], saved->regs[i]);
	}
	put(&apps_smmu_context, "saved sctlr", SMMU_CB_SCTLR, space.old_sctlr);
	__asm__ volatile ("dsb sy" ::: "memory");
	for (unsigned i = 0; i < sizeof(venus_dma_offsets) / sizeof(venus_dma_offsets[0]); i++) {
		uint32_t value = rd(apps_smmu_context.base + venus_dma_offsets[i]);
		if (value != saved->regs[i]) {
			say("sound: Venus CB%u register %#x restored %#x, expected %#x\n",
			    space.context, venus_dma_offsets[i], value, saved->regs[i]);
			restored = false;
		}
	}
	uint32_t final_cbar = rd(apps_smmu_second.base + cbar);
	/* Firmware may retain its exact stage-1 default on an inactive empty bank. */
	bool cbar_parked = saved->cbar == 0 && final_cbar == SMMU_CBAR_STAGE_1;
	restored &= (final_cbar == saved->cbar || cbar_parked) &&
	    rd(apps_smmu_context.base + SMMU_CB_FSR) == 0 &&
	    rd(apps_smmu.base + SMMU_SGFSR) == 0 &&
	    rd(apps_smmu_second.base + cba2r) == saved->cba2r &&
	    rd(apps_smmu_context.base + SMMU_CB_SCTLR) == space.old_sctlr &&
	    rd(apps_smmu.base + SMMU_SMR(space.match)) == space.old_smr &&
	    rd(apps_smmu.base + SMMU_S2CR(space.match)) == space.old_s2cr;
	space.on = false;
	say("sound: Venus SID 0x1801, CB%u rollback: %s; CBAR %#x -> %#x; FSR %#x -> %#x\n",
	    space.context, restored ? (cbar_parked ? "verified inactive" : "verified exact") : "mismatch",
	    saved->cbar, final_cbar, fsr, rd(apps_smmu_context.base + SMMU_CB_FSR));
	return restored && !(fsr & SMMU_FSR_ALL);
}

static bool
venus_dma_prepare(struct venus_dma_snapshot *saved)
{
	if (space_users || !space_find() || space.passed || space.page != 4096 ||
	    space.old_smr != 0 || space.old_s2cr != 0x200ff ||
	    rd(apps_smmu_context.base + SMMU_CB_SCTLR) != space.old_sctlr ||
	    rd(apps_smmu_context.base + SMMU_CB_FSR) != 0 ||
	    rd(apps_smmu.base + SMMU_SGFSR) != 0) {
		return false;
	}
	saved->cbar = get(&apps_smmu_second, "saved cbar", SMMU_CBAR(space.context));
	saved->cba2r = get(&apps_smmu_second, "saved cba2r", SMMU_CBA2R(space.context));
	for (unsigned i = 0; i < sizeof(venus_dma_offsets) / sizeof(venus_dma_offsets[0]); i++) {
		saved->regs[i] = rd(apps_smmu_context.base + venus_dma_offsets[i]);
	}
	/* A parked bank with a table or an unexpected type still belongs to firmware. */
	if ((saved->cbar != 0 && saved->cbar != SMMU_CBAR_STAGE_1) || saved->cba2r ||
	    saved->regs[2] || saved->regs[3] || saved->regs[4] || saved->regs[5]) {
		return false;
	}
	return rd(apps_smmu.base + SMMU_SMR(space.match)) == space.old_smr &&
	       rd(apps_smmu.base + SMMU_S2CR(space.match)) == space.old_s2cr;
}

/* Keep a bounded ring of zeroed periods queued, then drain it before closing. */
static bool
venus_silent_periods(uint8_t address, uint32_t state_reg)
{
	const uint32_t count = address == 0 ? 500 : 100;
	uint32_t submitted = 0, completed = 0, pending = 0;
	uint32_t startup = underflows, steady = 0, inject = 0;
	const uint32_t done_before = written_done;
	const uint64_t began = now_us();
	uint64_t last_check = began;
	bool ok = true, started = false;
	PE_parse_boot_argn("adsp_venus_afe_test_live_fault", &inject, sizeof(inject));

	for (unsigned p = 0; p < PERIODS; p++) {
		period_fill(p, true);
		if (!period_write(p)) {
			ok = false;
			break;
		}
		pending |= 1u << p;
		submitted++;
	}
	while (pending && now_us() - began < 12000000ull) {
		uint64_t now = now_us();
		if (address != 0 && now - last_check >= 250000u) {
			bool safe = hakios_speaker_cs35_live_safe(address, state_reg);
			if (safe && inject == 1 && address == 0x42 && completed >= 20) {
				safe = false;
				say("sound: Venus 0x42 injected live PCM safety failure\n");
			}
			if (!safe) {
				say("sound: Venus 0x%02x live PCM safety check failed after %u/%u completions, pending %#x\n",
				    address, completed, count, pending);
				return false;
			}
			last_check = now_us();
		}
		uint32_t back = returned & pending;
		if (!back) {
			sleep_ms(1);
			continue;
		}
		if (!started) {
			startup = underflows;
			started = true;
		}
		if (submitted < count) {
			steady = underflows - startup;
		}
		OSBitAndAtomic(~back, &returned);
		pending &= ~back;
		for (unsigned p = 0; p < PERIODS; p++) {
			if (!(back & (1u << p))) {
				continue;
			}
			completed++;
			if (ok && !write_errors && submitted < count) {
				if (period_write(p)) {
					pending |= 1u << p;
					submitted++;
				} else {
					ok = false;
				}
			}
		}
	}
	uint64_t elapsed_ms = (now_us() - began) / 1000;
	if (completed == count) {
		/* Leave the drained stream running briefly to check that underflow events arrive. */
		sleep_ms(100);
	}
	say("sound: Venus continuous silent PCM: submitted %u, completed %u, DSP events %u, write errors %u, pending %#x, "
	    "underflows startup/steady/drain %u/%u/%u, elapsed %llu ms\n", submitted, completed, written_done - done_before,
	    write_errors, pending, startup, steady, underflows - startup - steady, elapsed_ms);
	return ok && submitted == count && completed == count && written_done - done_before == count &&
	       !pending && !write_errors && !steady;
}

/* Silent playback through an isolated, temporary SID 0x1801 mapping. */
static bool
venus_silent_pcm(uint16_t port, uint32_t backend_rate, uint8_t address, uint32_t state_reg)
{
	struct venus_dma_snapshot saved;
	bool completed = false;

	lck_mtx_lock(&hakios_smmu_lock);
	if (!venus_dma_prepare(&saved)) {
		lck_mtx_unlock(&hakios_smmu_lock);
		say("sound: Venus silent PCM refused: no qualified free audio DMA context\n");
		return false;
	}
	shared_get(0);
	bool available =
	    (rd(apps_smmu_second.base + SMMU_CBA2R(space.context)) & 1) &&
	    (rd(apps_smmu_second.base + SMMU_CBAR(space.context)) & 0x30000) == 0x10000 &&
	    (rd(apps_smmu_context.base + SMMU_CB_TTBR0 + 4) & 0x00ffffff) ==
	    ((uint32_t)((kvtophys(space.tables) | (uint64_t)space.context << 48) >> 32) & 0x00ffffff);
	if (!available && space.tables != 0) {
		venus_dma_restore(&saved);
		shared_put(0);
	}
	lck_mtx_unlock(&hakios_smmu_lock);
	if (!available) {
		return false;
	}

	returned = 0;
	write_errors = 0;
	underflows = 0;
	hakios_adsp_apr_events(events);
	if (venus_stream_on(port, backend_rate, true)) {
		completed = venus_silent_periods(address, state_reg);
	}
	bool closed = venus_stream_off();
	hakios_adsp_apr_events(NULL);
	lck_mtx_lock(&hakios_smmu_lock);
	venus_dma_restore(&saved);
	bool restored = true;
	shared_put(0);
	lck_mtx_unlock(&hakios_smmu_lock);
	if (address != 0) {
		say("sound: Venus 0x%02x live PCM teardown: APR close %s, DMA restore %s\n",
		    address, closed ? "verified" : "failed", restored ? "verified" : "failed");
	}
	say("sound: Venus 48 kHz continuous silent PCM: %s\n", completed && closed && restored ? "passed" : "failed");
	return completed && closed && restored;
}

/* Drain completions on the PCM owner, including while the independent
 * amplifier worker finishes a bounded shutdown. */
static bool
venus_system_refill(uint32_t *pending, uint32_t *submitted, uint32_t *done,
    uint64_t *progress, uint32_t *startup_underflows)
{
	uint32_t back=returned & *pending;
	if (!back) return true;
	OSBitAndAtomic(~back,&returned);
	*pending &= ~back;
	*progress=now_us();
	if (*done==0) *startup_underflows=underflows;
	for (unsigned p=0;p<PERIODS;p++) {
		if (!(back & (1u<<p))) continue;
		(*done)++;
		period_fill_darwin(p);
		if (!period_write(p)) return false;
		*pending |= 1u<<p;
		(*submitted)++;
	}
	return true;
}

/* System PCM; optional stock output control runs on its own I2C worker. */
static bool
venus_system_pcm(uint16_t port, uint32_t backend_rate)
{
	struct venus_dma_snapshot saved;
	bool completed = false, active = false, closed = false;
	bool physical=hakios_speaker_cs35_output_selected(), worker_started=false;
	uint32_t output_extra=0;
	uint32_t pending = 0, submitted = 0, done = 0, generation = 0, startup_underflows = 0;
	uint32_t inject = 0, tone_secs = 0;
	uint64_t began, progress, checked;

	PE_parse_boot_argn("sound_venus_test_fault", &inject, sizeof(inject));
	PE_parse_boot_argn("sound_venus_tone", &tone_secs, sizeof(tone_secs));
	if (tone_secs > 10) tone_secs = 10;
	lck_mtx_lock(&hakios_smmu_lock);
	if (!venus_dma_prepare(&saved)) {
		lck_mtx_unlock(&hakios_smmu_lock);
		return false;
	}
	shared_get(0);
	bool available =
	    (rd(apps_smmu_second.base + SMMU_CBA2R(space.context)) & 1) &&
	    (rd(apps_smmu_second.base + SMMU_CBAR(space.context)) & 0x30000) == 0x10000 &&
	    (rd(apps_smmu_context.base + SMMU_CB_TTBR0 + 4) & 0x00ffffff) ==
	    ((uint32_t)((kvtophys(space.tables) | (uint64_t)space.context << 48) >> 32) & 0x00ffffff);
	if (!available) {
		venus_dma_restore(&saved);
		shared_put(0);
	}
	lck_mtx_unlock(&hakios_smmu_lock);
	if (!available) return false;
	if (physical) {
		venus_physical_route = true;
		uint32_t ceiling = 24;
		PE_parse_boot_argn("venus_output_below", &ceiling, sizeof(ceiling));
		venus_output_ceiling = ceiling > 816 ? 816 : ceiling;
		venus_guard_below = tone_secs > 0 ? venus_output_ceiling : HAKIOS_GUARD_SILENT;
		hakios_guard_configure(true, 0);
		say("sound: Venus physical sample guard enabled, unity gain, minimum extra attenuation %u eighth-dB\n",
		    venus_output_ceiling);
	}
	venus_pcm_running = true;
	venus_tone_frames = tone_secs * RATE;
	ring_head = ring_tail = 0;
	fed_frames = silent_frames = darwin_frames = 0;
	venus_nonzero_frames = venus_muted_frames = 0;
	venus_darwin_underflows = venus_ring_hold = venus_ring_empty = venus_amp_hold = 0;
	venus_ring_primed = false;
	last_sound_us = 0;
	venus_playback_muted = true;
	returned = written_done = write_errors = underflows = 0;
	hakios_adsp_apr_events(events);
	if (!venus_stream_on(port, backend_rate, true)) goto out;
	for (unsigned p = 0; p < PERIODS; p++) {
		period_fill_darwin(p);
		if (!period_write(p)) goto out;
		pending |= 1u << p;
		submitted++;
	}
	if (!hakios_speaker_cs35_digital_safe()) goto out;
	if (physical) {
		if (!hakios_speaker_cs35_output_start()) goto out;
		worker_started=true;
	}
	hakios_audio_set_sink(physical ? "Venus stock protected output" :
	    "Venus protected digital path (power output inhibited)", darwin_sink);
	say(physical ? "sound: Venus stock PCM sink ready, asynchronous amplifier owner\n" :
	    "sound: Venus system digital sink ready, both HALOs paused, power output inhibited\n");
	began = progress = checked = now_us();
	while (!stopping && (!venus_playback_secs || now_us() - began < (uint64_t)venus_playback_secs * 1000000u)) {
		uint64_t now = now_us();
		uint32_t extra, next_generation;
		bool muted;

		if (hakios_audio_volume(&extra, &muted, &next_generation) && next_generation != generation) {
			generation = next_generation;
			venus_playback_muted = muted;
			output_extra=extra;
			say(physical ? "sound: Venus stock volume request generation %u, muted=%u, attenuation=%u eighth-dB\n" :
			    "sound: Venus system volume generation %u, muted=%u, attenuation=%u eighth-dB, hardware mute retained\n",
			    generation, muted, extra);
		}
		/* A writer on another CPU may publish a timestamp newer than this loop's snapshot. */
		uint64_t sounded = last_sound_us;
		bool tone_playing = venus_tone_frames > 0;
		bool want_active = tone_playing || (!venus_playback_muted && sounded != 0 &&
		    (sounded > now || now - sounded < QUIET_BEFORE_OFF_US));
		if (physical) {
			bool alive;
			if (!hakios_speaker_cs35_output_status(&alive) || !alive) goto out;
			hakios_speaker_cs35_output_request(want_active, tone_playing ? 0 : output_extra,
			    tone_playing ? false : venus_playback_muted);
		} else if (want_active != active) {
			if (!hakios_speaker_cs35_digital_running(want_active)) goto out;
			active = want_active;
		}
		if (now - checked >= 250000u) {
			if (!physical && !hakios_speaker_cs35_digital_safe()) goto out;
			if (inject == 1 && done >= 100) {
				say("sound: Venus injected dual-session digital safety failure after %u completions\n", done);
				hakios_speaker_cs35_digital_cancel();
				if (!physical) (void)hakios_speaker_cs35_digital_safe();
				goto out;
			}
			checked = now_us();
		}
		if (!venus_system_refill(&pending,&submitted,&done,&progress,&startup_underflows)) goto out;
		if (write_errors || (done != 0 && underflows > startup_underflows) || now_us() - progress > 1000000u) {
			say("sound: Venus system PCM lost progress, writes=%u underflows=%u/%u\n", write_errors, startup_underflows, underflows);
			goto out;
		}
		sleep_ms(2);
	}
	completed = true;
out:
	/* Detach under audio_lock before the ring or DMA ownership is released. */
	hakios_audio_set_sink("nothing", NULL);
	bool paused;
	if (worker_started) {
		hakios_speaker_cs35_output_stop();
		uint64_t stop_began=now_us();
		for (;;) {
			bool alive;
			bool good=hakios_speaker_cs35_output_status(&alive);
			if (!alive) {paused=good;break;}
			if (now_us()-stop_began>3000000u) {
				say("sound: Venus amplifier worker did not release I2C within 3 s; quiescing\n");
				hakios_speaker_quiesce();
				paused = false;
				break;
			}
			if (!venus_system_refill(&pending,&submitted,&done,&progress,&startup_underflows))
				hakios_speaker_cs35_digital_cancel();
			sleep_ms(1);
		}
	} else {
		paused=hakios_speaker_cs35_digital_running(false);
	}
	closed = venus_stream_off();
	hakios_adsp_apr_events(NULL);
	lck_mtx_lock(&hakios_smmu_lock);
	venus_dma_restore(&saved);
	bool restored = true;
	shared_put(0);
	lck_mtx_unlock(&hakios_smmu_lock);
	venus_pcm_running = false;
	venus_tone_frames = 0;
	venus_guard_below = HAKIOS_GUARD_SILENT;
	venus_physical_route = false;
	say("sound: Venus system digital PCM: submitted %u, completed %u, source frames %llu, fed %llu, silence %llu, "
	    "write errors %u, underflows startup/steady %u/%u\n", submitted, done, darwin_frames, fed_frames, silent_frames,
	    write_errors, startup_underflows, underflows - startup_underflows);
	say("sound: Venus system digital samples: nonzero frames %llu, muted source frames %llu, darwin ring underflows %u\n",
	    venus_nonzero_frames, venus_muted_frames, venus_darwin_underflows);
	if (physical) guard_say(" at Venus physical session end", false);
	say("sound: Venus system digital teardown: PAUSE %s, APR close %s, DMA restore %s\n",
	    paused ? "verified" : "failed", closed ? "verified" : "failed", restored ? "verified" : "failed");
	return completed && paused && closed && restored && !write_errors;
}

static void
venus_system_thread(__unused void *parameter, __unused wait_result_t result)
{
	bool ready = venus_afe_path(true, true, venus_system_images, true);
	say("sound: Venus system digital session %s\n", ready ? "passed" : "failed");
	venus_system_running = false;
	thread_terminate(current_thread());
}

