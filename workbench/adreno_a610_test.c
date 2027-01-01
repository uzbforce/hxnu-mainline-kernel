/*
 * The pre-GMU Adreno 610 v2 driver (drivers/board/adreno_a610.c), compiled as it is against a
 * model of GCC, GPUCC, the GPU block, its SMMU and TrustZone's PAS calls. The model answers as the
 * phone's blocks do: a branch comes on when its enable bit is written, a GDSC follows its collapse
 * bit and mirrors its power-on bit in the status register, an RCG command clears itself, and the
 * command processor reads the ring pointers, records the packets ME_INIT, SET_SECURE_MODE and
 * CACHE_FLUSH_TS, and writes the fence word into the mapped fence page.
 *
 *   adreno_a610_test SCENARIO      one scenario a process
 */
#include "fakekernel.h"

extern char log_text[];

/* the fake board's blocks (workbench/devices/phone-a610) */
#define GCC             0x01400000ul
#define GPUCC           0x05990000ul
#define GPU             0x05900000ul
#define SMMU            0x059a0000ul
#define ZAP_REGION      0x55615000ul
#define CB0             0x8000ul

/* ---- the registers: a word each until written ------------------------------------------------------ */

#define REGS            16384
static struct {
	vm_offset_t address;
	uint32_t value;
	bool used;
} regs[REGS];

static uint32_t *
reg(vm_offset_t address)
{
	unsigned at = (unsigned)(address >> 2) % REGS;

	while (regs[at].used && regs[at].address != address) {
		at = (at + 1) % REGS;
	}
	if (!regs[at].used) {
		regs[at].used = true;
		regs[at].address = address;
		regs[at].value = 0;
	}
	return &regs[at].value;
}

/* every write, in order */
#define WRITES          32768
static struct {
	vm_offset_t address;
	uint32_t value;
} writes[WRITES];
static unsigned write_count;

static int
written(vm_offset_t address, uint32_t value, unsigned from)
{
	for (unsigned i = from; i < write_count && i < WRITES; i++) {
		if (writes[i].address == address && writes[i].value == value) {
			return (int)i;
		}
	}
	return -1;
}

static bool
is_cbcr(vm_offset_t address)
{
	return address == GCC + 0x71154 || address == GCC + 0x3600c || address == GCC + 0x36018 ||
	       address == GPUCC + 0x109c || address == GPUCC + 0x1078 || address == GPUCC + 0x1098 ||
	       address == GPUCC + 0x5000 || address == GPUCC + 0x1054 || address == GPUCC + 0x1060;
}

static bool
is_rcg_cmd(vm_offset_t address)
{
	return address == GPUCC + 0x101c || address == GPUCC + 0x1120;
}

/* ---- what the driver has of the kernel and the rest of the system ---------------------------------- */

vm_offset_t ml_io_map(vm_offset_t phys, vm_size_t size __unused) { return phys; }

/* the zap region is memory, not registers: a real buffer the driver writes bytes into */
static uint8_t zap_memory[0x2000];

vm_offset_t
ml_io_map_wcomb(vm_offset_t phys, vm_size_t size __unused)
{
	if (phys == ZAP_REGION) {
		return (vm_offset_t)zap_memory;
	}
	return phys;
}

/* host pointers to fake physical addresses below 4 GiB, stable and 16 KB apart */
static struct {
	uintptr_t page;
	uint64_t phys;
} phys_map[256];
static unsigned phys_count;

uint64_t
kvtophys(vm_offset_t va)
{
	uintptr_t page = va & ~(uintptr_t)(PAGE_SIZE - 1);

	for (unsigned i = 0; i < phys_count; i++) {
		if (phys_map[i].page == page) {
			return phys_map[i].phys + (va - page);
		}
	}
	if (phys_count == sizeof(phys_map) / sizeof(phys_map[0])) {
		return 0;
	}
	phys_map[phys_count].page = page;
	phys_map[phys_count].phys = 0x20000000ull + (uint64_t)phys_count * PAGE_SIZE;
	phys_count++;
	return phys_map[phys_count - 1].phys + (va - page);
}

void loader_return(void) {}
void hakios_tl(const char *format __unused, ...) {}

/* TrustZone: every PAS call succeeds, and is recorded */
#include "board/scm.h"
static int
test_scm_call(uint64_t function, uint64_t arguments, uint64_t first, uint64_t second, uint64_t third,
    uint64_t *answer);

/* the small image's firmware: synthetic files with the shapes the driver parses */
static uint8_t zap_mdt[52 + 3 * 32];
static uint8_t zap_seg[16];
static uint8_t sqe_fw[4 + 256 * 4];
static bool image_missing;

const uint8_t *
hakios_image_file(const char *dir __unused, const char *name, uint64_t *size, int *disk_out)
{
	*disk_out = 1;
	if (strcmp(name, "a610_zap.mdt") == 0) {
		if (image_missing) {
			*size = 0;
			return NULL;
		}
		*size = sizeof(zap_mdt);
		return zap_mdt;
	}
	if (strcmp(name, "a610_zap.b02") == 0) {
		*size = sizeof(zap_seg);
		return zap_seg;
	}
	if (strcmp(name, "a630_sqe.fw") == 0) {
		*size = sizeof(sqe_fw);
		return sqe_fw;
	}
	*size = 0;
	return NULL;
}

#define KERNEL 1
#define HAKIOS_MMIO_TEST 1
#define hakios_scm_call test_scm_call
#include "board/board.c"
#include "board/adreno_a610.c"
#undef hakios_scm_call

/* ---- the model's answers, after the driver's statics are known ------------------------------------- */

static unsigned scm_calls;
static struct {
	uint64_t function, first, second, third;
} scm_log[16];

static int
test_scm_call(uint64_t function, uint64_t arguments __unused, uint64_t first, uint64_t second,
    uint64_t third, uint64_t *answer)
{
	if (scm_calls < sizeof(scm_log) / sizeof(scm_log[0])) {
		scm_log[scm_calls].function = function;
		scm_log[scm_calls].first = first;
		scm_log[scm_calls].second = second;
		scm_log[scm_calls].third = third;
	}
	scm_calls++;
	*answer = 0;
	return 0;
}

static unsigned cp_me_init, cp_secure, cp_flush;
static uint32_t cp_fence_word;
static uint32_t test_rptr;
static void
cp_consume(uint32_t new_wptr)
{
	volatile uint32_t *words = ring.memory ? (volatile uint32_t *)ring.memory : NULL;
	uint32_t at = test_rptr;

	while (words != NULL && at != new_wptr) {
		uint32_t header = words[at];
		uint32_t op = header >> 16 & 0x7f;
		uint32_t count = header & 0xfff;
		uint32_t data[16];

		at = (at + 1) % A610_RB_DWORDS;
		for (uint32_t i = 0; i < count && i < 16; i++) {
			data[i] = words[at];
			at = (at + 1) % A610_RB_DWORDS;
		}
		if (op == CP_ME_INIT) {
			cp_me_init++;
		} else if (op == CP_SET_SECURE_MODE) {
			cp_secure++;
		} else if (op == CP_EVENT_WRITE && count >= 4 && data[0] == CACHE_FLUSH_TS) {
			cp_flush++;
			cp_fence_word = data[3];
			if (mem.memory != NULL) {
				*(volatile uint32_t *)mem.memory = data[3];
			}
		}
	}
	test_rptr = new_wptr;
}

uint32_t
hakios_test_rd(vm_offset_t address)
{
	return *reg(address);
}

void
hakios_test_wr(vm_offset_t address, uint32_t value)
{
	if (write_count < WRITES) {
		writes[write_count].address = address;
		writes[write_count].value = value;
	}
	write_count++;
	/* a clock branch: on while its enable bit is set, off while it is clear */
	if (is_cbcr(address)) {
		value = value & CBCR_EN ? value & ~CBCR_OFF : value | CBCR_OFF;
	}
	/* a power switch (CX at 0x106c, GX at 0x100c): collapsed while bit 0 is set */
	if (address == GPUCC + 0x106c) {
		value = value & 1 ? value & ~GDSC_PWR_ON : value | GDSC_PWR_ON;
		*reg(GPUCC + 0x1540) = value & GDSC_PWR_ON;        /* cx_hw_ctrl reports it */
	} else if (address == GPUCC + 0x100c) {
		value = value & 1 ? value & ~GDSC_PWR_ON : value | GDSC_PWR_ON;
	}
	/* an RCG update command completes at once */
	if (is_rcg_cmd(address) && (value & RCG_UPDATE)) {
		value &= ~RCG_UPDATE;
	}
	/* the command processor consumes the ring up to CP_RB_WPTR and does its packets */
	if (address == GPU + 4u * 0x807) {
		cp_consume(value % A610_RB_DWORDS);
		*reg(GPU + 4u * 0x806) = test_rptr;
	}
	*reg(address) = value;
}

#undef hakios_scm_call

static int failures;
#define CHECK(cond, ...) do { if (!(cond)) { failures++; fprintf(stderr, "FAIL %s:%d: %s: ", __FILE__, __LINE__, #cond); \
	fprintf(stderr, __VA_ARGS__); fprintf(stderr, "\n"); } } while (0)

static void
reset_model(void)
{
	memset(regs, 0, sizeof(regs));
	write_count = 0;
	phys_count = 0;
	scm_calls = 0;
	cp_me_init = cp_secure = cp_flush = 0;
	cp_fence_word = 0;
	test_rptr = 0;
	memset(zap_memory, 0, sizeof(zap_memory));
	/* a valid 32-bit ELF header with three program headers, the first a LOAD segment */
	memset(zap_mdt, 0, sizeof(zap_mdt));
	memcpy(zap_mdt, "\177ELF\1", 5);
	zap_mdt[28] = 52;                                   /* e_phoff */
	zap_mdt[44] = 3;                                    /* e_phnum */
	zap_mdt[52] = 1;                                    /* p_type LOAD, p_paddr 0 */
	zap_mdt[52 + 20] = 0x00;                            /* p_memsz 0x1000 */
	zap_mdt[52 + 21] = 0x10;
	memset(sqe_fw, 0, sizeof(sqe_fw));
}

/* the whole bring-up: power, zap, SMMU, CP self-test, then stop again */
static void
a610_bringup(void)
{
	board = "phone-a610";
	boot_args = "gpu=1";
	fake_delay_divisor = 100000;
	reset_model();
	hakios_adreno_a610_init();

	CHECK(logged("adreno: a610: phone-a610: Adreno 610 v2 (chip 0x6010001), core 300 MHz, gmem 132 KB"),
	    "board and chip said: %s", log_text);
	CHECK(logged("adreno: a610: powered:"), "powered: %s", log_text);
	CHECK(logged("adreno: a610: zap shader loaded through TrustZone (region 0x55615000, 4096 bytes)"),
	    "zap loaded: %s", log_text);
	CHECK(logged("adreno: a610: SMMU IDR"), "SMMU set up: %s", log_text);
	CHECK(logged("adreno: a610: CP up: ME_INIT, SET_SECURE_MODE 0, fence word 0xa6100001 written through the SMMU"),
	    "CP self-test passed: %s", log_text);
	CHECK(logged("adreno: a610: GPU STARTED"), "GPU started: %s", log_text);
	CHECK(logged("adreno: a610: stopped again after the self-test"), "stopped after the test: %s", log_text);

	/* TrustZone: shutdown, init_image, mem_setup, auth_and_reset, all for PAS 13 */
	CHECK(scm_calls == 4, "%u TrustZone calls", scm_calls);
	if (scm_calls == 4) {
		CHECK(scm_log[0].function == (SCM_64 | SCM_SIP | SCM_PAS_SHUTDOWN) && scm_log[0].first == 13,
		    "PAS shutdown: fn %#llx id %llu", (unsigned long long)scm_log[0].function,
		    (unsigned long long)scm_log[0].first);
		CHECK(scm_log[1].function == (SCM_64 | SCM_SIP | SCM_PAS_INIT_IMAGE) && scm_log[1].first == 13 &&
		    (scm_log[1].second >> 32) == 0, "PAS init image, low header: fn %#llx id %llu pa %#llx",
		    (unsigned long long)scm_log[1].function, (unsigned long long)scm_log[1].first,
		    (unsigned long long)scm_log[1].second);
		CHECK(scm_log[2].function == (SCM_64 | SCM_SIP | SCM_PAS_MEM_SETUP) && scm_log[2].first == 13 &&
		    scm_log[2].second == ZAP_REGION && scm_log[2].third == 0x1000,
		    "PAS mem setup: fn %#llx region %#llx size %llu", (unsigned long long)scm_log[2].function,
		    (unsigned long long)scm_log[2].second, (unsigned long long)scm_log[2].third);
		CHECK(scm_log[3].function == (SCM_64 | SCM_SIP | SCM_PAS_AUTH_AND_RESET) && scm_log[3].first == 13,
		    "PAS auth and reset: fn %#llx id %llu", (unsigned long long)scm_log[3].function,
		    (unsigned long long)scm_log[3].first);
	}

	/* the commands the model saw */
	CHECK(cp_me_init == 1 && cp_secure == 1 && cp_flush == 1,
	    "CP packets: ME_INIT %u, SET_SECURE_MODE %u, CACHE_FLUSH_TS %u", cp_me_init, cp_secure, cp_flush);
	CHECK(cp_fence_word == 0xA6100001u, "the fence value asked for: %#x", cp_fence_word);

	/* the SMMU: AArch64 descriptors, S1 translate, SCTLR 0x1167 seen, and off again after the stop */
	CHECK(*reg(SMMU + 0x1800) == 1, "CBA2R0 %#x", *reg(SMMU + 0x1800));
	CHECK(*reg(SMMU + 0x1000) == 0x1f300, "CBAR0 %#x", *reg(SMMU + 0x1000));
	CHECK(*reg(SMMU + 0x800) == 0x80010000u && *reg(SMMU + 0xc00) == 0, "SMR0 %#x S2CR0 %#x",
	    *reg(SMMU + 0x800), *reg(SMMU + 0xc00));
	CHECK(written(SMMU + CB0 + 0x0, 0x1167, 0) >= 0, "SCTLR on was written");
	CHECK(*reg(SMMU + CB0 + 0x0) == 0, "SCTLR is off after the stop: %#x", *reg(SMMU + CB0 + 0x0));

	/* the GPU clock: gfx3d from GPLL0 /2 = 300 MHz, source 5 */
	CHECK(*reg(GPUCC + 0x1020) == ((5u << 8) | 3u), "gfx3d source/divider %#x", *reg(GPUCC + 0x1020));
	CHECK(!(*reg(GPUCC + 0x100c) & GDSC_PWR_ON), "GX is off after the stop: %#x", *reg(GPUCC + 0x100c));
	CHECK(!(*reg(GPUCC + 0x106c) & GDSC_PWR_ON), "CX is off after the stop: %#x", *reg(GPUCC + 0x106c));
	CHECK(!(*reg(GCC + 0x71154) & CBCR_EN) && !(*reg(GCC + 0x3600c) & CBCR_EN) &&
	    !(*reg(GCC + 0x36018) & CBCR_EN), "GCC GPU branches are off after the stop");
	CHECK(!(*reg(GCC + 0x79004) & (1u << 15)), "GPLL0 vote is off after the stop");
}

/* gpu_mhz=600 picks GPLL0 /1 */
static void
a610_600mhz(void)
{
	board = "phone-a610";
	boot_args = "gpu=1 gpu_mhz=600";
	fake_delay_divisor = 100000;
	reset_model();
	hakios_adreno_a610_init();
	CHECK(logged("core 600 MHz"), "600 MHz said: %s", log_text);
	CHECK(*reg(GPUCC + 0x1020) == ((5u << 8) | 1u), "gfx3d source/divider %#x", *reg(GPUCC + 0x1020));
	CHECK(logged("adreno: a610: GPU STARTED"), "GPU started: %s", log_text);
}

/* no gpu= argument: nothing is touched, nothing is said */
static void
a610_no_arg(void)
{
	board = "phone-a610";
	boot_args = "";
	fake_delay_divisor = 100000;
	reset_model();
	hakios_adreno_a610_init();
	CHECK(write_count == 0 && scm_calls == 0, "%u writes, %u TrustZone calls", write_count, scm_calls);
	CHECK(!logged("adreno: a610:"), "nothing said: %s", log_text);
}

/* no zap shader in the small image: said, and whatever power_up switched on is switched off */
static void
a610_missing_zap(void)
{
	board = "phone-a610";
	boot_args = "gpu=1";
	fake_delay_divisor = 100000;
	reset_model();
	image_missing = true;
	hakios_adreno_a610_init();
	image_missing = false;
	CHECK(logged("no fw-test/a610_zap.mdt in the small image"), "missing firmware said: %s", log_text);
	CHECK(logged("adreno: a610: THE GPU IS NOT STARTED"), "failure said: %s", log_text);
	CHECK(scm_calls == 0, "%u TrustZone calls after a missing header", scm_calls);
	CHECK(!(*reg(GCC + 0x71154) & CBCR_EN) && !(*reg(GCC + 0x3600c) & CBCR_EN) &&
	    !(*reg(GCC + 0x36018) & CBCR_EN), "GCC GPU branches are off after the failure");
	CHECK(!(*reg(GPUCC + 0x100c) & GDSC_PWR_ON) && !(*reg(GPUCC + 0x106c) & GDSC_PWR_ON),
	    "GX and CX were collapsed again: GX %#x CX %#x", *reg(GPUCC + 0x100c), *reg(GPUCC + 0x106c));
}

int
main(int argc, char **argv)
{
	static const struct { const char *name; void (*run)(void); } scenarios[] = {
		{ "a610_bringup", a610_bringup }, { "a610_600mhz", a610_600mhz },
		{ "a610_no_arg", a610_no_arg }, { "a610_missing_zap", a610_missing_zap },
	};

	if (argc < 2) {
		for (unsigned i = 0; i < sizeof(scenarios) / sizeof(scenarios[0]); i++) {
			printf("%s\n", scenarios[i].name);
		}
		return 0;
	}
	for (unsigned i = 0; i < sizeof(scenarios) / sizeof(scenarios[0]); i++) {
		if (strcmp(argv[1], scenarios[i].name) == 0) {
			if (freopen("/dev/null", "w", stdout) == NULL) {
				return 2;
			}
			scenarios[i].run();
			fprintf(stderr, "%-24s %s\n", argv[1], failures ? "FAILED" : "ok");
			return failures ? 1 : 0;
		}
	}
	fprintf(stderr, "no scenario %s\n", argv[1]);
	return 2;
}
