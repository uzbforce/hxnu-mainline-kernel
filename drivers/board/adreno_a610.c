/*
 * The GPU: a pre-GMU Adreno 610 v2 (chip 0x06010001, SM6225 khaje). Unlike the A660 family in
 * board/adreno.c this GPU has no GMU, cx_misc, rscc or pdc. The sequences here are the ones proven
 * on SM6225 by TopazGpuW (MakrSas/topaz-woa) and ios-topaz's TopazAdreno.cpp:
 *
 *   1  power     GCC's GPU branches and GPLL0 vote; GPUCC CX and GX power switches; the GPU's
 *                crystal, AHB, GMU and SMMU clocks; gfx3d from GPLL0 (300 MHz, or 600 with gpu_mhz=600)
 *   2  zap       TrustZone PAS image 13: the signed a610_zap.mdt header, the a610_zap.b02 segment
 *                into gpu_region (the board's gpu { } zap-region), authenticate and reset
 *   3  SMMU      context bank 0, 4 KB granule, 4 GB of GPU addresses, SQE/ring/fence buffers mapped
 *   4  CP        the a630_sqe.fw microcode, A612 hardware clock gating, ME_INIT, SET_SECURE_MODE 0,
 *                then one CP_EVENT_WRITE (CACHE_FLUSH_TS) that must write a known word into our page
 *
 * Boot-arg gpu=1 starts it when the board lists the feature "gpu-a610v2" and has a gpu { } section.
 * After the CP self-test the GPU stays up and HakiosGPU is started, so msm clients (Mesa) can
 * allocate, map and submit buffers. Boot-arg gpu_keep=0 keeps the old self-test-then-stop
 * behaviour. A run that stops before the CP test says which stage failed and leaves the system
 * drawing in software.
 */
#include <kern/clock.h>
#include <kern/locks.h>
#include <libkern/libkern.h>
#include <mach/mach_types.h>
#include <mach/vm_param.h>
#include <pexpert/pexpert.h>
#include <sys/systm.h>
#include <vm/vm_kern.h>
#include <vm/vm_kern_xnu.h>

#include "kernel.h"
#include "scm.h"
#include "cache.h"
#include "time.h"

#include "board.h"
#include "log.h"

HAKIOS_DEFINE_SAY(true)
#define printf say

#define HAKIOS_MMIO_EXACT
#include "mmio.h"

/* ---- where the blocks are (the SoC file's clocks { } and adreno { }) ------------------------------- */

#define A610_GCC_PHYS        (a610_board->clocks.gcc)
#define A610_GCC_SIZE        0x80000u
#define A610_GPUCC_PHYS      (a610_board->adreno.gpucc)
#define A610_GPUCC_SIZE      0x9000u
#define A610_GPU_PHYS        (a610_board->adreno.gpu)
#define A610_GPU_SIZE        0x90000u
#define A610_SMMU_PHYS       (a610_board->adreno.smmu)
#define A610_SMMU_SIZE       0x10000u
#define A610_SMMU_CB0        0x8000u
#define A610_PAS_GPU         13u

#define CBCR_EN             (1u << 0)
#define CBCR_OFF            (1u << 31)
#define GDSC_COLLAPSE       (1u << 0)
#define GDSC_PWR_ON         (1u << 31)
#define RCG_UPDATE          (1u << 0)
#define SRC_GPLL0           5u

#define A610_ZAP_REGION_SIZE 0x2000u
#define A610_ZAP_SEGMENT     "a610_zap.b02"
#define A610_ZAP_HEADER      "a610_zap.mdt"
#define A610_SQE_FILE        "a630_sqe.fw"

#define A610_RB_BYTES        0x8000u
#define A610_RB_DWORDS       (A610_RB_BYTES / 4u)
#define A610_GMEM_BASE       0x100000ull
#define A610_GMEM_DEFAULT    0x21000ull

#define A610_VA_KERNEL       0xF0000000ull

extern const uint8_t *hakios_image_file(const char *dir, const char *name, uint64_t *size, int *disk_out);

static const struct hakios_board *a610_board;
static vm_offset_t gcc, gpucc, gpu, smmu;
static uint32_t core_mhz = 300;
static bool tried;
static bool gcc_axi, gcc_memnoc, gcc_snoc, gcc_pll;
static bool gx_on, cx_on, cx_gmu_on;

#define A610_VA_START        0x20000000ull
#define A610_VA_SIZE         0xC0000000ull
#define A610_VA_GRANULE      4096ull

struct a610_hole {
	uint64_t start, size;
};
static struct a610_hole a610_free[1024];
static unsigned a610_free_count;
static uint64_t a610_va_used, a610_va_lost, a610_va_holes;
static uint32_t a610_va_live, a610_va_refused;
static bool a610_kept;
static uint32_t a610_fence;
static uint64_t a610_ring_va, a610_fence_va;

/*
 * How long each submission took, as seen when its fence was first found done. The GPU writes the
 * fence after CP_WAIT_FOR_IDLE, so this includes the polling delay of the waiter, but it shows
 * whether the core is the thing a frame waits for or not (HakiosGPU's 5-second report).
 */
#define A610_PENDING 64
static struct {
	uint32_t fence;
	uint64_t submitted;
} a610_pending[A610_PENDING];
static unsigned a610_pending_next;
static uint64_t a610_worked_ns;
static uint32_t a610_worked_count, a610_worked_by[7];

/* ---- register access ------------------------------------------------------------------------------- */

static void
a610_wr(vm_offset_t base, uint32_t offset, uint32_t value)
{
	hakios_barrier();
	wr(base + offset, value);
}

static void
a610_rmw(vm_offset_t base, uint32_t offset, uint32_t clear, uint32_t set)
{
	a610_wr(base, offset, (rd(base + offset) & ~clear) | set);
}

static bool
a610_poll(vm_offset_t base, uint32_t offset, uint32_t mask, uint32_t want, uint32_t us)
{
	for (uint32_t i = 0; i <= us; i++) {
		if ((rd(base + offset) & mask) == want) {
			return true;
		}
		delay_for_interval(1, NSEC_PER_USEC);
	}
	return false;
}

static void
a610_gpu_wr(uint32_t reg, uint32_t value)
{
	a610_wr(gpu, 4u * reg, value);
}

static void
a610_gpu_wr64(uint32_t reg, uint64_t value)
{
	a610_gpu_wr(reg, (uint32_t)value);
	a610_gpu_wr(reg + 1, (uint32_t)(value >> 32));
}

static uint32_t
a610_gpu_rd(uint32_t reg)
{
	return rd(gpu + 4u * reg);
}

static void
a610_to_memory(void *memory, size_t size)
{
	hakios_cache_clean((uintptr_t)memory, (uintptr_t)memory + size);
	hakios_barrier();
}

/* ---- power (TopazGpuW PowerUp) -------------------------------------------------------------------- */

static bool
a610_branch_on(vm_offset_t base, uint32_t offset, const char *name)
{
	a610_rmw(base, offset, 0, CBCR_EN);
	if (!a610_poll(base, offset, CBCR_OFF, 0, 200)) {
		printf("adreno: a610: %s stays off (%#x)\n", name, rd(base + offset));
		return false;
	}
	return true;
}

static bool
a610_rcg_set(uint32_t cmd, uint32_t source, uint32_t divider)
{
	a610_wr(gpucc, cmd + 4, (source << 8) | (2u * divider - 1u));
	a610_rmw(gpucc, cmd, 0, RCG_UPDATE);
	if (!a610_poll(gpucc, cmd, RCG_UPDATE, 0, 500)) {
		printf("adreno: a610: gpucc rcg %#x does not take %u/%u (%#x)\n", cmd, source, divider,
		    rd(gpucc + cmd));
		return false;
	}
	return true;
}

static bool
a610_gdsc_on(uint32_t gdscr, uint32_t bcr, uint32_t clamp, uint32_t status)
{
	if (bcr != 0) {
		a610_rmw(gpucc, bcr, 0, 1);
		delay_for_interval(1, NSEC_PER_USEC);
		a610_rmw(gpucc, bcr, 1, 0);
	}
	if (clamp != 0) {
		a610_rmw(gpucc, clamp, 1, 0);
	}
	a610_rmw(gpucc, gdscr, GDSC_COLLAPSE, 0);
	delay_for_interval(1, NSEC_PER_USEC);
	if (!a610_poll(gpucc, status, GDSC_PWR_ON, GDSC_PWR_ON, 500)) {
		printf("adreno: a610: GDSC at gpucc+%#x did not turn on (status %#x)\n", gdscr,
		    rd(gpucc + status));
		return false;
	}
	return true;
}

static void
a610_power_cycle_if_on(void)
{
	if ((rd(gpucc + 0x100c) & GDSC_PWR_ON) == 0 && (rd(gpucc + 0x1540) & GDSC_PWR_ON) == 0) {
		return;
	}
	printf("adreno: a610: GPU was already on (GX %#x CX %#x): power cycling\n", rd(gpucc + 0x100c),
	    rd(gpucc + 0x1540));
	if (rd(gpucc + 0x100c) & GDSC_PWR_ON) {
		a610_gpu_wr(0x808, 0);          /* CP_SQE_CNTL: stop */
	}
	a610_rmw(gpucc, 0x1054, CBCR_EN, 0);
	a610_rmw(gpucc, 0x100c, 0, GDSC_COLLAPSE);
	a610_rmw(gpucc, 0x1508, 0, 1);
	a610_poll(gpucc, 0x100c, GDSC_PWR_ON, 0, 1000);
	a610_rmw(gpucc, 0x1098, CBCR_EN, 0);
	a610_rmw(gpucc, 0x106c, 0, GDSC_COLLAPSE);
	delay_for_interval(1000, NSEC_PER_USEC);
}

static bool
a610_power_up(void)
{
	a610_power_cycle_if_on();
	gcc_pll = true;
	a610_rmw(gcc, 0x79004, 0, 1u << 15);                    /* GPLL0 to the GPU CC */
	/* (as TopazGPU: these three branches report off here; go on) */
	gcc_axi = true;
	(void)a610_branch_on(gcc, 0x71154, "gcc_bimc_gpu_axi");
	gcc_memnoc = true;
	(void)a610_branch_on(gcc, 0x3600c, "gcc_gpu_memnoc_gfx");
	gcc_snoc = true;
	(void)a610_branch_on(gcc, 0x36018, "gcc_gpu_snoc_dvm_gfx");
	if (!a610_gdsc_on(0x106c, 0, 0, 0x1540)) {               /* CX */
		return false;
	}
	cx_on = true;
	if (!a610_branch_on(gpucc, 0x109c, "gpucc_cxo") ||
	    !a610_branch_on(gpucc, 0x1078, "gpucc_ahb")) {
		return false;
	}
	if (!a610_rcg_set(0x1120, SRC_GPLL0, 3)) {               /* gmu 200 MHz */
		return false;
	}
	a610_rmw(gpucc, 0x1098, 0xff0, 0xff0);
	cx_gmu_on = true;
	(void)a610_branch_on(gpucc, 0x1098, "gpucc_cx_gmu");
	(void)a610_branch_on(gpucc, 0x5000, "gpucc_hlos1_vote_gpu_smmu");
	if (!a610_gdsc_on(0x100c, 0x1008, 0x1508, 0x100c)) {     /* GX */
		return false;
	}
	gx_on = true;
	/* gfx3d from GPLL0: /2 = 300 MHz, /1 = 600 MHz */
	if (!a610_rcg_set(0x101c, SRC_GPLL0, core_mhz >= 600 ? 1 : 2)) {
		return false;
	}
	a610_rmw(gpucc, 0x1054, 0, (1u << 14) | (1u << 13));
	if (!a610_branch_on(gpucc, 0x1054, "gpucc_gx_gfx3d")) {
		return false;
	}
	(void)a610_branch_on(gpucc, 0x1060, "gpucc_gx_cxo");
	printf("adreno: a610: powered: RBBM_STATUS %#x, gfx3d %u MHz\n", a610_gpu_rd(0x210), core_mhz);
	return true;
}

static void
a610_bus_drain(void)
{
	if (gpu == 0) {
		return;
	}
	a610_gpu_wr(0x16, 1);                                    /* RBBM_GBIF_HALT */
	(void)a610_poll(gpu, 4u * 0x17, 1, 1, 1000);
	a610_gpu_wr(0x3c45, 3);                                  /* GBIF_HALT: client and arbiter */
	(void)a610_poll(gpu, 4u * 0x3c46, 3, 3, 1000);
	a610_gpu_wr(0x3c45, 0);
}

static void
a610_stop(void)
{
	if (gpucc == 0) {
		return;
	}
	if (gx_on) {
		a610_gpu_wr(0x808, 0);                          /* stop the command processor */
	}
	if (smmu != 0) {
		a610_wr(smmu, A610_SMMU_CB0 + 0x000, 0);         /* translation off */
	}
	if (gx_on) {
		a610_rmw(gpucc, 0x1054, CBCR_EN, 0);
		a610_rmw(gpucc, 0x100c, 0, GDSC_COLLAPSE);
		a610_rmw(gpucc, 0x1508, 0, 1);
		a610_poll(gpucc, 0x100c, GDSC_PWR_ON, 0, 1000);
		a610_rmw(gpucc, 0x1098, CBCR_EN, 0);
		gx_on = false;
	}
	if (cx_gmu_on) {
		a610_rmw(gpucc, 0x1098, CBCR_EN, 0);
		cx_gmu_on = false;
	}
	if (cx_on) {
		a610_rmw(gpucc, 0x106c, 0, GDSC_COLLAPSE);
		cx_on = false;
	}
	if (gcc_axi) {
		a610_rmw(gcc, 0x71154, CBCR_EN, 0);
		gcc_axi = false;
	}
	if (gcc_snoc) {
		a610_rmw(gcc, 0x36018, CBCR_EN, 0);
		gcc_snoc = false;
	}
	if (gcc_memnoc) {
		a610_rmw(gcc, 0x3600c, CBCR_EN, 0);
		gcc_memnoc = false;
	}
	if (gcc_pll) {
		a610_rmw(gcc, 0x79004, 1u << 15, 0);
		gcc_pll = false;
	}
}

/* ---- memory below 4 GiB ---------------------------------------------------------------------------- */

#if defined(FAKEKERNEL_H)
#define A610_LOW_PHYS_MAX_PNUM  0
#else
#define A610_LOW_PHYS_MAX_PNUM  ((ppnum_t)(atop(0x100000000ULL) - 1))
#endif

struct a610_block {
	uint8_t *memory;
	uint64_t phys;
	uint64_t size;
};

static struct a610_block ring, sqe, mem;

static bool
a610_buf_new(struct a610_block *b, uint64_t size, const char *name)
{
	vm_offset_t address = 0;

	size = round_page(size);
	if (kmem_alloc_contig(kernel_map, &address, (vm_size_t)size, PAGE_MASK, A610_LOW_PHYS_MAX_PNUM, 0,
	    KMA_KOBJECT | KMA_ZERO | KMA_DATA, VM_KERN_MEMORY_IOKIT) != KERN_SUCCESS) {
		printf("adreno: a610: no memory for %s (%llu bytes)\n", name, (unsigned long long)size);
		return false;
	}
	b->memory = (uint8_t *)address;
	b->size = size;
	b->phys = kvtophys(address);
	if ((b->phys >> 32) != 0) {
		printf("adreno: a610: %s is above 4 GiB (%#llx): the GPU cannot reach it\n", name,
		    (unsigned long long)b->phys);
		return false;
	}
	bzero(b->memory, (size_t)size);
	printf("adreno: a610: %s: %llu bytes, physical %#llx\n", name, (unsigned long long)size,
	    (unsigned long long)b->phys);
	return true;
}

/* ---- TrustZone: the zap shader (PAS image 13) ------------------------------------------------------ */

static uint32_t
load32(const uint8_t *p)
{
	uint32_t value;

	memcpy(&value, p, sizeof(value));
	return value;
}

static bool
a610_scm(const char *what, uint64_t function, uint64_t arguments, uint64_t first, uint64_t second,
    uint64_t third)
{
	uint64_t answer = ~0ull;
	int32_t result = hakios_scm_call(function, arguments, first, second, third, &answer);

	if (result != 0 || answer != 0) {
		printf("adreno: a610: TrustZone %s: status %d, answer %#llx\n", what, result,
		    (unsigned long long)answer);
		return false;
	}
	return true;
}

static const uint8_t *
a610_image(const char *name, uint64_t *size)
{
	int disk = -1;
	const uint8_t *data = hakios_image_file(a610_board->gpu.firmware, name, size, &disk);

	if (data == NULL) {
		printf("adreno: a610: no %s/%s in the small image: put the phone's /vendor/firmware/%s into "
		    "fw-gpu/ and run userland/build.sh\n", a610_board->gpu.firmware, name, name);
		return NULL;
	}
	printf("adreno: a610: %s/%s: %llu bytes in /dev/md%d\n", a610_board->gpu.firmware, name,
	    (unsigned long long)*size, disk);
	return data;
}

static bool
a610_zap_load(void)
{
	const uint8_t *mdt, *segment;
	uint64_t mdt_size = 0, segment_size = 0, st;
	struct a610_block header;
	vm_offset_t region;
	uint32_t phoff, phnum, min_a = 0xffffffffu, max_a = 0, seg_paddr = 0;
	uint64_t function = SCM_64 | SCM_SIP;

	mdt = a610_image(A610_ZAP_HEADER, &mdt_size);
	if (mdt == NULL || mdt_size < 52 || mdt_size > PAGE_SIZE) {
		printf("adreno: a610: %s is not a usable ELF header (%llu bytes)\n", A610_ZAP_HEADER,
		    (unsigned long long)mdt_size);
		return false;
	}
	if (memcmp(mdt, "\177ELF\1", 5) != 0) {
		printf("adreno: a610: %s is not a 32-bit ELF\n", A610_ZAP_HEADER);
		return false;
	}
	phoff = load32(mdt + 28);
	phnum = (uint32_t)mdt[44] | (uint32_t)mdt[45] << 8;
	for (uint32_t i = 0; i < phnum && phoff + 32 * (i + 1) <= mdt_size; i++) {
		const uint8_t *ph = mdt + phoff + 32 * i;
		uint32_t paddr = load32(ph + 12), memsz = load32(ph + 20), flags = load32(ph + 24);
		if (load32(ph) == 1 && memsz != 0 && ((flags >> 24) & 7) != 2) {
			min_a = paddr < min_a ? paddr : min_a;
			uint32_t end = (paddr + memsz + 0xfffu) & ~0xfffu;
			max_a = end > max_a ? end : max_a;
			seg_paddr = paddr;
		}
	}
	if (max_a <= min_a || max_a - min_a > A610_ZAP_REGION_SIZE) {
		printf("adreno: a610: zap layout unexpected (min %#x max %#x)\n", min_a, max_a);
		return false;
	}
	if (a610_board->gpu.zap_region == 0) {
		printf("adreno: a610: the board's gpu { } has no zap-region\n");
		return false;
	}
	if (!a610_buf_new(&header, PAGE_SIZE, "zap header")) {
		return false;
	}
	memcpy(header.memory, mdt, (size_t)mdt_size);
	a610_to_memory(header.memory, (size_t)mdt_size);

	/* A previous kernel may have left the zap shader loaded: give it up first. */
	(void)hakios_scm_call(function | SCM_PAS_SHUTDOWN, SCM_ONE_VALUE, A610_PAS_GPU, 0, 0, &st);
	if (!a610_scm("takes the zap shader's header", function | SCM_PAS_INIT_IMAGE, SCM_VALUE_AND_BUFFER,
	    A610_PAS_GPU, header.phys, 0)) {
		return false;
	}
	if (!a610_scm("takes the zap shader's place", function | SCM_PAS_MEM_SETUP, SCM_THREE_VALUES,
	    A610_PAS_GPU, a610_board->gpu.zap_region, max_a - min_a)) {
		return false;
	}
	segment = a610_image(A610_ZAP_SEGMENT, &segment_size);
	if (segment == NULL || segment_size == 0) {
		return false;
	}
	region = ml_io_map_wcomb(a610_board->gpu.zap_region, A610_ZAP_REGION_SIZE);
	if (region == 0) {
		printf("adreno: a610: cannot map the zap region %#x\n", a610_board->gpu.zap_region);
		return false;
	}
	{
		volatile uint32_t *words = (volatile uint32_t *)region;
		for (uint32_t i = 0; i < A610_ZAP_REGION_SIZE; i += 4) {
			words[i / 4] = 0;
		}
	}
	{
		volatile uint8_t *dst = (volatile uint8_t *)region;
		uint32_t at = seg_paddr - min_a;
		uint32_t count = (uint32_t)(segment_size < A610_ZAP_REGION_SIZE - at ?
		    segment_size : A610_ZAP_REGION_SIZE - at);
		for (uint32_t i = 0; i < count; i++) {
			dst[at + i] = segment[i];
		}
	}
	hakios_barrier();
	if (!a610_scm("does not authenticate and start the zap shader", function | SCM_PAS_AUTH_AND_RESET,
	    SCM_ONE_VALUE, A610_PAS_GPU, 0, 0)) {
		return false;
	}
	printf("adreno: a610: zap shader loaded through TrustZone (region %#x, %u bytes)\n",
	    a610_board->gpu.zap_region, max_a - min_a);
	return true;
}

/* ---- SMMU stage-1 tables (4 KB granule, 4 GB of GPU addresses) ------------------------------------- */

#define PTE_VALID           (1ull << 0)
#define PTE_TABLE           (1ull << 1)
#define PTE_AP_UNPRIV       (1ull << 6)
#define PTE_AP_RO           (1ull << 7)
#define PTE_SH_OUTER        (2ull << 8)
#define PTE_AF              (1ull << 10)
#define PTE_NOT_GLOBAL      (1ull << 11)
#define PTE_PAGE            (PTE_VALID | PTE_TABLE | PTE_AP_UNPRIV | PTE_SH_OUTER | PTE_AF | PTE_NOT_GLOBAL)

#define A610_TABLE_CHUNKS 512

struct a610_table {
	uint64_t *va;
	uint64_t pa;
	int chunk;
};

static struct a610_table l1, l2[4], l3_tables[2048];
static uint64_t *l3_of[2048];           /* one table for each 2 MB of GPU addresses */
static struct a610_block table_chunks[A610_TABLE_CHUNKS];
static bool table_chunk_dirty[A610_TABLE_CHUNKS];
static unsigned table_chunk_count, table_chunk_used = 4;
static uint8_t *table_chunk_va;
static uint64_t table_chunk_pa;
static uint64_t kernel_va_next = A610_VA_KERNEL;

/* The SMMU walks these descriptors from memory (TCR bit 23: non-cacheable walks). */
static void
a610_tables_to_memory(void)
{
	for (unsigned i = 0; i < table_chunk_count; i++) {
		if (table_chunk_dirty[i]) {
			a610_to_memory(table_chunks[i].memory, PAGE_SIZE);
			table_chunk_dirty[i] = false;
		}
	}
}

static void
a610_table_dirty(const struct a610_table *table)
{
	if (table->chunk >= 0 && table->chunk < (int)table_chunk_count) {
		table_chunk_dirty[table->chunk] = true;
	}
}

static bool
a610_table_alloc(struct a610_table *table)
{
	if (table_chunk_va == NULL || table_chunk_used == PAGE_SIZE / 4096) {
		if (table_chunk_count >= A610_TABLE_CHUNKS) {
			return false;
		}
		if (!a610_buf_new(&table_chunks[table_chunk_count], PAGE_SIZE, "smmu tables")) {
			return false;
		}
		table_chunk_va = table_chunks[table_chunk_count].memory;
		table_chunk_pa = table_chunks[table_chunk_count].phys;
		table_chunk_count++;
		table_chunk_used = 0;
	}
	table->va = (uint64_t *)(table_chunk_va + 4096 * table_chunk_used);
	table->pa = table_chunk_pa + 4096 * table_chunk_used;
	table->chunk = (int)(table_chunk_count - 1);
	table_chunk_dirty[table->chunk] = true;
	table_chunk_used++;
	bzero(table->va, 4096);
	return true;
}

static uint64_t *
a610_l3_for(uint64_t va, bool create)
{
	uint32_t i1 = (uint32_t)(va >> 30), i2 = (uint32_t)((va >> 21) & 511), i3 = (uint32_t)(va >> 21);

	if (i1 >= 4 || i3 >= sizeof(l3_tables) / sizeof(l3_tables[0])) {
		return NULL;
	}
	if (l2[i1].va == NULL) {
		if (!create || !a610_table_alloc(&l2[i1])) {
			return NULL;
		}
		l1.va[i1] = l2[i1].pa | PTE_VALID | PTE_TABLE;
		a610_table_dirty(&l1);
	}
	if (l3_of[i3] == NULL) {
		if (!create || !a610_table_alloc(&l3_tables[i3])) {
			return NULL;
		}
		l3_of[i3] = l3_tables[i3].va;
		l2[i1].va[i2] = l3_tables[i3].pa | PTE_VALID | PTE_TABLE;
		a610_table_dirty(&l2[i1]);
	}
	return l3_of[i3];
}

static bool
a610_mmu_map(uint64_t va, uint64_t pa, bool read_only)
{
	uint64_t *table;
	uint32_t i3;

	if ((va >> 32) != 0 || (pa >> 36) != 0) {
		return false;
	}
	table = a610_l3_for(va, true);
	if (table == NULL) {
		return false;
	}
	table[(va >> 12) & 511] = (pa & 0x0000fffffffff000ull) | PTE_PAGE | (read_only ? PTE_AP_RO : 0);
	i3 = (uint32_t)(va >> 21);
	a610_table_dirty(&l3_tables[i3]);
	return true;
}

static bool
a610_mmu_unmap(uint64_t va)
{
	uint64_t *table;
	uint32_t i3;

	if ((va >> 32) != 0) {
		return false;
	}
	table = a610_l3_for(va, false);
	if (table == NULL) {
		return true;
	}
	table[(va >> 12) & 511] = 0;
	i3 = (uint32_t)(va >> 21);
	a610_table_dirty(&l3_tables[i3]);
	return true;
}

static bool
a610_tlb_flush(void)
{
	hakios_barrier();
	a610_wr(smmu, A610_SMMU_CB0 + 0x610, 0);                 /* CB_TLBIASID */
	a610_wr(smmu, A610_SMMU_CB0 + 0x7f0, 0);                 /* CB_TLBSYNC */
	return a610_poll(smmu, A610_SMMU_CB0 + 0x7f4, 1, 0, 1000);
}

static void
a610_smmu_fault(const char *tag)
{
	printf("adreno: a610: [%s] SMMU gfsr %#x CB0 FSR %#x FAR %#x%08x FSYNR0 %#x\n", tag,
	    rd(smmu + 0x48), rd(smmu + A610_SMMU_CB0 + 0x58), rd(smmu + A610_SMMU_CB0 + 0x64),
	    rd(smmu + A610_SMMU_CB0 + 0x60), rd(smmu + A610_SMMU_CB0 + 0x68));
}

static bool
a610_smmu_setup(void)
{
	if (l1.va == NULL && !a610_table_alloc(&l1)) {
		return false;
	}
	a610_wr(smmu, A610_SMMU_CB0 + 0x000, 0);                 /* SCTLR off while programming */
	a610_wr(smmu, A610_SMMU_CB0 + 0x058, 0xffffffff);        /* FSR clear */
	a610_wr(smmu, 0x1800, 1);                                /* CBA2R0: AArch64 descriptors */
	a610_wr(smmu, 0x1000, 0x0001f300);                       /* CBAR0: S1 translate, S2 bypass */
	a610_wr(smmu, A610_SMMU_CB0 + 0x010, 0x38001);           /* TCR2: SEP upstream, PASize 36 bits */
	a610_wr(smmu, A610_SMMU_CB0 + 0x030, 0x802020);          /* TCR: SH0 outer, EPD1, T0SZ 32, NC walks */
	a610_wr(smmu, A610_SMMU_CB0 + 0x020, (uint32_t)l1.pa);
	a610_wr(smmu, A610_SMMU_CB0 + 0x024, (uint32_t)(l1.pa >> 32));
	a610_wr(smmu, A610_SMMU_CB0 + 0x028, 0);                 /* TTBR1 */
	a610_wr(smmu, A610_SMMU_CB0 + 0x02c, 0);
	a610_wr(smmu, A610_SMMU_CB0 + 0x038, 0xf404ff44);        /* MAIR0: NC, WBRWA, device */
	a610_wr(smmu, A610_SMMU_CB0 + 0x03c, 0);
	a610_wr(smmu, A610_SMMU_CB0 + 0x000, 0x1167);            /* SCTLR: ASIDPNE HUPCF CFIE CFRE AFE TRE M */
	a610_wr(smmu, 0xc00, 0);                                 /* S2CR0 -> CB0 */
	a610_wr(smmu, 0x800, (1u << 31) | (1u << 16));           /* SMR0: SID 0 */
	a610_tlb_flush();
	printf("adreno: a610: SMMU IDR %08x %08x %08x TTBR0 %08x%08x SCTLR %#x TCR %#x TCR2 %#x CBAR %#x\n",
	    rd(smmu + 0x20), rd(smmu + 0x24), rd(smmu + 0x28),
	    rd(smmu + A610_SMMU_CB0 + 0x24), rd(smmu + A610_SMMU_CB0 + 0x20),
	    rd(smmu + A610_SMMU_CB0), rd(smmu + A610_SMMU_CB0 + 0x30),
	    rd(smmu + A610_SMMU_CB0 + 0x10), rd(smmu + 0x1000));
	return true;
}

static bool
a610_buf_map(struct a610_block *b, uint64_t *iova)
{
	b->size = round_page(b->size);
	*iova = kernel_va_next;
	kernel_va_next += b->size + 4096;                        /* guard page */
	for (uint64_t off = 0; off < b->size; off += 4096) {
		if (!a610_mmu_map(*iova + off, b->phys + off, false)) {
			return false;
		}
	}
	return true;
}

/* ---- CP (TopazGpuW HwStart + one CACHE_FLUSH_TS self-test) ----------------------------------------- */

#define CP_INDIRECT_BUFFER  0x3f
#define CP_EVENT_WRITE      0x46
#define CP_ME_INIT          0x48
#define CP_SET_SECURE_MODE  0x66
#define CACHE_FLUSH_TS      4
#define A610_SELFTEST_WORD  0xA6100001u

static uint32_t wptr;

static uint32_t
a610_par(uint32_t v)
{
	return (0x9669u >> (0xf & (v ^ (v >> 4) ^ (v >> 8) ^ (v >> 12) ^ (v >> 16) ^ (v >> 20) ^
	    (v >> 24) ^ (v >> 28)))) & 1;
}

static uint32_t
a610_pkt7(uint32_t op, uint32_t count)
{
	return 0x70000000u | count | (a610_par(count) << 15) | ((op & 0x7f) << 16) |
	    (a610_par(op) << 23);
}

static void
a610_emit(uint32_t value)
{
	((volatile uint32_t *)ring.memory)[wptr % A610_RB_DWORDS] = value;
	wptr++;
}

static void
a610_kick(void)
{
	a610_to_memory(ring.memory, ring.size);
	a610_gpu_wr(0x807, wptr % A610_RB_DWORDS);               /* CP_RB_WPTR */
}

static bool
a610_ring_idle(uint32_t ms)
{
	for (uint32_t i = 0; i < ms * 100; i++) {
		if (a610_gpu_rd(0x806) == wptr % A610_RB_DWORDS) {
			return true;
		}
		delay_for_interval(10, NSEC_PER_USEC);
	}
	printf("adreno: a610: ring stuck: rptr %u wptr %u RBBM_STATUS %#x CP_HW_FAULT %#x\n",
	    a610_gpu_rd(0x806), wptr % A610_RB_DWORDS, a610_gpu_rd(0x210), a610_gpu_rd(0x821));
	a610_smmu_fault("ring");
	return false;
}

static const uint32_t a612_hwcg[][2] = {        /* Linux a6xx_catalog.c a612_hwcg (the A610 uses it) */
	{ 0x000B0, 0x22222222 }, { 0x000B4, 0x02222220 }, { 0x000B8, 0x00000081 }, { 0x000BC, 0x0000f3cf },
	{ 0x000C0, 0x22222222 }, { 0x000C4, 0x22222222 }, { 0x000C8, 0x22222222 }, { 0x000CC, 0x00022222 },
	{ 0x000D0, 0x11111111 }, { 0x000D4, 0x11111111 }, { 0x000D8, 0x11111111 }, { 0x000DC, 0x00011111 },
	{ 0x000E0, 0x77777777 }, { 0x000E4, 0x77777777 }, { 0x000E8, 0x77777777 }, { 0x000EC, 0x00077777 },
	{ 0x000F0, 0x22222222 }, { 0x000F4, 0x01202222 }, { 0x000F8, 0x00002220 }, { 0x00100, 0x00040f00 },
	{ 0x00104, 0x05522022 }, { 0x00105, 0x00005555 }, { 0x00106, 0x00000011 }, { 0x00107, 0x00445044 },
	{ 0x00108, 0x04222222 }, { 0x00111, 0x00002222 }, { 0x00114, 0x02222222 }, { 0x00117, 0x00000002 },
	{ 0x0011B, 0x00002222 }, { 0x00109, 0x00004000 }, { 0x00112, 0x00002222 }, { 0x00115, 0x00000200 },
	{ 0x0011C, 0x00000000 }, { 0x0010A, 0x00000000 }, { 0x00113, 0x00000000 }, { 0x00116, 0x04104004 },
	{ 0x0011D, 0x00000000 }, { 0x0010B, 0x22222222 }, { 0x00110, 0x00000004 }, { 0x0010F, 0x00000002 },
	{ 0x00533, 0x00000182 }, { 0x00044, 0x00000000 }, { 0x00042, 0x00000000 }, { 0x00118, 0x00000222 },
	{ 0x00119, 0x00000111 }, { 0x0011A, 0x00000555 },
};

static void
a610_hw_init_regs(void)
{
	static const uint32_t addr_mode[] = { 0x842, 0xC01, 0x8601, 0x8e05, 0x9e01, 0xbe05, 0xa601, 0x9601,
		0xE00, 0xae01, 0xb601, 0xF810 };
	uint64_t gmem = a610_board->gpu.gmem_bytes ? a610_board->gpu.gmem_bytes : A610_GMEM_DEFAULT;

	a610_gpu_wr(0x3c45, 0);
	(void)a610_gpu_rd(0x3c45);
	a610_gpu_wr(0x16, 0);
	(void)a610_gpu_rd(0x16);
	a610_gpu_wr(0xF803, 0);
	a610_gpu_wr64(0xF800, 0);
	a610_gpu_wr(0xF802, 0);
	for (unsigned i = 0; i < sizeof(addr_mode) / sizeof(addr_mode[0]); i++) {
		a610_gpu_wr(addr_mode[i], 1);
	}
	for (unsigned i = 0; i < sizeof(a612_hwcg) / sizeof(a612_hwcg[0]); i++) {
		a610_gpu_wr(a612_hwcg[i][0], a612_hwcg[i][1]);
	}
	a610_gpu_wr(0xAE, 0xaaa8aa82);                  /* RBBM_CLOCK_CNTL: a610 clock_cntl_on */
	for (unsigned i = 0; i < 4; i++) {
		a610_gpu_wr(0x3c03 + i, 0x00071620);
	}
	a610_gpu_wr(0x11, 3);
	a610_gpu_wr64(0xE05, 0x1fffffffff000ull + 0xfc0);
	a610_gpu_wr64(0xE09, 0x1fffffffff000ull);
	a610_gpu_wr64(0xE07, 0x1fffffffff000ull);
	a610_gpu_wr64(0xE0B, A610_GMEM_BASE);
	a610_gpu_wr64(0xE0D, A610_GMEM_BASE + gmem - 1);
	a610_gpu_wr(0xE18, 0x804);
	a610_gpu_wr(0xE17, 4);
	a610_gpu_wr(0x8c2, 0x00800060);
	a610_gpu_wr(0x8c1, 0x40201b16);
	a610_gpu_wr(0x8C3, 48);
	a610_gpu_wr(0x9e00, 0x00080000);
	a610_gpu_wr(0x98d, 1);
	a610_gpu_wr(0x1f, (1u << 30) | 0x3ffff);
	a610_gpu_wr(0xe19, 0x81);
	a610_gpu_wr(0x500, 1);                           /* RBBM_PERFCTR_CNTL */
	a610_gpu_wr(0x90E, 47);                          /* CP_MEM_POOL_DBG_ADDR */
	a610_gpu_wr(0x50B, 0xffffffff);                  /* RBBM_PERFCTR_GPU_BUSY_MASKED */
	a610_gpu_wr(0x8D0, 0);                           /* CP_PERFCTR_CP_SEL0 */
	a610_gpu_wr(0x8e08, 0x9);                        /* RB_NC_MODE_CNTL */
	a610_gpu_wr(0xb604, 0x9);                        /* TPL1_NC_MODE_CNTL */
	a610_gpu_wr(0xae02, 0x9);                        /* SP_NC_MODE_CNTL */
	a610_gpu_wr(0xE01, 1u << 23);                    /* UCHE_MODE_CNTL */
	a610_gpu_wr(0x534, 0);                           /* RBBM_NC_MODE_CNTL */
}

static bool
a610_cp_start(void)
{
	const uint8_t *fw;
	uint64_t fw_size = 0, sqe_iova = 0, ring_iova = 0, mem_iova = 0;

	fw = a610_image(A610_SQE_FILE, &fw_size);
	if (fw == NULL || fw_size <= 4) {
		return false;
	}
	if (sqe.memory == NULL && !a610_buf_new(&sqe, fw_size - 4, "sqe microcode")) {
		return false;
	}
	if (ring.memory == NULL && !a610_buf_new(&ring, A610_RB_BYTES, "cp ring")) {
		return false;
	}
	if (mem.memory == NULL && !a610_buf_new(&mem, PAGE_SIZE, "fence page")) {
		return false;
	}
	if (!a610_buf_map(&sqe, &sqe_iova) || !a610_buf_map(&ring, &ring_iova) ||
	    !a610_buf_map(&mem, &mem_iova)) {
		printf("adreno: a610: cannot map the CP buffers in the SMMU\n");
		return false;
	}
	a610_ring_va = ring_iova;
	a610_fence_va = mem_iova;
	a610_tables_to_memory();
	printf("adreno: a610: SMMU maps: l1[%u] %#llx l2[%u] %#llx l3[0] %#llx (sqe iova %#llx, ring %#llx, fence %#llx)\n",
	    (unsigned)(sqe_iova >> 30), (unsigned long long)l1.va[sqe_iova >> 30],
	    (unsigned)((sqe_iova >> 21) & 511),
	    (unsigned long long)(l2[sqe_iova >> 30].va ? l2[sqe_iova >> 30].va[(sqe_iova >> 21) & 511] : 0),
	    (unsigned long long)(l3_of[sqe_iova >> 21] ? l3_of[sqe_iova >> 21][(sqe_iova >> 12) & 511] : 0),
	    (unsigned long long)sqe_iova, (unsigned long long)ring_iova, (unsigned long long)mem_iova);
	memcpy(sqe.memory, fw + 4, (size_t)fw_size - 4);
	a610_to_memory(sqe.memory, sqe.size);
	a610_tlb_flush();
	a610_hw_init_regs();
	a610_gpu_wr64(0x830, sqe_iova);                  /* CP_SQE_INSTR_BASE */
	a610_gpu_wr64(0x800, ring_iova);                 /* CP_RB_BASE */
	a610_gpu_wr(0x802, 12u | (2u << 8) | (1u << 27));        /* CP_RB_CNTL */
	wptr = 0;
	a610_gpu_wr(0x807, 0);
	a610_to_memory(mem.memory, mem.size);
	hakios_barrier();
	a610_gpu_wr(0x808, 1);                           /* CP_SQE_CNTL */

	a610_emit(a610_pkt7(CP_ME_INIT, 8));
	a610_emit(0x2f);
	a610_emit(3);
	a610_emit(0x20000000);
	for (int i = 0; i < 5; i++) {
		a610_emit(0);
	}
	a610_kick();
	if (!a610_ring_idle(100)) {
		return false;
	}
	a610_emit(a610_pkt7(CP_SET_SECURE_MODE, 1));
	a610_emit(0);
	a610_kick();
	if (!a610_ring_idle(100)) {
		return false;
	}
	/* One event: write a known word through the SMMU into our fence page. */
	a610_emit(a610_pkt7(CP_EVENT_WRITE, 4));
	a610_emit(CACHE_FLUSH_TS);
	a610_emit((uint32_t)mem_iova);
	a610_emit((uint32_t)(mem_iova >> 32));
	a610_emit(A610_SELFTEST_WORD);
	a610_kick();
	if (!a610_ring_idle(100)) {
		return false;
	}
	hakios_cache_invalidate((uintptr_t)mem.memory, (uintptr_t)mem.memory + 64);
	hakios_barrier();
	{
		volatile uint32_t *fence = (volatile uint32_t *)mem.memory;
		if (*fence != A610_SELFTEST_WORD) {
			printf("adreno: a610: CP did not write the fence word (read %#x, wanted %#x)\n",
			    *fence, A610_SELFTEST_WORD);
			a610_smmu_fault("self-test");
			return false;
		}
	}
	printf("adreno: a610: CP up: ME_INIT, SET_SECURE_MODE 0, fence word %#x written through the SMMU\n",
	    A610_SELFTEST_WORD);
	return true;
}

static bool
a610_hw_start(void)
{
	gcc = ml_io_map(A610_GCC_PHYS, A610_GCC_SIZE);
	gpucc = ml_io_map(A610_GPUCC_PHYS, A610_GPUCC_SIZE);
	gpu = ml_io_map(A610_GPU_PHYS, A610_GPU_SIZE);
	smmu = ml_io_map(A610_SMMU_PHYS, A610_SMMU_SIZE);
	if (gcc == 0 || gpucc == 0 || gpu == 0 || smmu == 0) {
		printf("adreno: a610: cannot map GCC, GPUCC, GPU or SMMU registers\n");
		return false;
	}
	printf("adreno: a610: blocks: gpu %#x gpucc %#x smmu %#x\n", A610_GPU_PHYS, A610_GPUCC_PHYS,
	    A610_SMMU_PHYS);
	if (!a610_power_up()) {
		return false;
	}
	return a610_zap_load() && a610_smmu_setup() && a610_cp_start();
}

/* ---- start ----------------------------------------------------------------------------------------- */

/* ---- the kept GPU: what iokit/Kernel/BoardGPU.cpp asks of it --------------------------------------- */

#ifndef FAKEKERNEL_H
extern void HakiosGPUStart(void);
#endif

static uint64_t
a610_address_span(uint64_t size)
{
	uint64_t span;

	if (size == 0 || size > UINT64_MAX - A610_VA_GRANULE) {
		return 0;
	}
	span = (size + A610_VA_GRANULE - 1) & ~(A610_VA_GRANULE - 1);
	return span ? span : A610_VA_GRANULE;
}

bool
hakios_gpu_ready(void)
{
	return a610_kept;
}

bool
hakios_gpu_parameter(uint32_t which, uint64_t *value)
{
	if (!a610_kept || value == NULL) {
		return false;
	}
	switch (which) {
	case 0x01:                              /* GPU_ID */
		*value = 610;
		return true;
	case 0x02:                              /* GMEM_SIZE */
		*value = 128 * 1024;
		return true;
	case 0x03:                              /* CHIP_ID */
		*value = 0x06010001u;
		return true;
	case 0x04:                              /* MAX_FREQ */
		*value = 600000000ull;
		return true;
	case 0x05:                              /* TIMESTAMP */
		*value = mach_absolute_time();
		return true;
	case 0x06:                              /* GMEM_BASE */
		*value = A610_GMEM_BASE;
		return true;
	case 0x07:                              /* PRIORITIES */
		*value = 1;
		return true;
	case 0x08:                              /* PP_PGTABLE */
	case 0x09:                              /* FAULTS */
	case 0x0a:                              /* SUSPENDS */
	case 0x11:                              /* RAYTRACING */
		*value = 0;
		return true;
	case 0x10:                              /* HIGHEST_BANK_BIT */
		*value = 14;
		return true;
	default:
		return false;
	}
}

uint64_t
hakios_gpu_address(uint64_t size)
{
	uint64_t span = a610_address_span(size);

	if (!a610_kept || span == 0) {
		a610_va_refused++;
		return 0;
	}
	for (unsigned i = 0; i < a610_free_count; i++) {
		if (a610_free[i].size >= span) {
			uint64_t address = a610_free[i].start;

			a610_free[i].start += span;
			a610_free[i].size -= span;
			if (a610_free[i].size == 0) {
				memmove(&a610_free[i], &a610_free[i + 1], (--a610_free_count - i) * sizeof(a610_free[0]));
			}
			a610_va_used += span;
			a610_va_live++;
			return address;
		}
	}
	a610_va_refused++;
	return 0;
}

void
hakios_gpu_address_free(uint64_t address, uint64_t size)
{
	uint64_t span = a610_address_span(size);
	unsigned at;

	if (span == 0) {
		return;
	}
	for (at = 0; at < a610_free_count && a610_free[at].start < address; at++) {
	}
	if ((at > 0 && a610_free[at - 1].start + a610_free[at - 1].size > address) ||
	    (at < a610_free_count && address + span > a610_free[at].start)) {
		printf("adreno: a610: the addresses %#llx (%#llx bytes) are free already: not given back again\n",
		    (unsigned long long)address, (unsigned long long)span);
		return;
	}
	if (a610_va_used >= span) {
		a610_va_used -= span;
	}
	if (a610_va_live > 0) {
		a610_va_live--;
	}
	if (at > 0 && a610_free[at - 1].start + a610_free[at - 1].size == address) {
		a610_free[at - 1].size += span;
		if (at < a610_free_count && address + span == a610_free[at].start) {
			a610_free[at - 1].size += a610_free[at].size;
			memmove(&a610_free[at], &a610_free[at + 1], (--a610_free_count - at) * sizeof(a610_free[0]));
		}
	} else if (at < a610_free_count && address + span == a610_free[at].start) {
		a610_free[at].start = address;
		a610_free[at].size += span;
	} else if (a610_free_count < sizeof(a610_free) / sizeof(a610_free[0])) {
		memmove(&a610_free[at + 1], &a610_free[at], (a610_free_count++ - at) * sizeof(a610_free[0]));
		a610_free[at].start = address;
		a610_free[at].size = span;
	} else {
		a610_va_lost += span;
	}
	if (a610_free_count > a610_va_holes) {
		a610_va_holes = a610_free_count;
	}
}

void
hakios_gpu_space(uint64_t *used, uint32_t *live, uint64_t *largest, unsigned *holes, unsigned *most, uint64_t *lost,
    uint32_t *refused)
{
	*largest = 0;
	for (unsigned i = 0; i < a610_free_count; i++) {
		if (a610_free[i].size > *largest) {
			*largest = a610_free[i].size;
		}
	}
	*used = a610_va_used;
	*live = a610_va_live;
	*holes = a610_free_count;
	*most = (unsigned)a610_va_holes;
	*lost = a610_va_lost;
	*refused = a610_va_refused;
}

bool
hakios_gpu_map(uint64_t address, uint64_t phys, bool read_only)
{
	if (!a610_kept) {
		return false;
	}
	return a610_mmu_map(address, phys, read_only);
}

void
hakios_gpu_mapped(void)
{
	if (!a610_kept) {
		return;
	}
	a610_tables_to_memory();
	(void)a610_tlb_flush();
}

bool
hakios_gpu_unmap(uint64_t address, uint64_t size)
{
	if (!a610_kept) {
		return true;
	}
	for (uint64_t offset = 0; offset < size; offset += 4096) {
		(void)a610_mmu_unmap(address + offset);
	}
	a610_tables_to_memory();
	if (!a610_tlb_flush()) {
		printf("adreno: a610: the SMMU's TLB did not say it had forgotten %#llx..%#llx\n",
		    (unsigned long long)address, (unsigned long long)(address + size));
		return false;
	}
	return true;
}

void
hakios_gpu_to_memory(void *start, uint64_t size)
{
	if (start != NULL && size != 0) {
		hakios_cache_flush((uintptr_t)start, (uintptr_t)start + (uintptr_t)size);
	}
	hakios_barrier();
}

static void
a610_note_done(uint32_t fence)
{
	uint64_t now = mach_absolute_time();
	bool any = false;

	for (unsigned i = 0; i < A610_PENDING; i++) {
		if (a610_pending[i].submitted != 0 && (int32_t)(fence - a610_pending[i].fence) >= 0) {
			any = true;
			break;
		}
	}
	if (!any) {
		return;
	}
	for (unsigned i = 0; i < A610_PENDING; i++) {
		uint64_t began = a610_pending[i].submitted, took = 0;

		if (began == 0 || (int32_t)(fence - a610_pending[i].fence) < 0) {
			continue;
		}
		a610_pending[i].submitted = 0;
		absolutetime_to_nanoseconds(now - began, &took);
		a610_worked_ns += took;
		a610_worked_count++;
		if (took < 100000ull) {
			a610_worked_by[0]++;
		} else if (took < 250000ull) {
			a610_worked_by[1]++;
		} else if (took < 500000ull) {
			a610_worked_by[2]++;
		} else if (took < 1000000ull) {
			a610_worked_by[3]++;
		} else if (took < 2000000ull) {
			a610_worked_by[4]++;
		} else if (took < 4000000ull) {
			a610_worked_by[5]++;
		} else {
			a610_worked_by[6]++;
		}
	}
}

bool
hakios_gpu_done(uint32_t fence)
{
	volatile uint32_t *word;
	bool done;

	if (!a610_kept || fence == 0) {
		return true;
	}
	word = (volatile uint32_t *)mem.memory;
	hakios_cache_invalidate((uintptr_t)word, (uintptr_t)word + 64);
	hakios_barrier();
	done = (int32_t)(*word - fence) >= 0;
	if (done) {
		a610_note_done(fence);
	}
	return done;
}

uint32_t
hakios_gpu_last(void)
{
	return a610_fence;
}

void
hakios_gpu_worked(uint64_t *microseconds, uint32_t *submissions, uint32_t by[7])
{
	if (microseconds != NULL) {
		*microseconds = a610_worked_ns / 1000ull;
	}
	if (submissions != NULL) {
		*submissions = a610_worked_count;
	}
	if (by != NULL) {
		for (unsigned i = 0; i < 7; i++) {
			by[i] = a610_worked_by[i];
			a610_worked_by[i] = 0;
		}
	}
	a610_worked_ns = 0;
	a610_worked_count = 0;
}

void
hakios_gpu_report(const char *why)
{
	printf("adreno: a610: GPU report (%s): RBBM_STATUS %#x CP_RB_RPTR %u wptr %u CP_HW_FAULT %#x fence %u\n",
	    why ? why : "?", a610_gpu_rd(0x210), a610_gpu_rd(0x806), wptr % A610_RB_DWORDS,
	    a610_gpu_rd(0x821), a610_fence);
	a610_smmu_fault(why ? why : "report");
}

void
hakios_gpu_ib(uint64_t ib[2])
{
	if (ib == NULL) {
		return;
	}
	ib[0] = ((uint64_t)a610_gpu_rd(0x929) << 32) | a610_gpu_rd(0x928);
	ib[1] = a610_gpu_rd(0x92a);
}

bool
hakios_gpu_recover(void)
{
	printf("adreno: a610: the GPU cannot be recovered in a run without a reset of its whole state\n");
	return false;
}

uint32_t
hakios_gpu_submit(const uint64_t *addresses, const uint32_t *words, uint32_t count)
{
	uint32_t wanted, fence;
	bool room = false;

	if (!a610_kept || addresses == NULL || words == NULL || count == 0 || count > 200) {
		return 0;
	}
	wanted = 10 + 4 * count;
	for (uint32_t i = 0; i < 5000; i++) {
		uint32_t rptr = a610_gpu_rd(0x806) % A610_RB_DWORDS;
		uint32_t w = wptr % A610_RB_DWORDS;
		uint32_t free_words = (rptr + A610_RB_DWORDS - w - 1) % A610_RB_DWORDS;

		if (free_words >= wanted) {
			room = true;
			break;
		}
		delay_for_interval(100, NSEC_PER_USEC);
	}
	if (!room) {
		printf("adreno: a610: the ring has no room for %u buffers\n", count);
		return 0;
	}
	if (++a610_fence == 0) {
		a610_fence = 1;
	}
	fence = a610_fence;
	/* Invalidate the caches before the command buffers read memory. */
	a610_emit(a610_pkt7(CP_EVENT_WRITE, 1));
	a610_emit(0x18);
	a610_emit(a610_pkt7(CP_EVENT_WRITE, 1));
	a610_emit(0x19);
	for (uint32_t i = 0; i < count; i++) {
		a610_emit(a610_pkt7(CP_INDIRECT_BUFFER, 3));
		a610_emit((uint32_t)addresses[i]);
		a610_emit((uint32_t)(addresses[i] >> 32));
		a610_emit(words[i]);
	}
	a610_emit(a610_pkt7(0x26, 0));                  /* CP_WAIT_FOR_IDLE */
	a610_emit(a610_pkt7(CP_EVENT_WRITE, 4));
	a610_emit(CACHE_FLUSH_TS);
	a610_emit((uint32_t)a610_fence_va);
	a610_emit((uint32_t)(a610_fence_va >> 32));
	a610_emit(fence);
	a610_pending[a610_pending_next].fence = fence;
	a610_pending[a610_pending_next].submitted = mach_absolute_time();
	a610_pending_next = (a610_pending_next + 1) % A610_PENDING;
	a610_kick();
	return fence;
}

bool
hakios_adreno_a610_is_kept(void)
{
	return a610_kept;
}

void
hakios_gpu_stop(void)
{
	uint32_t waited = 0;

	if (!a610_kept) {
		return;
	}
	while (!hakios_gpu_done(a610_fence) && waited < 5000) {
		delay_for_interval(100, NSEC_PER_USEC);
		waited++;
	}
	printf("adreno: a610: the GPU is given back (%s after %u us)\n",
	    hakios_gpu_done(a610_fence) ? "it had finished what it was given" : "STILL AT WORK", 100 * waited);
	a610_kept = false;
	a610_gpu_wr(0x808, 0);
	a610_bus_drain();
	a610_stop();
	printf("adreno: a610: stopped; power, SMMU and command processor are down\n");
}

void
hakios_adreno_a610_init(void)
{
	uint32_t on = 0, mhz = 0, keep_arg = 0;
	bool keep = true;
	bool ok;

	if (!hakios_board_has(HAKIOS_HAS_GPU_A610V2) || tried) {
		return;                 /* no A610 on this board: nothing to say */
	}
	if (!PE_parse_boot_argn("gpu", &on, sizeof(on)) || on == 0) {
		return;                 /* gpu=1 asks for it */
	}
	tried = true;
#ifdef FAKEKERNEL_H
	keep = false;                   /* (the workbench's model tests the self-test and stop) */
#endif
	if (PE_parse_boot_argn("gpu_keep", &keep_arg, sizeof(keep_arg))) {
		keep = keep_arg != 0;
	}
	a610_board = hakios_board();
	if (a610_board == NULL || a610_board->gpu.chip_id != 0x06010001u) {
		printf("adreno: a610: this driver is for chip 0x06010001, not %#x\n",
		    a610_board ? a610_board->gpu.chip_id : 0);
		return;
	}
	if (PE_parse_boot_argn("gpu_mhz", &mhz, sizeof(mhz)) && mhz >= 600) {
		core_mhz = 600;
	}
	printf("adreno: a610: %s: %s (chip %#x), core %u MHz, gmem %u KB\n", a610_board->name, a610_board->gpu.model,
	    a610_board->gpu.chip_id, core_mhz, a610_board->gpu.gmem_bytes / 1024);
	ok = a610_hw_start();
	if (!ok) {
		printf("adreno: a610: THE GPU IS NOT STARTED; the system draws with its software renderer\n");
		a610_stop();
		return;
	}
	printf("adreno: a610: GPU STARTED: power, zap shader, SMMU and command processor are up\n");
	if (!keep) {
		a610_stop();
		printf("adreno: a610: stopped again after the self-test; Metal user space is a later step\n");
		return;
	}
	*(volatile uint32_t *)mem.memory = 0;
	a610_to_memory(mem.memory, 64);
	a610_fence = 0;
	a610_kept = true;
	a610_free_count = 1;
	a610_free[0].start = A610_VA_START;
	a610_free[0].size = A610_VA_SIZE;
	printf("adreno: a610: GPU kept: ring %#llx, fence %#llx, %u MB of GPU addresses; HakiosGPU is starting\n",
	    (unsigned long long)a610_ring_va, (unsigned long long)a610_fence_va,
	    (unsigned)(A610_VA_SIZE >> 20));
#ifndef FAKEKERNEL_H
	HakiosGPUStart();
#endif
}
