/*
 * The instructions of arm64e user code that a Cortex-A78/A55 (ARMv8.2) does not have, done
 * here when one of them traps (undefined instruction from EL0).
 *
 * Darwin 26 user space is arm64e only. arch/arm64/tools/pacstrip rewrites the code sections of the dyld
 * shared cache and of the programs we ship so that pointer authentication is the identity: a
 * signature is never made and never checked (RETAB -> RET, BLRAA -> BLR, PACIA/AUTIA -> NOP,
 * PACGA -> EOR, ...). What it could not rewrite, or does not know about (code outside the sections
 * it walks, code generated at run time), arrives here, and gets the same meaning:
 *
 *   RETAA/RETAB                        return through x30
 *   BRAA/BRAB/BRAAZ/BRABZ              branch to Xn
 *   BLRAA/BLRAB/BLRAAZ/BLRABZ          call Xn
 *   PAC* / AUT* (register forms), XPACI/XPACD    nothing (the pointer stays as it is)
 *   PACGA Xd, Xn, Xm                   Xd = Xn ^ Xm (register 31 the zero register, as pacstrip's EOR)
 *   LDRAA/LDRAB                        LDR of 64 bits, with the pre-index writeback
 *   LDAPR (RCPC3)                      the load, with an acquire barrier
 *   LDAPUR, LDAPURS, STLUR (RCPC2)     the access, with a barrier for the acquire or release order
 *   LSE atomics (ARMv8.1)              LDADD/LDCLR/LDEOR/LDSET/LDSMAX/LDSMIN/LDUMAX/LDUMIN,
 *                                      ST<op>, SWP, CAS, CASP: read-modify-write through the
 *                                      kernel's copy-in/copy-out, serialized by a lock (a later
 *                                      step can make these into native exclusives/trampolines)
 *   FJCVTZS (JSCVT)                    JavaScript's double -> int32, Z when exact
 *   SB                                 nothing (the exception return is a context synchronization)
 *
 * Anything else stays an undefined instruction (EXC_BAD_INSTRUCTION), as before. The first few
 * emulations of each kind are logged with the process and the address.
 */
/*
 * The setters of a saved state are Apple's for kernels with DTrace or of DEVELOPMENT only (mach/arm/thread_status.h);
 * the emulation sets the PC, LR and registers in every kernel, RELEASE among them (which did not build without them).
 */
#define HAS_SET_SAVED_STATE_PC          1
#define HAS_SET_SAVED_STATE_LR          1
#define HAS_SET_SAVED_STATE_REG         1
#define HAS_SET_SAVED_STATE_CPSR        1
#include <mach/mach_types.h>
#include <mach/arm/thread_status.h>
#include <kern/task.h>
#include <kern/misc_protos.h>
#include <arm64/proc_reg.h>
#include <machine/atomic.h>
#ifndef HAKIOS_A64EMU_HOST
#include <vm/vm_fault.h>
#include <vm/vm_map_xnu.h>
#include <mach/vm_statistics.h>
#endif /* !HAKIOS_A64EMU_HOST */

bool hakios_a64emu(arm_context_t *context);

#ifdef HAKIOS_A64EMU_HOST
/* (the host test models the VM fault-in step; see workbench/a64emu_test.c) */
extern bool a64emu_prefault(user_addr_t address, unsigned size, bool write);
#else
static bool
a64emu_prefault(user_addr_t address, unsigned size, bool write)
{
	vm_map_t map = current_map();
	vm_prot_t prot = VM_PROT_READ | (write ? VM_PROT_WRITE : 0);

	(void)size;
	if (map == VM_MAP_NULL) {
		return false;
	}
	return vm_fault(map, (vm_map_offset_t)address, prot, FALSE, VM_KERN_MEMORY_NONE,
	           THREAD_UNINT, PMAP_NULL, 0) == KERN_SUCCESS;
}
#endif /* HAKIOS_A64EMU_HOST */

enum {
	EMU_RET, EMU_BR, EMU_BLR, EMU_PAC, EMU_PACGA, EMU_LDRA, EMU_RCPC2, EMU_LDAPR, EMU_LSE, EMU_FJCVTZS, EMU_SB, EMU_KINDS
};
static const char *const emu_names[EMU_KINDS] = {
	"RETAA/RETAB", "BRAA*", "BLRAA*", "PAC/AUT", "PACGA", "LDRAA/LDRAB", "LDAPUR/STLUR", "LDAPR", "LSE atomic",
	"FJCVTZS", "SB"
};
static uint64_t emu_count[EMU_KINDS];

static uint64_t
xreg(arm_saved_state_t *ss, unsigned n, bool sp)
{
	if (n == 31) {
		return sp ? get_saved_state_sp(ss) : 0;
	}
	return get_saved_state_reg(ss, n);
}

static void
set_xreg(arm_saved_state_t *ss, unsigned n, uint64_t value, bool sp)
{
	if (n == 31) {
		if (sp) {
			set_saved_state_sp(ss, value);
		}
		return;
	}
	set_saved_state_reg(ss, n, value);
}

/*
 * The emulated loads and stores. An access of 4 or 8 bytes at an address that is a multiple of its size is one
 * access, as the instruction's own would be: copyin() and copyout() go a byte at a time under 16 bytes, and another
 * thread would see, or make, a value half old and half new -- a pointer or a counter of a lock-free structure torn.
 * (A load of 2 bytes reads the word they are in; a store of 2 bytes, or anything not so aligned, is a plain copy.)
 */
static int
user_load(user_addr_t address, uint64_t *value, unsigned size)
{
	uint32_t word;
	int error;

	if (size == 8 && (address & 7) == 0) {
		return copyin_atomic64(address, value);
	}
	if ((size == 4 && (address & 3) == 0) || (size == 2 && (address & 1) == 0)) {
		error = copyin_atomic32(address & ~(user_addr_t)3, &word);
		if (error == 0) {
			*value = size == 4 ? word : (word >> ((address & 2) * 8)) & 0xffff;
		}
		return error;
	}
	return copyin(address, value, size);
}

static int
user_store(user_addr_t address, uint64_t value, unsigned size)
{
	if (size == 8 && (address & 7) == 0) {
		return copyout_atomic64(value, address);
	}
	if (size == 4 && (address & 3) == 0) {
		return copyout_atomic32((uint32_t)value, address);
	}
	return copyout(&value, address, size);
}

/*
 * The LSE atomics. On a single core the trap handler does not run any other user code between the load
 * and the store; the lock also keeps the emulated read-modify-writes of several cores from losing each
 * other's updates. A page that is not there yet is faulted in by vm_fault() and the operation repeated.
 * (The barriers are the acquire/release ordering the emulated instruction has.)
 */
static uint32_t emu_lock_word;

static void
emu_lock(void)
{
	while (!os_atomic_cmpxchg(&emu_lock_word, 0, 1, acquire)) {
		while (os_atomic_load(&emu_lock_word, relaxed)) {
		}
	}
}

static void
emu_unlock(void)
{
	os_atomic_store(&emu_lock_word, 0, release);
}

static uint64_t
emu_mask(unsigned bytes)
{
	return bytes >= 8 ? ~0ULL : (1ULL << (bytes * 8)) - 1;
}

static int64_t
emu_signed(uint64_t value, unsigned bytes)
{
	unsigned bits = bytes * 8;

	if (bits >= 64) {
		return (int64_t)value;
	}
	return (int64_t)(value << (64 - bits)) >> (64 - bits);
}

static uint64_t
emu_lse_value(unsigned op, unsigned bytes, uint64_t old, uint64_t operand)
{
	uint64_t mask = emu_mask(bytes);

	old &= mask;
	operand &= mask;
	switch (op) {
	case 0:
		return (old + operand) & mask;                          /* ADD */
	case 1:
		return old & ~operand & mask;                           /* CLR */
	case 2:
		return (old ^ operand) & mask;                          /* EOR */
	case 3:
		return (old | operand) & mask;                          /* SET */
	case 4:
		return emu_signed(old, bytes) > emu_signed(operand, bytes) ? old : operand;     /* SMAX */
	case 5:
		return emu_signed(old, bytes) < emu_signed(operand, bytes) ? old : operand;     /* SMIN */
	case 6:
		return old > operand ? old : operand;                   /* UMAX */
	case 7:
		return old < operand ? old : operand;                   /* UMIN */
	default:
		return operand;                                         /* SWP */
	}
}

static bool
emu_update(user_addr_t address, unsigned bytes, unsigned op, uint64_t operand,
    bool acquire, bool release, uint64_t *old_out)
{
	if (bytes > 1 && (address & (bytes - 1)) != 0) {
		return false;
	}
	for (int attempt = 0; attempt < 3; attempt++) {
		uint64_t old;

		emu_lock();
		if (user_load(address, &old, bytes) == 0) {
			uint64_t value;

			if (acquire) {
				__builtin_arm_dmb(0x9);                 /* DMB ISHLD */
			}
			value = emu_lse_value(op, bytes, old, operand);
			if (release) {
				__builtin_arm_dmb(0xb);                 /* DMB ISH */
			}
			if (user_store(address, value, bytes) == 0) {
				*old_out = old;
				emu_unlock();
				if (acquire && release) {
					__builtin_arm_dmb(0xb);
				}
				return true;
			}
		}
		emu_unlock();
		if (!a64emu_prefault(address, bytes, true)) {
			return false;
		}
	}
	return false;
}

static bool
emu_cas(user_addr_t address, unsigned bytes, uint64_t expected, uint64_t desired,
    bool acquire, bool release, uint64_t *old_out)
{
	if (bytes > 1 && (address & (bytes - 1)) != 0) {
		return false;
	}
	for (int attempt = 0; attempt < 3; attempt++) {
		uint64_t old;

		emu_lock();
		if (user_load(address, &old, bytes) == 0) {
			if (acquire) {
				__builtin_arm_dmb(0x9);                 /* DMB ISHLD */
			}
			if (old == (expected & emu_mask(bytes))) {
				if (release) {
					__builtin_arm_dmb(0xb);         /* DMB ISH */
				}
				if (user_store(address, desired & emu_mask(bytes), bytes) == 0) {
					*old_out = old;
					emu_unlock();
					if (acquire && release) {
						__builtin_arm_dmb(0xb);
					}
					return true;
				}
			} else {
				*old_out = old;
				emu_unlock();
				return true;
			}
		}
		emu_unlock();
		if (!a64emu_prefault(address, bytes, true)) {
			return false;
		}
	}
	return false;
}

static bool
emu_casp128(user_addr_t address, uint64_t s_lo, uint64_t s_hi, uint64_t t_lo, uint64_t t_hi,
    bool acquire, bool release, uint64_t *old_lo, uint64_t *old_hi)
{
	if ((address & 15) != 0) {
		return false;
	}
	for (int attempt = 0; attempt < 3; attempt++) {
		uint8_t bytes[16];

		emu_lock();
		if (copyin(address, bytes, sizeof(bytes)) == 0) {
			uint64_t lo, hi;

			__builtin_memcpy(&lo, bytes, 8);
			__builtin_memcpy(&hi, bytes + 8, 8);
			if (acquire) {
				__builtin_arm_dmb(0x9);                 /* DMB ISHLD */
			}
			if (lo == s_lo && hi == s_hi) {
				if (release) {
					__builtin_arm_dmb(0xb);         /* DMB ISH */
				}
				__builtin_memcpy(bytes, &t_lo, 8);
				__builtin_memcpy(bytes + 8, &t_hi, 8);
				if (copyout(bytes, address, sizeof(bytes)) == 0) {
					*old_lo = lo;
					*old_hi = hi;
					emu_unlock();
					if (acquire && release) {
						__builtin_arm_dmb(0xb);
					}
					return true;
				}
			} else {
				*old_lo = lo;
				*old_hi = hi;
				emu_unlock();
				return true;
			}
		}
		emu_unlock();
		if (!a64emu_prefault(address, 16, true)) {
			return false;
		}
	}
	return false;
}

/* JavaScript's ToInt32 of a double, as FJCVTZS: the result modulo 2^32, and whether it was exact */
static uint32_t
js_int32(uint64_t bits, bool *exact)
{
	bool negative = (bits >> 63) != 0;
	int exponent = (int)((bits >> 52) & 0x7ff);
	uint64_t fraction = bits & ((1ULL << 52) - 1);
	uint64_t mantissa = fraction | (1ULL << 52), integer;
	uint32_t result;
	bool inexact, overflow;

	if (exponent == 0x7ff) {                        /* infinity, NaN */
		*exact = false;
		return 0;
	}
	if (exponent == 0) {                            /* zero, subnormal */
		*exact = fraction == 0 && !negative;    /* (-0 is not exact) */
		return 0;
	}
	int shift = exponent - 1075;
	if (shift >= 0) {                               /* |value| >= 2^52: an integer, out of range */
		result = shift < 32 ? (uint32_t)(mantissa << shift) : 0;
		*exact = false;
		return negative ? (uint32_t)-result : result;
	}
	if (-shift >= 64) {
		integer = 0;
		inexact = true;
	} else {
		integer = mantissa >> -shift;
		inexact = (mantissa & ((1ULL << -shift) - 1)) != 0;
	}
	overflow = integer > (negative ? 0x80000000ULL : 0x7fffffffULL);
	result = (uint32_t)integer;
	*exact = !inexact && !overflow && !(negative && integer == 0);
	return negative ? (uint32_t)-result : result;
}

static bool
emulate(arm_context_t *context, uint32_t instr, unsigned *kind)
{
	arm_saved_state_t *ss = &context->ss;
	uint64_t pc = get_saved_state_pc(ss);
	unsigned rd = instr & 31, rn = (instr >> 5) & 31, rm = (instr >> 16) & 31;

	if ((instr & 0x3ffffc00U) == 0x38bfc000U) {                     /* LDAPR, every size */
		unsigned bytes = 1U << (instr >> 30);
		uint64_t address = xreg(ss, rn, true), value = 0;
		bool loaded = false;

		*kind = EMU_LDAPR;
		for (int attempt = 0; attempt < 3 && !loaded; attempt++) {
			if (user_load((user_addr_t)address, &value, bytes) == 0) {
				loaded = true;
				break;
			}
			if (!a64emu_prefault((user_addr_t)address, bytes, false)) {
				return false;
			}
		}
		if (!loaded) {
			return false;
		}
		__builtin_arm_dmb(0x9);                                 /* DMB ISHLD */
		set_xreg(ss, rd, value, false);
		set_saved_state_pc(ss, pc + 4);
		return true;
	}
	if ((instr & 0x3f200c00U) == 0x38200000U) {                     /* LSE LD<op>, ST<op>, SWP */
		unsigned bytes = 1U << (instr >> 30), rs = (instr >> 16) & 31;
		unsigned o3 = (instr >> 15) & 1, opc = (instr >> 12) & 7;
		bool acquire = (instr >> 23) & 1, release = (instr >> 22) & 1;
		uint64_t old;

		if (o3 && opc != 0) {                                   /* (LDAPR above; LD64B and others not ARMv8.1) */
			return false;
		}
		if (!emu_update((user_addr_t)xreg(ss, rn, true), bytes, o3 ? 8 : opc, xreg(ss, rs, false),
		        acquire, release, &old)) {
			return false;
		}
		*kind = EMU_LSE;
		set_xreg(ss, rd, old, false);
		set_saved_state_pc(ss, pc + 4);
		return true;
	}
	if ((instr & 0x3fa07c00U) == 0x08a07c00U) {                     /* LSE CAS */
		unsigned bytes = 1U << (instr >> 30), rs = (instr >> 16) & 31;
		bool acquire = (instr >> 22) & 1, release = (instr >> 15) & 1;
		uint64_t old;

		if (!emu_cas((user_addr_t)xreg(ss, rn, true), bytes, xreg(ss, rs, false), xreg(ss, rd, false),
		        acquire, release, &old)) {
			return false;
		}
		*kind = EMU_LSE;
		set_xreg(ss, rs, old, false);
		set_saved_state_pc(ss, pc + 4);
		return true;
	}
	if ((instr & 0xbfa07c00U) == 0x08207c00U) {                     /* LSE CASP, 32- and 64-bit pairs */
		unsigned sz = (instr >> 30) & 1, rs = (instr >> 16) & 31;
		bool acquire = (instr >> 22) & 1, release = (instr >> 15) & 1;
		user_addr_t address = (user_addr_t)xreg(ss, rn, true);
		uint64_t s_lo, s_hi, t_lo, t_hi, old_lo = 0, old_hi = 0;

		if ((rs & 1) || (rd & 1)) {                             /* (the pairs are even registers) */
			return false;
		}
		s_lo = xreg(ss, rs, false);
		s_hi = xreg(ss, rs + 1, false);
		t_lo = xreg(ss, rd, false);
		t_hi = xreg(ss, rd + 1, false);
		if (sz == 0) {
			uint64_t expected = (s_lo & 0xffffffffULL) | ((s_hi & 0xffffffffULL) << 32);
			uint64_t desired = (t_lo & 0xffffffffULL) | ((t_hi & 0xffffffffULL) << 32);
			uint64_t old;

			if (!emu_cas(address, 8, expected, desired, acquire, release, &old)) {
				return false;
			}
			old_lo = old & 0xffffffffULL;
			old_hi = old >> 32;
		} else if (!emu_casp128(address, s_lo, s_hi, t_lo, t_hi, acquire, release, &old_lo, &old_hi)) {
			return false;
		}
		*kind = EMU_LSE;
		set_xreg(ss, rs, old_lo, false);
		set_xreg(ss, rs + 1, old_hi, false);
		set_saved_state_pc(ss, pc + 4);
		return true;
	}
	if ((instr & 0xfffffbffU) == 0xd65f0bffU) {                     /* RETAA, RETAB */
		*kind = EMU_RET;
		set_saved_state_pc(ss, get_saved_state_reg(ss, 30));
		return true;
	}
	if ((instr & 0xfffff800U) == 0xd71f0800U || (instr & 0xfffff81fU) == 0xd61f081fU) {     /* BRAA/BRAB, BRAAZ/BRABZ */
		*kind = EMU_BR;
		set_saved_state_pc(ss, xreg(ss, rn, false));
		return true;
	}
	if ((instr & 0xfffff800U) == 0xd73f0800U || (instr & 0xfffff81fU) == 0xd63f081fU) {     /* BLRAA/BLRAB, BLRAAZ/BLRABZ */
		uint64_t target = xreg(ss, rn, false);

		*kind = EMU_BLR;
		set_saved_state_lr(ss, pc + 4);
		set_saved_state_pc(ss, target);
		return true;
	}
	/* (PACIZA..AUTDZB, opcode 8 to 15, only with Rn 31: with another register they are unallocated, as pacstrip has them) */
	if (((instr & 0xffffc000U) == 0xdac10000U && ((instr & (1U << 13)) == 0 || rn == 31)) ||
	    (instr & 0xfffffbe0U) == 0xdac143e0U) {                     /* PAC*, AUT*, XPACI/XPACD */
		*kind = EMU_PAC;
		set_saved_state_pc(ss, pc + 4);
		return true;
	}
	if ((instr & 0xffe0fc00U) == 0x9ac03000U) {                     /* PACGA */
		*kind = EMU_PACGA;
		set_xreg(ss, rd, xreg(ss, rn, false) ^ xreg(ss, rm, false), false);
		set_saved_state_pc(ss, pc + 4);
		return true;
	}
	if ((instr & 0xff200400U) == 0xf8200400U) {                     /* LDRAA, LDRAB */
		int64_t offset = (int64_t)((uint64_t)(((instr >> 12) & 0x1ff) | ((instr >> 13) & 0x200)) << 54) >> 51;
		uint64_t address = xreg(ss, rn, true) + (uint64_t)offset, value;

		*kind = EMU_LDRA;
		if (user_load((user_addr_t)address, &value, sizeof(value)) != 0) {
			return false;                   /* (a bad address: the undefined instruction stands) */
		}
		if (instr & (1U << 11)) {
			set_xreg(ss, rn, address, true);
		}
		set_xreg(ss, rd, value, false);
		set_saved_state_pc(ss, pc + 4);
		return true;
	}
	if ((instr & 0x3f200c00U) == 0x19000000U) {                     /* LDAPUR*, STLUR* */
		unsigned size = 1U << (instr >> 30), opc = (instr >> 22) & 3;
		int64_t offset = (int64_t)((uint64_t)((instr >> 12) & 0x1ff) << 55) >> 55;
		uint64_t address = xreg(ss, rn, true) + (uint64_t)offset, value = 0;

		*kind = EMU_RCPC2;
		if (opc == 0) {                                         /* STLUR: release, then the store */
			value = xreg(ss, rd, false);
			__builtin_arm_dmb(0xb);                         /* DMB ISH */
			if (user_store((user_addr_t)address, value, size) != 0) {
				return false;
			}
		} else {
			if ((size == 8 && opc != 1) || (size == 4 && opc == 3)) {
				return false;                           /* (unallocated) */
			}
			if (user_load((user_addr_t)address, &value, size) != 0) {
				return false;
			}
			__builtin_arm_dmb(0x9);                         /* DMB ISHLD: acquire */
			if (opc >= 2 && size < 8) {                     /* LDAPURS*: sign-extended */
				unsigned bits = size * 8;

				value = (uint64_t)((int64_t)(value << (64 - bits)) >> (64 - bits));
				if (opc == 3) {
					value &= 0xffffffffULL;         /* (to a W register) */
				}
			}
			set_xreg(ss, rd, value, false);
		}
		set_saved_state_pc(ss, pc + 4);
		return true;
	}
	if ((instr & 0xfffffc00U) == 0x1e7e0000U) {                     /* FJCVTZS Wd, Dn */
		uint64_t bits;
		bool exact;
		uint32_t result;

		*kind = EMU_FJCVTZS;
		__builtin_memcpy(&bits, &context->ns.ns_64.v.q[rn], sizeof(bits));
		result = js_int32(bits, &exact);
		set_xreg(ss, rd, result, false);
		set_saved_state_cpsr(ss, (get_saved_state_cpsr(ss) & ~0xf0000000U) | (exact ? 0x40000000U : 0));
		set_saved_state_pc(ss, pc + 4);
		return true;
	}
	if (instr == 0xd50330ffU) {                                     /* SB */
		*kind = EMU_SB;
		set_saved_state_pc(ss, pc + 4);
		return true;
	}
	return false;
}

bool
hakios_a64emu(arm_context_t *context)
{
	arm_saved_state_t *ss = &context->ss;
	uint64_t pc;
	uint32_t instr;
	unsigned kind = EMU_KINDS;

	if (!PSR64_IS_USER64(get_saved_state_cpsr(ss))) {
		return false;
	}
	pc = get_saved_state_pc(ss);
	if (copyin((user_addr_t)pc, &instr, sizeof(instr)) != 0 || !emulate(context, instr, &kind)) {
		return false;
	}
	if (kind < EMU_KINDS) {
		uint64_t n = os_atomic_inc_orig(&emu_count[kind], relaxed);

		if (n < 3 || n == 1000 || n == 1000000) {
			printf("a64emu: pid %d: %s (%#x) at %#llx, %llu so far\n", task_pid(current_task()), emu_names[kind], instr,
			    (unsigned long long)pc, (unsigned long long)n + 1);
		}
	}
	return true;
}
