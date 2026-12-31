/*
 * USB device mode on Redmi Note 17 4G (zephyr, SM6225 "khaje"), with boot-arg usb=2.
 *
 * The phone's DWC3 controller is left by ABL in device mode, halted, with the HS PHY set up.
 * This driver restarts the device side and runs a CDC-ECM (USB Ethernet) gadget, enough for
 * Linux's cdc_ether and macOS to bring the link up without a driver of their own. The phone is
 * ue0 at 192.168.7.2/24, the PC side is 192.168.7.1.
 *
 * On top of the Ethernet link it carries two things of its own:
 *   - the kernel console (every character that reaches the console) as UDP datagrams to
 *     192.168.7.1:5140. The ring is 256 KiB; a reader starts with the last 64 KiB so boot
 *     messages are included. Boot-arg usblog=0 turns it off.
 *   - an ADB-like shell on TCP 192.168.7.2:2323: bytes from the client go to the kernel console
 *     tty (cons_cinput(), bsd/dev/arm/km.c), and console output streams back to the client.
 *     Boot-arg usbshell=0 turns it off.
 *
 * Boot-args: usb=0/absent off, usb=1 probe only (read registers, no writes), usb=2 start the
 * gadget. otg= selects host mode (usb_host_zephyr.c); if both are set, neither starts.
 *
 * The gadget core is adapted from ios-sapphire's sweet_usb.c (bsd/dev/sweet_usb.c, SM6225
 * DWC3 CDC-ECM gadget: patches 0072-0076, 0142, 0159, 0162, 0224, 0284, 0289-0291). Clock and
 * register offsets for zephyr follow drivers/board/usb_host_zephyr.c. This is a local port;
 * see docs/SOURCE_LEDGER.md for attribution.
 */
#include <sys/param.h>
#include <sys/systm.h>
#include <kern/clock.h>
#include <kern/thread.h>
#include <kern/sched_prim.h>
#include <kern/locks.h>
#include <libkern/libkern.h>
#include <machine/machine_routines.h>
#include <pexpert/pexpert.h>
#include <arm/caches_internal.h>
#include <vm/pmap.h>
#include <vm/vm_kern.h>
#include <vm/vm_kern_xnu.h>
#include <sys/kpi_mbuf.h>
#include <sys/kpi_socket.h>
#include <sys/sockio.h>
#include <net/bpf.h>
#include <net/if.h>
#include <net/if_types.h>
#include <net/ethernet.h>
#include <net/if_ether.h>
#include <net/ether_if_module.h>
#include <net/kpi_interface.h>
#include <net/kpi_protocol.h>
#include <netinet/in.h>

#include "kernel.h"
#include "board.h"
#include "mmio.h"
#include "log.h"
#include "time.h"
#include "qcom_cc.h"

extern void cons_cinput(char ch);
static void usb_device_thread(void *arg, wait_result_t wr);
static void usb_device_probe(void);

/* ---- zephyr GCC / DWC3 addresses (same blocks as usb_host_zephyr.c) ------------------------------------ */

#define GCC_BASE                0x01400000ULL
#define GCC_SIZE                0x1f0000
#define DWC3_BASE               0x04e00000ULL
#define DWC3_SIZE               0x100000

#define GCC_USB30_GDSCR         0x1a004
#define GCC_USB30_MASTER        0x1a010
#define GCC_USB30_SLEEP         0x1a014
#define GCC_USB30_MOCK_UTMI     0x1a018
#define GCC_USB30_MASTER_CMD    0x1a01c
#define GCC_USB30_MOCK_CMD      0x1a034
#define GCC_USB3_PRIM_CLKREF    0x9f000
#define GCC_AHB2PHY_USB         0x1d008
#define CLOCK_OFF               (1u << 31)

static vm_offset_t gcc, dwc;
static struct hakios_cc gcc_cc = { .name = "gcc" };
static struct hakios_cc_journal usb_journal;

static bool
usb_clocks_on(void)
{
	static const struct hakios_cc_rcg master = { .source = 2, .halves = 9 };
	static const struct hakios_cc_rcg xo = { .source = 0, .halves = 2 };
	uint32_t gdsc = rd(gcc + GCC_USB30_GDSCR);
	uint32_t master_cbcr = rd(gcc + GCC_USB30_MASTER);
	bool was_on = (gdsc & (1u << 31)) && !(gdsc & 1u) && !(master_cbcr & CLOCK_OFF);

	gcc_cc.base = gcc;
	printf("usbdev: gcc usb: gdsc %#x master %#x sleep %#x mock %#x clkref %#x ahb2phy %#x\n",
	    gdsc, master_cbcr, rd(gcc + GCC_USB30_SLEEP), rd(gcc + GCC_USB30_MOCK_UTMI),
	    rd(gcc + GCC_USB3_PRIM_CLKREF), rd(gcc + GCC_AHB2PHY_USB));
	if (!was_on) {
		if (!hakios_cc_gdsc_on(&usb_journal, &gcc_cc, GCC_USB30_GDSCR, "usb30_gdsc")) {
			printf("usbdev: usb30_gdsc did not come on (%#x)\n", rd(gcc + GCC_USB30_GDSCR));
			return false;
		}
		if (!hakios_cc_rcg_set(&usb_journal, &gcc_cc, GCC_USB30_MASTER_CMD, &master, 8, "usb master")) {
			printf("usbdev: usb master RCG did not take its rate (%#x)\n", rd(gcc + GCC_USB30_MASTER_CMD));
			return false;
		}
		(void)hakios_cc_rcg_set(&usb_journal, &gcc_cc, GCC_USB30_MOCK_CMD, &xo, 8, "usb mock utmi");
	}
	static const struct {
		uint32_t offset;
		const char *name;
	} branches[] = {
		{ GCC_USB30_MASTER, "usb master" },
		{ GCC_USB30_SLEEP, "usb sleep" },
		{ GCC_USB30_MOCK_UTMI, "usb mock utmi" },
		{ GCC_USB3_PRIM_CLKREF, "usb3 prim clkref" },
		{ GCC_AHB2PHY_USB, "ahb2phy usb" },
	};
	for (unsigned i = 0; i < sizeof(branches) / sizeof(branches[0]); i++) {
		if (rd(gcc + branches[i].offset) & CLOCK_OFF) {
			if (!hakios_cc_branch_on(&usb_journal, &gcc_cc, branches[i].offset, branches[i].name)) {
				printf("usbdev: %s clock stays off (%#x)\n", branches[i].name,
				    rd(gcc + branches[i].offset));
				return false;
			}
		}
	}
	return true;
}

/* ---- live console ring, fed by loader_log_putc (osfmk/arm64/loader_return.c) -------------------------- */

#define UD_CONSOLE_RING         (256u * 1024u)
static char usb_log_ring[UD_CONSOLE_RING];
static uint64_t usb_log_total;
static bool usb_log_on;
static int usb_debug;

/*
 * Called for every console character from loader_log_putc(), under the loader log's lock (and
 * with interrupts off), so it must never sleep or print. A reader that falls behind skips to
 * the oldest byte still in the ring (usb_log_copy()).
 */
void
hakios_usb_log_putc(char c)
{
	if (!__atomic_load_n(&usb_log_on, __ATOMIC_RELAXED)) {
		return;
	}
	uint64_t at = __atomic_load_n(&usb_log_total, __ATOMIC_RELAXED);
	usb_log_ring[at % UD_CONSOLE_RING] = c;
	__atomic_store_n(&usb_log_total, at + 1, __ATOMIC_RELEASE);
}

static uint64_t
usb_log_position(void)
{
	return __atomic_load_n(&usb_log_total, __ATOMIC_ACQUIRE);
}

static uint32_t
usb_log_copy(uint64_t *pos, char *out, uint32_t max)
{
	uint64_t total = usb_log_position();
	if (total - *pos > UD_CONSOLE_RING) {
		*pos = total - UD_CONSOLE_RING;
	}
	uint32_t n = (uint32_t)MIN((uint64_t)max, total - *pos);
	for (uint32_t i = 0; i < n; i++) {
		out[i] = usb_log_ring[(*pos + i) % UD_CONSOLE_RING];
	}
	*pos += n;
	return n;
}

/* ---- DWC3 gadget registers and DMA layout (from ios-sapphire's sweet_usb.c) ----------------------------- */

#define GCTL            0xc110
#define GSNPSID         0xc120
#define GEVNTADRLO      0xc400
#define GEVNTADRHI      0xc404
#define GEVNTSIZ        0xc408
#define GEVNTCOUNT      0xc40c
#define DCFG            0xc700
#define DCTL            0xc704
#define DEVTEN          0xc708
#define DSTS            0xc70c
#define DALEPENA        0xc720
#define DEPCMDPAR2(n)   (0xc800 + 0x10 * (n))
#define DEPCMDPAR1(n)   (0xc804 + 0x10 * (n))
#define DEPCMDPAR0(n)   (0xc808 + 0x10 * (n))
#define DEPCMD(n)       (0xc80c + 0x10 * (n))

/* Qualcomm wrapper ("QSCRATCH", at DWC3 + 0xf8800) */
#define QSCRATCH_HS_PHY_CTRL    0xf8810
#define   UTMI_OTG_VBUS_VALID   (1u << 20)
#define   SW_SESSVLD_SEL        (1u << 28)
#define QSCRATCH_SS_PHY_CTRL    0xf8830
#define   LANE0_PWR_PRESENT     (1u << 24)
#define QSCRATCH_GENERAL_CFG    0xf8808

#define DCTL_RUN_STOP   (1u << 31)
#define DCTL_CSFTRST    (1u << 30)
#define DSTS_DEVCTRLHLT (1u << 22)

#define DEPCMD_SETEPCONFIG       1
#define DEPCMD_SETTRANSFRESOURCE 2
#define DEPCMD_SETSTALL          4
#define DEPCMD_CLEARSTALL        5
#define DEPCMD_STARTTRANSFER     6
#define DEPCMD_ENDTRANSFER       8
#define DEPCMD_HIPRI_FORCERM     (1u << 11)
#define DEPCMD_DEPSTARTCFG       9
#define DEPCMD_CMDACT            (1u << 10)

#define TRB_HWO         (1u << 0)
#define TRB_LST         (1u << 1)
#define TRB_ISP_IMI     (1u << 10)
#define TRB_IOC         (1u << 11)
#define TRBCTL_SETUP    (2u << 4)
#define TRBCTL_STATUS2  (3u << 4)
#define TRBCTL_STATUS3  (4u << 4)
#define TRBCTL_DATA     (5u << 4)
#define TRBCTL_NORMAL   (1u << 4)

/* DMA area layout */
#define UD_EVT          0x0000          /* event buffer, 4 KiB */
#define UD_EVT_SIZE     0x1000
#define UD_TRB_OUT      0x1000          /* ep0 OUT TRB */
#define UD_TRB_IN       0x1010          /* ep0 IN TRB */
#define UD_TRB_RX       0x1020          /* ep1 OUT (bulk, host -> phone) */
#define UD_TRB_TX       0x1030          /* ep1 IN (bulk, phone -> host) */
#define UD_SETUP        0x1040          /* 8-byte setup packet */
#define UD_TRB_INT      0x1050          /* ep2 IN (interrupt, notifications) */
#define UD_DATA         0x1100          /* ep0 data stage, 512 bytes */
#define UD_NOTIFY       0x1300          /* 16-byte notification */
#define UD_RX           0x2000          /* one received frame */
#define UD_TX           0x2800          /* one frame to send */
#define UD_FRAME_MAX    0x800
#define UD_SIZE         0x4000

/* Physical endpoints: 2n = OUT, 2n+1 = IN */
#define EP_RX           2               /* 0x01 bulk OUT */
#define EP_TX           3               /* 0x81 bulk IN */
#define EP_INT          5               /* 0x82 interrupt IN */

#define UD_TXQ          32

static struct {
	vm_offset_t dwc;
	vm_offset_t dma;
	uint64_t    dma_pa;
	uint32_t    evt_pos;
	int         sleep_chan;
	enum { EP0_SETUP, EP0_DATA, EP0_WAIT_STATUS2, EP0_WAIT_STATUS3, EP0_STATUS } state;
	bool        data_in;        /* data stage direction */
	uint32_t    events;
	bool        configured;
	uint8_t     data_alt;       /* data interface alternate setting */
	/* network */
	ifnet_t     ifp;
	lck_mtx_t  *lock;           /* TX ring and TX endpoint */
	mbuf_t      txq[UD_TXQ];
	unsigned    txq_head, txq_count;
	bool        tx_busy;
	uint64_t    rx_frames, tx_frames;
	/* every endpoint's transfer (control 0/1 and data), to end them on a bus reset */
	bool        xfer_active[EP_INT + 1];
	uint8_t     xfer_rsc[EP_INT + 1];
	uint32_t    resets;
	/* transfers the controller finished without an event reaching us (ud_watch) */
	uint32_t    lost_rx, lost_tx, stale_rx;
	uint32_t    rx_rearms;      /* RX armed but silent, ended and armed again (ud_watch) */
	uint32_t    halt_clears;    /* CLEAR_FEATURE(ENDPOINT_HALT) / SET_INTERFACE: sequence numbers reset */
	uint64_t    watch_rx, watch_tx;
} ud;

static inline void
dwc_wr(uint32_t off, uint32_t v)
{
	*(volatile uint32_t *)(ud.dwc + off) = v;
	__asm__ volatile ("dsb sy" ::: "memory");
}

static inline uint32_t
dwc_rd(uint32_t off)
{
	uint32_t v = *(volatile uint32_t *)(ud.dwc + off);
	__asm__ volatile ("dmb oshld" ::: "memory");
	return v;
}

static void
ud_sync(uint32_t off, uint32_t len)
{
	flush_dcache64((addr64_t)(ud.dma_pa + off), len, TRUE);
}

static void
ud_sleep_chan(int *chan, unsigned ms)
{
	uint64_t deadline;
	clock_interval_to_deadline(ms, NSEC_PER_MSEC, &deadline);
	(void)assert_wait_deadline(chan, THREAD_UNINT, deadline);
	thread_block(THREAD_CONTINUE_NULL);
}

static int
ud_epcmd(unsigned ep, uint32_t cmd, uint32_t p0, uint32_t p1, uint32_t p2)
{
	dwc_wr(DEPCMDPAR0(ep), p0);
	dwc_wr(DEPCMDPAR1(ep), p1);
	dwc_wr(DEPCMDPAR2(ep), p2);
	dwc_wr(DEPCMD(ep), cmd | DEPCMD_CMDACT);
	for (int i = 0; i < 1000; i++) {
		uint32_t v = dwc_rd(DEPCMD(ep));
		if (!(v & DEPCMD_CMDACT)) {
			uint32_t status = (v >> 12) & 0xf;
			if (status) {
				printf("usbdev: ep%u cmd 0x%x status %u\n", ep, cmd & 0xf, status);
				return -1;
			}
			return 0;
		}
		delay(1);
	}
	printf("usbdev: ep%u cmd 0x%x timeout\n", ep, cmd & 0xf);
	return -1;
}

/* One TRB (at DMA offset trb) on physical endpoint ep: 0, or -1 if the controller refused it. */
static int
ud_start_trb(unsigned ep, uint32_t trb, uint32_t buf, uint32_t len, uint32_t ctl)
{
	volatile uint32_t *t = (volatile uint32_t *)(ud.dma + trb);
	uint64_t bpa = ud.dma_pa + buf;

	t[0] = (uint32_t)bpa;
	t[1] = (uint32_t)(bpa >> 32);
	t[2] = len;
	t[3] = ctl | TRB_HWO | TRB_LST | TRB_ISP_IMI | TRB_IOC;
	ud_sync(trb, 16);
	if (len) {
		ud_sync(buf, len);
	}
	uint64_t tpa = ud.dma_pa + trb;
	if (ud_epcmd(ep, DEPCMD_STARTTRANSFER, (uint32_t)(tpa >> 32), (uint32_t)tpa, 0) != 0) {
		return -1;
	}
	if (ep <= EP_INT) {
		/* the transfer resource index, for ENDTRANSFER (Linux: dwc3_gadget_ep_get_transfer_index) */
		ud.xfer_rsc[ep] = (uint8_t)((dwc_rd(DEPCMD(ep)) >> 16) & 0x7f);
		ud.xfer_active[ep] = true;
	}
	return 0;
}

static int
ud_start(unsigned ep, uint32_t buf, uint32_t len, uint32_t ctl)
{
	return ud_start_trb(ep, ep ? UD_TRB_IN : UD_TRB_OUT, buf, len, ctl);
}

/* End endpoint ep's transfer, if it has one. */
static void
ud_end_transfer(unsigned ep)
{
	if (ep <= EP_INT && ud.xfer_active[ep]) {
		ud_epcmd(ep, DEPCMD_ENDTRANSFER | DEPCMD_HIPRI_FORCERM | ((uint32_t)ud.xfer_rsc[ep] << 16), 0, 0, 0);
		delay(100);
		ud.xfer_active[ep] = false;
	}
}

/*
 * Arm ep0 for the next SETUP. If the controller refuses (a control transfer the host abandoned
 * is still active), end it and try again: otherwise ep0 never listens again.
 */
static void
ud_start_setup(void)
{
	ud.state = EP0_SETUP;
	if (ud_start(0, UD_SETUP, 8, TRBCTL_SETUP) != 0) {
		ud.xfer_active[0] = true;
		ud_end_transfer(0);
		ud_end_transfer(1);
		if (ud_start(0, UD_SETUP, 8, TRBCTL_SETUP) != 0) {
			printf("usbdev: ep0 cannot be armed for SETUP\n");
		}
	}
}

static void
ud_stall(void)
{
	ud_epcmd(0, DEPCMD_SETSTALL, 0, 0, 0);
	ud_start_setup();
}

/*
 * USB descriptors: a CDC-ECM (Ethernet) function, which Linux (cdc_ether) and macOS drive
 * without extra drivers. VID 0x1209 / PID 0x0001 = pid.codes test ID, not a product.
 */
static const uint8_t ud_dev_desc[18] = {
	18, 1, 0x00, 0x02, 0x02, 0x00, 0x00, 64,
	0x09, 0x12, 0x01, 0x00, 0x00, 0x01, 1, 2, 3, 1,
};
static const uint8_t ud_cfg_desc[80] = {
	9, 2, 80, 0, 2, 1, 0, 0x80, 250,                /* config: 2 interfaces, 500 mA */
	9, 4, 0, 0, 1, 0x02, 0x06, 0x00, 0,             /* comm interface 0: CDC ECM, 1 endpoint */
	5, 0x24, 0x00, 0x10, 0x01,                      /* header, CDC 1.10 */
	5, 0x24, 0x06, 0, 1,                            /* union: control 0, data 1 */
	13, 0x24, 0x0f, 4, 0, 0, 0, 0, 0xea, 0x05, 0, 0, 0, /* ethernet: MAC string 4, max segment 1514 */
	7, 5, 0x82, 0x03, 16, 0, 9,                     /* ep 0x82 interrupt IN, 16 bytes */
	9, 4, 1, 0, 0, 0x0a, 0x00, 0x00, 0,             /* data interface 1 alt 0: no endpoints */
	9, 4, 1, 1, 2, 0x0a, 0x00, 0x00, 0,             /* data interface 1 alt 1: two bulk endpoints */
	7, 5, 0x81, 0x02, 0x00, 0x02, 0,                /* ep 0x81 bulk IN, 512 */
	7, 5, 0x01, 0x02, 0x00, 0x02, 0,                /* ep 0x01 bulk OUT, 512 */
};
/* The host side's MAC (ECM iMACAddress); the phone's own is ..:02 */
static const char *const ud_strings[] = {
	NULL, "hakios-zephyr", "Redmi Note 17 (USB Ethernet)", "0001", "02005E77EE01",
};
static const uint8_t ud_phone_mac[ETHER_ADDR_LEN] = { 0x02, 0x00, 0x5e, 0x77, 0xee, 0x02 };

static uint32_t
ud_string(unsigned idx, uint8_t *out)
{
	if (idx == 0) {
		out[0] = 4; out[1] = 3; out[2] = 0x09; out[3] = 0x04;   /* en-US */
		return 4;
	}
	if (idx >= sizeof(ud_strings) / sizeof(ud_strings[0])) {
		return 0;
	}
	const char *str = ud_strings[idx];
	uint32_t n = 2;
	for (; *str && n < 126; str++) {
		out[n++] = (uint8_t)*str;
		out[n++] = 0;
	}
	out[0] = (uint8_t)n;
	out[1] = 3;
	return n;
}

static void ud_rx_arm(void);
static void ud_tx_kick_locked(void);
static void ud_ep_reset_seq(unsigned ep);

/* NETWORK_CONNECTION notification: the host brings its link up on it. */
static void
ud_notify_connected(void)
{
	uint8_t *n = (uint8_t *)(ud.dma + UD_NOTIFY);
	n[0] = 0xa1; n[1] = 0x00;       /* NETWORK_CONNECTION */
	n[2] = 1; n[3] = 0;             /* connected */
	n[4] = 0; n[5] = 0;             /* interface 0 */
	n[6] = 0; n[7] = 0;
	ud_start_trb(EP_INT, UD_TRB_INT, UD_NOTIFY, 8, TRBCTL_NORMAL);
}

/* SET_CONFIGURATION(1): bulk IN/OUT and the interrupt endpoint. */
static void
ud_configure(void)
{
	if (ud.configured) {
		return;
	}
	if (ud_epcmd(0, DEPCMD_DEPSTARTCFG | (2u << 16), 0, 0, 0) ||
	    ud_epcmd(EP_RX, DEPCMD_SETEPCONFIG, (2u << 1) | (512u << 3), (1u << 8) | ((uint32_t)EP_RX << 25), 0) ||
	    ud_epcmd(EP_RX, DEPCMD_SETTRANSFRESOURCE, 1, 0, 0) ||
	    ud_epcmd(EP_TX, DEPCMD_SETEPCONFIG, (2u << 1) | (512u << 3) | (1u << 17), (1u << 8) | ((uint32_t)EP_TX << 25), 0) ||
	    ud_epcmd(EP_TX, DEPCMD_SETTRANSFRESOURCE, 1, 0, 0) ||
	    ud_epcmd(EP_INT, DEPCMD_SETEPCONFIG, (3u << 1) | (16u << 3) | (2u << 17),
	    (1u << 8) | (8u << 16) | ((uint32_t)EP_INT << 25), 0) ||
	    ud_epcmd(EP_INT, DEPCMD_SETTRANSFRESOURCE, 1, 0, 0)) {
		printf("usbdev: data endpoints setup failed\n");
		return;
	}
	dwc_wr(DALEPENA, dwc_rd(DALEPENA) | (1u << EP_RX) | (1u << EP_TX) | (1u << EP_INT));
	ud.configured = true;
	ud_rx_arm();
	printf("usbdev: ECM endpoints configured\n");
}

static void
ud_setup(void)
{
	const uint8_t *st = (const uint8_t *)(ud.dma + UD_SETUP);
	uint8_t *data = (uint8_t *)(ud.dma + UD_DATA);
	uint8_t type = st[0], req = st[1];
	uint16_t value = (uint16_t)(st[2] | st[3] << 8);
	uint16_t index = (uint16_t)(st[4] | st[5] << 8);
	uint16_t length = (uint16_t)(st[6] | st[7] << 8);
	uint32_t n = 0;
	bool ok = true;

	if (usb_debug) {
		printf("usbdev: setup %02x %02x %04x %04x len %u\n", type, req, value, index, length);
	}
	ud.data_in = (type & 0x80) != 0;
	if ((type & 0x60) == 0x20) {    /* class request (e.g. SET_ETHERNET_PACKET_FILTER) */
		ok = (length == 0);
	} else if ((type & 0x60) != 0) {
		ok = false;
	} else if (req == 6) {          /* GET_DESCRIPTOR */
		switch (value >> 8) {
		case 1: memcpy(data, ud_dev_desc, sizeof(ud_dev_desc)); n = sizeof(ud_dev_desc); break;
		case 2: memcpy(data, ud_cfg_desc, sizeof(ud_cfg_desc)); n = sizeof(ud_cfg_desc); break;
		case 3: n = ud_string(value & 0xff, data); ok = n != 0; break;
		default: ok = false; break;
		}
	} else if (req == 5) {          /* SET_ADDRESS: takes effect now (DWC3 handles the timing) */
		uint32_t dcfg = dwc_rd(DCFG) & ~(0x7fu << 3);
		dwc_wr(DCFG, dcfg | ((uint32_t)(value & 0x7f) << 3));
		if (usb_debug) {
			printf("usbdev: address %u\n", value & 0x7f);
		}
	} else if (req == 9) {          /* SET_CONFIGURATION */
		if (value == 1) {
			ud_configure();
		}
		printf("usbdev: configured (%u)\n", value);
	} else if (req == 8) {          /* GET_CONFIGURATION */
		data[0] = ud.configured ? 1 : 0; n = 1;
	} else if (req == 0) {          /* GET_STATUS */
		data[0] = 0; data[1] = 0; n = 2;
	} else if (req == 11) {         /* SET_INTERFACE */
		if (index == 1) {
			if (value == 1 && ud.configured && ud.lock != NULL) {
				ud_ep_reset_seq(EP_RX);  /* a new alternate setting starts at DATA0 */
				ud_ep_reset_seq(EP_TX);
			}
			ud.data_alt = (uint8_t)value;
			if (value == 1 && ud.configured) {
				ud_notify_connected();
			}
		}
	} else if (req == 10) {         /* GET_INTERFACE */
		data[0] = index == 1 ? ud.data_alt : 0; n = 1;
	} else if (req == 1 && (type & 0x1f) == 2 && value == 0) { /* CLEAR_FEATURE(ENDPOINT_HALT) */
		unsigned a = index & 0xff;
		if (ud.configured && ud.lock != NULL) {
			if (a == 0x01) {
				ud_ep_reset_seq(EP_RX);
			} else if (a == 0x81) {
				ud_ep_reset_seq(EP_TX);
			} else if (a == 0x82) {
				ud_ep_reset_seq(EP_INT);
			}
		}
	} else if (req == 1 || req == 3) { /* other CLEAR/SET_FEATURE (remote wakeup; SET halt is not used here) */
	} else {
		ok = false;
	}
	if (!ok) {
		ud_stall();
		return;
	}
	if (length == 0) {
		ud.state = EP0_WAIT_STATUS2;    /* status stage on XferNotReady */
		return;
	}
	ud.state = EP0_DATA;
	if (ud.data_in) {
		if (n > length) {
			n = length;
		}
		ud_start(1, UD_DATA, n, TRBCTL_DATA);
	} else {
		ud_start(0, UD_DATA, 64, TRBCTL_DATA);  /* OUT data is not used here */
	}
}

/* ---- network interface (ue0) ---- */

/*
 * The host reset a data endpoint's data toggle (CLEAR_FEATURE(ENDPOINT_HALT), or SET_INTERFACE,
 * which resets every endpoint of the interface): the controller's sequence number must go back to
 * DATA0 as well (DWC3 ClearStall does that), its transfer ended first and armed again after.
 */
static void
ud_ep_reset_seq(unsigned ep)
{
	ud.halt_clears++;
	if (ep == EP_TX) {
		lck_mtx_lock(ud.lock);
		ud_end_transfer(EP_TX);
		(void)ud_epcmd(EP_TX, DEPCMD_CLEARSTALL, 0, 0, 0);
		ud.tx_busy = false;
		ud_tx_kick_locked();
		lck_mtx_unlock(ud.lock);
	} else if (ep == EP_RX) {
		ud_end_transfer(EP_RX);
		(void)ud_epcmd(EP_RX, DEPCMD_CLEARSTALL, 0, 0, 0);
		ud_rx_arm();
	} else if (ep == EP_INT) {
		ud_end_transfer(EP_INT);
		(void)ud_epcmd(EP_INT, DEPCMD_CLEARSTALL, 0, 0, 0);
	}
}

static void
ud_rx_arm(void)
{
	/* refused (a transfer still held by the controller): end it and arm again, or RX is dead for good */
	if (ud_start_trb(EP_RX, UD_TRB_RX, UD_RX, UD_FRAME_MAX, TRBCTL_NORMAL) != 0) {
		ud.xfer_active[EP_RX] = true;
		ud_end_transfer(EP_RX);
		(void)ud_start_trb(EP_RX, UD_TRB_RX, UD_RX, UD_FRAME_MAX, TRBCTL_NORMAL);
	}
}

static void
ud_rx_done(void)
{
	volatile uint32_t *t = (volatile uint32_t *)(ud.dma + UD_TRB_RX);
	ud_sync(UD_TRB_RX, 16);
	/*
	 * The completion event can come before the controller's write-back of the TRB is visible
	 * (HWO still set). Wait for the write-back; if HWO stays set the controller finished the
	 * transfer without writing the TRB back (that frame is lost): arm RX again at once.
	 */
	for (int i = 0; (t[3] & TRB_HWO) && i < 100; i++) {
		delay(10);
		ud_sync(UD_TRB_RX, 16);
	}
	if (t[3] & TRB_HWO) {
		ud.stale_rx++;
		ud_rx_arm();
		return;
	}
	uint32_t len = UD_FRAME_MAX - (t[2] & 0xffffff);
	ud_sync(UD_RX, UD_FRAME_MAX);
	if (ud.ifp != NULL && len >= ETHER_HDR_LEN && len <= ETHER_MAX_LEN) {
		/*
		 * One mbuf with a 2 KiB cluster holds any frame. (mbuf_allocpacket may return a first
		 * mbuf of length 0: stripping the header from it panicked "Failed mbuf validity
		 * check: len -14".)
		 */
		mbuf_t m = NULL;
		if (mbuf_gethdr(MBUF_DONTWAIT, MBUF_TYPE_DATA, &m) == 0 &&
		    mbuf_mclget(MBUF_DONTWAIT, MBUF_TYPE_DATA, &m) == 0 &&
		    (mbuf_flags(m) & MBUF_EXT) && mbuf_maxlen(m) >= len) {
			struct ifnet_stat_increment_param stats = {};
			memcpy(mbuf_data(m), (const void *)(ud.dma + UD_RX), len);
			mbuf_setlen(m, len);
			mbuf_pkthdr_setlen(m, len);
			void *frame_header = mbuf_data(m);
			mbuf_pkthdr_setrcvif(m, ud.ifp);
			mbuf_pkthdr_setheader(m, frame_header);
			mbuf_pkthdr_adjustlen(m, -ETHER_HDR_LEN);
			(void)mbuf_setdata(m, (char *)mbuf_data(m) + ETHER_HDR_LEN, mbuf_len(m) - ETHER_HDR_LEN);
			stats.packets_in = 1;
			stats.bytes_in = len;
			ud.rx_frames++;
			ifnet_input(ud.ifp, m, &stats);
		} else if (m != NULL) {
			mbuf_freem(m);
		}
	}
	ud_rx_arm();
}

/* Start the next queued frame if the IN endpoint is idle. ud.lock held. */
static void
ud_tx_kick_locked(void)
{
	while (!ud.tx_busy && ud.txq_count > 0 && ud.configured) {
		mbuf_t m = ud.txq[ud.txq_head];
		ud.txq_head = (ud.txq_head + 1) % UD_TXQ;
		ud.txq_count--;
		size_t len = mbuf_pkthdr_len(m);
		if (len > ETHER_MAX_LEN - ETHER_CRC_LEN) {
			mbuf_freem(m);
			continue;
		}
		mbuf_copydata(m, 0, len, (void *)(ud.dma + UD_TX));
		mbuf_freem(m);
		/* A frame of a multiple of 512 bytes would need a zero-length packet to end it; one
		 * pad byte does the same (IP ignores it). */
		if ((len % 512) == 0) {
			((uint8_t *)(ud.dma + UD_TX))[len++] = 0;
		}
		ud.tx_busy = true;
		ud.tx_frames++;
		if (ud_start_trb(EP_TX, UD_TRB_TX, UD_TX, (uint32_t)len, TRBCTL_NORMAL) != 0) {
			ud.tx_busy = false;
			break;
		}
	}
}

static errno_t
ud_if_output(ifnet_t ifp, mbuf_t m)
{
	lck_mtx_lock(ud.lock);
	if (ud.txq_count == UD_TXQ || !ud.configured) {
		lck_mtx_unlock(ud.lock);
		mbuf_freem(m);
		ifnet_stat_increment_out(ifp, 0, 0, 1);
		return 0;
	}
	ifnet_stat_increment_out(ifp, 1, mbuf_pkthdr_len(m), 0);
	ud.txq[(ud.txq_head + ud.txq_count) % UD_TXQ] = m;
	ud.txq_count++;
	ud_tx_kick_locked();
	lck_mtx_unlock(ud.lock);
	return 0;
}

static errno_t
ud_if_ioctl(ifnet_t ifp, unsigned long cmd, void *data __unused)
{
	switch (cmd) {
	case SIOCSIFADDR:
	case SIOCAIFADDR:
		ifnet_set_flags(ifp, IFF_UP, IFF_UP);
		return 0;
	case SIOCSIFFLAGS:
		ifnet_set_flags(ifp, (ifnet_flags(ifp) & IFF_UP) ? IFF_RUNNING : 0, IFF_RUNNING);
		return 0;
	case SIOCADDMULTI:
	case SIOCDELMULTI:
		return 0;
	default:
		return EOPNOTSUPP;
	}
}

static void
ud_if_detach(ifnet_t ifp __unused)
{
}

/* ue0, 192.168.7.2/24 (the host side is 192.168.7.1). */
static void
ud_if_create(void)
{
	struct ifnet_init_eparams init;
	static lck_grp_t *grp;
	static const char uniqueid[] = "hakios-ue0";

	grp = lck_grp_alloc_init("usbdev", LCK_GRP_ATTR_NULL);
	ud.lock = lck_mtx_alloc_init(grp, LCK_ATTR_NULL);
	if (ud.lock == NULL) {
		printf("usbdev: no lock for ue0\n");
		return;
	}
	bzero(&init, sizeof(init));
	init.ver = IFNET_INIT_CURRENT_VERSION;
	init.len = sizeof(init);
	init.flags = IFNET_INIT_LEGACY | IFNET_INIT_NX_NOAUTO;
	init.uniqueid = uniqueid;
	init.uniqueid_len = sizeof(uniqueid) - 1;
	init.name = "ue";
	init.unit = 0;
	init.family = IFNET_FAMILY_ETHERNET;
	init.type = IFT_ETHER;
	init.output = ud_if_output;
	init.demux = ether_demux;
	init.add_proto = ether_add_proto;
	init.del_proto = ether_del_proto;
	init.check_multi = ether_check_multi;
	init.framer_extended = ether_frameout_extended;
	init.ioctl = ud_if_ioctl;
	init.detach = ud_if_detach;
	init.broadcast_addr = etherbroadcastaddr;
	init.broadcast_len = ETHER_ADDR_LEN;
	if (ifnet_allocate_extended(&init, &ud.ifp) != 0) {
		printf("usbdev: ifnet_allocate failed\n");
		ud.ifp = NULL;
		return;
	}
	ifnet_set_capabilities_enabled(ud.ifp, 0, -1);
	ifnet_set_addrlen(ud.ifp, ETHER_ADDR_LEN);
	ifnet_set_hdrlen(ud.ifp, sizeof(struct ether_header));
	ifnet_set_mtu(ud.ifp, ETHERMTU);
	ifnet_set_baudrate(ud.ifp, 480000000);
	ifnet_set_offload(ud.ifp, 0);
	ifnet_set_flags(ud.ifp, IFF_BROADCAST | IFF_SIMPLEX | IFF_MULTICAST, 0xffff);
	if (ifnet_attach(ud.ifp, NULL) != 0) {
		printf("usbdev: ifnet_attach failed\n");
		ifnet_release(ud.ifp);
		ud.ifp = NULL;
		return;
	}
	ifnet_set_lladdr(ud.ifp, ud_phone_mac, ETHER_ADDR_LEN);
	bpfattach(ud.ifp, DLT_EN10MB, ETHER_HDR_LEN);

	errno_t err = proto_plumb(PF_INET, ud.ifp);
	socket_t so = NULL;
	if (err == 0) {
		err = sock_socket(PF_INET, SOCK_DGRAM, 0, NULL, NULL, &so);
	}
	if (err == 0) {
		struct ifaliasreq ifra;
		bzero(&ifra, sizeof(ifra));
		snprintf(ifra.ifra_name, sizeof(ifra.ifra_name), "ue0");
		struct sockaddr_in *a = (struct sockaddr_in *)&ifra.ifra_addr;
		a->sin_len = sizeof(*a);
		a->sin_family = AF_INET;
		a->sin_addr.s_addr = htonl(0xc0a80702);         /* 192.168.7.2 */
		a = (struct sockaddr_in *)&ifra.ifra_mask;
		a->sin_len = sizeof(*a);
		a->sin_family = AF_INET;
		a->sin_addr.s_addr = htonl(0xffffff00);
		a = (struct sockaddr_in *)&ifra.ifra_broadaddr;
		a->sin_len = sizeof(*a);
		a->sin_family = AF_INET;
		a->sin_addr.s_addr = htonl(0xc0a807ff);
		err = sock_ioctl(so, SIOCAIFADDR, &ifra);
		sock_close(so);
	}
	ifnet_set_flags(ud.ifp, IFF_UP | IFF_RUNNING, IFF_UP | IFF_RUNNING);
	printf("usbdev: ue0 192.168.7.2/24 %s (err %d)\n", err ? "NOT configured" : "up", err);
}

/* ---- bus reset / events / polling (from sweet_usb.c) ---------------------------------------------------- */

static void
ud_bus_reset(void)
{
	for (unsigned ep = EP_RX; ep <= EP_INT; ep++) {
		ud_end_transfer(ep);
	}
	dwc_wr(DALEPENA, dwc_rd(DALEPENA) & ~((1u << EP_RX) | (1u << EP_TX) | (1u << EP_INT)));
	if (ud.lock != NULL) {
		lck_mtx_lock(ud.lock);
	}
	ud.configured = false;
	ud.data_alt = 0;
	ud.tx_busy = false;
	while (ud.txq_count > 0) {
		mbuf_freem(ud.txq[ud.txq_head]);
		ud.txq_head = (ud.txq_head + 1) % UD_TXQ;
		ud.txq_count--;
	}
	if (ud.lock != NULL) {
		lck_mtx_unlock(ud.lock);
	}
	if (ud.state != EP0_SETUP || !ud.xfer_active[0]) {
		ud_end_transfer(0);
		ud_end_transfer(1);
		ud_start_setup();
	}
}

static void
ud_event(uint32_t ev)
{
	if (ev & 1) {                   /* device event */
		uint32_t type = (ev >> 8) & 0xf;
		if (type == 1) {        /* USB reset */
			dwc_wr(DCFG, dwc_rd(DCFG) & ~(0x7fu << 3));
			ud_bus_reset();
			if (ud.resets++ < 20) {
				printf("usbdev: bus reset\n");
			}
		} else if (type == 2) { /* connect done */
			uint32_t speed = dwc_rd(DSTS) & 7;
			/* ep0 max packet: 64 at high/full speed (modify action) */
			ud_epcmd(0, DEPCMD_SETEPCONFIG, (0u << 1) | (64u << 3) | (2u << 30),
			    (1u << 8) | (1u << 10) | (0u << 25), 0);
			ud_epcmd(1, DEPCMD_SETEPCONFIG, (0u << 1) | (64u << 3) | (2u << 30),
			    (1u << 8) | (1u << 10) | (1u << 25), 0);
			printf("usbdev: connected, speed %u\n", speed);
		} else if (type == 0) {
			printf("usbdev: disconnect\n");
		}
		return;
	}
	unsigned ep = (ev >> 1) & 0x1f;
	unsigned type = (ev >> 6) & 0xf;
	unsigned status = (ev >> 12) & 0xf;

	if (ep <= EP_INT && type == 1) {
		ud.xfer_active[ep] = false;
	}
	if (ep == EP_RX && type == 1) {
		ud_rx_done();
		return;
	}
	if (ep == EP_TX && type == 1) {
		lck_mtx_lock(ud.lock);
		ud.tx_busy = false;
		ud_tx_kick_locked();
		lck_mtx_unlock(ud.lock);
		return;
	}
	if (ep > 1) {
		return;
	}
	/*
	 * Control transfer state machine (Linux dwc3 ep0.c): SETUP completes -> request handled; the
	 * data stage (if any) is started right away; the status stage is started when the controller
	 * reports XferNotReady with status "control status"; its completion re-arms SETUP.
	 */
	if (type == 1) {                /* XferComplete */
		switch (ud.state) {
		case EP0_SETUP:
			ud_sync(UD_SETUP, 8);
			ud_setup();
			break;
		case EP0_DATA:
			ud.state = EP0_WAIT_STATUS3;
			break;
		case EP0_STATUS:
			ud_start_setup();
			break;
		default:
			break;
		}
		return;
	}
	if (type == 3 && status == 2) { /* XferNotReady, control status phase */
		if (ud.state == EP0_WAIT_STATUS2 || ud.state == EP0_WAIT_STATUS3) {
			uint32_t ctl = ud.state == EP0_WAIT_STATUS3 ? TRBCTL_STATUS3 : TRBCTL_STATUS2;
			ud.state = EP0_STATUS;
			ud_start(ep, UD_DATA, 0, ctl);
		}
	}
}

/*
 * Every 500 ms: a data transfer the controller has finished (HWO clear in its TRB) while no event
 * came for it, twice in a row with no frame moving. The link went dead that way under load
 * (rx and tx counters frozen for half a minute, no USB event, back at the next bus reset): take
 * the frame as if the event had come.
 */
static void
ud_watch(void)
{
	static bool rx_seen, tx_seen;
	volatile uint32_t *rt = (volatile uint32_t *)(ud.dma + UD_TRB_RX);
	volatile uint32_t *tt = (volatile uint32_t *)(ud.dma + UD_TRB_TX);

	if (!ud.configured || ud.lock == NULL) {
		rx_seen = tx_seen = false;
		return;
	}
	ud_sync(UD_TRB_RX, 16);
	bool rx_idle = ud.xfer_active[EP_RX] && !(rt[3] & TRB_HWO) && ud.rx_frames == ud.watch_rx;
	if (rx_idle && rx_seen) {
		if (ud.lost_rx++ < 20) {
			printf("usbdev: rx transfer done without an event (%u), taking it\n", ud.lost_rx);
		}
		ud.xfer_active[EP_RX] = false;
		ud_rx_done();
		rx_idle = false;
	}
	rx_seen = rx_idle;
	static unsigned rx_unarmed;
	if (!ud.xfer_active[EP_RX] && !(rt[3] & TRB_HWO)) {
		if (++rx_unarmed >= 2) {
			rx_unarmed = 0;
			ud_rx_arm();
		}
	} else {
		rx_unarmed = 0;
	}
	static unsigned rx_silent;
	if (ud.xfer_active[EP_RX] && (rt[3] & TRB_HWO) && ud.rx_frames == ud.watch_rx) {
		if (++rx_silent >= 4) {
			rx_silent = 0;
			ud.rx_rearms++;
			ud_end_transfer(EP_RX);
			ud_rx_arm();
		}
	} else {
		rx_silent = 0;
	}
	ud.watch_rx = ud.rx_frames;

	lck_mtx_lock(ud.lock);
	ud_sync(UD_TRB_TX, 16);
	bool tx_idle = ud.tx_busy && !(tt[3] & TRB_HWO) && ud.tx_frames == ud.watch_tx;
	if (tx_idle && tx_seen) {
		if (ud.lost_tx++ < 20) {
			printf("usbdev: tx transfer done without an event (%u), going on\n", ud.lost_tx);
		}
		ud.xfer_active[EP_TX] = false;
		ud.tx_busy = false;
		ud_tx_kick_locked();
		tx_idle = false;
	}
	tx_seen = tx_idle;
	ud.watch_tx = ud.tx_frames;
	lck_mtx_unlock(ud.lock);
}

/* ---- live console over UDP 192.168.7.1:5140, and shell over TCP 192.168.7.2:2323 ------------------------ */

static int usb_log_enable = 1, usb_shell_enable = 1;

static void
ud_log_thread(void *arg __unused, wait_result_t wr __unused)
{
	static char chunk[1400];
	static int log_chan;
	socket_t so = NULL;
	struct sockaddr_in to;
	uint64_t pos = usb_log_position();

	pos = pos > 65536 ? pos - 65536 : 0;
	bzero(&to, sizeof(to));
	to.sin_len = sizeof(to);
	to.sin_family = AF_INET;
	to.sin_port = htons(5140);
	to.sin_addr.s_addr = htonl(0xc0a80701);         /* 192.168.7.1 */
	for (;;) {
		ud_sleep_chan(&log_chan, 100);
		if (!ud.configured) {
			continue;
		}
		if (so == NULL && sock_socket(PF_INET, SOCK_DGRAM, IPPROTO_UDP, NULL, NULL, &so) != 0) {
			so = NULL;
			continue;
		}
		for (int burst = 0; burst < 8; burst++) {
			uint64_t save = pos;
			uint32_t n = usb_log_copy(&pos, chunk, sizeof(chunk));
			if (n == 0) {
				break;
			}
			struct iovec iov = { .iov_base = chunk, .iov_len = n };
			struct msghdr msg = {
				.msg_name = &to, .msg_namelen = sizeof(to),
				.msg_iov = &iov, .msg_iovlen = 1,
			};
			size_t sent = 0;
			if (sock_send(so, &msg, 0, &sent) != 0 || sent != n) {
				pos = save;     /* no route/ARP yet: retry later */
				break;
			}
		}
	}
}

/*
 * ADB-like shell: bytes from the TCP client go into the kernel console tty (cons_cinput), and
 * the console output ring is streamed back. One client at a time; a new connection can be made
 * after the old one closes (or after a USB bus reset drops the link).
 */
static void
ud_shell_close(socket_t *client)
{
	if (*client != NULL) {
		sock_close(*client);
		*client = NULL;
	}
}

static void
ud_shell_thread(void *arg __unused, wait_result_t wr __unused)
{
	static char inbuf[256];
	static char outbuf[4096];
	static int shell_chan;
	socket_t listener = NULL, client = NULL;
	uint64_t pos = 0;
	uint32_t out_len = 0, out_off = 0;
	bool listener_failed = false;

	for (;;) {
		if (listener == NULL) {
			struct sockaddr_in addr;
			bzero(&addr, sizeof(addr));
			addr.sin_len = sizeof(addr);
			addr.sin_family = AF_INET;
			addr.sin_port = htons(2323);
			addr.sin_addr.s_addr = htonl(0xc0a80702);       /* 192.168.7.2 */
			if (sock_socket(PF_INET, SOCK_STREAM, IPPROTO_TCP, NULL, NULL, &listener) != 0) {
				listener = NULL;
			} else if (sock_bind(listener, (struct sockaddr *)&addr) != 0 ||
			    sock_listen(listener, 4) != 0) {
				sock_close(listener);
				listener = NULL;
			}
			if (listener == NULL) {
				if (!listener_failed) {
					printf("usbdev: shell listener on 192.168.7.2:2323 failed, retrying\n");
					listener_failed = true;
				}
				ud_sleep_chan(&shell_chan, 1000);
				continue;
			}
			printf("usbdev: shell listening on 192.168.7.2:2323\n");
		}

		if (client == NULL) {
			errno_t err = sock_accept(listener, NULL, 0, MSG_DONTWAIT, NULL, NULL, &client);
			if (err != 0) {
				client = NULL;
				ud_sleep_chan(&shell_chan, 10);
				continue;
			}
			uint64_t total = usb_log_position();
			pos = total > 8192 ? total - 8192 : 0;
			out_len = out_off = 0;
		}

		if (!ud.configured) {
			ud_shell_close(&client);
			ud_sleep_chan(&shell_chan, 10);
			continue;
		}

		/* client -> console */
		for (;;) {
			struct iovec iov = { .iov_base = inbuf, .iov_len = sizeof(inbuf) };
			struct msghdr msg = { .msg_iov = &iov, .msg_iovlen = 1 };
			size_t got = 0;
			errno_t err = sock_receive(client, &msg, MSG_DONTWAIT, &got);
			if (err == EWOULDBLOCK || err == EAGAIN) {
				break;
			}
			if (err != 0 || got == 0) {
				ud_shell_close(&client);
				break;
			}
			for (size_t i = 0; i < got; i++) {
				cons_cinput(inbuf[i]);
			}
			if (got < sizeof(inbuf)) {
				break;
			}
		}
		if (client == NULL) {
			ud_sleep_chan(&shell_chan, 10);
			continue;
		}

		/* console -> client */
		if (out_off == out_len) {
			out_off = 0;
			out_len = usb_log_copy(&pos, outbuf, sizeof(outbuf));
		}
		while (out_off < out_len) {
			struct iovec iov = { .iov_base = outbuf + out_off, .iov_len = out_len - out_off };
			struct msghdr msg = { .msg_iov = &iov, .msg_iovlen = 1 };
			size_t sent = 0;
			errno_t err = sock_send(client, &msg, MSG_DONTWAIT, &sent);
			if (err == EWOULDBLOCK || err == EAGAIN) {
				break;
			}
			if (err != 0) {
				ud_shell_close(&client);
				break;
			}
			out_off += (uint32_t)sent;
			if (sent == 0) {
				break;
			}
		}
		if (client != NULL && out_off == out_len) {
			out_off = out_len = 0;
		}
		ud_sleep_chan(&shell_chan, 10);
	}
}

/* ---- gadget start --------------------------------------------------------------------------------------- */

static void
ud_thread(void *arg __unused, wait_result_t wr __unused)
{
	uint32_t ticks = 0;
	for (;;) {
		uint32_t count = dwc_rd(GEVNTCOUNT) & 0xffff;
		if (count) {
			ud_sync(UD_EVT, UD_EVT_SIZE);
			for (uint32_t done = 0; done < count; done += 4) {
				uint32_t ev = *(volatile uint32_t *)(ud.dma + UD_EVT + ud.evt_pos);
				ud.evt_pos = (ud.evt_pos + 4) % UD_EVT_SIZE;
				if (ud.events++ < 200 && usb_debug) {
					printf("usbdev: event 0x%08x\n", ev);
				}
				ud_event(ev);
			}
			dwc_wr(GEVNTCOUNT, count);
		}
		if ((ticks % 500) == 0) {
			ud_watch();
		}
		if ((++ticks % 30000) == 0) {
			printf("usbdev: ue0 rx %llu tx %llu frames, resets %u, halt clears %u\n",
			    (unsigned long long)ud.rx_frames, (unsigned long long)ud.tx_frames,
			    ud.resets, ud.halt_clears);
		}
		ud_sleep_chan(&ud.sleep_chan, 1);
	}
}

static void
usb_device_start(void)
{
	thread_t thread;
	int i;

	ud.dwc = dwc;
	if (kmem_alloc_contig(kernel_map, &ud.dma, UD_SIZE, PAGE_MASK, 0, 0,
	    KMA_DATA | KMA_ZERO | KMA_PERMANENT, VM_KERN_MEMORY_IOKIT) != KERN_SUCCESS) {
		printf("usbdev: no DMA memory\n");
		return;
	}
	ud.dma_pa = kvtophys(ud.dma);
	if (ud.dma_pa == 0) {
		printf("usbdev: no physical address for DMA\n");
		return;
	}
	ud_if_create();
	if (ud.lock == NULL) {
		printf("usbdev: no interface lock, gadget not started\n");
		return;
	}

	/* Device controller soft reset (PHY and global setup stay as ABL left them). */
	dwc_wr(DCTL, DCTL_CSFTRST);
	for (i = 0; i < 500 && (dwc_rd(DCTL) & DCTL_CSFTRST); i++) {
		delay(1000);
	}
	printf("usbdev: soft reset %s after %d ms, GCTL 0x%08x DCFG 0x%08x\n",
	    (dwc_rd(DCTL) & DCTL_CSFTRST) ? "STUCK" : "done", i, dwc_rd(GCTL), dwc_rd(DCFG));
	if (dwc_rd(DCTL) & DCTL_CSFTRST) {
		return;
	}

	dwc_wr(GEVNTADRLO, (uint32_t)(ud.dma_pa + UD_EVT));
	dwc_wr(GEVNTADRHI, (uint32_t)((ud.dma_pa + UD_EVT) >> 32));
	dwc_wr(GEVNTSIZ, (1u << 31) | UD_EVT_SIZE);     /* interrupt masked: polled */
	dwc_wr(GEVNTCOUNT, dwc_rd(GEVNTCOUNT) & 0xffff);
	ud.evt_pos = 0;

	/* High speed, address 0 */
	uint32_t dcfg = dwc_rd(DCFG) & ~(7u | (0x7fu << 3));
	dwc_wr(DCFG, dcfg | 0);
	/* Events: disconnect, USB reset, connect done */
	dwc_wr(DEVTEN, 0x7);

	/* Endpoint 0 OUT/IN: start config, control type, max packet 512 until connect done. */
	if (ud_epcmd(0, DEPCMD_DEPSTARTCFG, 0, 0, 0) ||
	    ud_epcmd(0, DEPCMD_SETEPCONFIG, (0u << 1) | (512u << 3), (1u << 8) | (1u << 10) | (0u << 25), 0) ||
	    ud_epcmd(0, DEPCMD_SETTRANSFRESOURCE, 1, 0, 0) ||
	    ud_epcmd(1, DEPCMD_SETEPCONFIG, (0u << 1) | (512u << 3), (1u << 8) | (1u << 10) | (1u << 25), 0) ||
	    ud_epcmd(1, DEPCMD_SETTRANSFRESOURCE, 1, 0, 0)) {
		printf("usbdev: endpoint 0 setup failed\n");
		return;
	}
	dwc_wr(DALEPENA, 0x3);
	ud_start_setup();

	{
		uint32_t hs = dwc_rd(QSCRATCH_HS_PHY_CTRL), ss = dwc_rd(QSCRATCH_SS_PHY_CTRL);
		printf("usbdev: QSCRATCH HS_PHY_CTRL 0x%08x SS_PHY_CTRL 0x%08x GENERAL_CFG 0x%08x\n",
		    hs, ss, dwc_rd(QSCRATCH_GENERAL_CFG));
		dwc_wr(QSCRATCH_HS_PHY_CTRL, hs | UTMI_OTG_VBUS_VALID | SW_SESSVLD_SEL);
		dwc_wr(QSCRATCH_SS_PHY_CTRL, ss | LANE0_PWR_PRESENT);
		printf("usbdev: VBUS override on: HS_PHY_CTRL 0x%08x SS_PHY_CTRL 0x%08x\n",
		    dwc_rd(QSCRATCH_HS_PHY_CTRL), dwc_rd(QSCRATCH_SS_PHY_CTRL));
	}

	dwc_wr(DCTL, dwc_rd(DCTL) | DCTL_RUN_STOP);
	for (i = 0; i < 500 && (dwc_rd(DSTS) & DSTS_DEVCTRLHLT); i++) {
		delay(1000);
	}
	printf("usbdev: running (DSTS 0x%08x after %d ms), DMA at 0x%llx\n",
	    dwc_rd(DSTS), i, (unsigned long long)ud.dma_pa);
	if (kernel_thread_start(ud_thread, NULL, &thread) == KERN_SUCCESS) {
		thread_set_thread_name(thread, "usbdev");
		thread_deallocate(thread);
	} else {
		printf("usbdev: no event thread\n");
		return;
	}
	if (usb_log_enable && ud.ifp != NULL &&
	    kernel_thread_start(ud_log_thread, NULL, &thread) == KERN_SUCCESS) {
		thread_set_thread_name(thread, "usbdev-log");
		thread_deallocate(thread);
	}
	if (usb_shell_enable && ud.ifp != NULL &&
	    kernel_thread_start(ud_shell_thread, NULL, &thread) == KERN_SUCCESS) {
		thread_set_thread_name(thread, "usbdev-sh");
		thread_deallocate(thread);
	}
}

/* Probe only (usb=1): report the state ABL left, write nothing. */
static void
usb_device_probe(void)
{
	uint32_t gdscr, master, sleep_cbcr, mock, clkref, ahb2phy;
	vm_offset_t g = ml_io_map(GCC_BASE, GCC_SIZE);

	if (g == 0) {
		printf("usbdev: GCC map failed\n");
		return;
	}
	gdscr = rd(g + GCC_USB30_GDSCR);
	master = rd(g + GCC_USB30_MASTER);
	sleep_cbcr = rd(g + GCC_USB30_SLEEP);
	mock = rd(g + GCC_USB30_MOCK_UTMI);
	clkref = rd(g + GCC_USB3_PRIM_CLKREF);
	ahb2phy = rd(g + GCC_AHB2PHY_USB);
	printf("usbdev: probe GDSC 0x%08x (%s) master 0x%08x sleep 0x%08x mock 0x%08x clkref 0x%08x ahb2phy 0x%08x\n",
	    gdscr, (gdscr & (1u << 31)) ? "on" : "off", master, sleep_cbcr, mock, clkref, ahb2phy);
	bool clocks_on = (gdscr & (1u << 31)) && !(master & CLOCK_OFF) && !(sleep_cbcr & CLOCK_OFF) &&
	    !(mock & CLOCK_OFF) && !(clkref & CLOCK_OFF) && !(ahb2phy & CLOCK_OFF);
	if (!clocks_on) {
		printf("usbdev: controller unpowered or unclocked; DWC3 not read\n");
		return;
	}
	vm_offset_t d = ml_io_map(DWC3_BASE, DWC3_SIZE);
	if (d == 0) {
		printf("usbdev: DWC3 map failed\n");
		return;
	}
	printf("usbdev: DWC3 GSNPSID 0x%08x GCTL 0x%08x GSTS 0x%08x GUSB2PHYCFG 0x%08x\n",
	    rd(d + GSNPSID), rd(d + GCTL), rd(d + 0xc118), rd(d + 0xc200));
	printf("usbdev: DWC3 DCFG 0x%08x DCTL 0x%08x DEVTEN 0x%08x DSTS 0x%08x DALEPENA 0x%08x\n",
	    rd(d + DCFG), rd(d + DCTL), rd(d + DEVTEN), rd(d + DSTS), rd(d + DALEPENA));
	printf("usbdev: DWC3 GEVNTADR 0x%08x%08x GEVNTSIZ 0x%08x GEVNTCOUNT 0x%08x\n",
	    rd(d + 0xc404), rd(d + 0xc400), rd(d + GEVNTSIZ), rd(d + GEVNTCOUNT));
	printf("usbdev: QSCRATCH HS_PHY_CTRL 0x%08x SS_PHY_CTRL 0x%08x GENERAL_CFG 0x%08x\n",
	    rd(d + QSCRATCH_HS_PHY_CTRL), rd(d + QSCRATCH_SS_PHY_CTRL), rd(d + QSCRATCH_GENERAL_CFG));
}

void
hakios_usbdevice_init(void)
{
	const struct hakios_board *b = hakios_board();
	int usb = 0, otg = 0;
	thread_t thread;

	if (b == NULL || b->name == NULL || strcmp(b->name, "zephyr") != 0) {
		return;
	}
	if (!PE_parse_boot_argn("usb", &usb, sizeof(usb)) || usb == 0) {
		return;
	}
	if (PE_parse_boot_argn("otg", &otg, sizeof(otg)) && otg != 0) {
		printf("usbdev: both usb=%d and otg=%d set: no USB mode started (use one)\n", usb, otg);
		return;
	}
	if (usb == 1) {
		usb_device_probe();
		return;
	}
	if (usb < 2) {
		return;
	}
	PE_parse_boot_argn("usblog", &usb_log_enable, sizeof(usb_log_enable));
	PE_parse_boot_argn("usbshell", &usb_shell_enable, sizeof(usb_shell_enable));
	PE_parse_boot_argn("usb_debug", &usb_debug, sizeof(usb_debug));
	__atomic_store_n(&usb_log_on, true, __ATOMIC_RELEASE);
	if (kernel_thread_start(usb_device_thread, NULL, &thread) != KERN_SUCCESS) {
		printf("usbdev: no thread for USB device mode\n");
		return;
	}
	thread_set_thread_name(thread, "usbdev-init");
	thread_deallocate(thread);
	printf("usbdev: started with usb=%d\n", usb);
}

/* The thread entry: map clocks and DWC3, then start the gadget. */
static void
usb_device_thread(void *arg __unused, wait_result_t wr __unused)
{
	gcc = ml_io_map(GCC_BASE, GCC_SIZE);
	dwc = ml_io_map(DWC3_BASE, DWC3_SIZE);
	if (gcc == 0 || dwc == 0) {
		printf("usbdev: mapping GCC/DWC3 failed (gcc %#lx dwc %#lx)\n", (unsigned long)gcc,
		    (unsigned long)dwc);
		goto done;
	}
	if (!usb_clocks_on()) {
		printf("usbdev: USB clocks are not on: device mode given up\n");
		goto done;
	}
	{
		uint32_t id = rd(dwc + GSNPSID);
		if (id == 0 || id == 0xffffffffu) {
			printf("usbdev: DWC3 is not readable (GSNPSID %#x)\n", id);
			goto done;
		}
		if ((id & 0xffff0000u) != 0x55330000u && (id & 0xffff0000u) != 0x33310000u) {
			printf("usbdev: GSNPSID %#x is no DWC3 this knows: no device mode\n", id);
			goto done;
		}
		printf("usbdev: DWC3 GSNPSID %#x\n", id);
	}
	usb_device_start();
done:
	thread_terminate(current_thread());
}
