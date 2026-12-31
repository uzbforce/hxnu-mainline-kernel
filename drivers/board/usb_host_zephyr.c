/*
 * USB host (OTG) on Redmi Note 17 4G (zephyr, SM6225 "khaje"), with boot-arg otg=3.
 *
 * The DWC3 controller is switched to host mode and driven by libpayload's xHCI/USB stack
 * (usb_lp_*.c, coreboot, BSD-3) from a kernel thread that polls. A boot-protocol USB
 * keyboard goes straight into the kernel console tty (cons_cinput(), bsd/dev/arm/km.c).
 *
 * Power comes from the NU6601 charger's boost converter (OTG). The charger and its TCPC
 * sit on QUP0 SE1 I2C (gpio4/gpio5, 400 kHz): NL6601 at 0x30 (ADC/HK), 0x31 (charger),
 * 0x33 (TCPC). Boost is enabled only when VBUS is absent, so a PC cable connected at
 * boot is not fought with 5 V. Everything is switched on after boot, so a failure here
 * says so in the log and never stops the rest of the system.
 *
 * Boot-args: otg=1 (required), otg_debug=1, otg_poll_us=N (default 2000).
 */
#include <stdarg.h>
#include <kern/clock.h>
#include <kern/kalloc.h>
#include <kern/thread.h>
#include <libkern/libkern.h>
#include <mach/mach_types.h>
#include <mach/vm_param.h>
#include <machine/machine_routines.h>
#include <pexpert/pexpert.h>
#include <sys/systm.h>
#include <vm/memory_types.h>
#include <vm/vm_kern.h>
#include <vm/vm_kern_xnu.h>

#include "kernel.h"
#include "board.h"
#include "mmio.h"
#include "log.h"
#include "time.h"
#include "qcom_cc.h"
#include "geni_i2c.h"

#include "usb_lp_usb.h"

extern vm_offset_t ml_io_map(vm_offset_t phys_addr, vm_size_t size);
extern vm_offset_t ml_io_map_unmappable(vm_offset_t phys_addr, vm_size_t size, unsigned int flags);
extern uint64_t kvtophys(vm_offset_t va);
extern kern_return_t thread_terminate(thread_t thread);
extern void thread_set_thread_name(thread_t thread, const char *name);
extern void cons_cinput(char ch);

/* ---- what libpayload asks of its environment ------------------------------------------------------------ */

unsigned lp_debugging;
static volatile bool leaving;

void
lp_say(const char *format, ...)
{
	char line[300];
	va_list list;

	va_start(list, format);
	vsnprintf(line, sizeof(line), format, list);
	va_end(list);
	loader_log_line(line);
	if (lp_debugging && !leaving && ml_get_interrupts_enabled()) {
		printf("%s", line);
	}
}

/* ---- memory: kalloc for libpayload's structures, one contiguous pool below 4 GB for DMA ----------------- */

void *
lp_malloc(size_t size)
{
	uint64_t *block = kalloc_data(size + 16, Z_WAITOK | Z_ZERO);

	if (block == NULL) {
		return NULL;
	}
	block[0] = size;
	return block + 2;
}

void *
lp_calloc(size_t count, size_t size)
{
	return count != 0 && size > SIZE_MAX / count ? NULL : lp_malloc(count * size);
}

#define POOL_MAX                (2u << 20)
#define POOL_MIN                (128u << 10)
#define POOL_BYTES              pool_bytes
#define GRANULE                 64u
#define GRANULES                (POOL_BYTES / GRANULE)

static vm_offset_t pool_va;
static uint64_t pool_pa;
static uint32_t pool_bytes;
static uint8_t pool_used[POOL_MAX / GRANULE / 8];
static uint16_t pool_run[POOL_MAX / GRANULE];
static uint32_t pool_peak;

static bool
in_pool(const volatile void *pointer)
{
	return pool_va != 0 && (vm_offset_t)pointer >= pool_va && (vm_offset_t)pointer < pool_va + POOL_BYTES;
}

static bool
granule_used(uint32_t g)
{
	return pool_used[g / 8] & (1u << (g % 8));
}

static void
granules_mark(uint32_t first, uint32_t count, bool used)
{
	for (uint32_t g = first; g < first + count; g++) {
		if (used) {
			pool_used[g / 8] |= (uint8_t)(1u << (g % 8));
		} else {
			pool_used[g / 8] &= (uint8_t)~(1u << (g % 8));
		}
	}
}

void *
lp_dma_memalign(size_t align, size_t size)
{
	uint32_t count = (uint32_t)((size + GRANULE - 1) / GRANULE), step;

	if (pool_va == 0 || size == 0 || size > POOL_BYTES || count > UINT16_MAX) {
		return NULL;
	}
	align = align < GRANULE ? GRANULE : align;
	if (align & (align - 1)) {
		return NULL;
	}
	step = (uint32_t)(align / GRANULE);
	for (uint32_t first = (uint32_t)(((pool_pa + align - 1) & ~(uint64_t)(align - 1)) - pool_pa) / GRANULE;
	    first + count <= GRANULES; first += step) {
		uint32_t g = first;

		while (g < first + count && !granule_used(g)) {
			g++;
		}
		if (g == first + count) {
			granules_mark(first, count, true);
			pool_run[first] = (uint16_t)count;
			if (first + count > pool_peak) {
				pool_peak = first + count;
			}
			memset((void *)(pool_va + (vm_offset_t)first * GRANULE), 0, (size_t)count * GRANULE);
			return (void *)(pool_va + (vm_offset_t)first * GRANULE);
		}
	}
	lp_say("usbhost: the DMA pool has no %lu bytes aligned to %lu left\n", (unsigned long)size, (unsigned long)align);
	return NULL;
}

void
lp_free(void *pointer)
{
	if (pointer == NULL) {
		return;
	}
	if (in_pool(pointer)) {
		uint32_t first = (uint32_t)(((vm_offset_t)pointer - pool_va) / GRANULE);

		if (pool_run[first] != 0) {
			granules_mark(first, pool_run[first], false);
			pool_run[first] = 0;
		}
		return;
	}
	uint64_t *block = (uint64_t *)pointer - 2;

	kfree_data(block, block[0] + 16);
}

int
lp_dma_coherent(const void *pointer)
{
	return in_pool(pointer);
}

uintptr_t
lp_virt_to_phys(const volatile void *pointer)
{
	static unsigned said;

	if (in_pool(pointer)) {
		return (uintptr_t)(pool_pa + ((vm_offset_t)pointer - pool_va));
	}
	if (said++ < 4) {
		lp_say("usbhost: an address outside the DMA pool asked for the controller (%p): 0 given\n", pointer);
	}
	return 0;
}

void *
lp_phys_to_virt(uintptr_t address)
{
	if (pool_va != 0 && address >= pool_pa && address < pool_pa + POOL_BYTES) {
		return (void *)(pool_va + (vm_offset_t)(address - pool_pa));
	}
	return (void *)address;
}

static bool
pool_init(void)
{
	vm_offset_t cached = 0;

	for (pool_bytes = POOL_MAX; pool_bytes >= POOL_MIN; pool_bytes /= 2) {
		if (kmem_alloc_contig(kernel_map, &cached, pool_bytes, 0, (ppnum_t)(atop(0x100000000ULL) - 1), 0,
		    KMA_KOBJECT | KMA_ZERO | KMA_DATA, VM_KERN_MEMORY_IOKIT) == KERN_SUCCESS) {
			break;
		}
		lp_say("usbhost: no %u KB of memory in one piece below 4 GB\n", pool_bytes >> 10);
	}
	if (pool_bytes < POOL_MIN) {
		pool_bytes = 0;
		return false;
	}
	pool_pa = kvtophys(cached);
	if (pool_pa == 0 || pool_pa + POOL_BYTES > 0x100000000ULL) {
		lp_say("usbhost: the DMA pool is at %#llx, not below 4 GB\n", (unsigned long long)pool_pa);
		return false;
	}
	for (vm_offset_t line = cached; line < cached + POOL_BYTES; line += 64) {
		__asm__ volatile ("dc civac, %0" : : "r" (line));
	}
	__asm__ volatile ("dsb sy" ::: "memory");
	if ((pool_va = ml_io_map_unmappable((vm_offset_t)pool_pa, POOL_BYTES, VM_WIMG_WCOMB)) == 0) {
		lp_say("usbhost: the DMA pool could not be mapped uncacheable\n");
		return false;
	}
	lp_say("usbhost: DMA pool: %u KB at %#llx, write-combining\n", POOL_BYTES >> 10, (unsigned long long)pool_pa);
	return true;
}

/* ---- what libpayload asks the platform (no quirks known; no generic driver) ------------------------------ */

u32
usb_quirk_check(__unused u16 vendor, __unused u16 device)
{
	return USB_QUIRK_NONE;
}

u32
pci_quirk_check(__unused pcidev_t controller)
{
	return USB_QUIRK_NONE;
}

int
usb_interface_check(__unused u16 vendor, __unused u16 device)
{
	return -1;
}

void
usb_poll_prepare(void)
{
}

void
usb_generic_create(usbdev_t *dev)
{
	lp_say("usbhost: device %d (%04x:%04x) has no driver here\n", dev->address,
	    dev->descriptor ? dev->descriptor->idVendor : 0, dev->descriptor ? dev->descriptor->idProduct : 0);
}

void
usb_generic_remove(__unused usbdev_t *dev)
{
}

static void
usb_nop_poll(__unused usbdev_t *dev)
{
}

static void
usb_nop_destroy(__unused usbdev_t *dev)
{
}

void
usb_nop_init(usbdev_t *dev)
{
	dev->poll = usb_nop_poll;
	dev->destroy = usb_nop_destroy;
}

/* ---- a boot-protocol HID keyboard into the kernel console ------------------------------------------------ */

#define HID_SET_IDLE            0x0a
#define HID_SET_PROTOCOL        0x0b
#define HID_PROTOCOL_BOOT       0
#define HID_PROTOCOL_REPORT     1
#define HID_PROTOCOL_KEYBOARD   1
#define WRITE_QUEUE_REPORTS     8

struct kbd {
	endpoint_t *in;
	endpoint_t *in2;
	void *queue;
	void *queue2;
	int size;
	u8 interface;
	bool caps;
	bool polled;
	bool mouse;
	unsigned reports;
	unsigned reports2;
	u8 last[8];
};

static void
kbd_destroy(usbdev_t *dev)
{
	struct kbd *h = dev->data;

	if (h == NULL) {
		return;
	}
	if (h->queue != NULL) {
		dev->controller->destroy_intr_queue(h->in, h->queue);
	}
	if (h->queue2 != NULL) {
		dev->controller->destroy_intr_queue(h->in2, h->queue2);
	}
	lp_say("usbhost: device %d: %s gone\n", dev->address, h->mouse ? "mouse" : "keyboard");
	lp_free(h);
	dev->data = NULL;
	dev->poll = usb_nop_poll;
	dev->destroy = usb_nop_destroy;
}

static void
kbd_report(usbdev_t *dev, struct kbd *h, const u8 *r)
{
	static const char plain[0x40] =
	    "\0\0\0\0" "abcdefghijklmnopqrstuvwxyz" "1234567890" "\r\033\177\t " "-=[]\\#;'`,./";
	static const char shifted[0x40] =
	    "\0\0\0\0" "ABCDEFGHIJKLMNOPQRSTUVWXYZ" "!@#$%^&*()" "\r\033\177\t " "_+{}|~:\"~<>?";
	bool shift = (r[0] & 0x22) != 0;

	if (++h->reports <= 24) {
		lp_say("usbhost: device %d: report %u %02x %02x %02x %02x %02x %02x %02x %02x\n",
		    dev->address, h->reports, r[0], r[1], r[2], r[3], r[4], r[5], r[6], r[7]);
	}
	if (h->mouse) {
		if (h->reports <= 24) {
			lp_say("usbhost: device %d: mouse buttons %#x dx %d dy %d\n", dev->address, r[0],
			    (signed char)r[1], (signed char)r[2]);
		}
		return;
	}
	if (r[2] != 1) {
		for (int i = 2; i < 8; i++) {
			u8 usage = r[i];
			bool was = false;
			char c;

			if (usage == 0 || usage > 0x38) {
				continue;
			}
			for (int j = 2; j < 8; j++) {
				if (h->last[j] == usage) {
					was = true;
					break;
				}
			}
			if (was) {
				continue;
			}
			if (usage == 0x39) {
				h->caps = !h->caps;
				continue;
			}
			c = shift ? shifted[usage] : plain[usage];
			if (h->caps && !shift && c >= 'a' && c <= 'z') {
				c = (char)(c - 'a' + 'A');
			}
			if (c != 0) {
				lp_say("usbhost: device %d: key %#x -> %#x\n", dev->address, usage, (unsigned char)c);
				cons_cinput(c);
			}
		}
	}
	memcpy(h->last, r, 8);
}

static void
kbd_poll(usbdev_t *dev)
{
	struct kbd *h = dev->data;
	const u8 *r;

	if (h == NULL || h->queue == NULL) {
		return;
	}
	if (!h->polled) {
		h->polled = true;
		lp_say("usbhost: device %d: %s poll started\n", dev->address, h->mouse ? "mouse" : "keyboard");
	}
	while ((r = dev->controller->poll_intr_queue(h->queue)) != NULL) {
		kbd_report(dev, h, r);
	}
	if (h->queue2 != NULL) {
		const u8 *r2;

		while ((r2 = dev->controller->poll_intr_queue(h->queue2)) != NULL) {
			if (++h->reports2 <= 24) {
				lp_say("usbhost: device %d: ep2 report %u %02x %02x %02x %02x %02x %02x %02x %02x\n",
				    dev->address, h->reports2, r2[0], r2[1], r2[2], r2[3], r2[4], r2[5], r2[6], r2[7]);
			}
		}
	}
}

static int
class_request(usbdev_t *dev, int request, int value, int interface)
{
	dev_req_t dr = {
		.bmRequestType = gen_bmRequestType(host_to_device, class_type, iface_recp),
		.bRequest = (unsigned char)request,
		.wValue = (unsigned short)value,
		.wIndex = (unsigned short)interface,
		.wLength = 0,
	};

	return dev->controller->control(dev, OUT, sizeof(dr), &dr, 0, NULL);
}

static int
hid_set_leds(usbdev_t *dev, int interface)
{
	dev_req_t dr = {
		.bmRequestType = gen_bmRequestType(host_to_device, class_type, iface_recp),
		.bRequest = 0x09,                      /* SET_REPORT */
		.wValue = 0x0200,                      /* output report */
		.wIndex = (unsigned short)interface,
		.wLength = 1,
	};
	u8 leds = 1;					/* Num Lock, to see it take */

	return dev->controller->control(dev, OUT, sizeof(dr), &dr, 1, &leds);
}

static int
hid_get_string(usbdev_t *dev, int index, u8 *buf, int len)
{
	dev_req_t dr = {
		.bmRequestType = gen_bmRequestType(device_to_host, standard_type, dev_recp),
		.bRequest = GET_DESCRIPTOR,
		.wValue = (unsigned short)((DT_STR << 8) | index),
		.wIndex = 0x0409,
		.wLength = (unsigned short)len,
	};

	return dev->controller->control(dev, IN, sizeof(dr), &dr, len, buf);
}

static int
hid_get_report_desc(usbdev_t *dev, int interface, u8 *buf, int len)
{
	dev_req_t dr = {
		.bmRequestType = gen_bmRequestType(device_to_host, standard_type, iface_recp),
		.bRequest = GET_DESCRIPTOR,
		.wValue = 0x2200,
		.wIndex = (unsigned short)interface,
		.wLength = (unsigned short)len,
	};

	return dev->controller->control(dev, IN, sizeof(dr), &dr, len, buf);
}

static void
hid_say_string(usbdev_t *dev, const char *what, int index)
{
	u8 buf[64];
	char out[33];
	int got, n = 0;

	if (index == 0) {
		return;
	}
	got = hid_get_string(dev, index, buf, sizeof(buf));
	if (got < 2) {
		lp_say("usbhost: device %d: %s string %d not read (%d)\n", dev->address, what, index, got);
		return;
	}
	for (int i = 2; i + 1 < got && n < 32; i += 2) {
		u8 c = buf[i];

		out[n++] = (buf[i + 1] == 0 && c >= 0x20 && c < 0x7f) ? (char)c : '?';
	}
	out[n] = 0;
	lp_say("usbhost: device %d: %s string %d = \"%s\"\n", dev->address, what, index, out);
}

static void
hid_say_config(usbdev_t *dev)
{
	configuration_descriptor_t *cd = dev->configuration;
	const u8 *p = (const u8 *)cd + cd->bLength;
	const u8 *end = (const u8 *)cd + cd->wTotalLength;
	int cur_intf = -1;

	while (p + 2 <= end && p[0] >= 2 && p + p[0] <= end) {
		if (p[1] == DT_INTF && p[0] >= sizeof(interface_descriptor_t)) {
			const interface_descriptor_t *i = (const interface_descriptor_t *)p;

			cur_intf = i->bInterfaceNumber;
			lp_say("usbhost: device %d: intf %u alt %u class %u sub %u proto %u endpoints %u\n",
			    dev->address, i->bInterfaceNumber, i->bAlternateSetting, i->bInterfaceClass,
			    i->bInterfaceSubClass, i->bInterfaceProtocol, i->bNumEndpoints);
		} else if (p[1] == DT_ENDP && p[0] >= sizeof(endpoint_descriptor_t)) {
			const endpoint_descriptor_t *e = (const endpoint_descriptor_t *)p;

			lp_say("usbhost: device %d: intf %d ep %#x attr %u mps %u interval %u\n",
			    dev->address, cur_intf, e->bEndpointAddress, e->bmAttributes, e->wMaxPacketSize, e->bInterval);
		} else if (p[1] == 0x21 && p[0] >= sizeof(hid_descriptor_t)) {
			const hid_descriptor_t *hd = (const hid_descriptor_t *)p;

			lp_say("usbhost: device %d: intf %d HID %u, report descriptor %u bytes\n",
			    dev->address, cur_intf, hd->bcdHID, hd->wReportDescriptorLength);
		}
		p += p[0];
	}
}

static int
hid_report_length(const configuration_descriptor_t *cd, int interface)
{
	const u8 *p = (const u8 *)cd + cd->bLength;
	const u8 *end = (const u8 *)cd + cd->wTotalLength;
	int cur = -1;

	while (p + 2 <= end && p[0] >= 2 && p + p[0] <= end) {
		if (p[1] == DT_INTF && p[0] >= sizeof(interface_descriptor_t)) {
			cur = ((const interface_descriptor_t *)p)->bInterfaceNumber;
		} else if (cur == interface && p[1] == 0x21 && p[0] >= sizeof(hid_descriptor_t)) {
			return ((const hid_descriptor_t *)p)->wReportDescriptorLength;
		}
		p += p[0];
	}
	return 0;
}

static void
hid_say_report_desc(usbdev_t *dev, int interface, int declared)
{
	u8 buf[256];
	int want = declared > 0 && declared <= (int)sizeof(buf) ? declared : 64;
	int got = hid_get_report_desc(dev, interface, buf, want);

	if (got <= 0) {
		lp_say("usbhost: device %d: intf %d report descriptor read failed (%d)\n", dev->address, interface, got);
		return;
	}
	lp_say("usbhost: device %d: intf %d report descriptor, %d of %d bytes\n", dev->address, interface, got, want);
	for (int i = 0; i < got; i += 8) {
		lp_say("usbhost:   rdesc %03x: %02x %02x %02x %02x %02x %02x %02x %02x\n", i,
		    buf[i], i + 1 < got ? buf[i + 1] : 0, i + 2 < got ? buf[i + 2] : 0, i + 3 < got ? buf[i + 3] : 0,
		    i + 4 < got ? buf[i + 4] : 0, i + 5 < got ? buf[i + 5] : 0, i + 6 < got ? buf[i + 6] : 0,
		    i + 7 < got ? buf[i + 7] : 0);
	}
}

void
usb_hid_init(usbdev_t *dev)
{
	configuration_descriptor_t *cd = dev->configuration;
	const u8 *p, *end;
	const interface_descriptor_t *intf = NULL;
	struct kbd *h;

	dev->poll = usb_nop_poll;
	dev->destroy = usb_nop_destroy;
	dev->data = NULL;
	if (cd == NULL) {
		return;
	}
	hid_say_config(dev);
	hid_say_string(dev, "manufacturer", dev->descriptor->iManufacturer);
	hid_say_string(dev, "product", dev->descriptor->iProduct);
	p = (const u8 *)cd;
	end = p + cd->wTotalLength;
	for (p += cd->bLength; p + 2 <= end && p[0] != 0 && p + p[0] <= end; p += p[0]) {
		if (p[1] == DT_INTF && p[0] >= sizeof(interface_descriptor_t)) {
			intf = (const interface_descriptor_t *)p;
			break;
		}
	}
	if (intf == NULL || intf->bInterfaceClass != 3) {
		return;
	}
	if (intf->bInterfaceSubClass != 1 || (intf->bInterfaceProtocol != HID_PROTOCOL_KEYBOARD &&
	    intf->bInterfaceProtocol != 2)) {
		lp_say("usbhost: device %d (%04x:%04x): HID subclass %u protocol %u, not a boot keyboard\n",
		    dev->address, dev->descriptor->idVendor, dev->descriptor->idProduct,
		    intf->bInterfaceSubClass, intf->bInterfaceProtocol);
		return;
	}
	if ((h = lp_calloc(1, sizeof(*h))) == NULL) {
		return;
	}
	h->interface = intf->bInterfaceNumber;
	h->mouse = intf->bInterfaceProtocol == 2;
	for (int i = 1; i < dev->num_endp; i++) {
		if (dev->endpoints[i].type == INTERRUPT && dev->endpoints[i].direction == IN) {
			if (h->in == NULL) {
				h->in = &dev->endpoints[i];
			} else if (h->in2 == NULL) {
				h->in2 = &dev->endpoints[i];
			}
		}
	}
	if (h->in == NULL) {
		lp_say("usbhost: device %d: keyboard has no interrupt IN endpoint\n", dev->address);
		lp_free(h);
		return;
	}
	{
		int report_mode = 0;
		int protocol = HID_PROTOCOL_BOOT;
		int proto, idle;

		PE_parse_boot_argn("hid_report", &report_mode, sizeof(report_mode));
		if (!h->mouse && report_mode) {
			protocol = HID_PROTOCOL_REPORT;
		}
		proto = class_request(dev, HID_SET_PROTOCOL, protocol, intf->bInterfaceNumber);
		idle = class_request(dev, HID_SET_IDLE, 0, intf->bInterfaceNumber);
		lp_say("usbhost: device %d: SET_PROTOCOL(%s) -> %d, SET_IDLE(0) -> %d\n", dev->address,
		    protocol ? "report" : "boot", proto, idle);
		if (!h->mouse) {
			lp_say("usbhost: device %d: SET_REPORT(leds=1) -> %d\n", dev->address,
			    hid_set_leds(dev, intf->bInterfaceNumber));
		}
	}
	hid_say_report_desc(dev, intf->bInterfaceNumber, hid_report_length(cd, intf->bInterfaceNumber));
	h->size = h->in->maxpacketsize > 64 ? 64 : h->in->maxpacketsize;
	if (h->size < 8) {
		h->size = 8;
	}
	h->queue = dev->controller->create_intr_queue(h->in, h->size, WRITE_QUEUE_REPORTS, h->in->interval);
	if (h->queue == NULL) {
		lp_say("usbhost: device %d: interrupt queue could not be made\n", dev->address);
		lp_free(h);
		return;
	}
	if (h->in2 != NULL) {
		int sz2 = h->in2->maxpacketsize > 64 ? 64 : h->in2->maxpacketsize;

		if (sz2 < 8) {
			sz2 = 8;
		}
		h->queue2 = dev->controller->create_intr_queue(h->in2, sz2, WRITE_QUEUE_REPORTS, h->in2->interval);
		lp_say("usbhost: device %d: second interrupt IN ep %#x, mps %u, interval %u, queue %s\n",
		    dev->address, h->in2->endpoint, (unsigned)h->in2->maxpacketsize, (unsigned)h->in2->interval,
		    h->queue2 != NULL ? "made" : "failed");
	}
	dev->data = h;
	dev->poll = kbd_poll;
	dev->destroy = kbd_destroy;
	lp_say("usbhost: device %d (%04x:%04x, %s speed): %s, reports of %d bytes, endpoint %#x, max packet %u, interval %u\n",
	    dev->address, dev->descriptor->idVendor, dev->descriptor->idProduct,
	    dev->speed == LOW_SPEED ? "low" : dev->speed == FULL_SPEED ? "full" : dev->speed == HIGH_SPEED ? "high" : "super",
	    h->mouse ? "mouse (diagnostic reports)" : "boot keyboard",
	    h->size, h->in->endpoint, (unsigned)h->in->maxpacketsize, (unsigned)h->in->interval);
}

/* ---- zephyr hardware addresses --------------------------------------------------------------------------- */

#define GCC_BASE                0x01400000ull
#define GCC_SIZE                0x1f0000
#define DWC3_BASE               0x04e00000ull
#define DWC3_SIZE               0x100000
#define SE1_BASE                0x04a84000ull
#define SE1_SIZE                0x4000
#define QUP_WRAP0_BASE          0x04ac0000ull
#define TLMM_BASE               0x0a7c0000ull

/* GCC: QUP0 wrapper votes (m_ahb bit6, s_ahb bit7, core bit8, core_2x bit9) and SE1 bit11 */
#define GCC_QUP0_VOTE           0x7900c
#define GCC_QUP0_M_AHB_CBCR     0x1f004
#define GCC_QUP0_S_AHB_CBCR     0x1f008
#define GCC_QUP0_CORE_CBCR      0x1f00c
#define GCC_QUP0_CORE_2X_CBCR   0x1f014
#define GCC_SE1_CBCR            0x1f274
#define GCC_SE1_CMD             0x1f278
#define GCC_SE1_CFG             0x1f27c
#define GCC_SE1_DFSR            0x1f28c
#define GCC_SE1_PERF_CFG(l)     (GCC_SE1_CBCR + 0x20 + 4 * (l))
#define GCC_SE1_PERF_M(l)       (GCC_SE1_CBCR + 0x60 + 4 * (l))
#define GCC_SE1_PERF_N(l)       (GCC_SE1_CBCR + 0xa0 + 4 * (l))

/* GCC: USB30 prim (khaje) */
#define GCC_USB30_GDSCR         0x1a004
#define GCC_USB30_MASTER        0x1a010
#define GCC_USB30_SLEEP         0x1a014
#define GCC_USB30_MOCK_UTMI     0x1a018
#define GCC_USB30_MASTER_CMD    0x1a01c
#define GCC_USB30_MOCK_CMD      0x1a034
#define GCC_USB30_MOCK_POSTDIV  0x1a04c
#define GCC_USB3_PRIM_CLKREF    0x9f000
#define GCC_AHB2PHY_USB         0x1d008
#define CLOCK_OFF               (1u << 31)

/* DWC3 core and Qualcomm wrapper */
#define DWC3_GCTL               0xc110
#define GCTL_PRTCAP_MASK        (3u << 12)
#define GCTL_PRTCAP_HOST        (1u << 12)
#define DWC3_GSNPSID            0xc120
#define DWC3_DCTL               0xc704
#define DCTL_RUN_STOP           (1u << 31)
#define DWC3_DSTS               0xc70c
#define DSTS_DEVCTRLHLT         (1u << 22)
#define DWC3_GSTS               0xc118
#define DWC3_GUSB2PHYCFG0       0xc200
#define GUSB2PHYCFG_SUSPHY      (1u << 6)
#define GUSB2PHYCFG_ENBLSLPM    (1u << 8)
#define DWC3_GUSB3PIPECTL0      0xc2c0
#define GUSB3PIPECTL_SUSPHY     (1u << 17)
#define DWC3_GEVNTSIZ0          0xc408
#define GEVNTSIZ_INTMASK        (1u << 31)
#define DWC3_DEVTEN             0xc708
#define GCTL_CORESOFTRESET      (1u << 11)
#define QSCRATCH_HS_PHY_CTRL    0xf8810
#define HS_PHY_VBUS_OVERRIDE    ((1u << 20) | (1u << 28))
#define QSCRATCH_SS_PHY_CTRL    0xf8830
#define SS_PHY_PWR_PRESENT      (1u << 24)
#define QSCRATCH_GENERAL_CFG    0xf8808
#define PIPE_UTMI_CLK_SEL       (1u << 0)
#define PIPE3_PHYSTATUS_SW      (1u << 3)
#define PIPE_UTMI_CLK_DIS       (1u << 8)

static vm_offset_t gcc, dwc, se1, qup, tlmm;
static struct hakios_cc gcc_cc = { .name = "gcc" };
static struct hakios_cc_journal se_journal, usb_journal;
static struct hakios_geni_i2c usb_i2c;
static uint32_t se_source_hz, se_clock_select;
static bool i2c_ready, host_on, xhci_started;
static uint32_t gctl_found, hs_found, ss_found, cfg_found, u2_found, u3_found, devten_found, evsz_found;
static uint32_t poll_us = 2000;
static uint64_t polls;
static hci_t *host;

#define HAKIOS_TLMM tlmm
#include "tlmm.h"

static uint32_t
se_rcg_rate(uint32_t cfg, uint32_t m, uint32_t not_n_minus_m)
{
	static const uint32_t parent[8] = { 19200000, 600000000, 300000000, 0, 0, 0, 0, 0 };
	uint64_t hz = parent[(cfg >> 8) & 7];
	uint32_t divider = cfg & 0x1f, mode = (cfg >> 12) & 3;

	if (divider) {
		hz = hz * 2 / (divider + 1);
	}
	if (mode) {
		uint32_t n = ((~not_n_minus_m) & 0xffff) + (m & 0xffff);

		if (n) {
			hz = hz * (m & 0xffff) / n;
		}
	}
	return (uint32_t)hz;
}

static bool
se1_clocks_on(void)
{
	static const struct hakios_cc_rcg xo = { .source = 0, .halves = 2 };
	const uint32_t wrapper_votes = (1u << 6) | (1u << 7) | (1u << 8) | (1u << 9);

	gcc_cc.base = gcc;
	(void)hakios_cc_votes_on(&se_journal, &gcc_cc, GCC_QUP0_VOTE, wrapper_votes, "qup0 wrapper");
	if (rd(gcc + GCC_SE1_DFSR) & 1) {
		for (uint32_t level = 0; level < 8; level++) {
			uint32_t hz = se_rcg_rate(rd(gcc + GCC_SE1_PERF_CFG(level)), rd(gcc + GCC_SE1_PERF_M(level)),
			    rd(gcc + GCC_SE1_PERF_N(level)));

			if ((hz == 19200000 || hz == 32000000) && se_source_hz == 0) {
				se_source_hz = hz;
				se_clock_select = level;
			} else if (hz >= 4000000 && hz < 19200000 && se_source_hz == 0) {
				se_source_hz = hz;
				se_clock_select = level;
			}
		}
		if (se_source_hz == 0) {
			lp_say("usbhost: se1: no usable preset clock rate\n");
			return false;
		}
	} else {
		if (!hakios_cc_rcg_set(&se_journal, &gcc_cc, GCC_SE1_CMD, &xo, 8, "se1")) {
			lp_say("usbhost: se1: its clock RCG did not take the crystal (%#x)\n", rd(gcc + GCC_SE1_CMD));
			return false;
		}
		se_source_hz = 19200000;
		se_clock_select = 0;
	}
	(void)hakios_cc_votes_on(&se_journal, &gcc_cc, GCC_QUP0_VOTE, 1u << 11, "se1");
	for (int i = 0; i < 1000; i++) {
		if (hakios_cc_cbcr_ready(rd(gcc + GCC_QUP0_M_AHB_CBCR)) &&
		    hakios_cc_cbcr_ready(rd(gcc + GCC_QUP0_S_AHB_CBCR)) &&
		    !(rd(gcc + GCC_SE1_CBCR) & CLOCK_OFF)) {
			return true;
		}
		delay(10);
	}
	lp_say("usbhost: se1: clocks stay off: qup m_ahb %#x s_ahb %#x core %#x core2x %#x se1 %#x\n",
	    rd(gcc + GCC_QUP0_M_AHB_CBCR), rd(gcc + GCC_QUP0_S_AHB_CBCR), rd(gcc + GCC_QUP0_CORE_CBCR),
	    rd(gcc + GCC_QUP0_CORE_2X_CBCR), rd(gcc + GCC_SE1_CBCR));
	return false;
}

static bool
wait_bits(vm_offset_t address, uint32_t mask, uint32_t value, uint32_t us)
{
	while (us-- > 0) {
		if ((rd(address) & mask) == value) {
			return true;
		}
		delay(1);
	}
	return false;
}

static bool
usb_clocks_on(void)
{
	static const struct hakios_cc_rcg master = { .source = 2, .halves = 9 };
	static const struct hakios_cc_rcg xo = { .source = 0, .halves = 2 };
	uint32_t gdsc = rd(gcc + GCC_USB30_GDSCR);
	uint32_t master_cbcr = rd(gcc + GCC_USB30_MASTER);
	bool was_on = (gdsc & (1u << 31)) && !(gdsc & 1u) && !(master_cbcr & CLOCK_OFF);

	gcc_cc.base = gcc;
	lp_say("usbhost: gcc usb: gdsc %#x master %#x sleep %#x mock %#x clkref %#x ahb2phy %#x master_cfg %#x\n",
	    gdsc, master_cbcr, rd(gcc + GCC_USB30_SLEEP), rd(gcc + GCC_USB30_MOCK_UTMI),
	    rd(gcc + GCC_USB3_PRIM_CLKREF), rd(gcc + GCC_AHB2PHY_USB), rd(gcc + GCC_USB30_MASTER_CMD + 4));
	if (!was_on) {
		if (!hakios_cc_gdsc_on(&usb_journal, &gcc_cc, GCC_USB30_GDSCR, "usb30_gdsc")) {
			lp_say("usbhost: usb30_gdsc did not come on (%#x)\n", rd(gcc + GCC_USB30_GDSCR));
			return false;
		}
		if (!hakios_cc_rcg_set(&usb_journal, &gcc_cc, GCC_USB30_MASTER_CMD, &master, 8, "usb master")) {
			lp_say("usbhost: usb master RCG did not take its rate (%#x)\n", rd(gcc + GCC_USB30_MASTER_CMD));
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
				lp_say("usbhost: %s clock stays off (%#x)\n", branches[i].name, rd(gcc + branches[i].offset));
				return false;
			}
		}
	}
	return true;
}

static bool
dwc_readable(void)
{
	uint32_t id = rd(dwc + DWC3_GSNPSID);

	return id != 0 && id != 0xffffffffu;
}

static void
core_soft_reset(void)
{
	wr(dwc + DWC3_GCTL, rd(dwc + DWC3_GCTL) | GCTL_CORESOFTRESET);
	delay(100000);
	wr(dwc + DWC3_GCTL, rd(dwc + DWC3_GCTL) & ~GCTL_CORESOFTRESET);
	delay(1000);
}

static void
utmi_as_pipe_clock(bool on)
{
	uint32_t v = rd(dwc + QSCRATCH_GENERAL_CFG);

	wr(dwc + QSCRATCH_GENERAL_CFG, v | PIPE_UTMI_CLK_DIS);
	delay(1000);
	wr(dwc + QSCRATCH_GENERAL_CFG, (on ? v | PIPE_UTMI_CLK_SEL | PIPE3_PHYSTATUS_SW : cfg_found) | PIPE_UTMI_CLK_DIS);
	delay(1000);
	wr(dwc + QSCRATCH_GENERAL_CFG, on ? (v | PIPE_UTMI_CLK_SEL | PIPE3_PHYSTATUS_SW) & ~PIPE_UTMI_CLK_DIS : cfg_found);
}

static bool
switch_to_host(void)
{
	gctl_found = rd(dwc + DWC3_GCTL);
	hs_found = rd(dwc + QSCRATCH_HS_PHY_CTRL);
	ss_found = rd(dwc + QSCRATCH_SS_PHY_CTRL);
	cfg_found = rd(dwc + QSCRATCH_GENERAL_CFG);
	u2_found = rd(dwc + DWC3_GUSB2PHYCFG0);
	u3_found = rd(dwc + DWC3_GUSB3PIPECTL0);
	devten_found = rd(dwc + DWC3_DEVTEN);
	evsz_found = rd(dwc + DWC3_GEVNTSIZ0);
	lp_say("usbhost: found GCTL %#x, GSTS %#x, DCTL %#x, DSTS %#x, GUSB2PHYCFG %#x, GUSB3PIPECTL %#x, GENERAL_CFG %#x, "
	    "HS_PHY_CTRL %#x, SS_PHY_CTRL %#x, DEVTEN %#x, GEVNTSIZ %#x\n", gctl_found, rd(dwc + DWC3_GSTS),
	    rd(dwc + DWC3_DCTL), rd(dwc + DWC3_DSTS), u2_found, u3_found, cfg_found, hs_found, ss_found, devten_found,
	    evsz_found);
	host_on = true;
	if (rd(dwc + DWC3_DCTL) & DCTL_RUN_STOP) {
		wr(dwc + DWC3_DCTL, rd(dwc + DWC3_DCTL) & ~DCTL_RUN_STOP);
		if (!wait_bits(dwc + DWC3_DSTS, DSTS_DEVCTRLHLT, DSTS_DEVCTRLHLT, 100000)) {
			lp_say("usbhost: step 1: the device side did not halt: no host mode\n");
			return false;
		}
	}
	wr(dwc + DWC3_DEVTEN, 0);
	wr(dwc + DWC3_GEVNTSIZ0, rd(dwc + DWC3_GEVNTSIZ0) | GEVNTSIZ_INTMASK);
	lp_say("usbhost: step 1: the device side stopped (DCTL %#x, DSTS %#x), its events off\n", rd(dwc + DWC3_DCTL),
	    rd(dwc + DWC3_DSTS));
	core_soft_reset();
	lp_say("usbhost: step 2: core soft reset held 100 ms (GCTL %#x)\n", rd(dwc + DWC3_GCTL));
	utmi_as_pipe_clock(true);
	lp_say("usbhost: step 3: the UTMI clock as the PIPE clock (GENERAL_CFG %#x)\n", rd(dwc + QSCRATCH_GENERAL_CFG));
	wr(dwc + DWC3_GCTL, (rd(dwc + DWC3_GCTL) & ~GCTL_PRTCAP_MASK) | GCTL_PRTCAP_HOST);
	delay(10000);
	lp_say("usbhost: step 4: port capability host (GCTL %#x, GSTS %#x)\n", rd(dwc + DWC3_GCTL), rd(dwc + DWC3_GSTS));
	wr(dwc + DWC3_GUSB2PHYCFG0, rd(dwc + DWC3_GUSB2PHYCFG0) & ~(GUSB2PHYCFG_SUSPHY | GUSB2PHYCFG_ENBLSLPM));
	wr(dwc + DWC3_GUSB3PIPECTL0, rd(dwc + DWC3_GUSB3PIPECTL0) & ~GUSB3PIPECTL_SUSPHY);
	lp_say("usbhost: step 5: PHYs kept out of suspend (GUSB2PHYCFG %#x, GUSB3PIPECTL %#x)\n",
	    rd(dwc + DWC3_GUSB2PHYCFG0), rd(dwc + DWC3_GUSB3PIPECTL0));
	wr(dwc + QSCRATCH_HS_PHY_CTRL, rd(dwc + QSCRATCH_HS_PHY_CTRL) & ~HS_PHY_VBUS_OVERRIDE);
	wr(dwc + QSCRATCH_SS_PHY_CTRL, rd(dwc + QSCRATCH_SS_PHY_CTRL) & ~SS_PHY_PWR_PRESENT);
	lp_say("usbhost: step 6: wrapper VBUS override off (HS_PHY_CTRL %#x, SS_PHY_CTRL %#x); xHCI CAPLENGTH %#x, "
	    "HCIVERSION %#x\n", rd(dwc + QSCRATCH_HS_PHY_CTRL), rd(dwc + QSCRATCH_SS_PHY_CTRL), rd(dwc) & 0xff,
	    rd(dwc) >> 16);
	return true;
}

/* ---- I2C on SE1 and the NU6601/SC6601 charger and TCPC --------------------------------------------------------- */

static bool
nu_read(uint8_t addr, uint8_t reg, uint8_t *value)
{
	return hakios_geni_i2c_read_reg(&usb_i2c, addr, reg, value, 1) == NULL;
}

static bool
nu_write(uint8_t addr, uint8_t reg, uint8_t value)
{
	return hakios_geni_i2c_write_reg(&usb_i2c, addr, reg, &value, 1) == NULL;
}

static bool
nu_rmw(uint8_t addr, uint8_t reg, uint8_t mask, uint8_t value)
{
	uint8_t v;

	if (!nu_read(addr, reg, &v)) {
		return false;
	}
	v = (uint8_t)((v & ~mask) | (value & mask));
	return nu_write(addr, reg, v);
}

static void
se1_i2c_setup(void)
{
	const char *wrong;

	tlmm = ml_io_map(TLMM_BASE, TLMM_SIZE);
	se1 = ml_io_map(SE1_BASE, SE1_SIZE);
	qup = ml_io_map(QUP_WRAP0_BASE, 0x1000);
	if (tlmm == 0 || se1 == 0 || qup == 0) {
		lp_say("usbhost: i2c: mapping failed (tlmm %#lx se1 %#lx qup %#lx)\n",
		    (unsigned long)tlmm, (unsigned long)se1, (unsigned long)qup);
		return;
	}
	gpio_configure(4, 20, PULL_NONE, 4, false);    /* qup1: SDA */
	gpio_configure(5, 20, PULL_NONE, 4, false);    /* qup1: SCL */
	if (!se1_clocks_on()) {
		return;
	}
	usb_i2c.se.name = "se1";
	usb_i2c.se.base = se1;
	usb_i2c.se.qup_version = rd(qup + 0x004);
	usb_i2c.source_hz = se_source_hz;
	usb_i2c.clock_select = se_clock_select;
	wrong = hakios_geni_i2c_setup(&usb_i2c, 400000);
	if (wrong != NULL) {
		lp_say("usbhost: i2c: setup failed: %s\n", wrong);
		return;
	}
	i2c_ready = true;
	lp_say("usbhost: i2c: se1 at %u Hz source (preset %u), qup %#x\n", se_source_hz, se_clock_select,
	    usb_i2c.se.qup_version);
}

/* Chargers on SE1: NU6601 (0x30 ADC/HK, 0x31 charger, 0x33 TCPC), SC6601 (0x61 charger, 0x62 TCPC) */
enum charger_kind {
	CHG_NONE = 0,
	CHG_NU6601,
	CHG_SC6601,
};

static int
charger_probe(void)
{
	uint8_t id30 = 0, rev = 0, id61 = 0, id3d = 0, tcpc = 0;
	bool ok30, ok61, ok3d, ok62;

	if (!i2c_ready) {
		return CHG_NONE;
	}
	ok30 = nu_read(0x30, 0x04, &id30) && nu_read(0x30, 0x05, &rev);
	ok61 = nu_read(0x61, 0x00, &id61);
	ok3d = nu_read(0x3d, 0x00, &id3d);
	ok62 = nu_read(0x62, 0x1a, &tcpc);
	lp_say("usbhost: charger probe: 0x30/04 %s %#x rev %#x; 0x61/00 %s %#x; 0x3d/00 %s %#x; 0x62/1a %s %#x\n",
	    ok30 ? "ok" : "fail", id30, rev, ok61 ? "ok" : "fail", id61, ok3d ? "ok" : "fail", id3d,
	    ok62 ? "ok" : "fail", tcpc);
	if (ok61 && (id61 == 0x66 || id61 == 0x61 || id61 == 0x62)) {
		lp_say("usbhost: charger is SC6601 (id %#x), TCPC at 0x62\n", id61);
		return CHG_SC6601;
	}
	if (ok30 && id30 == 0x61) {
		lp_say("usbhost: charger is NU6601, revision %u\n", rev);
		return CHG_NU6601;
	}
	lp_say("usbhost: no known charger on 0x30 or 0x61 (ids %#x, %#x); OTG boost is not handled\n", id30, id61);
	return CHG_NONE;
}

static bool
nu6601_tcpc_drp(void)
{
	uint8_t v;

	if (!nu_write(0x33, 0x1a, 0x0a) || !nu_write(0x33, 0xa2, 0x44)) {
		return false;
	}
	if (!nu_rmw(0x33, 0xa6, 0x01, 0x00)) {        /* manual mode off: hardware DRP */
		return false;
	}
	if (!nu_read(0x33, 0x99, &v) || !nu_write(0x33, 0x99, (uint8_t)(v | 0x02))) {   /* M_VBUS_80 */
		return false;
	}
	if (!nu_read(0x33, 0x9f, &v) || !nu_write(0x33, 0x9f, (uint8_t)((v & 0x9f) | 0x40))) {  /* Rp vref */
		return false;
	}
	if (!nu_write(0x33, 0x1a, 0x65)) {             /* DRP, Rp 3A? RES_SET(1,2,RP,RP) */
		return false;
	}
	if (!nu_write(0x33, 0x23, 0x99)) {             /* LOOK_CONNECTION */
		return false;
	}
	return true;
}

static bool
sc660x_write_bytes(uint8_t addr, uint8_t reg, const uint8_t *data, uint32_t length)
{
	return hakios_geni_i2c_write_reg(&usb_i2c, addr, reg, data, length) == NULL;
}

/* SC660x TCPC at 0x62: the init sequence and DRP role from Linux tcpc_sc660x.c */
static bool
sc660x_tcpc_drp(void)
{
	static const struct {
		uint8_t reg;
		uint8_t data[2];
		uint8_t len;
	} init[] = {
		{ 0x1a, { 0x0a }, 1 },             /* ROLE_CTRL: RD/RD */
		{ 0x23, { 0x33 }, 1 },             /* COMMAND: ENABLE_VBUS_DETECT */
		{ 0xa2, { 0x04 }, 1 },             /* DRP_CTRL: 51.2 + 6.4*4 ms toggle */
		{ 0xa3, { 0x4a, 0x01 }, 2 },       /* DRP_DUTY_CTRL: 330, normal Rp duty */
		{ 0x99, { 0x00 }, 1 },             /* ANA_MASK: VBUS_80 off */
		{ 0x9b, { 0x20 }, 1 },             /* ANA_CTRL2: shutdown off */
	};
	uint8_t role = 0, cc = 0;

	for (unsigned i = 0; i < sizeof(init) / sizeof(init[0]); i++) {
		if (!sc660x_write_bytes(0x62, init[i].reg, init[i].data, init[i].len)) {
			lp_say("usbhost: SC660x TCPC init failed at reg %#x\n", init[i].reg);
			return false;
		}
	}
	delay(1000);
	/* DRP with Rp 1.5 A (rp_lvl 1): RES_SET(1,1,RP,RP) = 0x55; then LOOK_CONNECTION */
	if (!nu_write(0x62, 0x1a, 0x55) || !nu_write(0x62, 0x23, 0x99)) {
		lp_say("usbhost: SC660x TCPC DRP command failed\n");
		return false;
	}
	delay(20000);
	(void)nu_read(0x62, 0x1a, &role);
	(void)nu_read(0x62, 0x1d, &cc);
	lp_say("usbhost: SC660x TCPC role %#x, CC status %#x\n", role, cc);
	return true;
}

static bool
nu6601_charger_key(bool unlock)
{
	static const uint8_t sequence[] = { 0xff, 0x78, 0x87, 0xaa, 0x55 };

	if (unlock) {
		for (unsigned i = 0; i < sizeof(sequence); i++) {
			if (!nu_write(0x30, 0xba, sequence[i])) {
				return false;
			}
		}
		return true;
	}
	return nu_write(0x30, 0xba, 0xff);
}

static bool
nu6601_otg_boost_on(uint8_t rev, uint8_t *final_stat)
{
	uint8_t stat = 0;

	/* 5.0 V out (0x0B), 1.5 A limit (2 << 4), clear boost stop */
	if (!nu_rmw(0x31, 0x54, 0x0f, 0x0b) || !nu_rmw(0x31, 0x55, 0x70, 2 << 4) ||
	    !nu_rmw(0x31, 0x54, 0x40, 0x40)) {
		return false;
	}
	/* stop charging from VBUS (HIZ / USB_SUSPEND), ignore VBUS UV, enable QRB auto */
	if (!nu_rmw(0x31, 0x49, 0x40, 0x40) || !nu_rmw(0x31, 0x40, 0x02, 0x02) ||
	    !nu_rmw(0x31, 0x3f, 0x04, 0x04)) {
		return false;
	}
	if (!nu6601_charger_key(true)) {
		return false;
	}
	if (rev == 2 && !nu_rmw(0x31, 0x5e, 0x0f, 0x0c)) {       /* HS_DRV 100P (3<<2), LS_DRV 25P */
		(void)nu6601_charger_key(false);
		return false;
	}
	if (!nu_rmw(0x31, 0x54, 0x80, 0x80)) {                  /* boost enable */
		(void)nu6601_charger_key(false);
		return false;
	}
	if (rev == 2) {
		(void)nu_write(0x30, 0xb4, 0x15);
		(void)nu_write(0x30, 0xb5, 0x30);
	}
	(void)nu6601_charger_key(false);
	for (int i = 0; i < 5; i++) {
		delay(30000);
		if (nu_read(0x31, 0x57, &stat) && ((stat >> 2) & 7) == 4) {      /* BOOST_GOOD */
			(void)nu_write(0x31, 0x58, 0x00);
			if (final_stat != NULL) {
				*final_stat = stat;
			}
			return true;
		}
	}
	return false;
}

/* SC6601 charger at 0x61: registers and boost sequence from Linux subpmic_sc6601.c */
static bool
sc6601_otg_boost_on(uint8_t *final_stat, uint8_t *final_ctrl, uint8_t *final_buck)
{
	uint8_t st = 0, ctrl = 0, buck = 0, hk = 0;
	bool ok = false;

	/* Watchdog off (HK_CTRL bits 2:0 = 0); boost and buck at 1 MHz (CHG_CTRL+4) */
	(void)nu_rmw(0x61, 0x07, 0x07, 0x00);
	(void)nu_rmw(0x61, 0x40, 0x1e, 0x0a);
	/* 5.0 V ((5000-3900)/100 = 11) and 1.5 A (index 3) */
	if (!nu_write(0x61, 0x39, (uint8_t)((11 << 3) | 3))) {
		return false;
	}
	/* Charging off (CHG_EN 0), HIZ off (bit 7 0), QRB auto on (QB_EN bit 2 1) */
	if (!nu_rmw(0x61, 0x3c, 0x87, 0x04)) {
		return false;
	}
	for (int i = 0; i < 5; i++) {
		/* BOOST_EN bit 1 = 1, CHG_EN bit 0 = 0 */
		if (!nu_rmw(0x61, 0x3c, 0x03, 0x02)) {
			return false;
		}
		delay(30000);
		if (!nu_read(0x61, 0x42, &st)) {
			return false;
		}
		if (st & 0x10) {        /* boost good: CHG_INT_STAT+1 bit 4 */
			ok = true;
			break;
		}
	}
	(void)nu_read(0x61, 0x3c, &ctrl);
	(void)nu_read(0x61, 0x58, &buck);
	(void)nu_read(0x61, 0x01, &hk);
	if (final_stat != NULL) {
		*final_stat = st;
	}
	if (final_ctrl != NULL) {
		*final_ctrl = ctrl;
	}
	if (final_buck != NULL) {
		*final_buck = buck;
	}
	lp_say("usbhost: SC6601 boost %s: CHG_CTRL %#x INT_STAT2 %#x BUCK_FLG %#x HK_STATE %#x\n",
	    ok ? "on" : "not ready", ctrl, st, buck, hk);
	return ok;
}

/* ---- the host thread ------------------------------------------------------------------------------------ */

static int
sc6601_vbus_mv(void)
{
	uint8_t c = 0, hi = 0, lo = 0;
	bool ok;

	if (!nu_read(0x61, 0x0f, &c)) {
		return -1;
	}
	if (!(c & 0x80)) {
		/* HK_ADC_CTRL bit 7: ADC on */
		if (!nu_write(0x61, 0x0f, (uint8_t)(c | 0x80))) {
			return -1;
		}
		delay(2000);
	}
	if (!nu_rmw(0x61, 0x0f, 0x20, 0x20)) {         /* bit 5: freeze the ADC values */
		return -1;
	}
	ok = nu_read(0x61, 0x13, &hi) && nu_read(0x61, 0x14, &lo);
	(void)nu_rmw(0x61, 0x0f, 0x20, 0x00);
	if (!ok) {
		return -1;
	}
	return (int)(((unsigned)hi << 8) | lo) * 3750 / 1000;
}

static void
usb_host_thread(__unused void *parameter, __unused wait_result_t result)
{
	uint32_t otg_debug = 0;
	bool said_vbus = false, boost_ok = false, tcpc_ok = false;
	int charger = CHG_NONE;
	uint8_t chg_rev = 0;
	int boost_retry = 0;
	int monitor = 0;
	uint8_t mon_int = 0xff, mon_buck = 0xff, mon_hk = 0xff, mon_ctrl = 0xff, mon_cc = 0xff;
	int mon_vbus = -1;

	(void)PE_parse_boot_argn("otg_debug", &otg_debug, sizeof(otg_debug));
	lp_debugging = otg_debug;
	if (!pool_init()) {
		lp_say("usbhost: no DMA pool: host mode given up\n");
		goto done;
	}
	gcc = ml_io_map(GCC_BASE, GCC_SIZE);
	dwc = ml_io_map(DWC3_BASE, DWC3_SIZE);
	if (gcc == 0 || dwc == 0) {
		lp_say("usbhost: mapping GCC/DWC3 failed\n");
		goto done;
	}
	se1_i2c_setup();
	charger = charger_probe();
	if (charger == CHG_NU6601) {
		tcpc_ok = nu6601_tcpc_drp();
		lp_say("usbhost: NU6601 TCPC DRP: %s\n", tcpc_ok ? "set" : "failed");
		(void)nu_read(0x30, 0x05, &chg_rev);
	} else if (charger == CHG_SC6601) {
		tcpc_ok = sc660x_tcpc_drp();
		lp_say("usbhost: SC660x TCPC DRP: %s\n", tcpc_ok ? "set" : "failed");
	} else {
		lp_say("usbhost: continuing without charger control (xHCI only)\n");
	}
	if (!usb_clocks_on()) {
		lp_say("usbhost: USB clocks are not on: host mode given up\n");
		goto done;
	}
	if (!dwc_readable()) {
		lp_say("usbhost: DWC3 is not readable (GSNPSID %#x)\n", rd(dwc + DWC3_GSNPSID));
		goto done;
	}
	{
		uint32_t id = rd(dwc + DWC3_GSNPSID);

		if ((id & 0xffff0000u) != 0x55330000u && (id & 0xffff0000u) != 0x33310000u) {
			lp_say("usbhost: GSNPSID %#x is no DWC3 this knows: no host mode\n", id);
			goto done;
		}
		lp_say("usbhost: DWC3 GSNPSID %#x\n", id);
	}
	if (!switch_to_host()) {
		goto done;
	}
	lp_say("usbhost: libpayload's xhci_init (CAPLENGTH %#x, HCIVERSION %#x)\n", rd(dwc) & 0xff, rd(dwc) >> 16);
	host = xhci_init((unsigned long)dwc);
	if (host == NULL) {
		lp_say("usbhost: xhci_init failed: no host mode\n");
		goto done;
	}
	xhci_started = true;
	lp_say("usbhost: xHCI running, polling every %u us\n", poll_us);
	for (;;) {
		usb_poll();
		polls++;
		if (charger != CHG_NONE && tcpc_ok && !boost_ok && boost_retry-- <= 0) {
			uint8_t det = 0, gen = 0, ints = 0;
			bool read_ok, have_vbus;

			if (charger == CHG_NU6601) {
				read_ok = nu_read(0x31, 0x45, &det);
				have_vbus = (det & 0x80) != 0;
			} else {
				/* SC6601: HK_GEN_STATE bit 1 is VBUS present */
				read_ok = nu_read(0x61, 0x01, &gen) && nu_read(0x61, 0x09, &ints);
				have_vbus = (gen & 0x02) != 0;
			}
			if (!read_ok) {
				lp_say("usbhost: VBUS_DET read failed\n");
				boost_retry = 500;
			} else if (have_vbus) {
				if (!said_vbus) {
					lp_say("usbhost: VBUS present (PC cable): waiting before OTG boost\n");
					said_vbus = true;
				}
				boost_retry = 250;
			} else {
				uint8_t boost_stat = 0, boost_ctrl = 0, boost_buck = 0;
				bool boosted;

				said_vbus = false;
				if (charger == CHG_NU6601) {
					boosted = nu6601_otg_boost_on(chg_rev, &boost_stat);
				} else {
					boosted = sc6601_otg_boost_on(&boost_stat, &boost_ctrl, &boost_buck);
				}
				if (boosted) {
					boost_ok = true;
					if (charger == CHG_NU6601) {
						lp_say("usbhost: NU6601 OTG boost on (BOOST_OP_STAT %#x)\n", boost_stat);
					} else {
						lp_say("usbhost: SC6601 OTG boost on (INT_STAT2 %#x, CHG_CTRL %#x, BUCK_FLG %#x)\n",
						    boost_stat, boost_ctrl, boost_buck);
					}
				} else {
					lp_say("usbhost: OTG boost failed; retrying\n");
					boost_retry = 500;
				}
			}
		}
		if (charger == CHG_SC6601 && boost_ok && ++monitor >= 500) {
			uint8_t a = 0, b = 0, c = 0, d = 0, e = 0;
			int mv;

			monitor = 0;
			if (nu_read(0x61, 0x42, &a) && nu_read(0x61, 0x58, &b) && nu_read(0x61, 0x01, &c) &&
			    nu_read(0x61, 0x3c, &d) && nu_read(0x62, 0x1d, &e)) {
				if (a != mon_int || b != mon_buck || c != mon_hk || d != mon_ctrl || e != mon_cc) {
					lp_say("usbhost: SC6601/CC state: INT_STAT2 %#x BUCK_FLG %#x HK_STATE %#x CHG_CTRL %#x CC %#x\n",
					    a, b, c, d, e);
					mon_int = a;
					mon_buck = b;
					mon_hk = c;
					mon_ctrl = d;
					mon_cc = e;
				}
			}
			mv = sc6601_vbus_mv();
			if (mv >= 0 && (mon_vbus < 0 || mv > mon_vbus + 30 || mv < mon_vbus - 30)) {
				lp_say("usbhost: SC6601 VBUS ADC: %d mV\n", mv);
				mon_vbus = mv;
			}
		}
		delay((int)poll_us);
	}
done:
	leaving = true;
	thread_terminate(current_thread());
}

void
hakios_usbhost_init(void)
{
	const struct hakios_board *b = hakios_board();
	int otg = 0, usb = 0;
	thread_t thread;

	if (b == NULL || b->name == NULL || strcmp(b->name, "zephyr") != 0) {
		return;
	}
	if (!PE_parse_boot_argn("otg", &otg, sizeof(otg)) || otg == 0) {
		return;
	}
	/* usb= selects device mode (usb_device_zephyr.c): never run both on one controller */
	if (PE_parse_boot_argn("usb", &usb, sizeof(usb)) && usb != 0) {
		return;
	}
	PE_parse_boot_argn("otg_poll_us", &poll_us, sizeof(poll_us));
	poll_us = poll_us < 500 ? 500 : poll_us > 20000 ? 20000 : poll_us;
	if (kernel_thread_start(usb_host_thread, NULL, &thread) != KERN_SUCCESS) {
		hakios_say("usbhost: no thread for USB host mode\n");
		return;
	}
	thread_set_thread_name(thread, "usbhost");
	thread_deallocate(thread);
	hakios_say("usbhost: started with otg=%d\n", otg);
}
