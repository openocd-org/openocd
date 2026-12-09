/* SPDX-License-Identifier: GPL-2.0-or-later */

#ifndef OPENOCD_JTAG_DRIVERS_CMSIS_DAP_H
#define OPENOCD_JTAG_DRIVERS_CMSIS_DAP_H

#include <stdint.h>

/* Define a short timeout in milliseconds that the driver uses to flush the
 * pipeline. The driver expects this timeout to occur, so the backend may want
 * to handle it differently than a normal (unexpected) timeout.
 */
#define CMSIS_DAP_TIMEOUT_SHORT_MS      10

struct cmsis_dap_backend;
struct cmsis_dap_backend_data;

struct pending_transfer_result {
	uint8_t cmd;
	uint32_t data;
	void *buffer;
};

/* Up to MIN(packet_count, MAX_PENDING_REQUESTS) requests may be issued
 * until the first response arrives */
#define MAX_PENDING_REQUESTS 4

struct pending_request_block {
	struct pending_transfer_result *transfers;
	unsigned int transfer_count;
	uint8_t command;
};

#define CMSIS_DAP_USB_STRING_SIZE	128

/* USB strings of the opened adapter, as reported by the USB backend.
 * DAP_Info returns no Vendor Name, Product Name or Serial Number (Len = 0)
 * when the USB device information is to be used instead.
 * An empty string means not available, e.g. with a non-USB backend. */
struct cmsis_dap_usb_info {
	char vendor[CMSIS_DAP_USB_STRING_SIZE];
	char product[CMSIS_DAP_USB_STRING_SIZE];
	char serial[CMSIS_DAP_USB_STRING_SIZE];
};

struct cmsis_dap {
	struct cmsis_dap_backend_data *bdata;
	const struct cmsis_dap_backend *backend;
	unsigned int packet_size;
	unsigned int packet_usable_size;
	unsigned int packet_buffer_size;
	uint8_t *packet_buffer;
	uint8_t *command;
	uint8_t *response;
	unsigned int response_size;

	/* DP/AP register r/w operation counters used for checking the packet size
	 * that would result from the queue run */
	unsigned int write_count;
	unsigned int read_count;

	/* We can use DAP_TransferBlock only if all SWD operations in the packet
	 * are either all writes or all reads and use the same DP/AP register.
	 * The following variables keep track of it */
	uint8_t common_swd_cmd;
	bool swd_cmds_differ;

	/* Pending requests are organized as a FIFO - circular buffer */
	struct pending_request_block pending_fifo[MAX_PENDING_REQUESTS];
	unsigned int packet_count;
	unsigned int pending_fifo_put_idx, pending_fifo_get_idx;
	unsigned int pending_fifo_block_count;

	uint16_t caps;

	uint32_t swo_buf_sz;
	bool trace_enabled;

	struct cmsis_dap_usb_info usb;
};

/* Read mode */
enum cmsis_dap_blocking {
	CMSIS_DAP_NON_BLOCKING,
	CMSIS_DAP_BLOCKING
};

struct cmsis_dap_backend {
	const char *name;
	int (*open)(struct cmsis_dap *dap, const uint16_t vids[], const uint16_t pids[], const char *serial);
	void (*close)(struct cmsis_dap *dap);
	int (*read)(struct cmsis_dap *dap, int transfer_timeout_ms,
				enum cmsis_dap_blocking blocking);
	int (*write)(struct cmsis_dap *dap, int len, int timeout_ms);
	int (*packet_buffer_alloc)(struct cmsis_dap *dap, unsigned int pkt_sz);
	void (*packet_buffer_free)(struct cmsis_dap *dap);
	void (*cancel_all)(struct cmsis_dap *dap);
};

extern const struct cmsis_dap_backend cmsis_dap_hid_backend;
extern const struct cmsis_dap_backend cmsis_dap_usb_backend;
extern const struct cmsis_dap_backend cmsis_dap_tcp_backend;
extern const struct command_registration cmsis_dap_usb_subcommand_handlers[];
extern const struct command_registration cmsis_dap_tcp_subcommand_handlers[];

#define REPORT_ID_SIZE   1

#endif
