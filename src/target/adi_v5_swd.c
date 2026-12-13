// SPDX-License-Identifier: GPL-2.0-or-later

/***************************************************************************
 *
 *   Copyright (C) 2010 by David Brownell
 ***************************************************************************/

/**
 * @file
 * Utilities to support ARM "Serial Wire Debug" (SWD), a low pin-count debug
 * link protocol used in cases where JTAG is not wanted.  This is coupled to
 * recent versions of ARM's "CoreSight" debug framework.  This specific code
 * is a transport level interface, with "target/arm_adi_v5.[hc]" code
 * understanding operation semantics, shared with the JTAG transport.
 *
 * Single DAP and multidrop-SWD support.
 *
 * for details, see "ARM IHI 0031A"
 * ARM Debug Interface v5 Architecture Specification
 * especially section 5.3 for SWD protocol
 * and "ARM IHI 0074C" ARM Debug Interface Architecture Specification ADIv6.0
 *
 * On many chips (most current Cortex-M3 parts) SWD is a run-time alternative
 * to JTAG.  Boards may support one or both.  There are also SWD-only chips,
 * (using SW-DP not SWJ-DP).
 *
 * Even boards that also support JTAG can benefit from SWD support, because
 * usually there's no way to access the SWO trace view mechanism in JTAG mode.
 * That is, trace access may require SWD support.
 *
 */

#ifdef HAVE_CONFIG_H
#include "config.h"
#endif

#include "arm.h"
#include "arm_adi_v5.h"
#include <helper/time_support.h>

#include <transport/transport.h>
#include <jtag/adapter.h>
#include <jtag/interface.h>

#include <jtag/swd.h>

/* for debug, set do_sync to true to force synchronous transfers */
static bool do_sync;

static struct adiv5_dap *swd_multidrop_selected_dap;

static bool swd_multidrop_in_swd_state;

/* Set when the adapter returns ERROR_NOT_IMPLEMENTED for a dormant sequence */
static bool swd_adapter_no_dormant;

enum swd_recovery_mode {
	SWD_RECOVERY_QUEUE,
	SWD_RECOVERY_RUN
};

static int swd_queue_dp_write_inner(struct adiv5_dap *dap, unsigned int reg,
		uint32_t data);


static int swd_send_sequence(struct adiv5_dap *dap, enum swd_special_seq seq)
{
	const struct swd_driver *swd = adiv5_dap_swd_driver(dap);
	assert(swd);

	return swd->switch_seq(seq);
}

static int swd_finish_read(struct adiv5_dap *dap)
{
	const struct swd_driver *swd = adiv5_dap_swd_driver(dap);
	if (!dap->last_read)
		return ERROR_OK;

	int retval = swd->read_reg(swd_cmd(true, false, DP_RDBUFF),
							   dap->last_read, 0);
	dap->last_read = NULL;
	return retval;
}

static int swd_clear_sticky_errors(struct adiv5_dap *dap)
{
	const struct swd_driver *swd = adiv5_dap_swd_driver(dap);
	assert(swd);

	LOG_DEBUG_IO("DP ABORT: clear sticky errors");
	return swd->write_reg(swd_cmd(false, false, DP_ABORT),
		STKCMPCLR | STKERRCLR | WDERRCLR | ORUNERRCLR, 0);
}

static int swd_run_inner(struct adiv5_dap *dap)
{
	const struct swd_driver *swd = adiv5_dap_swd_driver(dap);

	return swd->run();
}

static inline int check_sync(struct adiv5_dap *dap)
{
	return do_sync ? swd_run_inner(dap) : ERROR_OK;
}

/** Select the DP register bank */
static int swd_queue_dp_bankselect(struct adiv5_dap *dap, unsigned int reg)
{
	/* Only register address 0 (ADIv6 only) and 4 are banked. */
	if (is_adiv6(dap) ? (reg & 0xf) > 4 : (reg & 0xf) != 4)
		return ERROR_OK;

	uint32_t sel = (reg >> 4) & DP_SELECT_DPBANK;

	/* ADIv6 ensures DPBANKSEL = 0 after line reset */
	if ((dap->select_valid || (is_adiv6(dap) && dap->select_dpbanksel_valid))
			&& (sel == (dap->select & DP_SELECT_DPBANK)))
		return ERROR_OK;

	/* Use the AP part of dap->select regardless of dap->select_valid:
	 * if !dap->select_valid
	 * dap->select contains a speculative value likely going to be used
	 * in the following swd_queue_ap_bankselect() */
	sel |= (uint32_t)(dap->select & SELECT_AP_MASK);

	LOG_DEBUG_IO("DP BANK SELECT: %" PRIx32, sel);

	/* dap->select cache gets updated in the following call */
	return swd_queue_dp_write_inner(dap, DP_SELECT, sel);
}

static int swd_queue_dp_read_inner(struct adiv5_dap *dap, unsigned int reg,
		uint32_t *data)
{
	const struct swd_driver *swd = adiv5_dap_swd_driver(dap);
	assert(swd);

	int retval = swd_queue_dp_bankselect(dap, reg);
	if (retval != ERROR_OK)
		return retval;

	retval = swd->read_reg(swd_cmd(true, false, reg), data, 0);
	if (retval != ERROR_OK)
		return retval;

	return check_sync(dap);
}

static int swd_queue_dp_write_inner(struct adiv5_dap *dap, unsigned int reg,
		uint32_t data)
{
	const struct swd_driver *swd = adiv5_dap_swd_driver(dap);
	assert(swd);

	int retval = swd_finish_read(dap);
	if (retval != ERROR_OK)
		return retval;


	if (reg == DP_SELECT) {
		dap->select = data | (dap->select & (0xffffffffull << 32));

		retval = swd->write_reg(swd_cmd(false, false, reg), data, 0);
		if (retval != ERROR_OK)
			return retval;

		retval = check_sync(dap);
		dap->select_valid = (retval == ERROR_OK);
		dap->select_dpbanksel_valid = dap->select_valid;

		return retval;
	}

	if (reg == DP_SELECT1)
		dap->select = ((uint64_t)data << 32) | (dap->select & 0xffffffffull);

	/* DP_ABORT write is not banked.
	 * Prevent writing DP_SELECT before as it would fail on locked up DP */
	if (reg != DP_ABORT)
		retval = swd_queue_dp_bankselect(dap, reg);

	if (retval == ERROR_OK) {
		retval = swd->write_reg(swd_cmd(false, false, reg), data, 0);
		if (retval != ERROR_OK)
			return retval;

		retval = check_sync(dap);
	}

	if (reg == DP_SELECT1)
		dap->select1_valid = (retval == ERROR_OK);

	return retval;
}


static inline int swd_check_dpidr_in_loop(uint32_t dpidr)
{
	/* Without this check and with SWDIO pulled down a false DP detection
	 * is possible on an unconnected SWD or when target does not respond:
	 * The gradual drop of voltage at not driven SWDIO signal imposed
	 * by discharging pins and wiring capacity can be misinterpreted
	 * by the adapter as a valid read result:
	 * ACK 100, RDATA 00000000000000000000000000000000, PARITY 0 */
	if ((dpidr & BIT(0)) == 0) {
		/* The helper is used in the loop waiting for successful connection.
		 * Log to debug only, the error could be temporary */
		LOG_DEBUG("Connecting DP: bad IDR value 0x%08" PRIx32
				  ", bit 0 should read-as-one", dpidr);
		return ERROR_FAIL;
	}
	return ERROR_OK;
}

static int swd_check_dpidr_final(struct adiv5_dap *dap, uint32_t dpidr)
{
	unsigned int dp_ver = (dpidr & DP_DPIDR_VERSION_MASK) >> DP_DPIDR_VERSION_SHIFT;

	LOG_INFO("SWD DPIDR 0x%08" PRIx32 " DPv%u", dpidr, dp_ver);

	/* An SWD port of DPv2 or later implements SWD protocol version 2
	 * (ADIv5.2 B2.2.4), which requires the dormant state (ADIv6 B5.3).
	 * Switch through dormant on reconnect and quit, whichever sequence
	 * connected this time. */
	dap->switch_through_dormant = dp_ver >= 2;

	if (is_adiv6(dap)) {
		if (dp_ver < 3) {
			LOG_ERROR("Connecting DP: ADIv6 requires DPv3");
			return ERROR_FAIL;
		}
	} else {
		if (dp_ver > 2) {
			LOG_ERROR("Connecting DP: DPv3 requires dap create -adiv6 option");
			return ERROR_FAIL;
		}
	}

	dap->dp_dpidr = dpidr;
	return ERROR_OK;
}

static int swd_multidrop_select_inner(struct adiv5_dap *dap, uint32_t *dpidr_ptr,
		uint32_t *dlpidr_ptr, uint32_t dp_abort)
{
	int retval;
	uint32_t dpidr, dlpidr;

	assert(dap_is_multidrop(dap));

	/* Send JTAG_TO_DORMANT and DORMANT_TO_SWD just once
	 * and then use shorter LINE_RESET until communication fails */
	if (!swd_multidrop_in_swd_state) {
		swd_send_sequence(dap, JTAG_TO_DORMANT);
		swd_send_sequence(dap, DORMANT_TO_SWD);
	} else {
		swd_send_sequence(dap, LINE_RESET);
	}

	/*
	 * Zero dap->select and set dap->select_dpbanksel_valid
	 * to skip the write to DP_SELECT before DPIDR read, avoiding
	 * the protocol error.
	 * Clear the other validity flags because the rest of the DP
	 * SELECT and SELECT1 registers is unknown after line reset.
	 */
	dap->select = 0;
	dap->select_dpbanksel_valid = true;
	dap->select_valid = false;
	dap->select1_valid = false;

	retval = swd_queue_dp_write_inner(dap, DP_TARGETSEL, dap->multidrop_targetsel);
	if (retval != ERROR_OK)
		return retval;

	retval = swd_queue_dp_read_inner(dap, DP_DPIDR, &dpidr);
	if (retval != ERROR_OK)
		return retval;

	/* Ideally just clear ORUN flag which is set by reset */
	if (dp_abort & DAPABORT)
		LOG_WARNING("Connecting too long, issuing DAPABORT");
	else if (dp_abort & STKERRCLR)
		LOG_DEBUG_IO("DP ABORT: clear sticky errors");

	retval = swd_queue_dp_write_inner(dap, DP_ABORT, dp_abort);
	if (retval != ERROR_OK)
		return retval;

	if (dp_abort & DAPABORT) {
		/* Run the queue after DAPABORT */
		retval = swd_run_inner(dap);
		if (retval != ERROR_OK)
			return retval;
	}

	retval = swd_queue_dp_read_inner(dap, DP_DLPIDR, &dlpidr);
	if (retval != ERROR_OK)
		return retval;

	retval = swd_run_inner(dap);
	if (retval != ERROR_OK)
		return retval;

	retval = swd_check_dpidr_in_loop(dpidr);
	if (retval != ERROR_OK)
		return retval;

	if ((dpidr & DP_DPIDR_VERSION_MASK) < (2UL << DP_DPIDR_VERSION_SHIFT)) {
		LOG_INFO("Read DPIDR 0x%08" PRIx32
				 " has version < 2. A non multidrop capable device connected?",
				 dpidr);
		return ERROR_FAIL;
	}

	/* TODO: check TARGETID if DLIPDR is same for more than one DP */
	uint32_t expected_dlpidr = DP_DLPIDR_PROTVSN |
			(dap->multidrop_targetsel & DP_TARGETSEL_INSTANCEID_MASK);
	if (dlpidr != expected_dlpidr) {
		LOG_INFO("Read incorrect DLPIDR 0x%08" PRIx32
				 " (possibly CTRL/STAT value)",
				 dlpidr);
		return ERROR_FAIL;
	}

	LOG_DEBUG_IO("Selected DP_TARGETSEL 0x%08" PRIx32, dap->multidrop_targetsel);
	swd_multidrop_selected_dap = dap;
	swd_multidrop_in_swd_state = true;

	if (dpidr_ptr)
		*dpidr_ptr = dpidr;

	if (dlpidr_ptr)
		*dlpidr_ptr = dlpidr;

	return retval;
}

static int swd_multidrop_select(struct adiv5_dap *dap)
{
	if (!dap_is_multidrop(dap))
		return ERROR_OK;

	if (swd_multidrop_selected_dap == dap)
		return ERROR_OK;

	int retval = ERROR_OK;
	for (unsigned int retry = 0; ; retry++) {
		retval = swd_multidrop_select_inner(dap, NULL, NULL, ORUNERRCLR);
		if (retval == ERROR_OK)
			break;

		swd_multidrop_selected_dap = NULL;
		if (retry > 3) {
			LOG_ERROR("Failed to select multidrop %s", adiv5_dap_name(dap));
			dap->do_reconnect = true;
			return retval;
		}

		LOG_DEBUG("Failed to select multidrop %s, retrying...",
				  adiv5_dap_name(dap));
	}

	dap->do_reconnect = false;
	return retval;
}

static int swd_connect_multidrop(struct adiv5_dap *dap)
{
	int retval;
	uint32_t dpidr = 0xdeadbeef;
	uint32_t dlpidr = 0xdeadbeef;
	int64_t timeout = timeval_ms() + 500;
	bool timeout_reached = false;
	bool send_dapabort = false;
	bool switch_to_dormant = false;

	for (unsigned int retry_after_timeout = 0; ; ) {
		/* Do not make any assumptions about SWD state in case of reconnect */
		if (dap->do_reconnect)
			swd_multidrop_in_swd_state = false;

		/* Clear link state, including the SELECT cache. */
		dap->do_reconnect = false;
		dap_invalidate_cache(dap);
		swd_multidrop_selected_dap = NULL;

		uint32_t dp_abort = STKCMPCLR | STKERRCLR | WDERRCLR | ORUNERRCLR;
		if (send_dapabort)
			dp_abort |= DAPABORT;

		retval = swd_multidrop_select_inner(dap, &dpidr, &dlpidr, dp_abort);
		if (retval == ERROR_OK)
			break;

		/* Wait gracefully until timeout. Then try more force: DAPABORT */
		timeout_reached = timeval_ms() > timeout;
		if (timeout_reached) {
			retry_after_timeout++;
			if (retry_after_timeout > 6)
				break;

			/* Alternate DAPABORT and DORMANT methods to revive stalled DP */
			send_dapabort = retry_after_timeout & 1;
			switch_to_dormant = !send_dapabort;
		}

		alive_sleep((retval == ERROR_WAIT && !timeout_reached) ? 10 : 1);

		swd_multidrop_in_swd_state = false;

		if (switch_to_dormant)
			swd_send_sequence(dap, SWD_TO_DORMANT);
	}

	if (retval != ERROR_OK) {
		swd_multidrop_selected_dap = NULL;
		LOG_ERROR("Failed to connect multidrop %s", adiv5_dap_name(dap));
		return retval;
	}

	swd_multidrop_in_swd_state = true;

	retval = swd_check_dpidr_final(dap, dpidr);
	LOG_INFO("multidrop DLPIDR 0x%08" PRIx32, dlpidr);

	return retval;
}

static int swd_connect_single(struct adiv5_dap *dap)
{
	int dpidr_read_retval = ERROR_FAIL;
	int retval = ERROR_FAIL;
	int64_t timeout = timeval_ms() + 500;
	bool timeout_reached = false;
	bool send_dapabort = false;
	bool switch_to_dormant = false;
	uint32_t dpidr = 0xdeadbeef;
	bool dpidr_was_read = false;

	for (unsigned int retry_after_timeout = 0; ; ) {
		if (dpidr_read_retval != ERROR_OK) {
			retval = ERROR_NOT_IMPLEMENTED;
			if (dap->switch_through_dormant && !swd_adapter_no_dormant) {
				if (switch_to_dormant)
					retval = swd_send_sequence(dap, SWD_TO_DORMANT);
				else
					retval = swd_send_sequence(dap, JTAG_TO_DORMANT);

				if (retval != ERROR_NOT_IMPLEMENTED)
					retval = swd_send_sequence(dap, DORMANT_TO_SWD);

				if (retval == ERROR_NOT_IMPLEMENTED) {
					LOG_DEBUG("Adapter cannot switch through dormant, use JTAG-to-SWD");
					swd_adapter_no_dormant = true;
				}
			}
			switch_to_dormant = false;

			/* Without dormant, use the direct sequence */
			if (retval == ERROR_NOT_IMPLEMENTED)
				swd_send_sequence(dap, JTAG_TO_SWD);

			/* Clear link state, including the SELECT cache. */
			dap->do_reconnect = false;
			dap_invalidate_cache(dap);

			/* The sequences to enter in SWD (JTAG_TO_SWD and DORMANT_TO_SWD) end
			 * with a SWD line reset sequence (50 clk with SWDIO high).
			 * From ARM IHI 0031F ADIv5.2 and ARM IHI 0074C ADIv6.0,
			 * chapter B4.3.3 "Connection and line reset sequence":
			 * - DPv3 (ADIv6) only: line reset sets DP_SELECT_DPBANK to zero;
			 * - read of DP_DPIDR takes the connection out of reset;
			 * - write of DP_TARGETSEL keeps the connection in reset;
			 * - other accesses return protocol error (SWDIO not driven by target).
			 *
			 * dap_invalidate_cache() sets dap->select to zero and all validity
			 * flags to invalid. Set dap->select_dpbanksel_valid only
			 * to skip the write to DP_SELECT, avoiding the protocol error.
			 * Read DP_DPIDR to get out of reset.
			 */
			dap->select_dpbanksel_valid = true;

			retval = swd_queue_dp_read_inner(dap, DP_DPIDR, &dpidr);
			if (retval == ERROR_OK)
				retval = swd_run_inner(dap);

			if (retval == ERROR_OK) {
				LOG_DEBUG("DP IDR 0x%08" PRIx32, dpidr);
				retval = swd_check_dpidr_in_loop(dpidr);
			}

			dpidr_read_retval = retval;
			if (retval == ERROR_OK) {
				dpidr_was_read = true;
			} else {
				dap->switch_through_dormant = !dap->switch_through_dormant;
			}
		}

		if (dpidr_read_retval == ERROR_OK) {
			/* Overrun error has been set by line reset seq if overrun detection
			 * is active. Clear it before write to DP SELECT */

			if (send_dapabort) {
				LOG_WARNING("Too long SWD WAIT, issuing DAPABORT");
				/* DAPABORT needs some number of clock cycles to have an effect.
				 * If a wait sensitive operation immediately follows,
				 * it may return WAIT. Run the queue to be safe */
				retval = swd_queue_dp_write_inner(dap, DP_ABORT,
							DAPABORT | STKCMPCLR | STKERRCLR | WDERRCLR | ORUNERRCLR);
				if (retval == ERROR_OK)
					retval = swd_run_inner(dap);

			} else {
				retval = swd_clear_sticky_errors(dap);
			}

			/* CMSIS-DAP adapter can return ERROR_WAIT here in contradiction
			 * to ADI rules. WAIT comes from RDBUFF cmd, added by the adapter
			 * to get a delayed result (which is not applicable after write
			 * to DP ABORT). Fortunately it makes no difference whether we got
			 * WAIT earlier here or later from DP SELECT write. */

			/* Write DP SELECT regardless of the cached value.
			 * ADIv5 needs it before access to banked reg 4 (CTRL/STAT etc..)
			 * ADIv6 ensures DPBANKSEL field is initialized to zero
			 * Write DP SELECT anyway as the operation detects stalled DP. */

			/* We should be aware the overrun detection in DP has not been set
			 * and could be left from a previous operation in any state.
			 * Writing the zero data and zero parity is safe because in the case
			 * of WAIT or FAULT response the adapter expecting ORUNDETECT = 1
			 * sends the data whereas the DP with ORUNDETECT = 0 looks for
			 * the start bit of a next cmd (see IHI0031F, B4.2.5 and B4.2.6)
			 * Zero data prevents DP from interpreting them as a false cmd. */

			if (retval == ERROR_OK) {
				uint32_t sel = 0;
				LOG_DEBUG_IO("DP BANK SELECT: %" PRIx32, sel);

				/* dap->select cache gets updated in the following call */
				retval = swd_queue_dp_write_inner(dap, DP_SELECT, sel);
			}

			/* The overrun detection has not been enabled in DP.
			 * Running the queue between DP SELECT write and the following
			 * banked register (CTRL/STAT) access detects failed write
			 * in time to prevent misplaced access to other banks. */
			if (retval == ERROR_OK)
				retval = swd_run_inner(dap);

			if (retval == ERROR_OK)
				break;
		}

		/* Wait gracefully until timeout. Then try more force: DAPABORT */
		timeout_reached = timeval_ms() > timeout;
		if (timeout_reached) {
			retry_after_timeout++;
			if (retry_after_timeout > 6)
				break;
		}

		alive_sleep((retval == ERROR_WAIT && !timeout_reached) ? 10 : 1);

		if (dpidr_read_retval == ERROR_OK) {
			/* ERROR_WAIT means the DP is stalled by a not finished previous
			 * SWD operation - retry without re-sending sequences during
			 * graceful wait */
			if (retval != ERROR_WAIT) {
				/* Force SWD sequence and IDR read */
				dpidr_read_retval = ERROR_FAIL;
			} else if (timeout_reached) {
				/* Alternate DAPABORT and DORMANT methods to revive stalled DP */
				send_dapabort = retry_after_timeout & 1;
				switch_to_dormant = !send_dapabort;
				if (switch_to_dormant)
					dap->switch_through_dormant = true;

				/* Force SWD sequence and IDR read */
				dpidr_read_retval = ERROR_FAIL;
			}
		}
	}

	if (retval == ERROR_OK)
		return swd_check_dpidr_final(dap, dpidr);

	if (dpidr_was_read)
		LOG_ERROR("Error connecting DP: cannot write to ABORT / SELECT");
	else
		LOG_ERROR("Error connecting DP: cannot read IDR");

	return retval;
}

static int swd_pre_connect(struct adiv5_dap *dap)
{
	swd_multidrop_in_swd_state = false;

	return ERROR_OK;
}

static int swd_connect(struct adiv5_dap *dap)
{
	int status;

	/* FIXME validate transport config ... is the
	 * configured DAP present (check IDCODE)?
	 */

	/* Check if we should reset srst already when connecting, but not if reconnecting. */
	if (!dap->do_reconnect) {
		enum reset_types jtag_reset_config = jtag_get_reset_config();

		if (jtag_reset_config & RESET_CNCT_UNDER_SRST) {
			if (jtag_reset_config & RESET_SRST_NO_GATING)
				adapter_assert_reset();
			else
				LOG_WARNING("\'srst_nogate\' reset_config option is required");
		}
	}

	if (dap_is_multidrop(dap))
		status = swd_connect_multidrop(dap);
	else
		status = swd_connect_single(dap);

	if (status == ERROR_OK)
		status = dap_dp_init(dap);

	return status;
}

static int swd_error_recovery(struct adiv5_dap *dap, int err,
							  enum swd_recovery_mode mode)
{
	/* TODO: do not reconnect on all errors */
	if (err != ERROR_OK) {
		dap->do_reconnect = true;
		LOG_DEBUG_IO("Reconnect on next SWD op");
	}
	return err;
}

static int swd_check_reconnect(struct adiv5_dap *dap)
{
	if (dap->do_reconnect)
		return swd_connect(dap);

	return ERROR_OK;
}

static int swd_queue_ap_abort(struct adiv5_dap *dap, uint8_t *ack)
{
	const struct swd_driver *swd = adiv5_dap_swd_driver(dap);
	assert(swd);

	/* TODO: Send DAPABORT in swd_multidrop_select_inner()
	 * in the case the multidrop dap is not selected?
	 * swd_queue_ap_abort() is not currently used anyway...
	 */
	int retval = swd_multidrop_select(dap);
	if (retval != ERROR_OK)
		return retval;

	retval = swd->write_reg(swd_cmd(false, false, DP_ABORT),
		DAPABORT | STKCMPCLR | STKERRCLR | WDERRCLR | ORUNERRCLR, 0);
	if (retval != ERROR_OK)
		return retval;

	return check_sync(dap);
}

static int swd_queue_dp_read(struct adiv5_dap *dap, unsigned int reg,
		uint32_t *data)
{
	int retval = swd_check_reconnect(dap);
	if (retval != ERROR_OK)
		return retval;

	retval = swd_multidrop_select(dap);
	if (retval != ERROR_OK)
		return retval;

	retval = swd_queue_dp_read_inner(dap, reg, data);
	return swd_error_recovery(dap, retval, SWD_RECOVERY_QUEUE);
}

static int swd_queue_dp_write(struct adiv5_dap *dap, unsigned int reg,
		uint32_t data)
{
	int retval = swd_check_reconnect(dap);
	if (retval != ERROR_OK)
		return retval;

	retval = swd_multidrop_select(dap);
	if (retval != ERROR_OK)
		return retval;

	retval = swd_queue_dp_write_inner(dap, reg, data);
	return swd_error_recovery(dap, retval, SWD_RECOVERY_QUEUE);
}

/** Select the AP register bank */
static int swd_queue_ap_bankselect(struct adiv5_ap *ap, unsigned int reg)
{
	int retval;
	struct adiv5_dap *dap = ap->dap;
	uint64_t sel;

	if (is_adiv6(dap))
		sel = ap->ap_num | (reg & 0x00000FF0);
	else
		sel = (ap->ap_num << 24) | (reg & ADIV5_DP_SELECT_APBANK);

	uint64_t sel_diff = (sel ^ dap->select) & SELECT_AP_MASK;

	bool set_select = !dap->select_valid || (sel_diff & 0xffffffffull);
	bool set_select1 = is_adiv6(dap) && dap->asize > 32
						&& (!dap->select1_valid
							|| sel_diff & (0xffffffffull << 32));

	if (set_select && set_select1) {
		/* Prepare DP bank for DP_SELECT1 now to save one write */
		sel |= (DP_SELECT1 & 0x000000f0) >> 4;
	} else {
		/* Use the DP part of dap->select regardless of dap->select_valid:
		 * if !dap->select_valid
		 * dap->select contains a speculative value likely going to be used
		 * in the following swd_queue_dp_bankselect().
		 * Moreover dap->select_valid should never be false here as a DP bank
		 * is always selected before selecting an AP bank */
		sel |= dap->select & DP_SELECT_DPBANK;
	}

	if (set_select) {
		LOG_DEBUG_IO("AP BANK SELECT: %" PRIx32, (uint32_t)sel);

		retval = swd_queue_dp_write(dap, DP_SELECT, (uint32_t)sel);
		retval = swd_error_recovery(dap, retval, SWD_RECOVERY_QUEUE);
		if (retval != ERROR_OK)
			return retval;
	}

	if (set_select1) {
		LOG_DEBUG_IO("AP BANK SELECT1: %" PRIx32, (uint32_t)(sel >> 32));

		retval = swd_queue_dp_write(dap, DP_SELECT1, (uint32_t)(sel >> 32));
		retval = swd_error_recovery(dap, retval, SWD_RECOVERY_QUEUE);
		if (retval != ERROR_OK)
			return retval;
	}

	return ERROR_OK;
}

static int swd_queue_ap_read(struct adiv5_ap *ap, unsigned int reg,
		uint32_t *data)
{
	struct adiv5_dap *dap = ap->dap;
	const struct swd_driver *swd = adiv5_dap_swd_driver(dap);
	assert(swd);

	int retval = swd_check_reconnect(dap);
	if (retval != ERROR_OK)
		return retval;

	retval = swd_multidrop_select(dap);
	if (retval != ERROR_OK)
		return retval;

	retval = swd_queue_ap_bankselect(ap, reg);
	if (retval != ERROR_OK)
		return retval;

	retval = swd->read_reg(swd_cmd(true, true, reg),
						   dap->last_read, ap->memaccess_tck);
	retval = swd_error_recovery(dap, retval, SWD_RECOVERY_QUEUE);
	if (retval != ERROR_OK)
		return retval;

	dap->last_read = data;

	return check_sync(dap);
}

static int swd_queue_ap_write(struct adiv5_ap *ap, unsigned int reg,
		uint32_t data)
{
	struct adiv5_dap *dap = ap->dap;
	const struct swd_driver *swd = adiv5_dap_swd_driver(dap);
	assert(swd);

	int retval = swd_check_reconnect(dap);
	if (retval != ERROR_OK)
		return retval;

	retval = swd_multidrop_select(dap);
	if (retval != ERROR_OK)
		return retval;

	retval = swd_finish_read(dap);
	retval = swd_error_recovery(dap, retval, SWD_RECOVERY_QUEUE);
	if (retval != ERROR_OK)
		return retval;

	retval = swd_queue_ap_bankselect(ap, reg);
	if (retval != ERROR_OK)
		return retval;

	retval = swd->write_reg(swd_cmd(false, true, reg), data, ap->memaccess_tck);
	retval = swd_error_recovery(dap, retval, SWD_RECOVERY_QUEUE);
	if (retval != ERROR_OK)
		return retval;

	return check_sync(dap);
}

/** Executes all queued DAP operations. */
static int swd_run(struct adiv5_dap *dap)
{
	int retval = swd_multidrop_select(dap);
	if (retval != ERROR_OK)
		return retval;

	retval = swd_finish_read(dap);
	retval = swd_error_recovery(dap, retval, SWD_RECOVERY_QUEUE);
	if (retval != ERROR_OK)
		return retval;

	retval = swd_run_inner(dap);
	return swd_error_recovery(dap, retval, SWD_RECOVERY_RUN);
}

/** Put the SWJ-DP back to JTAG mode */
static void swd_quit(struct adiv5_dap *dap)
{
	const struct swd_driver *swd = adiv5_dap_swd_driver(dap);
	static bool done;

	/* There is no difference if the sequence is sent at the last
	 * or the first swd_quit() call, send it just once */
	if (done)
		return;

	done = true;
	if (dap_is_multidrop(dap)) {
		/* Emit the switch seq to dormant state regardless the state mirrored
		 * in swd_multidrop_in_swd_state. Doing so ensures robust operation
		 * in the case the variable is out of sync.
		 * Sending SWD_TO_DORMANT makes no change if the DP is already dormant. */
		swd->switch_seq(SWD_TO_DORMANT);
		swd_multidrop_in_swd_state = false;
		/* Revisit!
		 * Leaving DPs in dormant state was tested and offers some safety
		 * against DPs mismatch in case of unintentional use of non-multidrop SWD.
		 * To put SWJ-DPs to power-on state issue
		 * swd->switch_seq(DORMANT_TO_JTAG);
		 */
	} else {
		unsigned int dp_ver = (dap->dp_dpidr & DP_DPIDR_VERSION_MASK)
								>> DP_DPIDR_VERSION_SHIFT;
		int retval = ERROR_NOT_IMPLEMENTED;

		if (dap->switch_through_dormant || dp_ver >= 2)
			retval = swd->switch_seq(SWD_TO_DORMANT);

		/* Fall back to the direct sequence only if the adapter cannot
		 * send dormant sequences, not after a communication error */
		if (retval == ERROR_OK)
			retval = swd->switch_seq(DORMANT_TO_JTAG);

		if (retval == ERROR_NOT_IMPLEMENTED) {
			if (dp_ver >= 2) {
				LOG_INFO("Adapter does not support switching through DORMANT state. SWD-to-JTAG");
				LOG_INFO("sequence will be used instead although ARM deprecates it");
				LOG_INFO("for the currently connected DPv%u", dp_ver);
				LOG_INFO("The device may not leave SWD mode");
			}
			swd->switch_seq(SWD_TO_JTAG);
		}
	}

	/* flush the queue to shift out the sequence before exit */
	swd->run();
}

const struct dap_ops swd_dap_ops = {
	.pre_connect_init = swd_pre_connect,
	.connect = swd_connect,
	.send_sequence = swd_send_sequence,
	.queue_dp_read = swd_queue_dp_read,
	.queue_dp_write = swd_queue_dp_write,
	.queue_ap_read = swd_queue_ap_read,
	.queue_ap_write = swd_queue_ap_write,
	.queue_ap_abort = swd_queue_ap_abort,
	.run = swd_run,
	.quit = swd_quit,
};

static const struct command_registration swd_commands[] = {
	{
		/*
		 * Set up SWD and JTAG targets identically, unless/until
		 * infrastructure improves ...  meanwhile, ignore all
		 * JTAG-specific stuff like IR length for SWD.
		 *
		 * REVISIT can we verify "just one SWD DAP" here/early?
		 */
		.name = "newdap",
		.handler = handle_jtag_newtap,
		.mode = COMMAND_CONFIG,
		.help = "declare a new SWD DAP",
		.usage = "basename dap_type ['-irlen' count] "
			"['-enable'|'-disable'] "
			"['-expected-id' number] "
			"['-ignore-version'] "
			"['-ignore-bypass'] "
			"['-ircapture' number] "
			"['-ir-bypass' number] "
			"['-mask' number]",
	},
	COMMAND_REGISTRATION_DONE
};

static const struct command_registration swd_handlers[] = {
	{
		.name = "swd",
		.mode = COMMAND_ANY,
		.help = "SWD command group",
		.chain = swd_commands,
		.usage = "",
	},
	COMMAND_REGISTRATION_DONE
};

static int swd_select(struct command_context *ctx)
{
	const struct swd_driver *swd = adapter_driver->swd_ops;
	int retval;

	retval = register_commands(ctx, NULL, swd_handlers);
	if (retval != ERROR_OK)
		return retval;

	 /* be sure driver is in SWD mode; start
	  * with hardware default TRN (1), it can be changed later
	  */
	if (!swd || !swd->read_reg || !swd->write_reg || !swd->init) {
		LOG_DEBUG("no SWD driver?");
		return ERROR_FAIL;
	}

	retval = swd->init();
	if (retval != ERROR_OK) {
		LOG_DEBUG("can't init SWD driver");
		return retval;
	}

	return retval;
}

static int swd_init(struct command_context *ctx)
{
	/* nothing done here, SWD is initialized
	 * together with the DAP */
	return ERROR_OK;
}

static struct transport swd_transport = {
	.id = TRANSPORT_SWD,
	.select = swd_select,
	.init = swd_init,
};

static void swd_constructor(void) __attribute__((constructor));
static void swd_constructor(void)
{
	transport_register(&swd_transport);
}

/** Returns true if the current debug session
 * is using SWD as its transport.
 */
bool transport_is_swd(void)
{
	return get_current_transport() == &swd_transport;
}
