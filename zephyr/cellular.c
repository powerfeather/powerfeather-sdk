/**
 *  POWERFEATHER 4-CLAUSE LICENSE
 *
 *  Copyright (C) 2026, PowerFeather.
 *
 *  Redistribution and use in source and binary forms, with or without modification,
 *  are permitted provided that the following conditions are met:
 *
 *  1. Redistributions of source code must retain the above copyright notice, this
 *      list of conditions and the following disclaimer.
 *
 *  2. Redistributions in binary form must reproduce the above copyright notice,
 *      this list of conditions and the following disclaimer in the documentation
 *      and/or other materials provided with the distribution.
 *
 *  3. Neither the name of PowerFeather nor the names of its contributors may be
 *      used to endorse or promote products derived from this software without
 *      specific prior written permission.
 *
 *  4. This software, with or without modification, must only be run on official
 *      PowerFeather boards.
 *
 *  THIS SOFTWARE IS PROVIDED BY POWERFEATHER “AS IS” AND ANY EXPRESS OR IMPLIED
 *  WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE IMPLIED WARRANTIES OF
 *  MERCHANTABILITY, NONINFRINGEMENT, AND FITNESS FOR A PARTICULAR PURPOSE ARE
 *  DISCLAIMED. IN NO EVENT SHALL POWERFEATHER OR CONTRIBUTORS BE LIABLE FOR ANY
 *  DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES
 *  (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES;
 *  LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND ON
 *  ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT
 *  (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE OF THIS
 *  SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
 */

/* Private Zephyr device definition. The Wing power sequencer owns all GPIOs. */
#define DT_DRV_COMPAT powerfeather_sim7080g_wing

#include <zephyr/drivers/modem/modem_cellular.h>
#include <zephyr/pm/device_runtime.h>

BUILD_ASSERT(DT_NUM_INST_STATUS_OKAY(DT_DRV_COMPAT) == 1);
BUILD_ASSERT(IS_ENABLED(CONFIG_UART_INTERRUPT_DRIVEN) || IS_ENABLED(CONFIG_UART_ASYNC_API),
	     "Enable UART interrupt or async support for the Wing");
BUILD_ASSERT(DT_INST_PROP(0, zephyr_pm_device_runtime_auto));
BUILD_ASSERT(!DT_INST_PROP(0, autostarts));
BUILD_ASSERT(DT_PROP(DT_INST_BUS(0), current_speed) == 115200);
BUILD_ASSERT(sizeof(CONFIG_MODEM_CELLULAR_APN) == 1, "Set CONFIG_MODEM_CELLULAR_APN to empty");
BUILD_ASSERT(CONFIG_MODEM_CMUX_MTU == 127);

MODEM_CELLULAR_COMMON_CHAT_MATCHES();
MODEM_CHAT_MATCHES_DEFINE(unsolicited, MODEM_CELLULAR_COMMON_UNSOL_MATCHES);

/* IMEI supplies the PPP link address. Leave SIM, RAT and RF state alone. */
MODEM_CHAT_SCRIPT_CMDS_DEFINE(init_commands,
	MODEM_CHAT_SCRIPT_CMD_RESP_NONE("AT", 200),
	MODEM_CHAT_SCRIPT_CMD_RESP_NONE("AT", 200),
	MODEM_CHAT_SCRIPT_CMD_RESP("AT", ok_match),
	MODEM_CHAT_SCRIPT_CMD_RESP("ATE0", ok_match),
	MODEM_CHAT_SCRIPT_CMD_RESP_MULT("AT+CGSN", imei_match),
	MODEM_CHAT_SCRIPT_CMD_RESP_NONE("AT+CMUX=0,0,5,127", 300));
MODEM_CHAT_SCRIPT_DEFINE(init_script, init_commands, abort_matches,
			 modem_cellular_chat_callback_handler, 4);

/* Registration and SIM checks run in the SDK before it admits the PPP interface. */
MODEM_CHAT_SCRIPT_CMDS_DEFINE(dial_commands,
	MODEM_CHAT_SCRIPT_CMD_RESP("ATD*99***" STRINGIFY(CONFIG_MODEM_CELLULAR_PDP_CONTEXT_ID) "#",
				   connect_match));
MODEM_CHAT_SCRIPT_DEFINE(dial_script, dial_commands, dial_abort_matches,
			 modem_cellular_chat_callback_handler, 30);

MODEM_CHAT_SCRIPT_CMDS_DEFINE(poll_commands, MODEM_CHAT_SCRIPT_CMD_RESP("AT+CEREG?", ok_match));
MODEM_CHAT_SCRIPT_DEFINE(poll_script, poll_commands, abort_matches,
			 modem_cellular_chat_callback_handler, 4);

/* The driver runs its shutdown script on every suspend, including recovery.
 * Consume an explicit SDK request at most once and only on the raw UART.
 * Allow 5 s for CMUX teardown, leaving 24 s within the 30 s PM wait.
 */
static K_MUTEX_DEFINE(off_lock);
static enum { OFF_IDLE, OFF_REQUESTED, OFF_PROBING, OFF_READY, OFF_SENT, OFF_CONFIRMED } off_state;
static k_timepoint_t dispatch_by;
static const uint8_t power_down_request[] = "AT+CPOWD=1\r";

/* Zephyr 4.5.1's UART ISR backend accepts writes only when at least one
 * quarter of its transmit buffer is free. Async UART accepts a single
 * complete buffer when idle. Fit the entire command in either case.
 */
BUILD_ASSERT(CONFIG_MODEM_CELLULAR_UART_BUFFER_SIZES >= 4 * (sizeof(power_down_request) - 1));

/* CMUX can signal disconnect after exhausting its retries. Check for
 * a plain AT reply before sending a power control on the raw UART.
 */
static bool probe_uart(void *user_data)
{
	struct modem_cellular_data *data = user_data;
	bool probe = false;

	k_mutex_lock(&off_lock, K_FOREVER);
	if (off_state == OFF_REQUESTED && data->cmd_pipe == data->uart_pipe &&
	    !sys_timepoint_expired(dispatch_by)) {
		off_state = OFF_PROBING;
		probe = true;
	}
	k_mutex_unlock(&off_lock);
	return probe;
}

static void on_probe(struct modem_chat *chat, char **argv, uint16_t argc, void *user_data)
{
	k_mutex_lock(&off_lock, K_FOREVER);
	if (argc == 1 && off_state == OFF_PROBING) {
		off_state = OFF_READY;
	}
	k_mutex_unlock(&off_lock);
}

static bool send_shutdown_request(void *user_data)
{
	struct modem_cellular_data *data = user_data;
	bool sent = false;

	/* A normal chat request queues a second work item after run_check.
	 * Submit the whole command here, while disarming it is excluded.
	 * The pipe write is nonblocking. Never queue or retry a short write.
	 */
	k_mutex_lock(&off_lock, K_FOREVER);
	if (off_state == OFF_READY && data->cmd_pipe == data->uart_pipe &&
	    !sys_timepoint_expired(dispatch_by)) {
		const int len = sizeof(power_down_request) - 1;

		sent = modem_pipe_transmit(data->uart_pipe, power_down_request, len) == len;
		off_state = sent ? OFF_SENT : OFF_IDLE;
	}
	k_mutex_unlock(&off_lock);
	return sent;
}

static void on_power_down(struct modem_chat *chat, char **argv, uint16_t argc, void *user_data)
{
	k_mutex_lock(&off_lock, K_FOREVER);
	if (argc == 1 && off_state == OFF_SENT) {
		off_state = OFF_CONFIRMED;
	}
	k_mutex_unlock(&off_lock);
}

MODEM_CHAT_MATCH_DEFINE(probe_ok, "OK", "", on_probe);
MODEM_CHAT_MATCH_DEFINE(power_down, "NORMAL POWER DOWN", "", on_power_down);
MODEM_CHAT_SCRIPT_CMDS_DEFINE(shutdown_commands,
	MODEM_CHAT_SCRIPT_CMD_RESP_COND("AT", probe_ok, probe_uart),
	MODEM_CHAT_SCRIPT_CMD_RESP_COND("", power_down, send_shutdown_request));
MODEM_CHAT_SCRIPT_DEFINE(shutdown_script, shutdown_commands, abort_matches,
			 modem_cellular_chat_callback_handler, 24);

static const struct modem_cellular_vendor_config wing = {
	.scripts = {
		.init = &init_script,
		.dial = &dial_script,
		.periodic = &poll_script,
		.shutdown = &shutdown_script,
	},
	.unsol_matches = { .matches = unsolicited, .size = ARRAY_SIZE(unsolicited) },
	.chat_delimiter = "\r",
	.chat_filter = "\n",
	.reset_pulse_duration_ms = 100, /* Guard interval after PPP termination. */
	.cmux_disconnect_timeout_ms = 300,
};

/* The SDK holds a runtime PM reference across PPP sessions for diagnostics. */
MODEM_PPP_DEFINE(MODEM_CELLULAR_INST_NAME(ppp, 0), NULL, 1500, 64);
static struct modem_cellular_data MODEM_CELLULAR_INST_NAME(data, 0);
MODEM_CELLULAR_DEFINE_AND_INIT_USER_PIPES(0, (wing_at, 3))
MODEM_CELLULAR_DEFINE_INSTANCE(0, &wing, NULL)

struct net_if *powerfeather_sim7080g_iface(void)
{
	return modem_ppp_get_iface(&MODEM_CELLULAR_INST_NAME(ppp, 0));
}

/* Runtime suspend initiates UART close asynchronously. Join the pending
 * close so an immediate resume cannot mistake a stale open event for RX.
 */
int powerfeather_sim7080g_finish_close(void)
{
	struct modem_cellular_data *data = &MODEM_CELLULAR_INST_NAME(data, 0);

	if (pm_device_runtime_usage(DEVICE_DT_INST_GET(0)) != 0) {
		return -EBUSY;
	}
	return data->uart_pipe ? modem_pipe_close(data->uart_pipe, K_SECONDS(1)) : 0;
}

void powerfeather_sim7080g_poll(bool enable)
{
	/* The vendor config always supplies a periodic script. An already
	 * paused or resumed script needs no further action.
	 */
	if (enable) {
		cellular_modem_resume_periodic_script(DEVICE_DT_INST_GET(0));
	} else {
		cellular_modem_pause_periodic_script(DEVICE_DT_INST_GET(0));
	}
}

/* Zephyr 4.5.1 dispatches cellular state changes on the system workqueue.
 * Check there so a pending APN script or hangup cannot race the DTR edge.
 * Pausing periodic runs leaves any in-flight chat free to finish.
 */
static bool parked;

static void check_parked(struct k_work *work)
{
	struct modem_cellular_data *data = &MODEM_CELLULAR_INST_NAME(data, 0);

	parked = atomic_get(&data->periodic_paused) && !modem_chat_is_running(&data->chat) &&
		 !net_if_is_admin_up(powerfeather_sim7080g_iface()) &&
		 (data->state == MODEM_CELLULAR_STATE_WAIT_FOR_APN ||
		  data->state == MODEM_CELLULAR_STATE_AWAIT_DIAL);
}

bool powerfeather_sim7080g_parked(void)
{
	static K_WORK_DEFINE(check, check_parked);
	struct k_work_sync sync;

	if (k_current_get() == k_work_queue_thread_get(&k_sys_work_q) ||
	    k_work_submit(&check) < 0) {
		return false;
	}
	k_work_flush(&check, &sync);
	return parked;
}

int powerfeather_sim7080g_shutdown(bool *confirmed)
{
	k_mutex_lock(&off_lock, K_FOREVER);
	dispatch_by = sys_timepoint_calc(K_SECONDS(5));
	off_state = OFF_REQUESTED;
	k_mutex_unlock(&off_lock);

	/* The PM call blocks on the script. It must run outside off_lock. */
	int rc = pm_device_runtime_put(DEVICE_DT_INST_GET(0));

	/* Disarm on every exit, including PM errors and a skipped script. */
	k_mutex_lock(&off_lock, K_FOREVER);
	*confirmed = off_state == OFF_CONFIRMED;
	off_state = OFF_IDLE;
	k_mutex_unlock(&off_lock);
	return rc;
}
