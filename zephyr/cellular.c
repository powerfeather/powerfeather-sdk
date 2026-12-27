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
#include <zephyr/init.h>
#include <zephyr/net/net_mgmt.h>
#include <zephyr/pm/device_runtime.h>

BUILD_ASSERT(IS_ENABLED(CONFIG_UART_INTERRUPT_DRIVEN) || IS_ENABLED(CONFIG_UART_ASYNC_API),
	     "Enable UART interrupt or async support for the Wing");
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
struct wing_runtime {
	struct k_mutex *lock;
	enum { OFF_IDLE, OFF_REQUESTED, OFF_PROBING, OFF_READY, OFF_PARTIAL,
	       OFF_SENT, OFF_CONFIRMED } off;
	k_timepoint_t dispatch_by;
	net_mgmt_event_handler_t ppp_handler;
};

static struct wing_runtime *runtime(const struct device *dev)
{
	const struct modem_cellular_config *config = dev->config;
	struct wing_runtime *const *state = config->vendor_specific;

	return *state;
}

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
	struct wing_runtime *state = runtime(data->dev);
	bool probe = false;

	k_mutex_lock(state->lock, K_FOREVER);
	if (state->off == OFF_REQUESTED && data->cmd_pipe == data->uart_pipe &&
	    !sys_timepoint_expired(state->dispatch_by)) {
		state->off = OFF_PROBING;
		probe = true;
	}
	k_mutex_unlock(state->lock);
	return probe;
}

static void on_probe(struct modem_chat *chat, char **argv, uint16_t argc, void *user_data)
{
	struct modem_cellular_data *data = user_data;
	struct wing_runtime *state = runtime(data->dev);

	k_mutex_lock(state->lock, K_FOREVER);
	if (argc == 1 && state->off == OFF_PROBING) {
		state->off = OFF_READY;
	}
	k_mutex_unlock(state->lock);
}

static bool send_shutdown_request(void *user_data)
{
	struct modem_cellular_data *data = user_data;
	struct wing_runtime *state = runtime(data->dev);
	bool sent = false;

	/* A normal chat request queues a second work item after run_check.
	 * Submit the whole command here, while disarming it is excluded.
	 * The pipe write is nonblocking. Never queue or retry a short write.
	 */
	k_mutex_lock(state->lock, K_FOREVER);
	if (state->off == OFF_READY && data->cmd_pipe == data->uart_pipe &&
	    !sys_timepoint_expired(state->dispatch_by)) {
		const int len = sizeof(power_down_request) - 1;

		int written = modem_pipe_transmit(data->uart_pipe, power_down_request, len);

		sent = written == len;
		state->off = sent ? OFF_SENT : (written > 0 ? OFF_PARTIAL : OFF_IDLE);
	}
	k_mutex_unlock(state->lock);
	return sent;
}

static void on_power_down(struct modem_chat *chat, char **argv, uint16_t argc, void *user_data)
{
	struct modem_cellular_data *data = user_data;
	struct wing_runtime *state = runtime(data->dev);

	k_mutex_lock(state->lock, K_FOREVER);
	if (argc == 1 && state->off == OFF_SENT) {
		state->off = OFF_CONFIRMED;
	}
	k_mutex_unlock(state->lock);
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
#define WING_DEFINE(inst)                                                                          \
	BUILD_ASSERT(DT_INST_PROP(inst, zephyr_pm_device_runtime_auto));                            \
	BUILD_ASSERT(!DT_INST_PROP(inst, autostarts));                                             \
	BUILD_ASSERT(DT_PROP(DT_INST_BUS(inst), current_speed) == 115200);                         \
	static K_MUTEX_DEFINE(off_lock_##inst);                                                    \
	static struct wing_runtime state_##inst = { .lock = &off_lock_##inst };                    \
	static struct wing_runtime *const runtime_##inst = &state_##inst;                          \
	MODEM_PPP_DEFINE(MODEM_CELLULAR_INST_NAME(ppp, inst), NULL, 1500, 64);                     \
	static struct modem_cellular_data MODEM_CELLULAR_INST_NAME(data, inst);                    \
	MODEM_CELLULAR_DEFINE_AND_INIT_USER_PIPES(inst, (wing_at, 3))                              \
	MODEM_CELLULAR_DEFINE_INSTANCE(inst, &wing, &runtime_##inst)

DT_INST_FOREACH_STATUS_OKAY(WING_DEFINE)

struct net_if *powerfeather_sim7080g_iface(const struct device *dev)
{
	const struct modem_cellular_config *config = dev->config;

	return modem_ppp_get_iface(config->ppp);
}

/* Zephyr 4.5.1 checks the interface for admin changes, but its PPP_DEAD
 * handler accepts events from every interface. Forward just this modem's
 * events or hanging up one Wing would restart PPP on all the others.
 */
static void ppp_event(struct net_mgmt_event_callback *cb, uint64_t event, struct net_if *iface)
{
	struct modem_cellular_data *data =
		CONTAINER_OF(cb, struct modem_cellular_data, net_mgmt_event_callback);

	if (iface == powerfeather_sim7080g_iface(data->dev)) {
		runtime(data->dev)->ppp_handler(cb, event, iface);
	}
}

static int filter_ppp_events(void)
{
#define WING_DEVICE(inst) DEVICE_DT_INST_GET(inst),
	static const struct device *const devices[] = { DT_INST_FOREACH_STATUS_OKAY(WING_DEVICE) };

	for (size_t i = 0; i < ARRAY_SIZE(devices); ++i) {
		const struct device *dev = devices[i];
		struct modem_cellular_data *data = dev->data;
		struct net_mgmt_event_callback *cb = &data->net_mgmt_event_callback;

		if (device_is_ready(dev)) {
			net_mgmt_del_event_callback(cb);
			runtime(dev)->ppp_handler = cb->handler;
			net_mgmt_init_event_callback(cb, ppp_event, cb->event_mask);
			net_mgmt_add_event_callback(cb);
		}
	}
	return 0;
}

SYS_INIT(filter_ppp_events, APPLICATION, CONFIG_APPLICATION_INIT_PRIORITY);

/* Runtime suspend initiates UART close asynchronously. Join the pending
 * close so an immediate resume cannot mistake a stale open event for RX.
 */
int powerfeather_sim7080g_finish_close(const struct device *dev)
{
	struct modem_cellular_data *data = dev->data;

	if (pm_device_runtime_usage(dev) != 0) {
		return -EBUSY;
	}
	return data->uart_pipe ? modem_pipe_close(data->uart_pipe, K_SECONDS(1)) : 0;
}

void powerfeather_sim7080g_poll(const struct device *dev, bool enable)
{
	/* The vendor config always supplies a periodic script. An already
	 * paused or resumed script needs no further action.
	 */
	if (enable) {
		cellular_modem_resume_periodic_script(dev);
	} else {
		cellular_modem_pause_periodic_script(dev);
	}
}

/* Zephyr 4.5.1 dispatches cellular state changes on the system workqueue.
 * Check there so a pending APN script or hangup cannot race the DTR edge.
 * Pausing periodic runs leaves any in-flight chat free to finish.
 */
struct parked_check {
	struct k_work work;
	const struct device *dev;
	bool parked;
};

static void check_parked(struct k_work *work)
{
	struct parked_check *check = CONTAINER_OF(work, struct parked_check, work);
	struct modem_cellular_data *data = check->dev->data;

	check->parked = atomic_get(&data->periodic_paused) && !modem_chat_is_running(&data->chat) &&
			!net_if_is_admin_up(powerfeather_sim7080g_iface(check->dev)) &&
			(data->state == MODEM_CELLULAR_STATE_WAIT_FOR_APN ||
			 data->state == MODEM_CELLULAR_STATE_AWAIT_DIAL);
}

bool powerfeather_sim7080g_parked(const struct device *dev)
{
	struct parked_check check = { .dev = dev };
	struct k_work_sync sync;

	k_work_init(&check.work, check_parked);
	if (k_current_get() == k_work_queue_thread_get(&k_sys_work_q) ||
	    k_work_submit(&check.work) < 0) {
		return false;
	}
	k_work_flush(&check.work, &sync);
	return check.parked;
}

int powerfeather_sim7080g_shutdown(const struct device *dev, bool *sent, bool *confirmed)
{
	struct wing_runtime *state = runtime(dev);

	k_mutex_lock(state->lock, K_FOREVER);
	state->dispatch_by = sys_timepoint_calc(K_SECONDS(5));
	state->off = OFF_REQUESTED;
	k_mutex_unlock(state->lock);

	/* The PM call blocks on the script. It must run outside the lock. */
	int rc = pm_device_runtime_put(dev);

	/* Disarm on every exit, including PM errors and a skipped script. */
	k_mutex_lock(state->lock, K_FOREVER);
	*confirmed = state->off == OFF_CONFIRMED;
	*sent = state->off == OFF_PARTIAL || state->off == OFF_SENT || *confirmed;
	state->off = OFF_IDLE;
	k_mutex_unlock(state->lock);
	return rc;
}
