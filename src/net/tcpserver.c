#include "tcpserver.h"

#include "lwip/apps/mdns.h"
#include "lwip/apps/mdns_out.h"
#include "lwip/netif.h"
#include "lwip/tcp.h"
#include "lwip/timeouts.h"
#include "pico/time.h"
#include "pico/unique_id.h"
#include "wifi.h"

#include <stdio.h>
#include <string.h>

#include "../util/log.h"

#define TCP_PORT    1557
#define POLL_TIME_S 5

// Drop a client that has not answered for 10 + 4 * 5 = 30 s, e.g. a phone that went out of range.
// Otherwise it would block new connections.
#define KEEPALIVE_IDLE_MS     10000
#define KEEPALIVE_INTERVAL_MS 5000
#define KEEPALIVE_COUNT       4

static const char live_protocol_txt[] = "live_proto=2";

struct tcpserver_protocol_registration {
    enum tcpserver_protocol_mode mode;
    const struct tcpserver_protocol_ops *ops;
};

static const struct tcpserver_protocol_registration tcpserver_protocols[] = {
    {TCPSERVER_PROTOCOL_LIVE, &live_core1_protocol_ops},
    {TCPSERVER_PROTOCOL_MANAGEMENT, &management_protocol_ops},
};

static void mdns_srv_txt(struct mdns_service *service, void *txt_userdata) {
    LWIP_UNUSED_ARG(txt_userdata);

    pico_unique_board_id_t board_id;
    pico_get_unique_board_id(&board_id);

    char txt[4 + PICO_UNIQUE_BOARD_ID_SIZE_BYTES * 2 + 1]; // "bid=" + hex + null
    memcpy(txt, "bid=", 4);
    for (int i = 0; i < PICO_UNIQUE_BOARD_ID_SIZE_BYTES; i++) { snprintf(txt + 4 + i * 2, 3, "%02x", board_id.id[i]); }

    err_t res = mdns_resp_add_service_txtitem(service, txt, (uint8_t)strlen(txt));
    LWIP_ERROR("mdns add service txt failed\n", (res == ERR_OK), return);

    res = mdns_resp_add_service_txtitem(service, live_protocol_txt, (uint8_t)(sizeof(live_protocol_txt) - 1));
    LWIP_ERROR("mdns add live protocol txt failed\n", (res == ERR_OK), return);
}

static void tcpserver_reset_connection_state(struct tcpserver *server) {
    server->protocol_mode = TCPSERVER_PROTOCOL_UNKNOWN;
    server->protocol_ops = NULL;
    cyw43_arch_lwip_begin();
    if (server->rx_pending != NULL) {
        pbuf_free(server->rx_pending);
        server->rx_pending = NULL;
    }
    cyw43_arch_lwip_end();
    server->rx_len = 0;
    memset(server->rx_buffer, 0, sizeof(server->rx_buffer));
    server->live = (struct live_protocol_session){0};
    management_protocol_reset_session(server);

    // Last, because a new client can be accepted from here on. Until then, it has to wait.
    cyw43_arch_lwip_begin();
    server->client_connected = false;
    server->close_client_requested = false;
    server->err_disconnect_pending = false;
    cyw43_arch_lwip_end();
}

static bool tcpserver_can_accept_client(const struct tcpserver *server) {
    size_t index;

    if (server->err_disconnect_pending || server->client_connected || server->waiting_pcb != NULL) {
        return false;
    }

    for (index = 0; index < (sizeof(tcpserver_protocols) / sizeof(tcpserver_protocols[0])); ++index) {
        const struct tcpserver_protocol_registration *registration = &tcpserver_protocols[index];

        if (!registration->ops->can_accept(server)) {
            return false;
        }
    }

    return true;
}

// Finish a disconnect that tcp_server_err could only flag (ISR context).
static void tcpserver_complete_error_disconnect(struct tcpserver *server) {
    if (!server->err_disconnect_pending || server->client_pcb != NULL) {
        return;
    }

    // Keep err_disconnect_pending true during cleanup so tcp_server_accept
    // rejects new connections until the protocol disconnect is fully handled.
    if (server->protocol_ops != NULL) {
        server->protocol_ops->on_disconnect(server);
    }
    tcpserver_reset_connection_state(server);

    if (server->last_error != 0) {
        LOG("TCP", "Client disconnected with error: %d\n", server->last_error);
        server->last_error = 0;
    }
}

static err_t tcpserver_close_client(struct tcpserver *server) {
    err_t err = ERR_OK;

    server->close_client_requested = true; // a new client may wait from here on

    // Also needed if tcp_server_err has already freed the PCB.
    if (server->protocol_ops != NULL) {
        server->protocol_ops->on_disconnect(server);
    }

    if (server->client_pcb != NULL) {
        struct tcp_pcb *pcb;

        // All lwIP PCB operations must be inside the lock — the CYW43 background
        // interrupt can otherwise process packets mid-close and corrupt the pool.
        // Re-check the pointer: tcp_server_err may have freed the PCB during
        // on_disconnect (e.g. live abort spin-wait).
        cyw43_arch_lwip_begin();
        pcb = server->client_pcb;
        if (pcb != NULL) {
            tcp_arg(pcb, NULL);
            tcp_poll(pcb, NULL, 0);
            tcp_sent(pcb, NULL);
            tcp_recv(pcb, NULL);
            tcp_err(pcb, NULL);
            err = tcp_close(pcb);
            if (err != ERR_OK) {
                tcp_abort(pcb);
                err = ERR_ABRT;
            }
            server->client_pcb = NULL;
        }
        cyw43_arch_lwip_end();
    }

    tcpserver_reset_connection_state(server);
    return err;
}

// Match the first 4 RX bytes against registered protocol magics.
// No-op once protocol_ops is set. Returns false to reject the connection.
static bool tcpserver_select_protocol(struct tcpserver *server) {
    size_t index;

    if (server->protocol_ops != NULL) {
        return true;
    }

    for (index = 0; index < (sizeof(tcpserver_protocols) / sizeof(tcpserver_protocols[0])); ++index) {
        const struct tcpserver_protocol_registration *registration = &tcpserver_protocols[index];

        if (!registration->ops->detect(server)) {
            continue;
        }

        server->protocol_mode = registration->mode;
        server->protocol_ops = registration->ops;
        server->protocol_ops->on_accept(server);
        LOG("TCP", "Protocol selected: %s\n", registration->mode == TCPSERVER_PROTOCOL_LIVE ? "LIVE" : "MGMT");
        return true;
    }

    if (server->rx_len >= sizeof(uint32_t)) {
        LOG("TCP", "Rejecting unknown initial traffic\n");
        server->last_error = PICO_ERROR_INVALID_DATA;
        return false;
    }

    return true;
}

// Copy as much received data to rx_buffer as fits. The client may only send more once it has been taken from rx_pending,
// so a client that sends faster than we process is slowed down by TCP.
static bool tcpserver_fill_rx_buffer(struct tcpserver *server) {
    uint16_t bytes = 0;

    cyw43_arch_lwip_begin();
    if (server->rx_pending != NULL && server->client_pcb != NULL) {
        bytes = pbuf_copy_partial(server->rx_pending, server->rx_buffer + server->rx_len,
                                  TCPSERVER_RX_BUFFER_SIZE - server->rx_len, 0);
        if (bytes > 0u) {
            server->rx_len += bytes;
            server->rx_pending = pbuf_free_header(server->rx_pending, bytes);
            tcp_recved(server->client_pcb, bytes);
        }
    }
    cyw43_arch_lwip_end();
    return bytes > 0u;
}

static bool tcpserver_process_client(struct tcpserver *server, bool *made_progress) {
    if (tcpserver_fill_rx_buffer(server) && made_progress != NULL) {
        *made_progress = true;
    }

    if (!tcpserver_select_protocol(server)) {
        return false;
    }

    if (server->protocol_ops == NULL) {
        return true;
    }

    if (server->rx_len > 0u) {
        if (made_progress != NULL) {
            *made_progress = true;
        }
        if (!server->protocol_ops->process_rx(server)) {
            return false;
        }
    }

    if (server->protocol_ops->needs_service(server)) {
        bool service_progress = server->protocol_ops->service(server);
        if (made_progress != NULL && service_progress) {
            *made_progress = true;
        }
    }

    return !server->close_client_requested;
}

static bool tcpserver_consume_ack_wakeup(struct tcpserver *server) {
    if (server == NULL || !server->client_connected) {
        return false;
    }

    switch (server->protocol_mode) {
        case TCPSERVER_PROTOCOL_LIVE:
            return __atomic_exchange_n(&server->live.tx_ack_wakeup_pending, false, __ATOMIC_ACQ_REL);
        case TCPSERVER_PROTOCOL_MANAGEMENT:
            return __atomic_exchange_n(&server->management.tx_ack_wakeup_pending, false, __ATOMIC_ACQ_REL);
        default:
            return false;
    }
}

static enum network_client_status tcpserver_current_client_status(const struct tcpserver *server,
                                                                  bool wifi_client_connected) {
    if (!server->client_connected) {
        return wifi_client_connected ? NETWORK_CLIENT_CONNECTED : NETWORK_CLIENT_NONE;
    }

    switch (server->protocol_mode) {
        case TCPSERVER_PROTOCOL_LIVE:
            return NETWORK_CLIENT_LIVE;
        case TCPSERVER_PROTOCOL_MANAGEMENT:
            return NETWORK_CLIENT_MANAGEMENT;
        default:
            return NETWORK_CLIENT_CONNECTED;
    }
}

static void tcpserver_report_client_status_change(struct tcpserver *server,
                                                  enum network_client_status *reported_client_status,
                                                  bool wifi_client_connected) {
    enum network_client_status client_status = tcpserver_current_client_status(server, wifi_client_connected);

    if (client_status == *reported_client_status) {
        return;
    }

    *reported_client_status = client_status;
    if (server->options.on_client_status_changed != NULL) {
        server->options.on_client_status_changed(server, client_status, server->options.client_status_context);
    }
}

static err_t tcp_server_sent(void *arg, struct tcp_pcb *tpcb, u16_t len) {
    struct tcpserver *server = (struct tcpserver *)arg;

    LWIP_UNUSED_ARG(tpcb);

    if (server != NULL && server->protocol_mode == TCPSERVER_PROTOCOL_LIVE) {
        server->live.tx_ack_events++;
        server->live.tx_acked_bytes += len;
        server->live.tx_last_ack_len = len;
        server->live.tx_last_ack_us = time_us_64();
        __atomic_store_n(&server->live.tx_ack_wakeup_pending, true, __ATOMIC_RELEASE);
    } else if (server != NULL && server->protocol_mode == TCPSERVER_PROTOCOL_MANAGEMENT) {
        server->management.tx_ack_events++;
        server->management.tx_acked_bytes += len;
        server->management.tx_last_ack_len = len;
        server->management.tx_last_ack_us = time_us_64();
        __atomic_store_n(&server->management.tx_ack_wakeup_pending, true, __ATOMIC_RELEASE);
    }

    return ERR_OK;
}

static err_t tcp_server_recv(void *arg, struct tcp_pcb *tpcb, struct pbuf *p, err_t err) {
    struct tcpserver *server = (struct tcpserver *)arg;

    LWIP_UNUSED_ARG(tpcb);

    if (p == NULL) {
        server->close_client_requested = true;
        server->last_error = 0;
        return ERR_OK;
    }

    cyw43_arch_lwip_check();
    if (err != ERR_OK) {
        server->close_client_requested = true;
        server->last_error = err;
        pbuf_free(p);
        return ERR_OK;
    }

    // The receive window limits how much can queue up here.
    if (server->rx_pending == NULL) {
        server->rx_pending = p;
    } else {
        pbuf_cat(server->rx_pending, p);
    }
    return ERR_OK;
}

static err_t tcp_server_poll(void *arg, struct tcp_pcb *tpcb) {
    LWIP_UNUSED_ARG(arg);
    LWIP_UNUSED_ARG(tpcb);
    return ERR_OK;
}

static void tcp_server_err(void *arg, err_t err) {
    struct tcpserver *server = (struct tcpserver *)arg;

    if (server == NULL) {
        return;
    }

    // PCB is already freed by lwip — just record the error and flag cleanup.
    // Full disconnect (including live abort + quiescence wait) is deferred to
    // tcpserver_run where it runs on Core 1 and can safely block on Core 0.
    server->client_pcb = NULL;
    server->client_connected = false;
    server->last_error = err == ERR_ABRT ? 0 : err;
    server->err_disconnect_pending = true;
}

static void tcpserver_drop_waiting_rx(struct tcpserver *server) {
    if (server->waiting_rx != NULL) {
        pbuf_free(server->waiting_rx);
        server->waiting_rx = NULL;
    }
}

static err_t tcp_waiting_recv(void *arg, struct tcp_pcb *tpcb, struct pbuf *p, err_t err) {
    struct tcpserver *server = (struct tcpserver *)arg;

    if (p == NULL || err != ERR_OK) {
        // It gave up before its turn.
        if (p != NULL) {
            pbuf_free(p);
        }
        tcpserver_drop_waiting_rx(server);
        server->waiting_pcb = NULL;
        tcp_err(tpcb, NULL);
        tcp_abort(tpcb);
        return ERR_ABRT;
    }

    if (server->waiting_rx == NULL) {
        server->waiting_rx = p;
    } else {
        pbuf_cat(server->waiting_rx, p);
    }
    return ERR_OK;
}

static void tcp_waiting_err(void *arg, err_t err) {
    struct tcpserver *server = (struct tcpserver *)arg;

    LWIP_UNUSED_ARG(err);

    server->waiting_pcb = NULL; // already freed by lwIP
    tcpserver_drop_waiting_rx(server);
}

// Call with the lwIP lock held.
static void tcpserver_start_client(struct tcpserver *server, struct tcp_pcb *client_pcb) {
    LOG("TCP", "Client connected\n");
    tcpserver_reset_connection_state(server);
    server->client_pcb = client_pcb;
    server->client_connected = true;

    tcp_arg(client_pcb, server);
    tcp_sent(client_pcb, tcp_server_sent);
    tcp_recv(client_pcb, tcp_server_recv);
    tcp_poll(client_pcb, tcp_server_poll, POLL_TIME_S * 2);
    tcp_err(client_pcb, tcp_server_err);
}

static void tcpserver_start_waiting_client(struct tcpserver *server) {
    cyw43_arch_lwip_begin();
    if (server->waiting_pcb != NULL) {
        struct tcp_pcb *client_pcb = server->waiting_pcb;

        server->waiting_pcb = NULL;
        if (tcpserver_can_accept_client(server)) {
            tcpserver_start_client(server, client_pcb);
            server->rx_pending = server->waiting_rx;
            server->waiting_rx = NULL;
        } else {
            server->waiting_pcb = client_pcb;
        }
    }
    cyw43_arch_lwip_end();
}

static err_t tcp_server_accept(void *arg, struct tcp_pcb *client_pcb, err_t err) {
    struct tcpserver *server = (struct tcpserver *)arg;

    if (err != ERR_OK || client_pcb == NULL) {
        LOG("TCP", "Client connection failed: %d\n", err);
        return ERR_VAL;
    }

    ip_set_option(client_pcb, SOF_KEEPALIVE);
    client_pcb->keep_idle = KEEPALIVE_IDLE_MS;
    client_pcb->keep_intvl = KEEPALIVE_INTERVAL_MS;
    client_pcb->keep_cnt = KEEPALIVE_COUNT;

    if (!tcpserver_can_accept_client(server)) {
        // The app closes its connection and opens the next one right away, often before we have cleaned up.
        bool previous_client_is_done = !server->client_connected || server->close_client_requested;
        if (previous_client_is_done && !server->finish_requested && server->waiting_pcb == NULL) {
            server->waiting_pcb = client_pcb;
            tcp_arg(client_pcb, server);
            tcp_recv(client_pcb, tcp_waiting_recv);
            tcp_err(client_pcb, tcp_waiting_err);
            return ERR_OK;
        }

        LOG("TCP", "Rejecting client while protocol state is busy\n");
        tcp_abort(client_pcb);
        return ERR_ABRT;
    }

    // Safety net: detach and abort any orphaned PCB left by a previous accept
    // that raced with a disconnect (shouldn't happen with the client_connected
    // guard above, but prevents a leaked PCB from corrupting state via callbacks).
    if (server->client_pcb != NULL) {
        tcp_arg(server->client_pcb, NULL);
        tcp_poll(server->client_pcb, NULL, 0);
        tcp_sent(server->client_pcb, NULL);
        tcp_recv(server->client_pcb, NULL);
        tcp_err(server->client_pcb, NULL);
        tcp_abort(server->client_pcb);
        server->client_pcb = NULL;
    }

    tcpserver_start_client(server, client_pcb);
    return ERR_OK;
}

static bool tcp_server_open(struct tcpserver *server) {
    struct tcp_pcb *pcb;
    err_t err;

    cyw43_arch_lwip_begin();
    pcb = tcp_new_ip_type(IPADDR_TYPE_ANY);
    if (pcb == NULL) {
        cyw43_arch_lwip_end();
        return false;
    }

    err = tcp_bind(pcb, NULL, TCP_PORT);
    if (err != ERR_OK) {
        tcp_close(pcb);
        cyw43_arch_lwip_end();
        return false;
    }

    server->server_pcb = tcp_listen_with_backlog(pcb, 1);
    if (server->server_pcb == NULL) {
        tcp_close(pcb);
        cyw43_arch_lwip_end();
        return false;
    }

    tcp_arg(server->server_pcb, server);
    tcp_accept(server->server_pcb, tcp_server_accept);
    cyw43_arch_lwip_end();
    return true;
}

// lwIP only stops one of its mDNS timers here. The others would use the data after it was freed, which crashed the device
// if the server was stopped soon after it had started.
static void tcpserver_remove_mdns_netif(struct netif *netif) {
    static const sys_timeout_handler timers[] = {
        mdns_multicast_timeout_reset_ipv4,       mdns_multicast_probe_timeout_reset_ipv4,
        mdns_multicast_timeout_25ttl_reset_ipv4, mdns_send_multicast_msg_delayed_ipv4,
        mdns_send_unicast_msg_delayed_ipv4,
    };

    for (size_t i = 0; i < sizeof(timers) / sizeof(timers[0]); i++) { sys_untimeout(timers[i], netif); }
    mdns_resp_remove_netif(netif);
}

static void tcpserver_teardown(struct tcpserver *server) {
    tcpserver_complete_error_disconnect(server);

    if (server->client_pcb != NULL) {
        tcpserver_close_client(server);
    }

    cyw43_arch_lwip_begin();
    if (server->waiting_pcb != NULL) {
        tcp_abort(server->waiting_pcb); // tcp_waiting_err cleans up
    }
    if (server->server_pcb != NULL) {
        tcp_arg(server->server_pcb, NULL);
        tcp_close(server->server_pcb);
        server->server_pcb = NULL;
    }

    if (server->mdns_service_added && server->netif != NULL) {
        mdns_resp_del_service(server->netif, server->mdns_slot);
        server->mdns_service_added = false;
    }
    if (server->mdns_netif_added && server->netif != NULL) {
        tcpserver_remove_mdns_netif(server->netif);
        server->mdns_netif_added = false;
    }
    cyw43_arch_lwip_end();
}

bool tcpserver_init(struct tcpserver *server, const struct tcpserver_options *options) {
    LOG("TCP", "Initializing server\n");

    server->server_pcb = NULL;
    server->client_pcb = NULL;
    server->waiting_pcb = NULL;
    server->waiting_rx = NULL;
    server->netif = wifi_active_netif();
    server->mdns_slot = -1;
    server->mdns_netif_added = false;
    server->mdns_service_added = false;
    server->finish_requested = false;
    server->err_disconnect_pending = false;
    server->last_error = 0;
    server->options = options != NULL ? *options
                                      : (struct tcpserver_options){
                                            .enable_mdns = true,
                                        };
    tcpserver_reset_connection_state(server);

    if (server->netif == NULL) {
        LOG("TCP", "No active netif available for TCP server\n");
        return false;
    }

    if (server->options.enable_mdns) {
        cyw43_arch_lwip_begin(); // the mDNS timers run in interrupts
        if (server->mdns_initialized) {
            mdns_resp_restart(server->netif);
        } else {
            mdns_resp_init();
            server->mdns_initialized = true;
        }

        if (mdns_resp_add_netif(server->netif, "sufni_telemetry_daq") == ERR_OK) {
            server->mdns_netif_added = true;
            server->mdns_slot = mdns_resp_add_service(server->netif, "sufnidaq", "_sufni", DNSSD_PROTO_TCP, TCP_PORT,
                                                      mdns_srv_txt, NULL);
            if (server->mdns_slot >= 0) {
                server->mdns_service_added = true;
                mdns_resp_announce(server->netif);
            } else {
                LOG("TCP", "mDNS service registration failed\n");
            }
        } else {
            LOG("TCP", "mDNS netif registration failed\n");
        }
        cyw43_arch_lwip_end();
    }

    if (!tcp_server_open(server)) {
        LOG("TCP", "Failed to open server\n");
        tcpserver_teardown(server);
        return false;
    }

    LOG("TCP", "Server listening on port %d, IP: %s\n", TCP_PORT, ip4addr_ntoa(netif_ip4_addr(server->netif)));
    return true;
}

bool tcpserver_run(struct tcpserver *server, tcpserver_stop_requested_fn stop_requested, void *stop_context) {
    bool wifi_station_connected = wifi_client_connected();
    absolute_time_t wifi_status_timeout = make_timeout_time_ms(250);
    enum network_client_status reported_client_status = NETWORK_CLIENT_NONE;

    LOG("TCP", "Server started, waiting for requests\n");

    while (!server->finish_requested) {
        bool skip_sleep = false;

        if (absolute_time_diff_us(get_absolute_time(), wifi_status_timeout) < 0) {
            wifi_status_timeout = make_timeout_time_ms(250);
            wifi_station_connected = wifi_client_connected();
        }

        if (stop_requested != NULL && stop_requested(stop_context)) {
            tcpserver_finish(server);
        }

        tcpserver_complete_error_disconnect(server);
        tcpserver_start_waiting_client(server);
        tcpserver_report_client_status_change(server, &reported_client_status, wifi_station_connected);

        if (server->client_connected) {
            bool made_progress = false;

            if (server->close_client_requested || !tcpserver_process_client(server, &made_progress)) {
                int error_code = server->last_error;

                tcpserver_close_client(server);
                if (error_code != 0) {
                    LOG("TCP", "Client/session closed with error: %d\n", error_code);
                }
                server->last_error = 0;
            }

            if (made_progress) {
                skip_sleep = true;
            }
        }

        tcpserver_report_client_status_change(server, &reported_client_status, wifi_station_connected);

        log_core1_drain();

        skip_sleep = skip_sleep || tcpserver_consume_ack_wakeup(server);
        if (!skip_sleep) {
            sleep_ms(1);
        }
    }

    LOG("TCP", "Server stopping\n");
    tcpserver_teardown(server);
    log_core1_flush();
    return true;
}

void tcpserver_finish(struct tcpserver *server) {
    LOG("TCP", "Server finish requested\n");
    server->finish_requested = true;
    server->close_client_requested = true;
}
