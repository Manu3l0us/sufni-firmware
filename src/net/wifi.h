#ifndef WIFI_H
#define WIFI_H

#include <stdbool.h>

#include "lwip/netif.h"

struct config;

typedef bool (*wifi_should_stop_fn)(void *context);

// In STA mode, tries to connect for up to 20 s. should_stop (may be NULL) is asked all the time and can end this early.
bool wifi_start_with_config(const struct config *cfg, bool do_ntp, wifi_should_stop_fn should_stop, void *context);
void wifi_stop(void);
struct netif *wifi_active_netif(void);
bool wifi_client_connected(void);

#endif // WIFI_H