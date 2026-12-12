/*
 * Copyright (c) 2026 Tobias Jaster
 *
 * SPDX-License-Identifier: Apache-2.0 OR GPL-2.0-or-later
 */
#ifndef GARTENNODE_RELAY_MODEL_H
#define GARTENNODE_RELAY_MODEL_H

#include <stdbool.h>
#include <stddef.h>

#ifdef __cplusplus
extern "C" {
#endif

#define GARTENNODE_RELAY_MODEL_MAX_RELAYS 8

typedef enum {
	GARTENNODE_RELAY_NORMAL = 0,
	GARTENNODE_RELAY_STAY_OPEN = 1,
	GARTENNODE_RELAY_STAY_CLOSE = 2,
} GartenNodeRelayMode;

typedef struct {
	size_t relay_count;
	GartenNodeRelayMode modes[GARTENNODE_RELAY_MODEL_MAX_RELAYS];
} GartenNodeRelayModel;

int gartennode_relay_model_init(GartenNodeRelayModel *model,
				size_t relay_count);
int gartennode_relay_model_parse_mode(const char *text,
				      GartenNodeRelayMode *mode);
int gartennode_relay_model_set_mode(GartenNodeRelayModel *model,
				    size_t relay, GartenNodeRelayMode mode);
int gartennode_relay_model_contact(const GartenNodeRelayModel *model,
				   size_t relay, bool commanded,
				   bool *contact_closed);
int gartennode_relay_model_update(const GartenNodeRelayModel *model,
				  const bool *commanded, size_t count,
				  bool *contacts_closed);

#ifdef __cplusplus
}
#endif

#endif
