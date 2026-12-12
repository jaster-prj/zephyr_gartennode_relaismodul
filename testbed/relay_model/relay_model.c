/*
 * Copyright (c) 2026 Tobias Jaster
 *
 * SPDX-License-Identifier: Apache-2.0 OR GPL-2.0-or-later
 */
#include "relay_model.h"

#include <ctype.h>
#include <string.h>

int gartennode_relay_model_init(GartenNodeRelayModel *model,
				size_t relay_count)
{
	if (model == NULL || relay_count == 0 ||
	    relay_count > GARTENNODE_RELAY_MODEL_MAX_RELAYS) {
		return -1;
	}

	model->relay_count = relay_count;
	for (size_t i = 0; i < GARTENNODE_RELAY_MODEL_MAX_RELAYS; i++) {
		model->modes[i] = GARTENNODE_RELAY_NORMAL;
	}
	return 0;
}

int gartennode_relay_model_parse_mode(const char *text,
				      GartenNodeRelayMode *mode)
{
	char normalized[64];
	size_t source = 0;
	size_t target = 0;
	bool pending_space = false;

	if (text == NULL || mode == NULL) {
		return -1;
	}
	while (text[source] != '\0' && target < sizeof(normalized) - 1) {
		unsigned char ch = (unsigned char)text[source++];

		if (ch == '_' || isspace(ch)) {
			pending_space = target != 0;
			continue;
		}
		if (pending_space && target < sizeof(normalized) - 1) {
			normalized[target++] = ' ';
		}
		pending_space = false;
		normalized[target++] = (char)tolower(ch);
	}
	if (text[source] != '\0') {
		return -1;
	}
	normalized[target] = '\0';

	if (strcmp(normalized, "normal") == 0) {
		*mode = GARTENNODE_RELAY_NORMAL;
	} else if (strcmp(normalized, "stay open") == 0) {
		*mode = GARTENNODE_RELAY_STAY_OPEN;
	} else if (strcmp(normalized, "stay close") == 0 ||
		   strcmp(normalized, "stay closed") == 0) {
		*mode = GARTENNODE_RELAY_STAY_CLOSE;
	} else {
		return -1;
	}
	return 0;
}

int gartennode_relay_model_set_mode(GartenNodeRelayModel *model,
				    size_t relay, GartenNodeRelayMode mode)
{
	if (model == NULL || relay >= model->relay_count ||
	    (mode != GARTENNODE_RELAY_NORMAL &&
	     mode != GARTENNODE_RELAY_STAY_OPEN &&
	     mode != GARTENNODE_RELAY_STAY_CLOSE)) {
		return -1;
	}
	model->modes[relay] = mode;
	return 0;
}

int gartennode_relay_model_contact(const GartenNodeRelayModel *model,
				   size_t relay, bool commanded,
				   bool *contact_closed)
{
	if (model == NULL || contact_closed == NULL ||
	    relay >= model->relay_count) {
		return -1;
	}
	switch (model->modes[relay]) {
	case GARTENNODE_RELAY_STAY_OPEN:
		*contact_closed = false;
		break;
	case GARTENNODE_RELAY_STAY_CLOSE:
		*contact_closed = true;
		break;
	case GARTENNODE_RELAY_NORMAL:
	default:
		*contact_closed = commanded;
		break;
	}
	return 0;
}

int gartennode_relay_model_update(const GartenNodeRelayModel *model,
				  const bool *commanded, size_t count,
				  bool *contacts_closed)
{
	if (model == NULL || commanded == NULL || contacts_closed == NULL ||
	    count != model->relay_count) {
		return -1;
	}
	for (size_t i = 0; i < count; i++) {
		if (gartennode_relay_model_contact(model, i, commanded[i],
						   &contacts_closed[i]) != 0) {
			return -1;
		}
	}
	return 0;
}
