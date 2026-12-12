/*
 * Logical relay contact behavior for the GartenNode Relais module.
 * This models contact outcomes only, not mains voltage.
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qapi/error.h"
#include "qapi/visitor.h"
#include "qobject/qdict.h"
#include "qobject/qjson.h"
#include "qobject/qstring.h"
#include "qobject/qobject.h"
#include "qom/object.h"
#include "qom/object_interfaces.h"
#include "relay_model.h"

#define TYPE_GARTENNODE_RELAISMODUL_RELAY_BANK \
    "gartennode-relaismodul-relay-bank"
OBJECT_DECLARE_SIMPLE_TYPE(RelaismodulRelayBank,
                           GARTENNODE_RELAISMODUL_RELAY_BANK)

#define RELAY_COUNT 6
static const unsigned int relay_pins[RELAY_COUNT] = { 2, 1, 0, 5, 4, 3 };

struct RelaismodulRelayBank {
    Object parent_obj;
    GartenNodeRelayModel model;
    char *error_configuration;
};

static void relay_qobject_unref(QObject *obj)
{
    qobject_unref(obj);
}

G_DEFINE_AUTOPTR_CLEANUP_FUNC(QObject, relay_qobject_unref)

static void relay_set_configuration(Object *obj, Visitor *v, const char *name,
                                    void *opaque, Error **errp)
{
    RelaismodulRelayBank *s = GARTENNODE_RELAISMODUL_RELAY_BANK(obj);
    g_autofree char *json = NULL;
    g_autoptr(QObject) parsed = NULL;
    GartenNodeRelayModel candidate;
    QDict *config;

    if (!visit_type_str(v, name, &json, errp)) {
        return;
    }
    parsed = qobject_from_json(json, errp);
    if (!parsed) {
        return;
    }
    if (qobject_type(parsed) != QTYPE_QDICT) {
        error_setg(errp, "error-configuration must be a JSON object");
        return;
    }
    candidate = s->model;
    config = qobject_to(QDict, parsed);
    for (const QDictEntry *entry = qdict_first(config); entry;
         entry = qdict_next(config, entry)) {
        const char *key = qdict_entry_key(entry);
        QObject *value = qdict_entry_value(entry);
        int relay;

        if (sscanf(key, "relay%d", &relay) != 1 || relay < 1 ||
            relay > RELAY_COUNT || strlen(key) != strlen("relay1")) {
            error_setg(errp, "invalid relay key '%s' in error-configuration", key);
            return;
        }
        if (qobject_type(value) != QTYPE_QSTRING) {
            error_setg(errp, "%s must be a string", key);
            return;
        }
        GartenNodeRelayMode mode;

        if (gartennode_relay_model_parse_mode(
                qstring_get_str(qobject_to(QString, value)), &mode) != 0 ||
            gartennode_relay_model_set_mode(&candidate, relay - 1, mode) != 0) {
            error_setg(errp, "%s must be Normal, Stay OPEN, or Stay CLOSE", key);
            return;
        }
    }
    s->model = candidate;
    g_free(s->error_configuration);
    s->error_configuration = g_strdup(json);
}

static void relay_get_configuration(Object *obj, Visitor *v, const char *name,
                                    void *opaque, Error **errp)
{
    RelaismodulRelayBank *s = GARTENNODE_RELAISMODUL_RELAY_BANK(obj);
    char *value = g_strdup(s->error_configuration ?: "{}");

    visit_type_str(v, name, &value, errp);
    g_free(value);
}

static bool relay_contact_state(Object *obj, unsigned int relay, Error **errp)
{
    RelaismodulRelayBank *s = GARTENNODE_RELAISMODUL_RELAY_BANK(obj);
    Object *pcf;
    uint64_t latch;

    bool commanded = false;
    bool contact_closed;

    if (s->model.modes[relay] != GARTENNODE_RELAY_NORMAL) {
        if (gartennode_relay_model_contact(&s->model, relay, false,
                                           &contact_closed) != 0) {
            error_setg(errp, "invalid relay model index");
            return false;
        }
        return contact_closed;
    }
    pcf = object_resolve_path("/machine/peripheral/pcf8575", NULL);
    if (!pcf) {
        error_setg(errp, "Relais-module PCF8575 is not available");
        return false;
    }
    latch = object_property_get_uint(pcf, "output-latch", errp);
    if (*errp) {
        return false;
    }
    /* Firmware uses active-high relay commands; the PCF output follows them. */
    commanded = (latch & (1U << relay_pins[relay])) != 0;
    if (gartennode_relay_model_contact(&s->model, relay, commanded,
                                       &contact_closed) != 0) {
        error_setg(errp, "invalid relay model index");
        return false;
    }
    return contact_closed;
}

#define DEFINE_CONTACT_PROPERTY(n) \
    static void relay_get_contact_##n(Object *obj, Visitor *v, \
                                      const char *name, void *opaque, \
                                      Error **errp) \
    { \
        bool value = relay_contact_state(obj, n - 1, errp); \
        if (!*errp) { \
            visit_type_bool(v, name, &value, errp); \
        } \
    }

DEFINE_CONTACT_PROPERTY(1)
DEFINE_CONTACT_PROPERTY(2)
DEFINE_CONTACT_PROPERTY(3)
DEFINE_CONTACT_PROPERTY(4)
DEFINE_CONTACT_PROPERTY(5)
DEFINE_CONTACT_PROPERTY(6)

static void relaismodul_relay_bank_init(Object *obj)
{
    RelaismodulRelayBank *s = GARTENNODE_RELAISMODUL_RELAY_BANK(obj);

    gartennode_relay_model_init(&s->model, RELAY_COUNT);
    s->error_configuration = g_strdup("{}");
    object_property_add(obj, "error-configuration", "str",
                        relay_get_configuration, relay_set_configuration,
                        NULL, NULL);
#define ADD_CONTACT_PROPERTY(n) \
    object_property_add(obj, "contact-state-" #n, "bool", \
                        relay_get_contact_##n, NULL, NULL, NULL)
    ADD_CONTACT_PROPERTY(1);
    ADD_CONTACT_PROPERTY(2);
    ADD_CONTACT_PROPERTY(3);
    ADD_CONTACT_PROPERTY(4);
    ADD_CONTACT_PROPERTY(5);
    ADD_CONTACT_PROPERTY(6);
#undef ADD_CONTACT_PROPERTY
}

static void relaismodul_relay_bank_finalize(Object *obj)
{
    RelaismodulRelayBank *s = GARTENNODE_RELAISMODUL_RELAY_BANK(obj);

    g_free(s->error_configuration);
}

static const TypeInfo relaismodul_relay_bank_type = {
    .name = TYPE_GARTENNODE_RELAISMODUL_RELAY_BANK,
    .parent = TYPE_OBJECT,
    .instance_size = sizeof(RelaismodulRelayBank),
    .instance_init = relaismodul_relay_bank_init,
    .instance_finalize = relaismodul_relay_bank_finalize,
    .interfaces = (const InterfaceInfo[]) {
        { TYPE_USER_CREATABLE },
        { }
    }
};

static void relaismodul_relay_bank_register_types(void)
{
    type_register_static(&relaismodul_relay_bank_type);
}

type_init(relaismodul_relay_bank_register_types)
