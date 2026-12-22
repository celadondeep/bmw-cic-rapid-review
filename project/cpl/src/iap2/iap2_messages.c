#include "iap2_messages.h"

#include <string.h>

/* Iap2IdentificationClient.MESSAGES_SENT_BY_ACCESSORY with PowerSourceUpdate
 * (0xAE03) removed and AccessoryWiFiConfigurationInformation appended, which
 * is what the wireless branch does. Location (0xFFFB) and vehicle status
 * (0xA101) are never declared on the Bluetooth link. */
const uint16_t IAP2_WIRELESS_MESSAGES_SENT[] = {
    IAP2_MSG_AUTHENTICATION_CERTIFICATE,
    IAP2_MSG_AUTHENTICATION_RESPONSE,
    IAP2_MSG_START_NOW_PLAYING_UPDATES,
    IAP2_MSG_STOP_NOW_PLAYING_UPDATES,
    IAP2_MSG_START_ROUTE_GUIDANCE_UPDATES,
    IAP2_MSG_STOP_ROUTE_GUIDANCE_UPDATES,
    IAP2_MSG_START_POWER_UPDATES,
    IAP2_MSG_STOP_POWER_UPDATES,
    IAP2_MSG_START_COMMUNICATIONS_UPDATES,
    IAP2_MSG_STOP_COMMUNICATIONS_UPDATES,
    IAP2_MSG_START_CALL_STATE_UPDATES,
    IAP2_MSG_STOP_CALL_STATE_UPDATES,
    IAP2_MSG_CARPLAY_START_SESSION,
    IAP2_MSG_ACCESSORY_WIFI_CONFIGURATION,
};
const size_t IAP2_WIRELESS_MESSAGES_SENT_COUNT =
    sizeof(IAP2_WIRELESS_MESSAGES_SENT) / sizeof(IAP2_WIRELESS_MESSAGES_SENT[0]);

/* MESSAGES_RECEIVED_FROM_PHONE followed by WIRELESS_PHONE_MESSAGES. */
const uint16_t IAP2_WIRELESS_MESSAGES_RECEIVED[] = {
    IAP2_MSG_REQUEST_AUTHENTICATION_CERTIFICATE,
    IAP2_MSG_REQUEST_AUTHENTICATION_CHALLENGE_RESPONSE,
    IAP2_MSG_AUTHENTICATION_FAILED,
    IAP2_MSG_AUTHENTICATION_SUCCEEDED,
    IAP2_MSG_EA_OPEN_SESSION,
    IAP2_MSG_EA_CLOSE_SESSION,
    IAP2_MSG_NOW_PLAYING_UPDATE,
    IAP2_MSG_ROUTE_GUIDANCE_UPDATE,
    IAP2_MSG_ROUTE_GUIDANCE_MANEUVER_UPDATE,
    IAP2_MSG_POWER_UPDATE,
    IAP2_MSG_COMMUNICATIONS_UPDATE,
    IAP2_MSG_CALL_STATE_UPDATE,
    IAP2_MSG_CARPLAY_AVAILABILITY,
    IAP2_MSG_WIRELESS_CARPLAY_UPDATE,
    IAP2_MSG_DEVICE_TRANSPORT_IDENTIFIER,
    IAP2_MSG_REQUEST_ACCESSORY_WIFI_CONFIGURATION,
};
const size_t IAP2_WIRELESS_MESSAGES_RECEIVED_COUNT =
    sizeof(IAP2_WIRELESS_MESSAGES_RECEIVED) / sizeof(IAP2_WIRELESS_MESSAGES_RECEIVED[0]);

/* MESSAGES_SENT_BY_ACCESSORY as it stands: the wired branch keeps
 * PowerSourceUpdate and has no Wi-Fi message. */
const uint16_t IAP2_WIRED_MESSAGES_SENT[] = {
    IAP2_MSG_AUTHENTICATION_CERTIFICATE,
    IAP2_MSG_AUTHENTICATION_RESPONSE,
    IAP2_MSG_START_NOW_PLAYING_UPDATES,
    IAP2_MSG_STOP_NOW_PLAYING_UPDATES,
    IAP2_MSG_START_ROUTE_GUIDANCE_UPDATES,
    IAP2_MSG_STOP_ROUTE_GUIDANCE_UPDATES,
    IAP2_MSG_START_POWER_UPDATES,
    IAP2_MSG_STOP_POWER_UPDATES,
    IAP2_MSG_START_COMMUNICATIONS_UPDATES,
    IAP2_MSG_STOP_COMMUNICATIONS_UPDATES,
    IAP2_MSG_START_CALL_STATE_UPDATES,
    IAP2_MSG_STOP_CALL_STATE_UPDATES,
    IAP2_MSG_POWER_SOURCE_UPDATE,
    IAP2_MSG_CARPLAY_START_SESSION,
};
const size_t IAP2_WIRED_MESSAGES_SENT_COUNT =
    sizeof(IAP2_WIRED_MESSAGES_SENT) / sizeof(IAP2_WIRED_MESSAGES_SENT[0]);

/* MESSAGES_RECEIVED_FROM_PHONE alone. */
const uint16_t IAP2_WIRED_MESSAGES_RECEIVED[] = {
    IAP2_MSG_REQUEST_AUTHENTICATION_CERTIFICATE,
    IAP2_MSG_REQUEST_AUTHENTICATION_CHALLENGE_RESPONSE,
    IAP2_MSG_AUTHENTICATION_FAILED,
    IAP2_MSG_AUTHENTICATION_SUCCEEDED,
    IAP2_MSG_EA_OPEN_SESSION,
    IAP2_MSG_EA_CLOSE_SESSION,
    IAP2_MSG_NOW_PLAYING_UPDATE,
    IAP2_MSG_ROUTE_GUIDANCE_UPDATE,
    IAP2_MSG_ROUTE_GUIDANCE_MANEUVER_UPDATE,
    IAP2_MSG_POWER_UPDATE,
    IAP2_MSG_COMMUNICATIONS_UPDATE,
    IAP2_MSG_CALL_STATE_UPDATE,
    IAP2_MSG_CARPLAY_AVAILABILITY,
};
const size_t IAP2_WIRED_MESSAGES_RECEIVED_COUNT =
    sizeof(IAP2_WIRED_MESSAGES_RECEIVED) / sizeof(IAP2_WIRED_MESSAGES_RECEIVED[0]);

static int hex_digit(char c)
{
    if (c >= '0' && c <= '9')
        return c - '0';
    if (c >= 'a' && c <= 'f')
        return c - 'a' + 10;
    if (c >= 'A' && c <= 'F')
        return c - 'A' + 10;
    return -1;
}

int iap2_parse_mac(const char *text, uint8_t out[6])
{
    if (!text || strlen(text) != 17)
        return -1;
    for (int i = 0; i < 6; i++) {
        int high = hex_digit(text[i * 3]);
        int low = hex_digit(text[i * 3 + 1]);
        if (high < 0 || low < 0 || (i < 5 && text[i * 3 + 2] != ':'))
            return -1;
        out[i] = (uint8_t)((high << 4) | low);
    }
    return 0;
}

/* The strings both identification variants carry. */
struct identity {
    const char *name, *model, *manufacturer, *serial, *firmware_version, *hardware_version;
    const char *language, *ea_protocol;
};

/* Parameters 0 to 13, which differ between the variants only in the message
 * lists and the power capability. */
static void put_identity(struct iap2_buf *b, const struct identity *id, const uint16_t *sent,
                         size_t sent_count, const uint16_t *received, size_t received_count,
                         uint8_t power_capability)
{
    const char *language = id->language ? id->language : "en";
    const char *ea_protocol = id->ea_protocol ? id->ea_protocol : "com.shilapi.xcertplay";

    iap2_put_string(b, 0, id->name);
    iap2_put_string(b, 1, id->model);
    iap2_put_string(b, 2, id->manufacturer);
    iap2_put_string(b, 3, id->serial);
    iap2_put_string(b, 4, id->firmware_version);
    iap2_put_string(b, 5, id->hardware_version);
    iap2_put_u16_list(b, 6, sent, sent_count);
    iap2_put_u16_list(b, 7, received, received_count);
    iap2_put_u8(b, 8, power_capability); /* PowerProvidingCapability: 0 none, 2 advanced */
    iap2_put_u16(b, 9, 20);              /* MaximumCurrentDrawnFromDevice, mA */

    size_t group = iap2_group_begin(b, 10); /* externalAccessoryProtocols */
    iap2_put_u8(b, 0, 1);                   /* protocol identifier */
    iap2_put_string(b, 1, ea_protocol);
    iap2_put_u8(b, 2, 0);                   /* match action */
    iap2_group_end(b, group);

    iap2_put_string(b, 12, language); /* CurrentLanguage */
    /* SupportedLanguage: DiPlay writes its one language as a string list,
     * which encodes the same as a single string. */
    iap2_put_string(b, 13, language);
}

/* The components after the transport ones: location, then route guidance. */
static void put_components(struct iap2_buf *b, const char *name, int with_location)
{
    size_t group;
    if (with_location) {
        group = iap2_group_begin(b, 22); /* LocationInformationComponent */
        iap2_put_u16(b, 0, 0);           /* componentID */
        iap2_put_string(b, 1, name);
        iap2_put_void(b, 17);            /* GPGGA */
        iap2_put_void(b, 18);            /* GPRMC */
        iap2_group_end(b, group);
    }

    group = iap2_group_begin(b, 30); /* RouteGuidanceDisplayComponent */
    iap2_put_u16(b, 0, IAP2_ROUTE_GUIDANCE_COMPONENT_ID);
    iap2_put_string(b, 1, "RouteGuidance");
    iap2_put_u16(b, 2, 64); /* MaxCurrentRoadNameLength */
    iap2_put_u16(b, 4, 64); /* MaxAfterManeuverRoadNameLength */
    iap2_put_u16(b, 6, 8);  /* MaxGuidanceManeuverStorageCapacity */
    iap2_group_end(b, group);
}

void iap2_build_identification(struct iap2_buf *b, const struct iap2_wireless_config *c,
                               int with_location)
{
    const struct identity id = {c->name,     c->model,         c->manufacturer,
                                c->serial,   c->firmware_version, c->hardware_version,
                                c->language, c->ea_protocol};
    uint8_t mac[6] = {0};
    iap2_parse_mac(c->bluetooth_mac, mac);
    size_t group;

    /* With location, DiPlay inserts its messages after the base lists and
     * before the wireless-only ones. */
    uint16_t sent[IAP2_WIRELESS_MESSAGES_SENT_COUNT + 1], received[IAP2_WIRELESS_MESSAGES_RECEIVED_COUNT + 2];
    size_t sent_count = 0, received_count = 0;
    for (size_t i = 0; i < IAP2_WIRELESS_MESSAGES_SENT_COUNT; i++) {
        if (with_location && IAP2_WIRELESS_MESSAGES_SENT[i] == IAP2_MSG_ACCESSORY_WIFI_CONFIGURATION)
            sent[sent_count++] = IAP2_MSG_LOCATION_INFORMATION;
        sent[sent_count++] = IAP2_WIRELESS_MESSAGES_SENT[i];
    }
    for (size_t i = 0; i < IAP2_WIRELESS_MESSAGES_RECEIVED_COUNT; i++) {
        if (with_location && IAP2_WIRELESS_MESSAGES_RECEIVED[i] == IAP2_MSG_WIRELESS_CARPLAY_UPDATE) {
            received[received_count++] = IAP2_MSG_START_LOCATION_INFORMATION;
            received[received_count++] = IAP2_MSG_STOP_LOCATION_INFORMATION;
        }
        received[received_count++] = IAP2_WIRELESS_MESSAGES_RECEIVED[i];
    }
    put_identity(b, &id, sent, sent_count, received, received_count, 0);

    /* Parameter names in the two transport groups are DiPlay's catalog names. */
    group = iap2_group_begin(b, 17); /* BluetoothTransport */
    iap2_put_u16(b, 0, 0);           /* componentID */
    iap2_put_string(b, 1, "blue");   /* component name */
    iap2_put_void(b, 2);             /* isSupported */
    iap2_put_bytes(b, 3, mac, sizeof(mac)); /* bluetoothMAC */
    iap2_put_string(b, 4, "blue");   /* transportName */
    iap2_put_void(b, 5);             /* isAvailable */
    iap2_group_end(b, group);

    group = iap2_group_begin(b, 24); /* WirelessCarPlayTransport */
    iap2_put_u16(b, 0, 1);           /* componentID */
    iap2_put_string(b, 1, c->ssid);  /* SSID */
    iap2_put_void(b, 2);             /* TransportSupportsiAP2Connection */
    iap2_put_u16(b, 3, 1);           /* transportIdentifier */
    iap2_put_void(b, 4);             /* TransportSupportsCarPlay (omit 5 = TransportSupportsThemeAssets / Ultra) */
    iap2_group_end(b, group);

    put_components(b, c->name, with_location);
}

void iap2_build_identification_wired(struct iap2_buf *b, const struct iap2_wired_config *c,
                                     int with_location)
{
    const struct identity id = {c->name,     c->model,         c->manufacturer,
                                c->serial,   c->firmware_version, c->hardware_version,
                                c->language, c->ea_protocol};
    /* Here the location messages simply go at the end of each list. */
    uint16_t sent[IAP2_WIRED_MESSAGES_SENT_COUNT + 1], received[IAP2_WIRED_MESSAGES_RECEIVED_COUNT + 2];
    size_t sent_count = IAP2_WIRED_MESSAGES_SENT_COUNT;
    size_t received_count = IAP2_WIRED_MESSAGES_RECEIVED_COUNT;
    memcpy(sent, IAP2_WIRED_MESSAGES_SENT, sizeof(IAP2_WIRED_MESSAGES_SENT));
    memcpy(received, IAP2_WIRED_MESSAGES_RECEIVED, sizeof(IAP2_WIRED_MESSAGES_RECEIVED));
    if (with_location) {
        sent[sent_count++] = IAP2_MSG_LOCATION_INFORMATION;
        received[received_count++] = IAP2_MSG_START_LOCATION_INFORMATION;
        received[received_count++] = IAP2_MSG_STOP_LOCATION_INFORMATION;
    }
    put_identity(b, &id, sent, sent_count, received, received_count, 2);

    size_t group = iap2_group_begin(b, 16); /* USBHostTransport */
    iap2_put_u16(b, 0, 0);                  /* componentID */
    iap2_put_string(b, 1, "USBHostTransport");
    iap2_put_void(b, 2);                    /* isSupported */
    iap2_put_u8(b, 3, (uint8_t)c->usb_interface); /* CarPlay interface number */
    iap2_put_void(b, 4);                    /* isAvailable */
    iap2_group_end(b, group);

    put_components(b, c->name, with_location);
}

void iap2_build_location(struct iap2_buf *b, const char *nmea)
{
    iap2_put_string(b, 0, nmea);
}

void iap2_build_certificate(struct iap2_buf *b, const uint8_t *certificate, size_t len)
{
    iap2_put_bytes(b, 0, certificate, len);
}

void iap2_build_challenge_response(struct iap2_buf *b, const uint8_t *signature, size_t len)
{
    iap2_put_bytes(b, 0, signature, len);
}

void iap2_build_wifi_configuration(struct iap2_buf *b, const struct iap2_wireless_config *c)
{
    if (c->bssid)
        iap2_put_bytes(b, 0, c->bssid, 6);
    iap2_put_string(b, 1, c->ssid);
    iap2_put_string(b, 2, c->passphrase ? c->passphrase : "");
    iap2_put_u8(b, 3, (uint8_t)c->security);
    iap2_put_u8(b, 4, (uint8_t)c->channel);
}

void iap2_build_carplay_start_session(struct iap2_buf *b, const struct iap2_wireless_config *c)
{
    /* Group 0 (wired IPv6 addresses) is absent on the wireless path. */
    size_t group = iap2_group_begin(b, 1);
    iap2_put_string(b, 0, c->ssid);
    iap2_put_string(b, 1, c->passphrase ? c->passphrase : "");
    iap2_put_u8(b, 2, (uint8_t)c->channel);
    for (size_t i = 0; i < c->ip_address_count; i++)
        iap2_put_string(b, 3, c->ip_addresses[i]);
    iap2_put_u8(b, 4, (uint8_t)c->security);
    iap2_group_end(b, group);

    iap2_put_u32(b, 2, (uint32_t)c->airplay_port);
    iap2_put_string(b, 3, c->device_id);
    iap2_put_string(b, 4, c->public_key_hex);
    iap2_put_string(b, 5, c->source_version);
}

void iap2_build_carplay_start_session_wired(struct iap2_buf *b, const struct iap2_wired_config *c)
{
    /* Group 0: one string 0 per IPv6 address; its optional u32 1 is never
     * sent. Group 1 (wireless) is absent. */
    size_t group = iap2_group_begin(b, 0);
    for (size_t i = 0; i < c->ip_address_count; i++)
        iap2_put_string(b, 0, c->ip_addresses[i]);
    iap2_group_end(b, group);

    iap2_put_u32(b, 2, (uint32_t)c->airplay_port);
    if (c->device_id)
        iap2_put_string(b, 3, c->device_id);
    iap2_put_string(b, 4, c->public_key_hex);
    iap2_put_string(b, 5, c->source_version);
}

void iap2_build_power_source_update(struct iap2_buf *b, int available_current_ma, int charging)
{
    iap2_put_u16(b, 0, (uint16_t)available_current_ma);
    iap2_put_u8(b, 1, charging ? 1 : 0);
}

static void put_voids(struct iap2_buf *b, const uint16_t *ids, size_t count)
{
    for (size_t i = 0; i < count; i++)
        iap2_put_void(b, ids[i]);
}

uint16_t iap2_build_subscription(struct iap2_buf *b, int index)
{
    /* Each void parameter asks for one attribute; the numbers are DiPlay's. */
    static const uint16_t media_item[] = {1, 4, 6, 12, 26};
    static const uint16_t playback[] = {0, 1, 7};
    static const uint16_t power[] = {4, 5, 6};
    static const uint16_t communications[] = {0, 4, 5};
    static const uint16_t call_state[] = {0, 1, 2, 3, 4, 11};
    size_t group;

    switch (index) {
    case 0:
        group = iap2_group_begin(b, 0); /* MediaItemAttributes */
        put_voids(b, media_item, sizeof(media_item) / sizeof(media_item[0]));
        iap2_group_end(b, group);
        group = iap2_group_begin(b, 1); /* PlaybackAttributes */
        put_voids(b, playback, sizeof(playback) / sizeof(playback[0]));
        iap2_group_end(b, group);
        return IAP2_MSG_START_NOW_PLAYING_UPDATES;
    case 1:
        iap2_put_u16(b, 0, IAP2_ROUTE_GUIDANCE_COMPONENT_ID);
        iap2_put_void(b, 1);
        iap2_put_void(b, 2);
        return IAP2_MSG_START_ROUTE_GUIDANCE_UPDATES;
    case 2:
        put_voids(b, power, sizeof(power) / sizeof(power[0]));
        return IAP2_MSG_START_POWER_UPDATES;
    case 3:
        put_voids(b, communications, sizeof(communications) / sizeof(communications[0]));
        return IAP2_MSG_START_COMMUNICATIONS_UPDATES;
    default:
        put_voids(b, call_state, sizeof(call_state) / sizeof(call_state[0]));
        return IAP2_MSG_START_CALL_STATE_UPDATES;
    }
}

/* Reads the u8 "available" flag of one optional transport group. */
static int availability_of(const uint8_t *body, size_t len, uint16_t id, int *out)
{
    struct iap2_param group, flag;
    uint8_t value;
    *out = -1;
    int rc = iap2_param_find(body, len, id, &group);
    if (rc <= 0)
        return rc;
    rc = iap2_param_find(group.data, group.len, 0, &flag);
    if (rc <= 0)
        return rc;
    if (iap2_param_u8(&flag, &value) != 0 || value > 1)
        return -1;
    *out = value;
    return 0;
}

int iap2_parse_carplay_availability(const uint8_t *body, size_t len,
                                    struct iap2_carplay_availability *out)
{
    if (availability_of(body, len, 0, &out->wired) < 0 ||
        availability_of(body, len, 1, &out->wireless) < 0 ||
        availability_of(body, len, 2, &out->theme_assets) < 0)
        return -1;
    return 0;
}

int iap2_parse_wireless_carplay_update(const uint8_t *body, size_t len)
{
    struct iap2_param p;
    uint8_t value;
    if (iap2_param_find(body, len, 0, &p) != 1 || iap2_param_u8(&p, &value) != 0 || value > 1)
        return -1;
    return value;
}

static int optional_string(const uint8_t *body, size_t len, uint16_t id, char *out, size_t size)
{
    struct iap2_param p;
    out[0] = '\0';
    int rc = iap2_param_find(body, len, id, &p);
    if (rc <= 0)
        return rc;
    return iap2_param_string(&p, out, size);
}

int iap2_parse_device_transport_identifier(const uint8_t *body, size_t len, char *bluetooth,
                                           size_t bluetooth_size, char *usb, size_t usb_size)
{
    if (optional_string(body, len, 0, bluetooth, bluetooth_size) < 0 ||
        optional_string(body, len, 1, usb, usb_size) < 0)
        return -1;
    return 0;
}
