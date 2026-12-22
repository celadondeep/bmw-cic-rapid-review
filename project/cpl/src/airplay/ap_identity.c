/*
 * The receiver's long-term identity (AirPlayIdentity) and the phones it has
 * paired with (PairingStore), kept as two small text files so they survive a
 * restart. DiPlay keeps the same data in Android preferences.
 */
#include <limits.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "ap_internal.h"

#define TAG "ap-ident"
#define IDENTITY_FILE "airplay-identity"
#define PAIRINGS_FILE "airplay-pairings"

static FILE *open_in_dir(const struct airplay_server *server, const char *name, const char *mode)
{
    char path[PATH_MAX];
    if (!server->cfg.storage_dir)
        return NULL;
    snprintf(path, sizeof(path), "%s/%s", server->cfg.storage_dir, name);
    return fopen(path, mode);
}

static bool unhex(const char *text, uint8_t *out, size_t len)
{
    for (size_t i = 0; i < len; i++) {
        unsigned v;
        if (sscanf(text + i * 2, "%2x", &v) != 1)
            return false;
        out[i] = (uint8_t)v;
    }
    return true;
}

static void random_uuid(char out[40])
{
    uint8_t r[16];
    ap_random(r, sizeof(r));
    r[6] = (uint8_t)((r[6] & 0x0F) | 0x40);
    r[8] = (uint8_t)((r[8] & 0x3F) | 0x80);
    snprintf(out, 40, "%02x%02x%02x%02x-%02x%02x-%02x%02x-%02x%02x-%02x%02x%02x%02x%02x%02x", r[0],
             r[1], r[2], r[3], r[4], r[5], r[6], r[7], r[8], r[9], r[10], r[11], r[12], r[13],
             r[14], r[15]);
}

static bool read_identity(struct airplay_server *server)
{
    FILE *f = open_in_dir(server, IDENTITY_FILE, "r");
    if (!f)
        return false;
    char seed_hex[80] = "", public_hex[80] = "", id[40] = "";
    int n = fscanf(f, "private=%79s public=%79s pairing_id=%39s", seed_hex, public_hex, id);
    fclose(f);
    uint8_t derived[32];
    if (n != 3 || strlen(seed_hex) != 64 || strlen(public_hex) != 64 ||
        !unhex(seed_hex, server->seed, 32) || !unhex(public_hex, server->public_key, 32))
        return false;
    /* A stored public key that does not belong to the seed would make every
     * signature fail in ways that are hard to diagnose later. */
    ap_ed25519_public(derived, server->seed);
    if (memcmp(derived, server->public_key, 32) != 0)
        return false;
    snprintf(server->pairing_id, sizeof(server->pairing_id), "%s", id);
    return true;
}

static void write_identity(const struct airplay_server *server)
{
    FILE *f = open_in_dir(server, IDENTITY_FILE, "w");
    if (!f) {
        if (server->cfg.storage_dir)
            LOGW(TAG, "cannot write %s/%s; the phone will have to pair again next start",
                 server->cfg.storage_dir, IDENTITY_FILE);
        return;
    }
    char seed_hex[65];
    ap_hex(seed_hex, server->seed, 32);
    fprintf(f, "private=%s\npublic=%s\npairing_id=%s\n", seed_hex, server->public_key_hex,
            server->pairing_id);
    fclose(f);
}

static void read_pairings(struct airplay_server *server)
{
    FILE *f = open_in_dir(server, PAIRINGS_FILE, "r");
    if (!f)
        return;
    char key_hex[80], id[64];
    while (server->npairings < AP_MAX_PAIRINGS && fscanf(f, "%79s %63s", key_hex, id) == 2) {
        struct ap_pairing *p = &server->pairings[server->npairings];
        if (strlen(key_hex) == 64 && unhex(key_hex, p->public_key, 32)) {
            snprintf(p->id, sizeof(p->id), "%s", id);
            server->npairings++;
        }
    }
    fclose(f);
}

static void write_pairings(const struct airplay_server *server)
{
    FILE *f = open_in_dir(server, PAIRINGS_FILE, "w");
    if (!f)
        return;
    for (int i = 0; i < server->npairings; i++) {
        char key_hex[65];
        ap_hex(key_hex, server->pairings[i].public_key, 32);
        fprintf(f, "%s %s\n", key_hex, server->pairings[i].id);
    }
    fclose(f);
}

int ap_identity_load(struct airplay_server *server)
{
    bool loaded = read_identity(server);
    if (!loaded) {
        ap_random(server->seed, 32);
        ap_ed25519_public(server->public_key, server->seed);
        random_uuid(server->pairing_id);
    }
    ap_hex(server->public_key_hex, server->public_key, 32);
    if (!loaded)
        write_identity(server);
    read_pairings(server);

    if (server->cfg.device_id) {
        snprintf(server->device_id, sizeof(server->device_id), "%s", server->cfg.device_id);
    } else {
        /* DiPlayBootstrap.deviceId: a locally administered MAC made from the
         * hash of the public key, so it is stable for a given identity. */
        uint8_t hash[32];
        struct ap_part part[] = {{server->public_key, 32}};
        ap_sha256(hash, part, 1);
        hash[0] = (uint8_t)((hash[0] & 0xFC) | 0x02);
        snprintf(server->device_id, sizeof(server->device_id), "%02X:%02X:%02X:%02X:%02X:%02X",
                 hash[0], hash[1], hash[2], hash[3], hash[4], hash[5]);
    }
    snprintf(server->bt_address, sizeof(server->bt_address), "%s",
             server->cfg.bluetooth_address ? server->cfg.bluetooth_address : server->device_id);
    LOGI(TAG, "identity %s pairedPhones=%d", loaded ? "loaded" : "generated", server->npairings);
    return 0;
}

void ap_pairing_save(struct airplay_server *server, const char *id, const uint8_t key[32])
{
    pthread_mutex_lock(&server->pair_lock);
    struct ap_pairing *slot = NULL;
    for (int i = 0; i < server->npairings; i++)
        if (strcmp(server->pairings[i].id, id) == 0)
            slot = &server->pairings[i];
    if (!slot) {
        /* Full: forget the oldest phone rather than refuse a new one. */
        if (server->npairings == AP_MAX_PAIRINGS) {
            memmove(&server->pairings[0], &server->pairings[1],
                    sizeof(server->pairings[0]) * (AP_MAX_PAIRINGS - 1));
            server->npairings--;
        }
        slot = &server->pairings[server->npairings++];
    }
    snprintf(slot->id, sizeof(slot->id), "%s", id);
    memcpy(slot->public_key, key, 32);
    write_pairings(server);
    pthread_mutex_unlock(&server->pair_lock);
}

bool ap_pairing_find(struct airplay_server *server, const char *id, uint8_t key[32])
{
    bool found = false;
    pthread_mutex_lock(&server->pair_lock);
    for (int i = 0; i < server->npairings; i++) {
        if (strcmp(server->pairings[i].id, id) == 0) {
            memcpy(key, server->pairings[i].public_key, 32);
            found = true;
        }
    }
    pthread_mutex_unlock(&server->pair_lock);
    return found;
}
