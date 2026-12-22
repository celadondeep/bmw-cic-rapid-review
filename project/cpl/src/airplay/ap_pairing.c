/*
 * POST /pair-setup, /pair-verify and /auth-setup, following DiPlay's PairSetup,
 * PairVerify and MfiSapAuthSetup. The first two speak TLV8; a failure is
 * reported inside a normal 200 response as {State, Error=2}.
 */
#include <sched.h>
#include <stdlib.h>
#include <string.h>

#include "ap_internal.h"

#define TAG "ap-pair"

#define TLV_IDENTIFIER 1
#define TLV_SALT 2
#define TLV_PUBLIC_KEY 3
#define TLV_PROOF 4
#define TLV_ENCRYPTED_DATA 5
#define TLV_STATE 6
#define TLV_ERROR 7
#define TLV_SIGNATURE 10
#define ERROR_AUTHENTICATION 2

/* The fixed "PIN" CarPlay pairing uses; there is nothing to show the user. */
#define SETUP_USERNAME "Pair-Setup"
#define SETUP_CODE "3939"

static void put_state(struct ap_buf *out, int state)
{
    uint8_t b = (uint8_t)state;
    ap_tlv8_put(out, TLV_STATE, &b, 1);
}

static void put_error(struct ap_buf *out, int state, const char *step, const char *why)
{
    uint8_t e = ERROR_AUTHENTICATION;
    LOGW(TAG, "%s failed at state %d: %s", step, state, why);
    out->len = 0;
    put_state(out, state);
    ap_tlv8_put(out, TLV_ERROR, &e, 1);
}

static int request_state(const uint8_t *body, size_t len)
{
    uint8_t *value = NULL;
    size_t value_len = 0;
    int state = -1;
    if (ap_tlv8_get(body, len, TLV_STATE, &value, &value_len)) {
        if (value_len >= 1)
            state = value[0];
        free(value);
    }
    return state;
}

/* A TLV item, or NULL when absent. Caller frees. */
static uint8_t *item(const uint8_t *buf, size_t len, uint8_t type, size_t *out_len)
{
    uint8_t *value = NULL;
    *out_len = 0;
    return ap_tlv8_get(buf, len, type, &value, out_len) ? value : NULL;
}

void ap_pair_setup_reset(struct ap_pair_setup *ps)
{
    ap_srp_free(ps->srp);
    memset(ps, 0, sizeof(*ps));
}

/* ---- the SRP state, ahead ----
 * The phone runs a whole pair-setup on every connection, and its first answer needs two 3072-bit exponentiations that
 * do not depend on the phone: 0.6 s of the CIC's CPU, 0.85 s with the random generator's first seed. They are made
 * while the phone is not there yet, at the priority of the HMI's own workers (below the rest of CarPlay's threads),
 * so that the HMI does not wait for them. A connection that comes first waits for the rest, at its own priority. */

#define AHEAD_PRIO 9

static void *ahead_main(void *arg)
{
    struct ap_srp_ahead *a = arg;
    struct ap_srp *srp = ap_srp_start(SETUP_USERNAME, SETUP_CODE, NULL, NULL);
    pthread_mutex_lock(&a->lock);
    a->srp = srp;
    a->busy = false;
    pthread_cond_broadcast(&a->cond);
    pthread_mutex_unlock(&a->lock);
    LOGI(TAG, "SRP computed ahead%s", srp ? "" : ": FAILED");
    return NULL;
}

/* Under the lock: the computation gets the caller's priority, as the caller now waits for it. */
static void ahead_hurry(struct ap_srp_ahead *a)
{
#ifdef __QNXNTO__
    struct sched_param sp;
    int policy;
    if (pthread_getschedparam(pthread_self(), &policy, &sp) == 0 && sp.sched_priority > AHEAD_PRIO)
        (void)pthread_setschedparam(a->thread, SCHED_RR, &sp);
#else
    (void)a;
#endif
}

void ap_srp_ahead_init(struct airplay_server *server)
{
    struct ap_srp_ahead *a = &server->srp_ahead;
    memset(a, 0, sizeof(*a));
    pthread_mutex_init(&a->lock, NULL);
    pthread_cond_init(&a->cond, NULL);
}

void ap_srp_ahead_prepare(struct airplay_server *server)
{
    struct ap_srp_ahead *a = &server->srp_ahead;
    pthread_attr_t attr;
    if (atomic_load(&server->stopping))
        return;
    pthread_mutex_lock(&a->lock);
    if (!a->srp && !a->busy) {
        if (a->started)
            pthread_join(a->thread, NULL); /* it has given up the lock for the last time: ends at once */
        pthread_attr_init(&attr);
#ifdef __QNXNTO__
        struct sched_param sp;
        int policy;
        if (pthread_getschedparam(pthread_self(), &policy, &sp) == 0 && sp.sched_priority > AHEAD_PRIO) {
            sp.sched_priority = AHEAD_PRIO;
            pthread_attr_setinheritsched(&attr, PTHREAD_EXPLICIT_SCHED);
            pthread_attr_setschedpolicy(&attr, SCHED_RR);
            pthread_attr_setschedparam(&attr, &sp);
        }
#endif
        a->busy = a->started = pthread_create(&a->thread, &attr, ahead_main, a) == 0;
        pthread_attr_destroy(&attr);
    }
    pthread_mutex_unlock(&a->lock);
}

/* The prepared state, which is the caller's from now on; NULL if there is none. */
static struct ap_srp *ahead_take(struct ap_srp_ahead *a)
{
    struct ap_srp *srp;
    pthread_mutex_lock(&a->lock);
    if (a->busy)
        ahead_hurry(a);
    while (a->busy)
        pthread_cond_wait(&a->cond, &a->lock);
    srp = a->srp;
    a->srp = NULL;
    pthread_mutex_unlock(&a->lock);
    return srp;
}

void ap_srp_ahead_free(struct airplay_server *server)
{
    struct ap_srp_ahead *a = &server->srp_ahead;
    ap_srp_free(ahead_take(a));
    if (a->started)
        pthread_join(a->thread, NULL);
    pthread_cond_destroy(&a->cond);
    pthread_mutex_destroy(&a->lock);
}

static void setup_m2(struct ap_session *s, struct ap_buf *out)
{
    struct ap_pair_setup *ps = &s->pair_setup;
    bool ahead;
    ap_pair_setup_reset(ps);
    ps->srp = ahead_take(&s->server->srp_ahead);
    ahead = ps->srp != NULL;
    if (!ahead)
        ps->srp = ap_srp_start(SETUP_USERNAME, SETUP_CODE, NULL, NULL);
    if (!ps->srp) {
        put_error(out, 1, "pair-setup", "SRP start failed");
        return;
    }
    put_state(out, 2);
    size_t b_len;
    const uint8_t *b = ap_srp_public(ps->srp, &b_len);
    ap_tlv8_put(out, TLV_PUBLIC_KEY, b, b_len);
    ap_tlv8_put(out, TLV_SALT, ap_srp_salt(ps->srp), AP_SRP_SALT_BYTES);
    LOGI(TAG, "pair-setup M1 -> M2: SRP-6a (3072-bit, SHA-512) started, salt and B sent (%s)",
         ahead ? "computed ahead" : "computed now");
}

static void setup_m4(struct ap_session *s, const uint8_t *body, size_t len, struct ap_buf *out)
{
    struct ap_pair_setup *ps = &s->pair_setup;
    size_t a_len, proof_len;
    uint8_t *a = item(body, len, TLV_PUBLIC_KEY, &a_len);
    uint8_t *proof = item(body, len, TLV_PROOF, &proof_len);
    uint8_t server_proof[64];
    if (!ps->srp || !a || !proof) {
        put_error(out, 4, "pair-setup", "M3 without M1, public key or proof");
    } else if (!ap_srp_verify(ps->srp, a, a_len, proof, proof_len, ps->session_key,
                              server_proof)) {
        put_error(out, 4, "pair-setup", "client SRP proof did not verify");
    } else {
        ps->have_key = true;
        put_state(out, 4);
        ap_tlv8_put(out, TLV_PROOF, server_proof, sizeof(server_proof));
        LOGI(TAG, "pair-setup M3 -> M4: client proof verified, server proof sent");
    }
    free(a);
    free(proof);
}

static void setup_m6(struct ap_session *s, const uint8_t *body, size_t len, struct ap_buf *out)
{
    struct airplay_server *server = s->server;
    struct ap_pair_setup *ps = &s->pair_setup;
    size_t enc_len, id_len = 0, ltpk_len = 0, sig_len = 0;
    uint8_t *enc = item(body, len, TLV_ENCRYPTED_DATA, &enc_len);
    uint8_t *id = NULL, *ltpk = NULL, *sig = NULL;
    uint8_t key[32], nonce[12], sign_key[32];
    struct ap_buf msg = {0}, sub = {0};
    const char *why = NULL;

    if (!ps->have_key || !enc || enc_len < AP_TAG_LEN) {
        why = "M5 without a session key or encrypted data";
        goto done;
    }
    ap_hkdf(ps->session_key, 64, "Pair-Setup-Encrypt-Salt", "Pair-Setup-Encrypt-Info", key, 32);
    ap_nonce_label(nonce, "PS-Msg05");
    if (ap_chacha_open(key, nonce, NULL, 0, enc, enc_len, enc) != 0) {
        why = "M5 did not decrypt";
        goto done;
    }
    enc_len -= AP_TAG_LEN;
    id = item(enc, enc_len, TLV_IDENTIFIER, &id_len);
    ltpk = item(enc, enc_len, TLV_PUBLIC_KEY, &ltpk_len);
    sig = item(enc, enc_len, TLV_SIGNATURE, &sig_len);
    if (!id || !ltpk || !sig || ltpk_len != 32 || sig_len != 64 ||
        id_len >= sizeof(server->pairings[0].id)) {
        why = "M5 is missing the identifier, public key or signature";
        goto done;
    }
    /* The phone signs HKDF(K, controller salt/info) | its id | its public key. */
    ap_hkdf(ps->session_key, 64, "Pair-Setup-Controller-Sign-Salt",
            "Pair-Setup-Controller-Sign-Info", sign_key, 32);
    ap_buf_append(&msg, sign_key, 32);
    ap_buf_append(&msg, id, id_len);
    ap_buf_append(&msg, ltpk, 32);
    if (!ap_ed25519_verify(sig, ltpk, msg.data, msg.len)) {
        why = "controller signature did not verify";
        goto done;
    }
    char id_text[64];
    memcpy(id_text, id, id_len);
    id_text[id_len] = 0;
    ap_pairing_save(server, id_text, ltpk);

    /* Our half: id, long-term public key, and a signature over the mirror image. */
    uint8_t our_sig[64];
    size_t our_id_len = strlen(server->pairing_id);
    ap_hkdf(ps->session_key, 64, "Pair-Setup-Accessory-Sign-Salt",
            "Pair-Setup-Accessory-Sign-Info", sign_key, 32);
    msg.len = 0;
    ap_buf_append(&msg, sign_key, 32);
    ap_buf_append(&msg, server->pairing_id, our_id_len);
    ap_buf_append(&msg, server->public_key, 32);
    ap_ed25519_sign(our_sig, server->seed, msg.data, msg.len);

    ap_tlv8_put(&sub, TLV_IDENTIFIER, (const uint8_t *)server->pairing_id, our_id_len);
    ap_tlv8_put(&sub, TLV_PUBLIC_KEY, server->public_key, 32);
    ap_tlv8_put(&sub, TLV_SIGNATURE, our_sig, 64);
    static const uint8_t tag_room[AP_TAG_LEN];
    size_t plain_len = sub.len;
    if (ap_buf_append(&sub, tag_room, AP_TAG_LEN) != 0) {
        why = "out of memory";
        goto done;
    }
    ap_nonce_label(nonce, "PS-Msg06");
    ap_chacha_seal(key, nonce, NULL, 0, sub.data, plain_len, sub.data);
    put_state(out, 6);
    ap_tlv8_put(out, TLV_ENCRYPTED_DATA, sub.data, sub.len);
    LOGI(TAG, "pair-setup M5 -> M6: the phone paired and stored; our identity sent");
done:
    if (why)
        put_error(out, 6, "pair-setup", why);
    free(enc);
    free(id);
    free(ltpk);
    free(sig);
    ap_buf_free(&msg);
    ap_buf_free(&sub);
}

void ap_pair_setup_handle(struct ap_session *s, const uint8_t *body, size_t len, struct ap_buf *out)
{
    int state = request_state(body, len);
    switch (state) {
    case 1:
        setup_m2(s, out);
        break;
    case 3:
        setup_m4(s, body, len, out);
        break;
    case 5:
        setup_m6(s, body, len, out);
        break;
    default:
        put_error(out, state < 0 ? 0 : state, "pair-setup", "unexpected state");
        break;
    }
}

static void verify_m2(struct ap_session *s, const uint8_t *body, size_t len, struct ap_buf *out)
{
    struct airplay_server *server = s->server;
    struct ap_pair_verify *pv = &s->pair_verify;
    size_t peer_len;
    uint8_t *peer = item(body, len, TLV_PUBLIC_KEY, &peer_len);
    if (!peer || peer_len != 32) {
        put_error(out, 2, "pair-verify", "M1 without a 32-byte public key");
        free(peer);
        return;
    }
    uint8_t secret[32], nonce[12], sig[64];
    struct ap_buf msg = {0}, sub = {0};
    size_t id_len = strlen(server->pairing_id);

    ap_x25519_generate(secret, pv->public_key);
    memcpy(pv->peer_public_key, peer, 32);
    ap_x25519_shared(pv->shared, secret, peer);
    ap_hkdf(pv->shared, 32, "Pair-Verify-Encrypt-Salt", "Pair-Verify-Encrypt-Info",
            pv->encrypt_key, 32);
    pv->started = true;
    pv->verified = false;

    /* Signed: our ephemeral key | our pairing id | the phone's ephemeral key. */
    ap_buf_append(&msg, pv->public_key, 32);
    ap_buf_append(&msg, server->pairing_id, id_len);
    ap_buf_append(&msg, peer, 32);
    ap_ed25519_sign(sig, server->seed, msg.data, msg.len);

    ap_tlv8_put(&sub, TLV_IDENTIFIER, (const uint8_t *)server->pairing_id, id_len);
    ap_tlv8_put(&sub, TLV_SIGNATURE, sig, 64);
    static const uint8_t tag_room[AP_TAG_LEN];
    size_t plain_len = sub.len;
    ap_buf_append(&sub, tag_room, AP_TAG_LEN);
    ap_nonce_label(nonce, "PV-Msg02");
    if (sub.len == plain_len + AP_TAG_LEN) {
        ap_chacha_seal(pv->encrypt_key, nonce, NULL, 0, sub.data, plain_len, sub.data);
        put_state(out, 2);
        ap_tlv8_put(out, TLV_PUBLIC_KEY, pv->public_key, 32);
        ap_tlv8_put(out, TLV_ENCRYPTED_DATA, sub.data, sub.len);
        LOGI(TAG, "pair-verify M1 -> M2: X25519 exchange done, signed identity sent");
    } else {
        put_error(out, 2, "pair-verify", "out of memory");
    }
    free(peer);
    ap_buf_free(&msg);
    ap_buf_free(&sub);
}

static void verify_m4(struct ap_session *s, const uint8_t *body, size_t len, struct ap_buf *out)
{
    struct ap_pair_verify *pv = &s->pair_verify;
    size_t enc_len, id_len = 0, sig_len = 0;
    uint8_t *enc = item(body, len, TLV_ENCRYPTED_DATA, &enc_len);
    uint8_t *id = NULL, *sig = NULL;
    uint8_t nonce[12], ltpk[32];
    struct ap_buf msg = {0};
    const char *why = NULL;
    char id_text[64] = "";

    if (!pv->started || !enc || enc_len < AP_TAG_LEN) {
        why = "M3 without M1 or encrypted data";
        goto done;
    }
    ap_nonce_label(nonce, "PV-Msg03");
    if (ap_chacha_open(pv->encrypt_key, nonce, NULL, 0, enc, enc_len, enc) != 0) {
        why = "M3 did not decrypt";
        goto done;
    }
    enc_len -= AP_TAG_LEN;
    id = item(enc, enc_len, TLV_IDENTIFIER, &id_len);
    sig = item(enc, enc_len, TLV_SIGNATURE, &sig_len);
    if (!id || !sig || sig_len != 64 || id_len >= sizeof(id_text)) {
        why = "M3 is missing the identifier or signature";
        goto done;
    }
    memcpy(id_text, id, id_len);
    id_text[id_len] = 0;
    if (!ap_pairing_find(s->server, id_text, ltpk)) {
        /* The phone remembers a pairing we have lost (new storage directory).
         * It reacts to this error by running pair-setup again. */
        LOGW(TAG, "pair-verify: this phone is not in the pairing store");
        why = "unknown controller";
        goto done;
    }
    ap_buf_append(&msg, pv->peer_public_key, 32);
    ap_buf_append(&msg, id, id_len);
    ap_buf_append(&msg, pv->public_key, 32);
    if (!ap_ed25519_verify(sig, ltpk, msg.data, msg.len)) {
        why = "controller signature did not verify";
        goto done;
    }
    pv->verified = true;
    snprintf(pv->controller_id, sizeof(pv->controller_id), "%s", id_text);
    put_state(out, 4);
    LOGI(TAG, "pair-verify M3 -> M4: the phone verified");
done:
    if (why)
        put_error(out, 4, "pair-verify", why);
    free(enc);
    free(id);
    free(sig);
    ap_buf_free(&msg);
}

void ap_pair_verify_handle(struct ap_session *s, const uint8_t *body, size_t len,
                           struct ap_buf *out)
{
    int state = request_state(body, len);
    if (state == 1)
        verify_m2(s, body, len, out);
    else if (state == 3)
        verify_m4(s, body, len, out);
    else
        put_error(out, 0, "pair-verify", "unexpected state");
}

static void put_u32(struct ap_buf *out, size_t value)
{
    uint8_t b[4] = {(uint8_t)(value >> 24), (uint8_t)(value >> 16), (uint8_t)(value >> 8),
                    (uint8_t)value};
    ap_buf_append(out, b, 4);
}

int ap_auth_setup_handle(struct cp_mfi *mfi, const uint8_t *body, size_t len, struct ap_buf *out)
{
    /* Request: one version byte (1) and the phone's X25519 public key. */
    if (!mfi || len != 33 || body[0] != 1) {
        LOGW(TAG, "auth-setup: unexpected request (%zu bytes, mfi %s)", len,
             mfi ? "present" : "missing");
        return -1;
    }
    const uint8_t *peer = body + 1;
    uint8_t secret[32], public_key[32], shared[32], hash[20], aes_key[16], aes_iv[16];
    uint8_t digest[32], signature[64];
    ap_x25519_generate(secret, public_key);
    ap_x25519_shared(shared, secret, peer);
    uint8_t any = 0;
    for (size_t i = 0; i < sizeof(shared); i++)
        any |= shared[i];
    if (!any) {
        LOGW(TAG, "auth-setup: degenerate peer key");
        return -1;
    }
    struct ap_part key_parts[] = {{(const uint8_t *)"AES-KEY", 7}, {shared, 32}};
    ap_sha1(hash, key_parts, 2);
    memcpy(aes_key, hash, 16);
    struct ap_part iv_parts[] = {{(const uint8_t *)"AES-IV", 6}, {shared, 32}};
    ap_sha1(hash, iv_parts, 2);
    memcpy(aes_iv, hash, 16);

    /* Protocol 3 signs SHA-256(our key | phone key) with the P-256 MFi key.
     * (Version 2 chips sign a SHA-1; cp_mfi only offers 32-byte digests.) */
    if (mfi->protocol_major != 3) {
        LOGE(TAG, "auth-setup: MFi protocol major %d is not supported", mfi->protocol_major);
        return -1;
    }
    struct ap_part sign_parts[] = {{public_key, 32}, {peer, 32}};
    ap_sha256(digest, sign_parts, 2);
    if (mfi->sign(mfi, digest, signature) != 0) {
        LOGE(TAG, "auth-setup: MFi signing failed");
        return -1;
    }
    ap_aes_ctr128(aes_key, aes_iv, signature, sizeof(signature), signature);

    /* Response: key | u32 length, certificate | u32 length, encrypted signature. */
    ap_buf_append(out, public_key, 32);
    put_u32(out, mfi->certificate_len);
    ap_buf_append(out, mfi->certificate, mfi->certificate_len);
    put_u32(out, sizeof(signature));
    if (ap_buf_append(out, signature, sizeof(signature)) != 0)
        return -1;
    LOGI(TAG, "auth-setup: MFi signature over the key exchange sent (certificate %zu bytes)",
         mfi->certificate_len);
    return 0;
}
