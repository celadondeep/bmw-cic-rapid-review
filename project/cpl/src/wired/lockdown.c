#include "lockdown.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>

#include <mbedtls/asn1write.h>
#include <mbedtls/ctr_drbg.h>
#include <mbedtls/entropy.h>
#include <mbedtls/oid.h>
#include <mbedtls/pk.h>
#include <mbedtls/rsa.h>
#include <mbedtls/x509_crt.h>

#include "cp_log.h"
#include "tls_stream.h"

#define TAG "lockdown"
#define PROTOCOL_VERSION "2"
#define MAX_MESSAGE (1024 * 1024)

struct lockdown {
    struct cp_stream *mux;     /* the usbmux connection */
    struct cp_stream *tls;     /* set once the session turned TLS on */
    char label[64];
    char session_id[64];
};

static struct cp_stream *io(struct lockdown *ld) { return ld->tls ? ld->tls : ld->mux; }

/* ---------------- messages ---------------- */

static int read_full(struct cp_stream *s, uint8_t *buf, size_t len, int timeout_ms)
{
    size_t got = 0;
    while (got < len) {
        int n = s->read(s, buf + got, len - got, timeout_ms);
        if (n <= 0)
            return -1;
        got += (size_t)n;
    }
    return 0;
}

static int send_plist(struct lockdown *ld, const struct pl *msg)
{
    size_t len;
    char *xml = pl_to_xml(msg, &len);
    if (!xml)
        return -1;
    uint8_t hdr[4] = {(uint8_t)(len >> 24), (uint8_t)(len >> 16), (uint8_t)(len >> 8), (uint8_t)len};
    LOGT(TAG, "-> %s", xml);
    /* One write: header and body in the same TLS record or mux packet. */
    uint8_t *pkt = malloc(len + 4);
    int rc = -1;
    if (pkt) {
        memcpy(pkt, hdr, 4);
        memcpy(pkt + 4, xml, len);
        rc = io(ld)->write(io(ld), pkt, len + 4);
        free(pkt);
    }
    free(xml);
    return rc;
}

static struct pl *recv_plist(struct lockdown *ld, int timeout_ms)
{
    uint8_t hdr[4];
    if (read_full(io(ld), hdr, 4, timeout_ms) != 0)
        return NULL;
    uint32_t len = (uint32_t)hdr[0] << 24 | (uint32_t)hdr[1] << 16 | (uint32_t)hdr[2] << 8 | hdr[3];
    if (len == 0 || len > MAX_MESSAGE) {
        LOGE(TAG, "reply of %u bytes", len);
        return NULL;
    }
    char *body = malloc(len + 1);
    if (!body)
        return NULL;
    if (read_full(io(ld), (uint8_t *)body, len, timeout_ms) != 0) {
        free(body);
        return NULL;
    }
    body[len] = '\0';
    LOGT(TAG, "<- %s", body);
    struct pl *reply = pl_from_xml(body, len);
    if (!reply)
        LOGE(TAG, "reply is not an XML plist (%.40s...)", body);
    free(body);
    return reply;
}

struct pl *lockdown_call(struct lockdown *ld, struct pl *request, int timeout_ms)
{
    if (pl_set(request, "Label", pl_string(ld->label)) != 0 || send_plist(ld, request) != 0)
        return NULL;
    struct pl *reply = recv_plist(ld, timeout_ms);
    const char *want = pl_get_string(request, "Request");
    const char *got = pl_get_string(reply, "Request");
    if (reply && want && got && strcmp(want, got) != 0)
        LOGW(TAG, "asked %s, the phone answered %s", want, got);
    return reply;
}

static struct pl *request(const char *name)
{
    struct pl *d = pl_dict();
    if (d && pl_set(d, "Request", pl_string(name)) != 0) {
        pl_free(d);
        return NULL;
    }
    return d;
}

struct pl *lockdown_get_value(struct lockdown *ld, const char *domain, const char *key)
{
    struct pl *req = request("GetValue"), *reply, *value = NULL;
    if (!req)
        return NULL;
    if (domain)
        pl_set(req, "Domain", pl_string(domain));
    if (key)
        pl_set(req, "Key", pl_string(key));
    reply = lockdown_call(ld, req, 10000);
    pl_free(req);
    const char *err = pl_get_string(reply, "Error");
    if (err)
        LOGD(TAG, "GetValue %s: %s", key ? key : "(all)", err);
    else if (pl_get(reply, "Value"))
        value = pl_copy(pl_get(reply, "Value"));
    pl_free(reply);
    return value;
}

struct lockdown *lockdown_open(struct usbmux *mux, const char *label, int timeout_ms)
{
    struct lockdown *ld = calloc(1, sizeof(*ld));
    if (!ld)
        return NULL;
    snprintf(ld->label, sizeof(ld->label), "%s", label);
    if (!(ld->mux = usbmux_connect(mux, USBMUX_LOCKDOWN_PORT, timeout_ms))) {
        LOGE(TAG, "cannot reach lockdown on the phone");
        free(ld);
        return NULL;
    }
    struct pl *req = request("QueryType");
    struct pl *reply = req ? lockdown_call(ld, req, timeout_ms) : NULL;
    const char *type = pl_get_string(reply, "Type");
    if (!type || strcmp(type, "com.apple.mobile.lockdown") != 0) {
        LOGE(TAG, "QueryType answered %s", type ? type : "nothing");
        pl_free(req);
        pl_free(reply);
        lockdown_close(ld);
        return NULL;
    }
    pl_free(req);
    pl_free(reply);
    return ld;
}

void lockdown_close(struct lockdown *ld)
{
    if (!ld)
        return;
    if (ld->tls) {
        ld->tls->close(ld->tls);
        tls_stream_free(ld->tls);
    } else if (ld->mux) {
        ld->mux->close(ld->mux);
    }
    free(ld);
}

/* ---------------- pair record ---------------- */

static int data_item(struct pl *d, const char *key, const unsigned char *pem)
{
    return pl_set(d, key, pl_data(pem, strlen((const char *)pem)));
}

static void uuid(mbedtls_ctr_drbg_context *drbg, char out[37])
{
    unsigned char r[16];
    mbedtls_ctr_drbg_random(drbg, r, sizeof(r));
    r[6] = (unsigned char)((r[6] & 0x0f) | 0x40);
    r[8] = (unsigned char)((r[8] & 0x3f) | 0x80);
    snprintf(out, 37, "%02X%02X%02X%02X-%02X%02X-%02X%02X-%02X%02X-%02X%02X%02X%02X%02X%02X",
             r[0], r[1], r[2], r[3], r[4], r[5], r[6], r[7], r[8], r[9], r[10], r[11], r[12], r[13],
             r[14], r[15]);
}

/* basicConstraints, critical: CA true for the root, false otherwise. */
static int basic_constraints(mbedtls_x509write_cert *crt, int ca)
{
    unsigned char buf[16];
    unsigned char *c = buf + sizeof(buf);
    int len = 0, rc;
    if (ca) {
        if ((rc = mbedtls_asn1_write_bool(&c, buf, 1)) < 0)
            return rc;
        len += rc;
    }
    if ((rc = mbedtls_asn1_write_len(&c, buf, (size_t)len)) < 0)
        return rc;
    len += rc;
    if ((rc = mbedtls_asn1_write_tag(&c, buf, MBEDTLS_ASN1_CONSTRUCTED | MBEDTLS_ASN1_SEQUENCE)) < 0)
        return rc;
    len += rc;
    return mbedtls_x509write_crt_set_extension(crt, MBEDTLS_OID_BASIC_CONSTRAINTS,
                                               MBEDTLS_OID_SIZE(MBEDTLS_OID_BASIC_CONSTRAINTS), 1,
                                               buf + sizeof(buf) - len, (size_t)len);
}

/* Names of the certificates. libimobiledevice leaves them empty, but mbedTLS
 * writes an empty Name that its own parser rejects (-0x23e0: X509 invalid name +
 * ASN1 out of data) when the root certificate is parsed again as the TLS
 * client certificate during StartSession. */
#define ROOT_NAME "CN=CIC CarPlay Root"
#define HOST_NAME "CN=CIC CarPlay Host"
#define DEVICE_NAME "CN=CIC CarPlay Device"

/* One certificate for `subject` (named subject_name), signed by `issuer`
 * (the root, ROOT_NAME), PEM into out. */
static int make_cert(mbedtls_pk_context *subject, const char *subject_name, mbedtls_pk_context *issuer,
                     int ca, mbedtls_ctr_drbg_context *drbg, unsigned char *out, size_t size)
{
    mbedtls_x509write_cert crt;
    unsigned char serial = 1; /* as libimobiledevice: 0 is not accepted */
    char from[16], until[16];
    time_t now = time(NULL), later = now + 10L * 365 * 24 * 3600;
    struct tm tm;
    int rc;
    gmtime_r(&now, &tm);
    strftime(from, sizeof(from), "%Y%m%d%H%M%S", &tm);
    gmtime_r(&later, &tm);
    strftime(until, sizeof(until), "%Y%m%d%H%M%S", &tm);
    mbedtls_x509write_crt_init(&crt);
    mbedtls_x509write_crt_set_version(&crt, MBEDTLS_X509_CRT_VERSION_3);
    mbedtls_x509write_crt_set_md_alg(&crt, MBEDTLS_MD_SHA256);
    mbedtls_x509write_crt_set_subject_key(&crt, subject);
    mbedtls_x509write_crt_set_issuer_key(&crt, issuer);
    if ((rc = mbedtls_x509write_crt_set_subject_name(&crt, subject_name)) == 0 &&
        (rc = mbedtls_x509write_crt_set_issuer_name(&crt, ROOT_NAME)) == 0 &&
        (rc = mbedtls_x509write_crt_set_serial_raw(&crt, &serial, 1)) == 0 &&
        (rc = mbedtls_x509write_crt_set_validity(&crt, from, until)) == 0 &&
        (rc = basic_constraints(&crt, ca)) == 0 &&
        (rc = mbedtls_x509write_crt_set_subject_key_identifier(&crt)) == 0 &&
        (ca || (rc = mbedtls_x509write_crt_set_key_usage(
                    &crt, MBEDTLS_X509_KU_DIGITAL_SIGNATURE | MBEDTLS_X509_KU_KEY_ENCIPHERMENT)) == 0))
        rc = mbedtls_x509write_crt_pem(&crt, out, size, mbedtls_ctr_drbg_random, drbg);
    mbedtls_x509write_crt_free(&crt);
    return rc;
}

static int make_rsa(mbedtls_pk_context *pk, mbedtls_ctr_drbg_context *drbg)
{
    int rc = mbedtls_pk_setup(pk, mbedtls_pk_info_from_type(MBEDTLS_PK_RSA));
    return rc ? rc : mbedtls_rsa_gen_key(mbedtls_pk_rsa(*pk), mbedtls_ctr_drbg_random, drbg, 2048, 65537);
}

int pair_record_generate(struct pair_record *pr, const uint8_t *device_public_key, size_t len,
                         const char *system_buid)
{
    mbedtls_entropy_context entropy;
    mbedtls_ctr_drbg_context drbg;
    mbedtls_pk_context root, host, device;
    unsigned char *pem = malloc(8192);
    unsigned char *dev = malloc(len + 1);
    char host_id[37];
    int rc = -1, step = 0;
    pr->dict = NULL;
    mbedtls_entropy_init(&entropy);
    mbedtls_ctr_drbg_init(&drbg);
    mbedtls_pk_init(&root);
    mbedtls_pk_init(&host);
    mbedtls_pk_init(&device);
    struct pl *d = pl_dict();
    if (!pem || !dev || !d)
        goto done;
    memcpy(dev, device_public_key, len);
    dev[len] = '\0';
    LOGI(TAG, "generating the pair record (two RSA-2048 keys)");
    if ((rc = mbedtls_ctr_drbg_seed(&drbg, mbedtls_entropy_func, &entropy,
                                    (const unsigned char *)"cp-pair", 7)) != 0 || (++step, 0) ||
        (rc = mbedtls_pk_parse_public_key(&device, dev, len + 1)) != 0 || (++step, 0) ||
        (rc = make_rsa(&root, &drbg)) != 0 || (++step, 0) ||
        (rc = make_rsa(&host, &drbg)) != 0 || (++step, 0) ||
        (rc = make_cert(&root, ROOT_NAME, &root, 1, &drbg, pem, 8192)) != 0 ||
        data_item(d, "RootCertificate", pem) || (++step, 0) ||
        (rc = make_cert(&host, HOST_NAME, &root, 0, &drbg, pem, 8192)) != 0 ||
        data_item(d, "HostCertificate", pem) || (++step, 0) ||
        (rc = make_cert(&device, DEVICE_NAME, &root, 0, &drbg, pem, 8192)) != 0 ||
        data_item(d, "DeviceCertificate", pem) || (++step, 0) ||
        (rc = mbedtls_pk_write_key_pem(&root, pem, 8192)) != 0 || data_item(d, "RootPrivateKey", pem) ||
        (++step, 0) || (rc = mbedtls_pk_write_key_pem(&host, pem, 8192)) != 0 ||
        data_item(d, "HostPrivateKey", pem)) {
        static const char *const steps[] = {"random generator", "device public key", "root key",
                                            "host key", "root certificate", "host certificate",
                                            "device certificate", "root key PEM", "host key PEM"};
        LOGE(TAG, "pair record: %s failed (-0x%04x)", steps[step], (unsigned)-rc);
        rc = -1;
        goto done;
    }
    uuid(&drbg, host_id);
    if (pl_set(d, "HostID", pl_string(host_id)) != 0 ||
        pl_set(d, "SystemBUID", pl_string(system_buid)) != 0) {
        rc = -1;
        goto done;
    }
    pr->dict = d;
    d = NULL;
    rc = 0;
done:
    pl_free(d);
    free(pem);
    free(dev);
    mbedtls_pk_free(&root);
    mbedtls_pk_free(&host);
    mbedtls_pk_free(&device);
    mbedtls_ctr_drbg_free(&drbg);
    mbedtls_entropy_free(&entropy);
    return rc;
}

/* 0 if the record's certificate `name` parses with mbedTLS. */
static int cert_parses(const struct pl *dict, const char *name, const char *path)
{
    const struct pl *c = pl_get_data(dict, name);
    mbedtls_x509_crt crt;
    char *pem;
    int rc = -1;
    if (!c || !c->len || !(pem = malloc(c->len + 1)))
        return -1;
    memcpy(pem, c->data, c->len);
    pem[c->len] = '\0';
    mbedtls_x509_crt_init(&crt);
    rc = mbedtls_x509_crt_parse(&crt, (const unsigned char *)pem, c->len + 1);
    mbedtls_x509_crt_free(&crt);
    free(pem);
    if (rc != 0)
        LOGW(TAG, "pair record: %s does not parse (-0x%04x)", name, (unsigned)-rc);
    return rc ? -1 : 0;
}

int pair_record_load(struct pair_record *pr, const char *path)
{
    FILE *f = fopen(path, "rb");
    pr->dict = NULL;
    if (!f)
        return -1;
    char *buf = malloc(65536);
    size_t n = buf ? fread(buf, 1, 65535, f) : 0;
    fclose(f);
    if (buf && n) {
        buf[n] = '\0';
        pr->dict = pl_from_xml(buf, n);
    }
    free(buf);
    if (pr->dict && (!pl_get_string(pr->dict, "HostID") || !pl_get_data(pr->dict, "RootCertificate") ||
                     !pl_get_data(pr->dict, "RootPrivateKey"))) {
        LOGW(TAG, "the saved pair record is not complete");
        pl_free(pr->dict);
        pr->dict = NULL;
    }
    /* A record from before the certificates had names (TLS cannot load it):
     * dropped, so the phone is paired again. */
    if (pr->dict && cert_parses(pr->dict, "RootCertificate", path) != 0) {
        LOGW(TAG, "pair record not usable for TLS: pairing again");
        pl_free(pr->dict);
        pr->dict = NULL;
    }
    return pr->dict ? 0 : -1;
}

int pair_record_save(const struct pair_record *pr, const char *path)
{
    size_t len;
    char tmp[512];
    char *xml = pl_to_xml(pr->dict, &len);
    if (!xml)
        return -1;
    snprintf(tmp, sizeof(tmp), "%s.new", path);
    FILE *f = fopen(tmp, "wb");
    int ok = f && fwrite(xml, 1, len, f) == len;
    if (f && fclose(f) != 0)
        ok = 0;
    free(xml);
    if (!ok || rename(tmp, path) != 0) {
        LOGE(TAG, "could not write the pair record %s", path);
        remove(tmp);
        return -1;
    }
    return 0;
}

void pair_record_free(struct pair_record *pr)
{
    pl_free(pr->dict);
    pr->dict = NULL;
}

/* ---------------- pairing, session, services ---------------- */

const char *lockdown_pair(struct lockdown *ld, struct pair_record *pr)
{
    static char error[64];
    struct pl *req = request("Pair"), *record = pl_dict(), *options = pl_dict(), *reply;
    static const char *const shared[] = {"DeviceCertificate", "HostCertificate", "RootCertificate",
                                         "HostID", "SystemBUID"};
    if (!req || !record || !options) {
        pl_free(req);
        pl_free(record);
        pl_free(options);
        return "ConnectionFailed";
    }
    for (unsigned i = 0; i < sizeof(shared) / sizeof(shared[0]); i++)
        pl_set(record, shared[i], pl_copy(pl_get(pr->dict, shared[i])));
    pl_set(options, "ExtendedPairingErrors", pl_bool(1));
    pl_set(req, "PairRecord", record);
    pl_set(req, "ProtocolVersion", pl_string(PROTOCOL_VERSION));
    pl_set(req, "PairingOptions", options);
    reply = lockdown_call(ld, req, 30000);
    pl_free(req);
    if (!reply)
        return "ConnectionFailed";
    const char *err = pl_get_string(reply, "Error");
    if (err) {
        snprintf(error, sizeof(error), "%s", err);
        pl_free(reply);
        return error;
    }
    const struct pl *bag = pl_get_data(reply, "EscrowBag");
    if (bag)
        pl_set(pr->dict, "EscrowBag", pl_copy(bag));
    pl_free(reply);
    return NULL;
}

const char *lockdown_start_session(struct lockdown *ld, const struct pair_record *pr)
{
    static char error[64];
    struct pl *req = request("StartSession"), *reply;
    if (!req)
        return "ConnectionFailed";
    pl_set(req, "HostID", pl_string(pl_get_string(pr->dict, "HostID")));
    pl_set(req, "SystemBUID", pl_string(pl_get_string(pr->dict, "SystemBUID")));
    reply = lockdown_call(ld, req, 10000);
    pl_free(req);
    if (!reply)
        return "ConnectionFailed";
    const char *err = pl_get_string(reply, "Error");
    if (err) {
        snprintf(error, sizeof(error), "%s", err);
        pl_free(reply);
        return error;
    }
    const char *sid = pl_get_string(reply, "SessionID");
    snprintf(ld->session_id, sizeof(ld->session_id), "%s", sid ? sid : "");
    int ssl = pl_get_bool(reply, "EnableSessionSSL");
    pl_free(reply);
    LOGD(TAG, "session %s%s", ld->session_id, ssl ? ", TLS" : "");
    if (ssl) {
        const struct pl *cert = pl_get_data(pr->dict, "RootCertificate");
        const struct pl *key = pl_get_data(pr->dict, "RootPrivateKey");
        if (!(ld->tls = tls_stream_start(ld->mux, (const char *)cert->data, cert->len,
                                         (const char *)key->data, key->len, 10000)))
            return "SessionTLSFailed";
    }
    return NULL;
}

int lockdown_start_service(struct lockdown *ld, const char *service, uint16_t *port, int *ssl)
{
    struct pl *req = request("StartService"), *reply;
    int64_t p = 0;
    if (!req)
        return -1;
    pl_set(req, "Service", pl_string(service));
    reply = lockdown_call(ld, req, 10000);
    pl_free(req);
    const char *err = pl_get_string(reply, "Error");
    if (!reply || err || pl_get_int(reply, "Port", &p) != 0 || p <= 0 || p > 65535) {
        LOGE(TAG, "StartService %s: %s", service, err ? err : reply ? "no port" : "no answer");
        pl_free(reply);
        return -1;
    }
    *port = (uint16_t)p;
    *ssl = pl_get_bool(reply, "EnableServiceSSL");
    pl_free(reply);
    return 0;
}
