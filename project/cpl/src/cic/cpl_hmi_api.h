/* C ABI boundary between the small NOR-flash shim (CPPlugin.so) and the HMI
 * runtime inside libcicplay.so (src/plugin/cpl_hmi.cpp).
 *
 * CPPlugin.so keeps only HmiMain's C++ PluginApp/Parcel/KeyMap glue, early
 * boot hooks (nosvs.on, HMI ProcUnit capture), and a single dlopen/dlsym of
 * cicplay_hmi_bind(). Everything that runs once libcicplay.so is loaded (IBA
 * profiles, display/audio/voice/L1 state machine, key/PTT/Tel/TUI/GPS hooks,
 * HSCT resolver, camera guard, auto-open loop) lives in libcicplay.so on HDD,
 * keeping CPPlugin.so small on tight /mnt/EFS_RO NOR flash. */
#ifndef CPL_HMI_API_H
#define CPL_HMI_API_H

#ifdef __cplusplus
extern "C" {
#endif

#define CPL_HMI_API_VERSION 1

/* Callbacks provided by CPPlugin.so (NOR flash) to libcicplay.so's HMI module. */
typedef struct cpl_hmi_host {
    int version;
    void *app;                   /* opaque bmw::PluginApp* */
    int hmi_tid;                 /* pthread_self() of HmiMain's HMI thread (cpl_create) */
    void *hmi_pu;                /* HMI ProcUnit captured on HMI thread at cpl_create, or 0 */
    unsigned long hmi_pu_fn;     /* IbaCurrentPU address used to capture hmi_pu, or 0 */
    int logs_on;                 /* initial logging state from cpl_create */
    void (*ui)(void *app, unsigned model, const char *text);
    void (*trigger_event)(void *app, unsigned event_id);
    void (*location_activate)(void *app);
} cpl_hmi_host;

/* Operations provided by libcicplay.so's HMI module to CPPlugin.so. */
typedef struct cpl_hmi_ops {
    int version;
    void (*on_connect)(void *app);
    void (*on_disconnect)(void *app);
    void (*on_auto)(void *app);
    void (*on_logs)(void *app, int on);
    void (*on_page_open)(void *app);
    void (*on_keys)(const unsigned *values, unsigned valid);
    void (*on_focus)(int gained, int has_val);
    void (*on_visible)(int vis);
    void (*on_location)(const char *text);
    void (*ao_loop)(volatile int *quit_flag);
    void (*destroy)(void);
} cpl_hmi_ops;

/* Exported by libcicplay.so: binds the HMI module to CPPlugin.so's host callbacks.
 * Returns NULL if host is NULL or host->version != CPL_HMI_API_VERSION. */
const cpl_hmi_ops *cicplay_hmi_bind(const cpl_hmi_host *host);

#ifdef __cplusplus
}
#endif

#endif
