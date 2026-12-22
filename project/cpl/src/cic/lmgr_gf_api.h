/* The CIC's layermanager client and libgf calls, as l1_layer.c uses them. No GF or layermanager headers exist in
 * the SDK; prototypes and lp_surface_info layout match the CIC's libgf.so.1 and layermanager client. Both libraries
 * are dlopen'd, so nothing here is linked. */
#ifndef CIC_LMGR_GF_API_H
#define CIC_LMGR_GF_API_H

#include <stddef.h>

/* libgf.so.1 (argument order as HmiMain calls them and libgf's bodies read them). */
typedef void *gf_handle;
typedef int (*gf_dev_attach_fn)(gf_handle *dev, const char *name, void *info);
typedef void (*gf_surface_get_info_fn)(gf_handle surf, void *info); /* 0x12d00 sets no return value */
typedef void (*gf_surface_free_fn)(gf_handle surf);

/* HmiMain's import, wrapped by l1_layer.c (layermanager client). */
typedef int (*lmgr_show_fn)(int *cids, int n, int display);
/* The client keeps one connection per thread; a thread without one gets 4 from every call (0 connected). */
typedef int (*lmgr_connect_fn)(void);
/* A displayable's opacity, 0..255; kept by the server while it is in no list. */
typedef int (*lmgr_opacity_fn)(int cid, unsigned opacity, int display);

/* Hardware layer L1 (gf 6) and the capture unit (l1_layer.c). Prototypes follow the CIC's libgf.so.1 ABI
 * (gf_layer_set_brightness .. _hue are void setters that store the value and set a dirty bit). */
typedef int (*gf_display_attach_fn)(gf_handle *disp, gf_handle dev, int index, void *info);
typedef int (*gf_layer_attach_fn)(gf_handle *layer, gf_handle disp, int index, unsigned flags);
typedef void (*gf_layer_set_surfaces_fn)(gf_handle layer, gf_handle *surfaces, int n);
typedef void (*gf_layer_viewport_fn)(gf_handle layer, int x1, int y1, int x2, int y2);
typedef void (*gf_layer_fn)(gf_handle layer);                      /* gf_layer_enable / _disable */
typedef void (*gf_layer_int_fn)(gf_handle layer, int v);           /* brightness, contrast, saturation, hue */
typedef void (*gf_layer_set_blending_fn)(gf_handle layer, const void *alpha);   /* gf_alpha_t, 36 bytes read */
typedef int (*gf_layer_update_fn)(gf_handle layer, unsigned flags);
typedef int (*gf_surface_create_layer_fn)(gf_handle *surf, gf_handle *layers, int nlayers, int surface_index,
                                          int w, int h, unsigned format, void *palette, unsigned flags);
typedef int (*gf_dev_select_zone_fn)(gf_handle dev, int zone);
typedef int (*gf_dev_get_meminfo_fn)(gf_handle dev, void *info);
typedef int (*gf_vcap_attach_fn)(gf_handle *vcap, gf_handle dev, int unit, unsigned flags);
typedef void (*gf_vcap_bind_to_layer_fn)(gf_handle vcap, gf_handle layer);
typedef int (*gf_vcap_update_fn)(gf_handle vcap, unsigned flags);

/* gf_surface_info_t (libgf gf_surface_get_info 0x12d00; layermanager CScreenShot 0x804948e):
 *   +0 sid  +4 w  +8 h  +12 GF format  +16 stride  +20 vaddr  +24 paddr (64-bit)
 *   +32/+36 palette  +40 flags; 68 bytes read, the rest is room. */
typedef struct {
    unsigned sid;
    unsigned w, h;
    unsigned format;
    unsigned stride;
    unsigned char *vaddr;
    unsigned paddr_lo;
    unsigned paddr_hi;
    unsigned pal_ncolors;
    void *pal_colors;
    unsigned flags;
    unsigned rest[6];
    unsigned spare[16];
} lp_surface_info;

#if defined(__QNXNTO__)
typedef char lp_check_stride[offsetof(lp_surface_info, stride) == 16 ? 1 : -1];
typedef char lp_check_vaddr[offsetof(lp_surface_info, vaddr) == 20 ? 1 : -1];
typedef char lp_check_paddr[offsetof(lp_surface_info, paddr_lo) == 24 ? 1 : -1];
typedef char lp_check_flags[offsetof(lp_surface_info, flags) == 40 ? 1 : -1];
#endif

#endif
