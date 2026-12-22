/*
 * The XDAIS IALG / IDMA2 / XDM 0.9 IVIDDEC types the shim needs, written out here (no TI XDAIS headers
 * in this tree). Layouts match TI's public XDAIS definitions as verified against vdd:
 *   - IALG_MemRec is 20 bytes {size, alignment, space, attrs, base} (vddAllocAlgMem walks 20-byte records);
 *   - the vdd -> CAL table cal_viddec_fxns (0x81983400) is 13 words: implementationId + 12 functions,
 *     in IALG_Fxns order followed by IVIDDEC process/control and two Ittiam extras;
 *   - IDMA2_Fxns (0x81983434) is 5 words: implementationId + 4 functions.
 * Only 32-bit scalars and pointers in prototypes (COFF ABI: no structs by value, no long).
 */
#ifndef XDAIS_MIN_H
#define XDAIS_MIN_H

#include <stdint.h>

#define IALG_EOK    0
#define IALG_EFAIL  (-1)

/* IALG_MemSpace */
#define IALG_DARAM0   0
#define IALG_DARAM1   1
#define IALG_SARAM0   2
#define IALG_SARAM1   3
#define IALG_DARAM2   4
#define IALG_SARAM2   5
#define IALG_ESDATA   0x10
#define IALG_EXTERNAL 0x11

/* IALG_MemAttrs */
#define IALG_SCRATCH   0
#define IALG_PERSIST   1
#define IALG_WRITEONCE 2

typedef struct IALG_MemRec {
    uint32_t size;
    int32_t  alignment;
    int32_t  space;
    int32_t  attrs;
    void    *base;
} IALG_MemRec;

struct IALG_Fxns;
/* An algorithm instance: its first word is its fxns pointer (XDAIS rule; vdd stores it). */
typedef struct IALG_Obj { struct IALG_Fxns *fxns; } IALG_Obj;
typedef IALG_Obj *IALG_Handle;

/* XDM 0.9 XDM_BufDesc ({bufs, numBufs = 1, bufSizes}) */
typedef struct XDM_BufDesc {
    uint8_t **bufs;
    int32_t   numBufs;
    int32_t  *bufSizes;
} XDM_BufDesc;

/* The 13-word table at cal_viddec_fxns, slot by slot. */
typedef struct IALG_Fxns {
    void *implementationId;                                                         /* +0x00 */
    void    (*algActivate)(IALG_Handle h);                                          /* +0x04 */
    int32_t (*algAlloc)(const void *params, struct IALG_Fxns **parent, IALG_MemRec *memTab); /* +0x08 */
    int32_t (*algControl)(IALG_Handle h, int32_t cmd, void *status);                /* +0x0c */
    void    (*algDeactivate)(IALG_Handle h);                                        /* +0x10 */
    int32_t (*algFree)(IALG_Handle h, IALG_MemRec *memTab);                         /* +0x14 */
    int32_t (*algInit)(IALG_Handle h, const IALG_MemRec *memTab, IALG_Handle parent,
                       const void *params);                                         /* +0x18 */
    void    (*algMoved)(IALG_Handle h, const IALG_MemRec *memTab, IALG_Handle parent,
                        const void *params);                                        /* +0x1c */
    int32_t (*algNumAlloc)(void);                                                   /* +0x20 */
    int32_t (*process)(IALG_Handle h, XDM_BufDesc *inBufs, XDM_BufDesc *outBufs,
                       void *inArgs, void *outArgs);                                /* +0x24 */
    int32_t (*control)(IALG_Handle h, int32_t cmd, void *dynParams, void *status);  /* +0x28 */
    /* Ittiam extras: signatures not traced. Forwarded with 6 word arguments (A4..B8). */
    int32_t (*ext2c)(uint32_t, uint32_t, uint32_t, uint32_t, uint32_t, uint32_t);   /* +0x2c */
    int32_t (*ext30)(uint32_t, uint32_t, uint32_t, uint32_t, uint32_t, uint32_t);   /* +0x30, inferred getVersion */
} IALG_Fxns;

/* IDMA2_ChannelRec is 8 bytes (initIDMA mallocs count x 8) */
typedef struct IDMA2_ChannelRec {
    void   *handle;
    int32_t queueId;
} IDMA2_ChannelRec;

typedef struct IDMA2_Fxns {
    void *implementationId;                                                         /* +0x00 */
    void     (*dmaChangeChannels)(IALG_Handle h, IDMA2_ChannelRec *recs);           /* +0x04 */
    uint32_t (*dmaGetChannelCnt)(void);                                             /* +0x08 */
    uint32_t (*dmaGetChannels)(IALG_Handle h, IDMA2_ChannelRec *recs);              /* +0x0c */
    int32_t  (*dmaInit)(IALG_Handle h, IDMA2_ChannelRec *recs);                     /* +0x10 */
} IDMA2_Fxns;

#endif
