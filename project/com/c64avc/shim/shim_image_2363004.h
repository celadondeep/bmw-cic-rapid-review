/*
 * shim_image.h for the 2363004-byte image (C1A / B1107-501-1121A, CIC M11222A; DSP 4.05, sha256 f8a1d45b887a...). What each
 * name is: shim_image.h's 2356132 part. Values derived by static analysis.
 * Included by shim_image.h only.
 */
#ifndef SHIM_IMAGE_2363004_H
#define SHIM_IMAGE_2363004_H

#define SHIM_CAL_TABLE_ADDR        0x81983ba0u
#define SHIM_CAL_CINIT_FILE_OFS    0x001362f0u
#define ORIG_CAL_IMPLID            0x00000000u
#define ORIG_CAL_ACTIVATE          0x8197c584u
#define ORIG_CAL_ALLOC             0x8197c5c0u
#define ORIG_CAL_ALGCONTROL        0x8197c57cu
#define ORIG_CAL_DEACTIVATE        0x8197c970u
#define ORIG_CAL_FREE              0x8197cb04u
#define ORIG_CAL_INIT              0x8197d464u
#define ORIG_CAL_MOVED             0x8197c45cu
#define ORIG_CAL_NUMALLOC          0x8197c454u
#define ORIG_CAL_PROCESS           0x8197d760u
#define ORIG_CAL_CONTROL           0x8197de54u
#define ORIG_CAL_EXT2C             0x8197e1bcu
#define ORIG_CAL_EXT30             0x8197e1f4u
#define SHIM_IDMA2_TABLE_ADDR      0x81983bd4u
#define SHIM_IDMA2_CINIT_FILE_OFS  0x00136330u
#define ORIG_IDMA2_IMPLID          0x00000000u
#define ORIG_IDMA2_CHANGE          0x8197c3b4u
#define ORIG_IDMA2_GETCNT          0x8197e240u
#define ORIG_IDMA2_GETCHANS        0x8197e284u
#define ORIG_IDMA2_INIT            0x8197e2bcu
#define IMG_DBG_PRINTF             0x81f97f80u
#define IMG_CACHE_WB_RANGE         0x81fa77a0u
#define IMG_CACHE_WBINV_L1D        0x81fa82a0u
#define IMG_CACHE_INV_L1P          0x81fa83a0u
#define IMG_HTIME                  0x8199a640u
#define IMG_PCI_MASTER_READ        0x81f8d038u
#define IMG_PCI_MASTER_WRITE       0x81f8cf48u
#define IMG_IPC_READ_CALL          0x81eed4d4u
#define IMG_IPC_WRITE_CALL         0x81eed594u
#define IMG_PCI_EVT1_FXN           0x8191e7d0u
#define IMG_PCI_EVT1_ARG           0x8191e7d4u
#define IMG_SEM_CREATE             0x8199d920u
#define IMG_SEM_PEND               0x8199d8c0u
#define IMG_SEM_POST               0x8199cc20u
#define IMG_HWI_DISABLE            0x8199daa0u
#define IMG_HWI_RESTORE            0x8199daccu
#define IMG_CACHE_INV_L2           0x81fa76a0u
#define IMG_TSK_CREATE             0x81999500u
#define IMG_TSK_ATTRS_DEFAULT      0x819dcdf4u
#define IMG_AVS_BASE_PTS           0x81908d50u
#define IMG_AVS_BASE_TICK          0x81908d54u
#define IMG_DSP_MS_TICK            0x819dcdd8u
#define IMG_AVS_MODE               0x81908d94u
#define IMG_AVS_SPEED              0x81908ce4u
#define IMG_AVS_LAST_APTS          0x8190de08u
#define IMG_AVS_AUD_ERR            0x8190de38u
#define IMG_AES_FILL_PCT           0x8191d634u
#define IMG_TVO_CUR_DISPLAY        0x8191bc10u
#define IMG_TVO_READY_COUNT        0x8191c13cu
#define IMG_MAIN_CODE_END          0x81faccc0u
#define VDD_POOL_SEM_PTR           0x8191ce58u

#endif
