/*
 * shim_image.h for the 2362340-byte image (CIC B1009-500-1023C Build 107, SP-Daten v41 program 9248099A; DSP 4.01,
 * Jun 28 2010, sha256 05f2ae2444e2...). What each name is: shim_image.h's 2356132 part. Every value is the
 * 2363004 image's (shim_image_2363004.h) mapped by word alignment of the two images and checked in the code that uses
 * it (static analysis; no car with this image has run it). Included by shim_image.h only.
 */
#ifndef SHIM_IMAGE_2362340_H
#define SHIM_IMAGE_2362340_H

#define SHIM_CAL_TABLE_ADDR        0x81983b00u
#define SHIM_CAL_CINIT_FILE_OFS    0x00136080u
#define ORIG_CAL_IMPLID            0x00000000u
#define ORIG_CAL_ACTIVATE          0x8197c4e4u
#define ORIG_CAL_ALLOC             0x8197c520u
#define ORIG_CAL_ALGCONTROL        0x8197c4dcu
#define ORIG_CAL_DEACTIVATE        0x8197c8d0u
#define ORIG_CAL_FREE              0x8197ca64u
#define ORIG_CAL_INIT              0x8197d3c4u
#define ORIG_CAL_MOVED             0x8197c3bcu
#define ORIG_CAL_NUMALLOC          0x8197c3b4u
#define ORIG_CAL_PROCESS           0x8197d6c0u
#define ORIG_CAL_CONTROL           0x8197ddb4u
#define ORIG_CAL_EXT2C             0x8197e11cu
#define ORIG_CAL_EXT30             0x8197e154u
#define SHIM_IDMA2_TABLE_ADDR      0x81983b34u
#define SHIM_IDMA2_CINIT_FILE_OFS  0x001360c0u
#define ORIG_IDMA2_IMPLID          0x00000000u
#define ORIG_IDMA2_CHANGE          0x8197c314u
#define ORIG_IDMA2_GETCNT          0x8197e1a0u
#define ORIG_IDMA2_GETCHANS        0x8197e1e4u
#define ORIG_IDMA2_INIT            0x8197e21cu
#define IMG_DBG_PRINTF             0x81f97d20u
#define IMG_CACHE_WB_RANGE         0x81fa7540u
#define IMG_CACHE_WBINV_L1D        0x81fa8040u
#define IMG_CACHE_INV_L1P          0x81fa8140u
#define IMG_HTIME                  0x8199a5c0u
#define IMG_PCI_MASTER_READ        0x81f8cdd8u
#define IMG_PCI_MASTER_WRITE       0x81f8cce8u
#define IMG_IPC_READ_CALL          0x81eed4d4u
#define IMG_IPC_WRITE_CALL         0x81eed594u
#define IMG_PCI_EVT1_FXN           0x8191e750u
#define IMG_PCI_EVT1_ARG           0x8191e754u
#define IMG_SEM_CREATE             0x8199d8a0u
#define IMG_SEM_PEND               0x8199d840u
#define IMG_SEM_POST               0x8199cba0u
#define IMG_HWI_DISABLE            0x8199da20u
#define IMG_HWI_RESTORE            0x8199da4cu
#define IMG_CACHE_INV_L2           0x81fa7440u
#define IMG_TSK_CREATE             0x81999480u
#define IMG_TSK_ATTRS_DEFAULT      0x819dcdf4u
#define IMG_AVS_BASE_PTS           0x81908cd0u
#define IMG_AVS_BASE_TICK          0x81908cd4u
#define IMG_DSP_MS_TICK            0x819dcdd8u
#define IMG_AVS_MODE               0x81908d14u
#define IMG_AVS_SPEED              0x81908c64u
#define IMG_AVS_LAST_APTS          0x8190dd88u
#define IMG_AVS_AUD_ERR            0x8190ddb8u
#define IMG_AES_FILL_PCT           0x8191d5b4u
#define IMG_TVO_CUR_DISPLAY        0x8191bb90u
#define IMG_TVO_READY_COUNT        0x8191c0bcu
#define IMG_MAIN_CODE_END          0x81faca60u
#define VDD_POOL_SEM_PTR           0x8191cdd8u

#endif
