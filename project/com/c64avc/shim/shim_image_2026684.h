/*
 * shim_image.h for the 2026684-byte image (CIC B1003-500-0947B Build 51; build "Sep 4 2009 13:43:13", no "DSP
 * version =" string, IS_H264_MP_Dec_C64x 1.9.4.25; sha256 03e269e9d380...). What each name is: shim_image.h's
 * 2356132 part. Every value is the 2356132 image's mapped by word alignment of the two images (cross-checked against
 * the 2362232 image's mapped the same way) and checked in the code that uses it (static analysis; no car with this
 * image has run it). Included by shim_image.h only.
 *
 * Unlike the 2010 images, this one keeps its uninitialised data right after its low sections and its section 68 above
 * the main code (0x81f6a1c0..0x81f7e980); nothing in it refers to 0x819c7f18..0x81ec0000, so the blob, .ipchook and
 * the RGB stage keep the 2363004 addresses. The cache functions are found by the register pair they program, not by
 * alignment (their bodies are copies of each other). Its main code section is 0xaa1c0 bytes long.
 */
#ifndef SHIM_IMAGE_2026684_H
#define SHIM_IMAGE_2026684_H

#define SHIM_CAL_TABLE_ADDR        0x81973f80u
#define SHIM_CAL_CINIT_FILE_OFS    0x000f3158u
#define ORIG_CAL_IMPLID            0x00000000u
#define ORIG_CAL_ACTIVATE          0x8196c984u
#define ORIG_CAL_ALLOC             0x8196c9c0u
#define ORIG_CAL_ALGCONTROL        0x8196c97cu
#define ORIG_CAL_DEACTIVATE        0x8196cd70u
#define ORIG_CAL_FREE              0x8196cf04u
#define ORIG_CAL_INIT              0x8196d864u
#define ORIG_CAL_MOVED             0x8196c85cu
#define ORIG_CAL_NUMALLOC          0x8196c854u
#define ORIG_CAL_PROCESS           0x8196db60u
#define ORIG_CAL_CONTROL           0x8196e254u
#define ORIG_CAL_EXT2C             0x8196e5bcu
#define ORIG_CAL_EXT30             0x8196e5f4u
#define SHIM_IDMA2_TABLE_ADDR      0x81973fb4u
#define SHIM_IDMA2_CINIT_FILE_OFS  0x000f3198u
#define ORIG_IDMA2_IMPLID          0x00000000u
#define ORIG_IDMA2_CHANGE          0x8196c7b4u
#define ORIG_IDMA2_GETCNT          0x8196e640u
#define ORIG_IDMA2_GETCHANS        0x8196e684u
#define ORIG_IDMA2_INIT            0x8196e6bcu
#define IMG_DBG_PRINTF             0x81f591a8u
#define IMG_CACHE_WB_RANGE         0x81f65ba0u   /* L2WBAR / L2WWC 0x01844000 / 04 */
#define IMG_CACHE_WBINV_L1D        0x81f64fa0u   /* L1DWIBAR / L1DWIWC 0x01844030 / 34 */
#define IMG_CACHE_INV_L1P          0x81f655a0u   /* L1PIBAR / L1PIWC 0x01844020 / 24 */
#define IMG_HTIME                  0x81983540u
#define IMG_PCI_MASTER_READ        0x81f4c5b8u
#define IMG_PCI_MASTER_WRITE       0x81f4c4c8u
#define IMG_IPC_READ_CALL          0x81ec3074u   /* word 0x0112ab10, file 0x42da8, fetch packet 0x81ec3060 */
#define IMG_IPC_WRITE_CALL         0x81ec3134u   /* word 0x01127510, file 0x42e68, fetch packet 0x81ec3120 */
#define IMG_PCI_EVT1_FXN           0x818d6a30u
#define IMG_PCI_EVT1_ARG           0x818d6a34u
#define IMG_SEM_CREATE             0x81986820u
#define IMG_SEM_PEND               0x819867c0u
#define IMG_SEM_POST               0x81985b20u
#define IMG_HWI_DISABLE            0x819869a0u
#define IMG_HWI_RESTORE            0x819869ccu
#define IMG_CACHE_INV_L2           0x81f64da0u   /* L2IBAR / L2IWC 0x01844018 / 1c */
#define IMG_TSK_CREATE             0x81982400u
#define IMG_TSK_ATTRS_DEFAULT      0x819c5df4u
#define IMG_AVS_BASE_PTS           0x818c15d0u
#define IMG_AVS_BASE_TICK          0x818c15d4u
#define IMG_DSP_MS_TICK            0x819c5dd8u
#define IMG_AVS_MODE               0x818c1614u
#define IMG_AVS_SPEED              0x818c1564u
#define IMG_AVS_LAST_APTS          0x818c6680u
#define IMG_AVS_AUD_ERR            0x818c66b0u
#define IMG_AES_FILL_PCT           0x818d5adcu
#define IMG_TVO_CUR_DISPLAY        0x818d4460u   /* tvo object 0x818d43c8 + 0x98 */
#define IMG_TVO_READY_COUNT        0x818d498cu
#define IMG_MAIN_CODE_END          0x81f6a1c0u
#define VDD_POOL_SEM_PTR           0x818d5200u

#endif
