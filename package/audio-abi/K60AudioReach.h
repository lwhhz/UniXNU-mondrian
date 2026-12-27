/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/* Copyright (c) 2026, UniXNU contributors. */
/* AudioReach APM / GPR packet encoder for K60 (mondrian / SM8475).
 * Derived from UniXNU-sheng ShengAudioReach.{h,c}; defaults speaker sink to
 * TERTIARY MI2S/TDM (intf_idx = 2, GPIO121..124) on SD1 (GPIO124 = dout). */
#ifndef K60_AUDIOREACH_H
#define K60_AUDIOREACH_H
#include <stdint.h>
#ifdef __cplusplus
extern "C" {
#endif

#define AR_APM_IID 1u
#define AR_OP_GRAPH_OPEN 0x01001000u
#define AR_OP_GRAPH_PREPARE 0x01001001u
#define AR_OP_GRAPH_START 0x01001002u
#define AR_OP_GRAPH_STOP 0x01001003u
#define AR_OP_GRAPH_CLOSE 0x01001004u
#define AR_OP_SET_CFG 0x01001006u
#define AR_OP_MEM_MAP 0x0100100Cu
#define AR_OP_MEM_UNMAP 0x0100100Du
#define AR_OP_MEM_MAP_DONE 0x02001001u
#define AR_OP_WRITE 0x0400100Au
#define AR_OP_WRITE_DONE 0x05001004u
#define AR_OP_READ 0x0400100Bu
#define AR_OP_READ_DONE 0x05001005u
#define AR_OP_EOS_RENDERED 0x05001001u

#define AR_MOD_WR_SHMEM 0x07001000u
#define AR_MOD_RD_SHMEM 0x07001001u
#define AR_MOD_PCM_CNV 0x07001003u
#define AR_MOD_PCM_ENC 0x07001004u
#define AR_MOD_PCM_DEC 0x07001005u
#define AR_MOD_I2S_SINK 0x0700100Au

#define AR_SG_PLAY 0x4001u
#define AR_SG_SPEAKER 0x4005u
#define AR_IID_PLAY_SHMEM 0x6001u
#define AR_IID_PLAY_DEC 0x6002u
#define AR_IID_PLAY_CNV 0x6003u
#define AR_IID_SPEAKER_I2S 0x6051u

/* LPAIF I2S interface indices (linux/sound/soc/qcom/qdsp6/audioreach.h). */
#define AR_LPAIF 0u
#define AR_I2S_PRIMARY 0u
#define AR_I2S_SECONDARY 1u
#define AR_I2S_TERTIARY 2u
#define AR_I2S_SD0 1u
#define AR_I2S_SD1 2u
#define AR_I2S_WS_EXTERNAL 0u
#define AR_I2S_WS_INTERNAL 1u

typedef struct {
    uint32_t rate;
    uint16_t bits;
    uint16_t channels;
} ArFormat;

uint32_t ar_open_speaker_device(uint8_t *out, uint32_t capacity, uint32_t port, uint32_t token);
uint32_t ar_config_speaker_device_ex(uint8_t *out, uint32_t capacity, uint32_t port, uint32_t token,
                                     const ArFormat *f, uint32_t lpaif, uint32_t intf_idx,
                                     uint16_t sd_line, uint16_t ws_src);
uint32_t ar_config_speaker_device(uint8_t *out, uint32_t capacity, uint32_t port, uint32_t token, const ArFormat *f);
uint32_t ar_open_playback_stream(uint8_t *out, uint32_t capacity, uint32_t port, uint32_t token);
uint32_t ar_config_playback_stream(uint8_t *out, uint32_t capacity, uint32_t port, uint32_t token, const ArFormat *f);
uint32_t ar_config_playback_shmem(uint8_t *out, uint32_t capacity, uint32_t port, uint32_t token, const ArFormat *f);
uint32_t ar_graph_command(uint8_t *out, uint32_t capacity, uint32_t port, uint32_t token, uint32_t opcode, uint32_t sg);
uint32_t ar_map(uint8_t *out, uint32_t capacity, uint32_t port, uint32_t token, uint64_t address, uint32_t bytes);
uint32_t ar_unmap(uint8_t *out, uint32_t capacity, uint32_t port, uint32_t token, uint32_t handle);
uint32_t ar_write(uint8_t *out, uint32_t capacity, uint32_t port, uint32_t token, uint64_t address, uint32_t handle, uint32_t bytes);

typedef struct {
    uint32_t opcode, token, src_port;
    uint32_t result_opcode, status;
    uint32_t handle;
    uint64_t address;
    uint32_t data_bytes, offset;
} ArAnswer;
enum {ArUnknown = 0, ArBasicResult = 1, ArMapped = 2, ArWriteDone = 3, ArReadDone = 4, ArFrameworkState = 5, ArBad = -1};
int ar_parse(const uint8_t *in, uint32_t length, ArAnswer *a);

#ifdef __cplusplus
}
#endif
#endif
