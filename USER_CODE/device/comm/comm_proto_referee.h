#ifndef __COMM_PROTO_REFEREE_H__
#define __COMM_PROTO_REFEREE_H__

#include "comm_core.h"

#ifdef __cplusplus
extern "C" {
#endif

#define COMM_REFEREE_MAX_PAYLOAD 256U

extern const comm_protocol_t g_proto_referee;

/* 共用 0xA5 裁判系统格式流式拆帧器（供 Referee 与 ImageLink 共用） */
comm_parse_ret_t comm_referee_extract_a5(const uint8_t *buf, uint16_t len,
                                         uint16_t max_payload_len,
                                         uint16_t *cmd_id,
                                         const uint8_t **payload,
                                         uint16_t *payload_len,
                                         uint16_t *consumed);

#ifdef __cplusplus
}
#endif

#endif /* __COMM_PROTO_REFEREE_H__ */
