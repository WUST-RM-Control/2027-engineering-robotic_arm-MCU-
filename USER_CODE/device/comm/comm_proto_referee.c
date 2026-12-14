#include "comm_proto_referee.h"
#include "CRC8_CRC16.h"
#include "Referee_Unpack.h"

#define COMM_A5_SOF 0xA5U
#define COMM_A5_OVERHEAD (LEN_HEADER + LEN_CMDID + LEN_TAIL)

comm_parse_ret_t comm_referee_extract_a5(const uint8_t *buf, uint16_t len,
                                         uint16_t max_payload_len,
                                         uint16_t *cmd_id,
                                         const uint8_t **payload,
                                         uint16_t *payload_len,
                                         uint16_t *consumed) {
  if (len == 0U) {
    *consumed = 0U;
    return COMM_PARSE_NEED_MORE;
  }
  if (buf[0] != COMM_A5_SOF) {
    *consumed = 1U;
    return COMM_PARSE_INVALID;
  }
  if (len < LEN_HEADER) {
    *consumed = 0U;
    return COMM_PARSE_NEED_MORE;
  }
  if (verify_CRC8_check_sum((uint8_t *)buf, LEN_HEADER) != TRUE) {
    *consumed = 1U;
    return COMM_PARSE_INVALID;
  }

  /* 修正旧版仅读 1 字节长度的截断 Bug：小端 16 位读取 Data_Length */
  uint16_t data_len =
      (uint16_t)buf[DATA_LENGTH] | ((uint16_t)buf[DATA_LENGTH + 1U] << 8);
  if (data_len > max_payload_len) {
    *consumed = 1U;
    return COMM_PARSE_INVALID;
  }

  uint16_t total_len = (uint16_t)(COMM_A5_OVERHEAD + data_len);
  if (len < total_len) {
    *consumed = 0U;
    return COMM_PARSE_NEED_MORE;
  }
  if (verify_CRC16_check_sum((uint8_t *)buf, total_len) != TRUE) {
    *consumed = 1U;
    return COMM_PARSE_INVALID;
  }

  *cmd_id =
      (uint16_t)buf[CMD_ID_Offset] | ((uint16_t)buf[CMD_ID_Offset + 1U] << 8);
  *payload = &buf[DATA_Offset];
  *payload_len = data_len;
  *consumed = total_len;
  return COMM_PARSE_OK;
}

static comm_parse_ret_t referee_parse(struct comm_port_t *port,
                                      const uint8_t *buf, uint16_t len,
                                      uint16_t *consumed) {
  (void)port;
  uint16_t cmd_id = 0U;
  const uint8_t *payload = NULL;
  uint16_t payload_len = 0U;

  comm_parse_ret_t ret =
      comm_referee_extract_a5(buf, len, COMM_REFEREE_MAX_PAYLOAD, &cmd_id,
                              &payload, &payload_len, consumed);
  if (ret == COMM_PARSE_OK) {
    Referee_ApplyPayload(cmd_id, payload, payload_len);
  }
  return ret;
}

const comm_protocol_t g_proto_referee = {
    .name = "referee_0xa5",
    .parse = referee_parse,
    .on_init = NULL,
    .on_timeout = NULL,
};
