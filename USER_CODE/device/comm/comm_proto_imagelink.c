#include "comm_proto_imagelink.h"
#include "Referee_Unpack.h"
#include "Remote_Control.h"
#include "comm_os.h"
#include "comm_proto_referee.h"

#define COMM_IMAGELINK_RC_SOF0 0xA9U
#define COMM_IMAGELINK_RC_SOF1 0x53U
#define COMM_IMAGELINK_RC_LEN 20U

static comm_parse_ret_t imagelink_parse(struct comm_port_t *port,
                                        const uint8_t *buf, uint16_t len,
                                        uint16_t *consumed) {
  (void)port;
  if (len == 0U) {
    *consumed = 0U;
    return COMM_PARSE_NEED_MORE;
  }

  if (buf[0] == 0xA5U) {
    uint16_t cmd_id = 0U;
    const uint8_t *payload = NULL;
    uint16_t payload_len = 0U;

    comm_parse_ret_t ret =
        comm_referee_extract_a5(buf, len, COMM_REFEREE_MAX_PAYLOAD, &cmd_id,
                                &payload, &payload_len, consumed);
    if (ret == COMM_PARSE_OK) {
      ImageLink_ApplyPayload(cmd_id, payload, payload_len);
    }
    return ret;
  }

  if (buf[0] == COMM_IMAGELINK_RC_SOF0) {
    if (len < 2U) {
      *consumed = 0U;
      return COMM_PARSE_NEED_MORE;
    }
    if (buf[1] != COMM_IMAGELINK_RC_SOF1) {
      *consumed = 1U;
      return COMM_PARSE_INVALID;
    }
    if (len < COMM_IMAGELINK_RC_LEN) {
      *consumed = 0U;
      return COMM_PARSE_NEED_MORE;
    }
    if (!Remote_Validate_SBUS_18B(&buf[2])) {
      *consumed = 2U;
      return COMM_PARSE_INVALID;
    }
    Remote_Rx_Commit_SBUS_Source(&buf[2], REMOTE_SRC_IMAGELINK,
                                 comm_os_get_ms());
    *consumed = COMM_IMAGELINK_RC_LEN;
    return COMM_PARSE_OK;
  }

  *consumed = 1U;
  return COMM_PARSE_INVALID;
}

const comm_protocol_t g_proto_imagelink = {
    .name = "imagelink",
    .parse = imagelink_parse,
    .on_init = NULL,
    .on_timeout = NULL,
};
