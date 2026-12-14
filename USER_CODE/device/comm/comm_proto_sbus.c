#include "comm_proto_sbus.h"
#include "Remote_Control.h"
#include "comm_os.h"

#define COMM_SBUS_FRAME_LEN 18U

static comm_parse_ret_t sbus_parse(struct comm_port_t *port, const uint8_t *buf,
                                   uint16_t len, uint16_t *consumed) {
  (void)port;
  if (len < COMM_SBUS_FRAME_LEN) {
    *consumed = 0U;
    return COMM_PARSE_NEED_MORE;
  }

  /* DR16 无固定帧头，校验通道范围与开关枚举，错位时滑 1 字节重同步 */
  if (!Remote_Validate_SBUS_18B(buf)) {
    *consumed = 1U;
    return COMM_PARSE_INVALID;
  }

  Remote_Rx_Commit_SBUS_Source(buf, REMOTE_SRC_SBUS, comm_os_get_ms());
  *consumed = COMM_SBUS_FRAME_LEN;
  return COMM_PARSE_OK;
}

const comm_protocol_t g_proto_sbus = {
    .name = "sbus_dr16",
    .parse = sbus_parse,
    .on_init = NULL,
    .on_timeout = NULL,
};
