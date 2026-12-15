//=====================================================================================
//                                 motor_core[电机框架层]
//      设备/驱动/分组 的注册、匹配(probe)与反馈分发。不含任何具体电机协议。
//=====================================================================================

#include "motor_core.h"
#include "CAN_Driver.h"
#include "DWT.h"
#include <math.h>
#include <string.h>

/*===| 常数级 RX 查找表参数：二级稀疏页表兼顾 O(1) 中断查找与低 DTCMRAM 占用 |===*/
#define MOTOR_DEVICE_MAX 64U
#define MOTOR_CAN_BUS_COUNT 3U
#define MOTOR_CAN_ID_MAX 2048U    /* 标准 11 位 CAN ID 范围 0x000..0x7FF */
#define MOTOR_LUT_PAGE_SHIFT 5U   /* 每页 32 个连续标准 ID */
#define MOTOR_LUT_PAGE_SIZE (1U << MOTOR_LUT_PAGE_SHIFT)
#define MOTOR_LUT_PAGE_COUNT (MOTOR_CAN_ID_MAX >> MOTOR_LUT_PAGE_SHIFT) /* 64 页 */
#define MOTOR_LUT_POOL_MAX 24U    /* 最多缓存 24 个活跃 32-ID 块（768 B） */
#define MOTOR_LUT_EMPTY_DEV 0U    /* 0 表示空槽，1..N 对应 s_device_table[N-1] */

/*===| 全局链表头与查找表：驱动表与设备表 |===*/
static motor_driver_t *s_driver_head = NULL;
static motor_driver_t *s_driver_tail = NULL;
static motor_device_t *s_device_head = NULL;
static motor_device_t *s_device_tail = NULL;

static motor_device_t *s_device_table[MOTOR_DEVICE_MAX];
static int8_t s_rx_dir[MOTOR_CAN_BUS_COUNT][MOTOR_LUT_PAGE_COUNT];
static uint8_t s_rx_pages[MOTOR_LUT_POOL_MAX][MOTOR_LUT_PAGE_SIZE];
static uint8_t s_rx_page_used = 0U;
static uint8_t s_rx_lut_fallback = 0U;

static uint16_t s_driver_count = 0;
static uint16_t s_device_count = 0;

static inline int8_t motor_bus_index(const FDCAN_HandleTypeDef *hfdcan) {
  if (hfdcan == &hfdcan1)
    return 0;
  if (hfdcan == &hfdcan2)
    return 1;
  if (hfdcan == &hfdcan3)
    return 2;
  return -1;
}

/*===| 注册期临界区：表只在初始化阶段被写，用关中断保证链表一致 |===*/
static inline uint32_t motor_enter_critical(void) {
  uint32_t primask = __get_PRIMASK();
  __disable_irq();
  return primask;
}

static inline void motor_exit_critical(uint32_t primask) {
  if (primask == 0U)
    __enable_irq();
}

int motor_driver_register(motor_driver_t *drv) {
  if (drv == NULL || drv->name == NULL || drv->ops == NULL)
    return -1;
  if (drv->type_id == 0U)
    return -1;

  uint32_t primask = motor_enter_critical();
  drv->next = NULL;
  if (s_driver_tail == NULL) {
    s_driver_head = drv;
    s_driver_tail = drv;
  } else {
    s_driver_tail->next = drv;
    s_driver_tail = drv;
  }
  s_driver_count++;
  motor_exit_critical(primask);

  return 0;
}

int motor_device_register(motor_device_t *dev, uint16_t count) {
  if (dev == NULL || count == 0U)
    return -1;

  uint32_t primask = motor_enter_critical();
  for (uint16_t i = 0; i < count; i++) {
    motor_device_t *d = &dev[i];

    if (d->type_id == 0U)
      continue;
    if (s_device_count >= MOTOR_DEVICE_MAX) {
      motor_exit_critical(primask);
      return -1;
    }

    /* 框架只填"框架自己的"字段；group/上下限/通道/上下文分别由
       motor_init.c 的声明与型号表、驱动 probe 负责 */
    d->ops = NULL;
    d->driver = NULL;
    d->ctx = NULL;
    d->channel = -1;
    /* 上电默认失能：应用显式调用 motor_enable(_all) 才算使能，
       恢复流程也不会在此之前把电机拉起来（对应老工程的 Robo_Enable 门控） */
    d->enabled = 0U;
    d->index = (uint8_t)s_device_count;
    d->output = 0.0f;
    d->feedback_count = 0U;
    d->feedback_cycle = 0U;
    d->online_rx_ping = 0U;
    d->next = NULL;

    if (s_device_tail == NULL) {
      s_device_head = d;
      s_device_tail = d;
    } else {
      s_device_tail->next = d;
      s_device_tail = d;
    }
    s_device_table[s_device_count] = d;
    s_device_count++;
  }
  motor_exit_critical(primask);

  return 0;
}

void motor_rx_lut_rebuild(void) {
  uint32_t primask = motor_enter_critical();
  memset(s_rx_dir, -1, sizeof(s_rx_dir));
  s_rx_page_used = 0U;
  s_rx_lut_fallback = 0U;

  for (motor_device_t *dev = s_device_head; dev != NULL; dev = dev->next) {
    if (dev->ops == NULL || dev->ops->storage_data == NULL)
      continue;

    int8_t bus = motor_bus_index(dev->hfdcan);
    if (bus < 0 || dev->rx_id >= MOTOR_CAN_ID_MAX ||
        dev->index >= MOTOR_DEVICE_MAX) {
      s_rx_lut_fallback = 1U;
      continue;
    }

    uint16_t page_idx = dev->rx_id >> MOTOR_LUT_PAGE_SHIFT;
    uint16_t offset = dev->rx_id & (MOTOR_LUT_PAGE_SIZE - 1U);
    int8_t page_slot = s_rx_dir[bus][page_idx];
    if (page_slot < 0) {
      if (s_rx_page_used >= MOTOR_LUT_POOL_MAX) {
        s_rx_lut_fallback = 1U;
        continue;
      }
      page_slot = (int8_t)s_rx_page_used++;
      memset(s_rx_pages[(uint8_t)page_slot], 0, sizeof(s_rx_pages[0]));
      s_rx_dir[bus][page_idx] = page_slot;
    }

    if (s_rx_pages[(uint8_t)page_slot][offset] != MOTOR_LUT_EMPTY_DEV) {
      /* 同一 (总线, rx_id) 出现多设备时保留链式兜底路径，避免丢帧 */
      s_rx_lut_fallback = 1U;
      continue;
    }
    s_rx_pages[(uint8_t)page_slot][offset] = (uint8_t)(dev->index + 1U);
  }
  motor_exit_critical(primask);
}

int motor_driver_match(void) {
  int matched = 0;

  for (motor_device_t *dev = s_device_head; dev != NULL; dev = dev->next) {
    for (motor_driver_t *drv = s_driver_head; drv != NULL; drv = drv->next) {
      if (drv->type_id != dev->type_id)
        continue;

      /* 1. 已经 probe 过的设备只重新绑定，不重复执行 probe：
            probe 会分配上下文，重复执行会造成上下文泄漏与参数被覆盖 */
      if (dev->ops != NULL) {
        dev->driver = drv;
        matched++;
        break;
      }

      /* 2. 先绑定，再 probe：probe 里要读 dev->driver 的默认上下限 */
      dev->ops = drv->ops;
      dev->driver = drv;

      if (drv->probe != NULL && drv->probe(dev) != 0) {
        /* 驱动拒绝该设备：回滚，保持未匹配 */
        dev->ops = NULL;
        dev->driver = NULL;
        dev->ctx = NULL;
        dev->channel = -1;
        break;
      }

      /* 3. 具体型号参数由 motor_init.c 的型号表随后覆盖 */
      matched++;
      break;
    }
  }

  motor_rx_lut_rebuild();
  return matched;
}

motor_device_t *motor_device_get(uint16_t idx) {
  if (idx >= s_device_count)
    return NULL;
  return s_device_table[idx];
}

motor_device_t *motor_find_by_name(const char *name) {
  if (name == NULL)
    return NULL;

  for (motor_device_t *dev = s_device_head; dev != NULL; dev = dev->next) {
    const char *a = dev->name;
    const char *b = name;
    if (a == NULL)
      continue;
    while (*a != '\0' && *a == *b) {
      a++;
      b++;
    }
    if (*a == '\0' && *b == '\0')
      return dev;
  }

  return NULL;
}

motor_device_t *motor_find_by_tx_id(FDCAN_HandleTypeDef *hfdcan, uint16_t tx_id) {
  if (hfdcan == NULL)
    return NULL;
  for (motor_device_t *dev = s_device_head; dev != NULL; dev = dev->next) {
    if (dev->hfdcan == hfdcan && dev->tx_id == tx_id)
      return dev;
  }
  return NULL;
}

int motor_set_zero_offset(motor_device_t *dev, float zero_offset_rad) {
  if (dev == NULL || !isfinite(zero_offset_rad))
    return -1;
  /* 反馈由 CAN 中断更新，修改零点与重算反馈必须在同一个临界区完成。 */
  uint32_t primask = motor_enter_critical();
  dev->data.Zero_Offset_Rad = zero_offset_rad;
  if (dev->data.Position_Initialized != 0U)
    motor_store_position(&dev->data, dev->data.Raw_Angle_Rad,
                         dev->data.Raw_Total_Angle_Rad);
  motor_exit_critical(primask);
  return 0;
}

int motor_set_current_zero(motor_device_t *dev) {
  if (dev == NULL)
    return -1;
  uint32_t primask = motor_enter_critical();
  int result = -1;
  if (dev->data.Position_Initialized != 0U)
    result = motor_set_zero_offset(dev, dev->data.Raw_Total_Angle_Rad);
  motor_exit_critical(primask);
  return result;
}

static inline int motor_deliver_rx(motor_device_t *dev, const uint8_t *data) {
  if (dev == NULL || dev->ops == NULL || dev->ops->storage_data == NULL)
    return -1;

  /* 同总线 rx_id 唯一：由驱动 storage_data 校验载荷并返回 0（有效）或 -1（忽略）；
     If_Online 由驱动按协议置位，框架不覆盖，也仅在成功解码时推进计数。 */
  uint32_t rx_cycle = DWT->CYCCNT;
  if (dev->ops->storage_data(dev, data) != 0)
    return -1;
  dev->feedback_cycle = rx_cycle;
  dev->feedback_count++;
  if (dev->data.If_Online != 0U)
    dev->online_rx_ping = 1U;
  return 0;
}

int motor_receive(FDCAN_HandleTypeDef *hfdcan, uint16_t id,
                  const uint8_t *data) {
  if (hfdcan == NULL || data == NULL)
    return -1;

  int8_t bus = motor_bus_index(hfdcan);
  if (bus >= 0 && id < MOTOR_CAN_ID_MAX) {
    int8_t page_slot = s_rx_dir[bus][id >> MOTOR_LUT_PAGE_SHIFT];
    if (page_slot >= 0) {
      uint8_t dev_slot =
          s_rx_pages[(uint8_t)page_slot][id & (MOTOR_LUT_PAGE_SIZE - 1U)];
      if (dev_slot != MOTOR_LUT_EMPTY_DEV) {
        return motor_deliver_rx(s_device_table[dev_slot - 1U], data);
      }
    }
  }

  if (s_rx_lut_fallback == 0U)
    return -1;

  for (motor_device_t *dev = s_device_head; dev != NULL; dev = dev->next) {
    if (dev->hfdcan != hfdcan || dev->rx_id != id)
      continue;
    if (motor_deliver_rx(dev, data) == 0)
      return 0;
  }

  return -1;
}

uint16_t motor_driver_count(void) { return s_driver_count; }

uint16_t motor_device_count(void) { return s_device_count; }

void Get_TotalAngle_Speed(motor_data_t *data, float K) {
  if (data == NULL)
    return;

  float dt = DWT_GetDeltaT(&data->Total_Angle_DWT_Count);
  if (dt <= 0.0f)
    return;

  float speed =
      (data->Total_Angle_Rad - data->Total_Angle_Last_Rad) / dt;

  data->Total_Angle_Speed_RPM_Last = data->Estimated_Velocity_RadS * RAD_S_TO_RPM;
  data->Estimated_Velocity_RadS =
      K * speed + (1.0f - K) * data->Estimated_Velocity_RadS;

  data->Total_Angle_Last_Rad = data->Total_Angle_Rad;
  motor_update_debug_units(data);
}
