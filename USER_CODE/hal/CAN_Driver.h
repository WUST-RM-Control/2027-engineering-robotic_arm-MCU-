#ifndef __CAN_Driver__
#define __CAN_Driver__

#include "main.h"
#include "osal.h"
#include <stdint.h>

/*===| CAN_TX 任务通知位与冷却退避周期（供 application/sys_tasks 使用） |===*/
#define CAN_FLAG_TX_WAKEUP 0x01U
#define CAN_FLAG_BUS_RECOVER 0x02U
#define CAN_RECOVER_POLL_MS 5U

/*===| 通用 CAN RX 分发回调签名（供上层注册电机、超电、外置 IMU 等解包器） |===*/
typedef void (*can_rx_handler_t)(FDCAN_HandleTypeDef *hfdcan, uint16_t std_id,
                                 const uint8_t *data, void *user_ctx);

/*===| 发送队列元素：一帧 CAN 报文 |===*/
typedef struct {
  uint16_t id;
  uint8_t data[8];
} can_tx_msg_t;

/*===| 单条 FDCAN 总线运行时诊断计数（用于调试器观察与故障定位） |===*/
typedef struct {
  volatile uint32_t tx_enqueue_count;   /* 成功入软件发送队列次数 */
  volatile uint32_t tx_overwrite_count; /* 软件队列满覆盖最旧帧次数 */
  volatile uint32_t tx_sent_count;      /* 成功写入硬件 TX FIFO 次数 */
  volatile uint32_t tx_hw_fail_count;   /* 硬件 TX FIFO 写入失败次数 */
  volatile uint32_t rx_frame_count;     /* RX FIFO0 成功读取帧数 */
  volatile uint32_t rx_lost_count;      /* RX FIFO0 溢出丢帧次数（RF0L） */
  volatile uint32_t err_warning_count;  /* Error Warning 次数（EW） */
  volatile uint32_t err_passive_count;  /* Error Passive 次数（EP） */
  volatile uint32_t bus_off_count;      /* 进入 Bus-Off 次数（BO=1） */
  volatile uint32_t ara_count;          /* 访问保留地址次数（ARA） */
  volatile uint32_t mraf_count;         /* Message RAM 访问失败次数（MRAF） */
  volatile uint32_t wdg_count;          /* Message RAM 看门狗次数（WDI） */
  volatile uint32_t elo_count;          /* 错误记录计数器溢出次数（ELO） */
  volatile uint32_t proto_err_count;    /* 仲裁/数据协议错误次数（PEA/PED） */
  volatile uint32_t recover_req_count;  /* 请求单总线恢复次数 */
  volatile uint32_t recover_ok_count;   /* 单总线恢复成功次数 */
  volatile uint32_t recover_fail_count; /* 单总线恢复失败次数 */
  volatile uint32_t last_error_code;    /* 最近一次 HAL ErrorCode 快照 */
  volatile uint32_t last_psr;           /* 最近一次 FDCAN_PSR 寄存器快照 */
  volatile uint32_t last_ecr;           /* 最近一次 FDCAN_ECR 寄存器快照 */
  volatile uint8_t tec;                 /* 最近一次发送错误计数 TEC */
  volatile uint8_t rec;                 /* 最近一次接收错误计数 REC */
  volatile uint8_t bus_off_active;      /* 最近观测到的 Bus-Off 状态 */
  volatile uint8_t recover_pending;     /* 当前是否有待执行恢复请求 */
} can_bus_diag_t;

extern can_bus_diag_t g_can_bus_diag[3];

void CAN_Init(void);

/*===| 非阻塞发送：入队即返回；队列满时覆盖最旧帧 |===*/
void CAN_Send_Data(FDCAN_HandleTypeDef *hfdcan, uint16_t ID, uint8_t *TX_Data);

void CAN_Filter_Init(FDCAN_HandleTypeDef *hfdcan);

/*===| 单条 CAN 总线恢复接口：仅在任务/初始化上下文阻塞复位该路外设；
        若在 ISR 中调用，自动转为置位恢复请求并唤醒 CAN_TX_Task
        @return 0 = 恢复成功，1 = 冷却中或已转异步调度，-1 = 参数/HAL 失败 |===*/
int CAN_Recover_Bus(FDCAN_HandleTypeDef *hfdcan);

/*===| ISR 安全回调辅助：由 int/can_callback.c 调用，不阻塞不调 HAL 复位 |===*/
void CAN_Request_Bus_Recover_FromISR(FDCAN_HandleTypeDef *hfdcan);
void CAN_Record_Rx_Frames_FromISR(FDCAN_HandleTypeDef *hfdcan, uint32_t frames,
                                  uint8_t lost);
void CAN_Handle_ErrorStatus_FromISR(FDCAN_HandleTypeDef *hfdcan,
                                    uint32_t error_status_its);
void CAN_Handle_Error_FromISR(FDCAN_HandleTypeDef *hfdcan);

/*===| 注册 CAN RX 分发回调（必须在 CAN_Init 开启接收中断前调用）
        @return 0 = 注册成功，-1 = 参数非法或回调表已满 |===*/
int CAN_RegisterRxHandler(can_rx_handler_t handler, void *user_ctx);

/*===| ISR 接收分发入口：由 INT/can_callback.c 调用，逐个分发至已注册回调 |===*/
void CAN_DispatchRx_FromISR(FDCAN_HandleTypeDef *hfdcan, uint16_t std_id,
                            const uint8_t *data);

/*===| 绑定 CAN_TX 任务句柄（由 application/sys_tasks/can_tx_task.c 启动后调用） |===*/
void CAN_BindTxTask(osal_thread_t task);

/*===| 处理待恢复的异常总线（供 CAN_TX_Task 调用）
        @return 1 = 仍有总线处于冷却退避待重试；0 = 无待重试 |===*/
uint8_t CAN_ProcessPendingRecovery(void);

/*===| 排空一轮三条总线的软件发送队列（供 CAN_TX_Task 调用）
        @return 1 = 本轮至少发出一帧；0 = 未发出任何帧 |===*/
uint8_t CAN_TxDrainOnce(void);

/*===| 手动排空一轮发送队列：只给不启动 RTOS 内核的临时工具用（Motor_DM_read）。
        内核运行时队列由 CAN_TX_Task 消费，不要调用 |===*/
void CAN_TX_Flush(void);

const can_bus_diag_t *CAN_Get_Diag(const FDCAN_HandleTypeDef *hfdcan);

#endif
