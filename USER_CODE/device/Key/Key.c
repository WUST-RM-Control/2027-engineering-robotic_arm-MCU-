#include "Key.h"
#include "math_utils.h"

Key_Data_StructTypeDef Key_Data;

static GPIO_TypeDef *s_key_port = USER_Key_GPIO_Port;
static uint16_t s_key_pin = USER_Key_Pin;

void Key_BindPin(GPIO_TypeDef *port, uint16_t pin) {
  if (port != NULL && pin != 0U) {
    s_key_port = port;
    s_key_pin = pin;
  }
}

void Key_Scan_Task(void) // 10ms
{
  Key_Data.Pin_Now = HAL_GPIO_ReadPin(s_key_port, s_key_pin);

  if (Key_Data.Pin_Now == 0 && Key_Data.Pin_Last == 1) {
    //按下瞬间
    Key_Data.Push_Time = 0;
    Key_Data.Release_Time = 0;
  }
  if (Key_Data.Pin_Now == 0 && Key_Data.Pin_Last == 0) {
    //持续按下
    Key_Data.Push_Time++;
    Limit_int(&Key_Data.Push_Time, 110, 0);
  }
  if (Key_Data.Pin_Now == 1 && Key_Data.Pin_Last == 0) {
    //松开瞬间
    if (Key_Data.Push_Time >= 100)
      Key_Data.State = LongPush;
    else
      Key_Data.State = ShortPush;
  }
  if (Key_Data.Pin_Now == 1 && Key_Data.Pin_Last == 1) {
    //持续松开
    Key_Data.Release_Time++;
    Limit_int(&Key_Data.Release_Time, 100, 0);
    if (Key_Data.Release_Time >= 50)
      Key_Data.State = Release;
  }

  Key_Data.Pin_Last = Key_Data.Pin_Now;
}

void Key_Init(void) {

  Key_Data.Pin_Now = 1;
  Key_Data.Pin_Last = 1;
  Key_Data.State = Release;
}

Key_State Get_Key_State(void) {
  Key_State temp = Key_Data.State;
  Key_Data.State = Release;
  return temp;
}
