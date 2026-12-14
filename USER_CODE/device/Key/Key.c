#include "Key.h"
#include "Function.h"

Key_Data_StructTypeDef Key_Data;

void Key_Scan_Task(void) // 10ms
{
  Key_Data.Pin_Now = HAL_GPIO_ReadPin(Key_GPIO_Port, Key_Pin);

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
