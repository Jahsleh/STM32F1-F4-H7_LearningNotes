#ifndef TASK_PLANNING_H
#define TASK_PLANNING_H

typedef enum
{
	ZhengFangXing = 0x01,
	SanJiaoXing,
	YuanXing,
	Task1 = 0x01,
	Task2 = 0x02
}ShuMeiPai;

void Task_init(void);
void Task_init1(void);
void Task_Plan_Single_Car(void);
void Task_Plan_Single_Car1(void);

#endif
