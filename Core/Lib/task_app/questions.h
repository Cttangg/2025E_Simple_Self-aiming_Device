#ifndef QUESTIONS_H
#define QUESTIONS_H

#include <stdbool.h>

/* Q1～Q3已接入，Q4入口留空。
 * Start初始化并返回是否可启动；Task每轮前台调用一次，
 * 禁止阻塞。Stop仅清理本题状态，电机停机由task_app统一负责。
 * 运行中调用TaskApp_NodeReached/Complete/Fault报告事件。 */
bool Question1_Start(void);
void Question1_Task(void);
void Question1_Stop(void);
bool Question2_Start(void);
void Question2_Task(void);
void Question2_Stop(void);
bool Question3_Start(void);
void Question3_Task(void);
void Question3_Stop(void);
bool Question4_Start(void);
void Question4_Task(void);
void Question4_Stop(void);

#endif
