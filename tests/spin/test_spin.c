/* 链接真实motor和debug模块，覆盖成对控制、板上超时与UART背压回放。 */
#include "motor.h"
#include "motor_spin_test.h"
#include "motor_port.h"
#include "debug_serial.h"
#include "uart.h"
#include "key.h"
#include "grayscale.h"
#include "indicator.h"
#include "icm45686.h"
#include "imu_attitude.h"
#include "display.h"
#include "task_app.h"
#include "questions.h"
const RouteEvent *Question_LogAt(uint8_t index) { (void)index; return NULL; }
const TrackTrace *Question_TraceAt(uint8_t w, uint8_t i)
{
  (void)w;
  (void)i;
  return NULL;
}
#include <assert.h>
#include <stdio.h>
#include <string.h>
#include <stdlib.h>

TIM_TypeDef test_tim = {.PSC=71, .ARR=499};
RCC_TypeDef test_rcc;
TIM_HandleTypeDef htim1 = {&test_tim, HAL_TIM_STATE_READY};
static uint16_t counters[2], duty[2];
static unsigned samples, writes;
static Motor_Binding bindings[2] = {{.encoder_sign=1}, {.encoder_sign=1}};
static char rx[512], tx[50000];
static unsigned rx_len, rx_pos, tx_len;
static uint8_t task_state;
uint32_t HAL_GetTick(void) { return samples / 2U; }
uint32_t HAL_RCC_GetPCLK2Freq(void) { return 72000000U; }
void HAL_NVIC_ClearPendingIRQ(int irq) { (void)irq; }
int HAL_TIM_Base_Start_IT(TIM_HandleTypeDef *h) { (void)h; return HAL_OK; }
int MotorPort_Init(void) { return 0; }
uint16_t MotorPort_EncoderCount(uint8_t id) { return counters[id]; }
const Motor_Binding *MotorPort_Binding(uint8_t id) { return &bindings[id]; }
void MotorPort_SetDuty(uint8_t id, uint16_t value) { assert(value<=1000); duty[id]=value; }
void MotorPort_SetDirection(uint8_t id, uint8_t value) { (void)id; (void)value; }
bool Key_ReadEvent(Key_Event *e) { (void)e; return false; }
uint8_t Grayscale_Read(void) { return 0; }
Icm45686_Result Icm45686_GetLatest(Icm45686_Sample *s) { (void)s; return ICM45686_NO_DATA; }
bool ImuAttitude_GetLatest(ImuAttitude_Sample *s) { (void)s; return false; }
void Display_OnKeyPressed(Key_Id key) { (void)key; }
void TaskApp_OnKeyEvent(const Key_Event *event) { (void)event; }
void TaskApp_Release(void) {}
bool TaskApp_StartQ4(int32_t laps) { (void)laps; return false; }
void TaskApp_GetStatus(TaskApp_Status *out) { memset(out, 0, sizeof(*out)); out->state = task_state; }
void TaskApp_ManualIndicators(void) {}
void LED_Set(bool v) { (void)v; }
void Buzzer_Set(bool v) { (void)v; }
uint16_t UART_Read(UART_Port p, uint8_t *data, uint16_t cap)
{
  (void)p;
  unsigned n=rx_len-rx_pos;
  if (n>cap) { n=cap; }
  memcpy(data,rx+rx_pos,n); rx_pos+=n;
  return (uint16_t)n;
}
UART_Status UART_Send(UART_Port p, const uint8_t *data, uint16_t n, uint16_t *sent)
{
  (void)p;
  *sent=0;
  if (++writes%5U==0U) { return UART_ERR_FULL; }
  if (n>7) { n=7; }
  assert(tx_len+n<sizeof(tx));
  memcpy(tx+tx_len,data,n); tx_len+=n; tx[tx_len]=0; *sent=n;
  return UART_OK;
}
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *h);
static void tick(int left, int right)
{
  for (unsigned i=0;i<2;i++)
  {
    counters[0]=(uint16_t)(counters[0]+left);
    counters[1]=(uint16_t)(counters[1]+right);
    samples++;
    HAL_TIM_PeriodElapsedCallback(&htim1);
  }
}
static MotorSpin_Info info(void) { MotorSpin_Info v; MotorSpin_GetInfo(&v); return v; }
static Motor_SpeedSample speed(Motor_Id id)
{
  Motor_SpeedSample v; assert(Motor_GetSpeedSample(id,&v)==MOTOR_OK); return v;
}
static void stopped(void)
{
  assert(duty[0]==0 && duty[1]==0);
  assert(!speed(MOTOR_1).enabled && !speed(MOTOR_2).enabled);
}
static void ready(void)
{
  for (unsigned i=0;i<6000 && info().state!=MOTOR_SPIN_READY;i++)
  {
    MotorSpin_Info v=info();
    int delta=(v.state==MOTOR_SPIN_BASELINE ? v.from : v.state==MOTOR_SPIN_CAPTURE ? v.to : 0)/250;
    tick(v.mode==2 ? 1 : delta, v.mode==1 ? 1 : v.mode==2 ? delta : -delta);
    if(v.mode==0)
    {
      assert(speed(MOTOR_1).enabled==speed(MOTOR_2).enabled);
      assert(speed(MOTOR_1).target_milli==-speed(MOTOR_2).target_milli);
    }
    else
    {
      Motor_Id other=v.mode==1 ? MOTOR_2 : MOTOR_1;
      assert(!speed(other).enabled && speed(other).target_milli==0 && duty[other]==0);
    }
  }
  assert(info().state==MOTOR_SPIN_READY);
  stopped();
}
static void release(void)
{
  assert(MotorSpin_BeginRead()==MOTOR_OK); MotorSpin_Release();
  assert(info().state==MOTOR_SPIN_IDLE);
}
static void command(const char *s)
{
  assert(strlen(s)<sizeof(rx)); strcpy(rx,s); rx_len=(unsigned)strlen(s); rx_pos=0;
  while(rx_pos<rx_len) { DebugSerial_Task(); }
}
int main(int argc, char **argv)
{
  assert(Motor_Init()==MOTOR_OK); DebugSerial_Init();
  /* 上层活动时三种阶跃入口均不能启动底层测试。 */
  task_state = TASK_APP_RUNNING;
  command("spin_step 0 1000 256\n");
  command("wheel1_step 0 1000 256\n");
  command("wheel2_step 0 1000 256\n");
  assert(info().state == MOTOR_SPIN_IDLE);
  stopped();
  task_state = TASK_APP_IDLE;
  assert(Motor_SetOutput(MOTOR_1,100)==MOTOR_ERR_PARAM);
  assert(Motor_SetSpeed(MOTOR_2,1000)==MOTOR_ERR_PARAM);
  assert(MotorSpin_Start(1000,-1000,300)==MOTOR_ERR_PARAM);
  assert(MotorSpin_Start(0,7000,300)==MOTOR_ERR_PARAM);
  assert(MotorSpin_StartWheel(MOTOR_1,0,MOTOR_SPIN_SINGLE_MAX_SPEED_MILLI+1,300)==MOTOR_ERR_PARAM);
  assert(MotorSpin_Start(0,1000,255)==MOTOR_ERR_PARAM);
  assert(MotorSpin_Start(0,1000,5001)==MOTOR_ERR_PARAM);
  assert(MotorSpin_BeginRead()==MOTOR_ERR_NOT_READY);
  stopped();

  /* 主循环完全不运行，仍由定时器自动停机。 */
  assert(MotorSpin_Start(0,1000,300)==MOTOR_OK);
  for(unsigned i=0;i<199;i++) {tick(0,0); stopped();}
  tick(0,0);
  assert(info().state==MOTOR_SPIN_CAPTURE && info().count==1);
  assert(speed(MOTOR_1).target_milli==1000 && speed(MOTOR_2).target_milli==-1000);
  assert(Motor_GetOutput(MOTOR_1)>0 && Motor_GetOutput(MOTOR_2)<0);
  assert(MotorSpin_Start(0,-1000,300)==MOTOR_ERR_BUSY);
  assert(Motor_SetSpeedGains(MOTOR_1,0,0)==MOTOR_ERR_BUSY);
  assert(Motor_SetStartupAcceleration(4000)==MOTOR_ERR_BUSY);
  ready();
  assert(info().reason==MOTOR_SPIN_COMPLETE && info().count==256);
  assert(MotorSpin_BeginRead()==MOTOR_OK);
  for(uint16_t i=0;i<256;i++)
  {
    MotorSpin_Point p; assert(MotorSpin_Read(i,&p)==MOTOR_OK);
    assert(p.elapsed_ms==i && p.speed[0]==-p.speed[1]);
  }
  assert(speed(MOTOR_1).total_counts==-speed(MOTOR_2).total_counts);
  MotorSpin_Point invalid; assert(MotorSpin_Read(256,&invalid)==MOTOR_ERR_PARAM);
  MotorSpin_Release();
  /* 完成回放后仍可重读上一条；新试验才覆盖。 */
  assert(MotorSpin_BeginRead()==MOTOR_OK); MotorSpin_Release();

  /* 反方向的同向变速，必须先等两轮基线同时稳定。 */
  assert(MotorSpin_Start(-1000,-2000,256)==MOTOR_OK); ready();
  assert(info().reason==0 && info().count==256); release();
  assert(MotorSpin_StartWheel(MOTOR_1,0,MOTOR_SPIN_SINGLE_MAX_SPEED_MILLI,256)==MOTOR_OK); ready();
  assert(info().reason==0 && info().mode==1 && info().count==256); release();
  assert(MotorSpin_Start(1000,0,256)==MOTOR_OK); ready();
  assert(info().reason==0 && info().count==256); release();

  assert(MotorSpin_Start(0,1000,300)==MOTOR_OK);
  for(unsigned i=0;i<205;i++) {tick(0,0);}
  assert(Motor_Stop(MOTOR_1)==MOTOR_OK); stopped(); ready();
  assert(info().reason==MOTOR_SPIN_ABORTED && info().count<256); release();
  assert(MotorSpin_Start(0,1000,300)==MOTOR_OK);
  for(unsigned i=0;i<205;i++) {tick(0,0);}
  command("stop\n"); stopped(); ready();
  assert(info().reason==MOTOR_SPIN_ABORTED); release();

  /* 单轮编码器方向错误、两轮不平衡和基线未到位分别中止。 */
  assert(MotorSpin_Start(0,1000,300)==MOTOR_OK);
  while(info().state==MOTOR_SPIN_WAIT_STOP) {tick(0,0);}
  for(unsigned i=0;i<25;i++) {tick(-4,4);}
  stopped(); ready(); assert(info().reason==MOTOR_SPIN_WRONG_DIRECTION); release();
  assert(MotorSpin_Start(0,1000,300)==MOTOR_OK);
  while(info().state==MOTOR_SPIN_WAIT_STOP) {tick(0,0);}
  for(unsigned i=0;i<105;i++) {tick(8,0);}
  stopped(); ready(); assert(info().reason==MOTOR_SPIN_IMBALANCE); release();
  assert(MotorSpin_Start(1000,2000,300)==MOTOR_OK);
  for(unsigned i=0;i<3500;i++) {tick(0,0);}
  assert(info().state==MOTOR_SPIN_READY && info().reason==MOTOR_SPIN_BASE_TIMEOUT); release();

  assert(MotorSpin_Start(0,1000,300)==MOTOR_OK);
  for(unsigned i=0;i<3100;i++) {tick(4,-4);}
  assert(info().state==MOTOR_SPIN_READY && info().reason==MOTOR_SPIN_STOP_TIMEOUT);
  stopped(); release();
  for(unsigned i=0;i<10;i++) {tick(0,0);}

  assert(MotorSpin_StartWheel(MOTOR_1,0,1000,256)==MOTOR_OK); ready();
  assert(info().mode==1 && info().reason==0); release();
  assert(MotorSpin_StartWheel(MOTOR_2,-1000,-2000,256)==MOTOR_OK); ready();
  assert(info().mode==2 && info().reason==0); release();
  assert(MotorSpin_StartWheel(MOTOR_1,0,1000,5000)==MOTOR_OK); ready();
  assert(info().reason==0 && info().count==256); release();
  for(unsigned i=0;i<10;i++) {tick(0,0);}
  assert(MotorSpin_Start(0,1000,256)==MOTOR_OK);
  while(info().state==MOTOR_SPIN_WAIT_STOP) {tick(0,0);}
  for(unsigned i=0;i<1800;i++) {tick(4,-4);}
  assert(info().state==MOTOR_SPIN_READY && info().reason==MOTOR_SPIN_COAST_TIMEOUT);
  stopped(); release();
  for(unsigned i=0;i<10;i++) {tick(0,0);}

  /* 串口解析与分块背压：自动回放完整256行，不丢行、不覆盖记录。 */
  tx_len=0; tx[0]=0;
  command("spin_step 0 1000 256\n");
  unsigned motion_bytes=0;
  for(unsigned i=0;i<2500 && info().state!=MOTOR_SPIN_READY;i++)
  {
    MotorSpin_Info v=info();
    tick(v.state==MOTOR_SPIN_CAPTURE ? 4 : 0, v.state==MOTOR_SPIN_CAPTURE ? -4 : 0);
    if(info().state!=MOTOR_SPIN_READY)
    {
      DebugSerial_Task();
      if(info().state==MOTOR_SPIN_CAPTURE)
      {
        if(motion_bytes==0) {motion_bytes=tx_len;}
        assert(tx_len==motion_bytes); /* 记录期间不打印速度数据。 */
      }
    }
  }
  assert(info().state==MOTOR_SPIN_READY);
  for(unsigned i=0;i<10000 && info().state!=MOTOR_SPIN_IDLE;i++) {tick(0,0); DebugSerial_Task();}
  assert(info().state==MOTOR_SPIN_IDLE); stopped();
  if(argc==2)
  {
    FILE *file=fopen(argv[1],"wb"); assert(file);
    assert(fwrite(tx,1,tx_len,file)==tx_len); fclose(file);
  }
  unsigned data_lines=0, headers=0, ends=0;
  char *line=tx;
  while(*line)
  {
    char *next=strchr(line,'\n'); assert(next); *next=0;
    int v[10], used=0;
    assert(sscanf(line,"fw:%d,%d,%d,%d,%d,%d,%d,%d,%d,%d%n",
        &v[0],&v[1],&v[2],&v[3],&v[4],&v[5],&v[6],&v[7],&v[8],&v[9],&used)==10);
    assert(line[used]==0);
    if(v[0]==0) {headers++;}
    if(v[0]==1)
    {
      assert(v[2]==(int)data_lines && v[3]==(int)data_lines);
      assert(v[4]==-v[5]); data_lines++;
    }
    if(v[0]==2) {assert(v[2]==256 && v[3]==0); ends++;}
    line=next+1;
  }
  assert(headers==1 && data_lines==256 && ends==1);
  puts("PASS: paired targets, 1ms capture, IRQ-only timeout, guards and serial replay/backpressure");
  return 0;
}
