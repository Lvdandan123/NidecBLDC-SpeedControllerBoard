#include	"config.h"
#include	"STC8G_H_GPIO.h"
#include	"STC8G_H_ADC.h"
#include	"STC8G_H_UART.h"
#include	"STC8G_H_NVIC.h"
#include	"STC8G_H_Delay.h"
#include	"STC8G_H_Switch.h"

/*************   功能说明   ***************

芯片: STC8G1K08A-36I-SOP8
1. 串口1: P3.0(RxD) P3.1(TxD), 波特率38400, 8, N, 1, 仅发送.
2. ADC: P3.2(ADC2)接电位器, 10bit采样, 在ADC中断中连续采样16次取平均滤波.
3. PWM: P3.3输出软件PWM方波(Timer0中断翻转GPIO), 频率约997Hz, 占空比随ADC线性调整.
   (注: STC8G1K08A无PCA/硬件PWM外设, 只能用软件PWM实现)
4. 开关: P5.5读取高低电平. 高电平→使能发送, 每100ms发一条功率指令; 低电平→停止发送.
5. LED: P5.4串联电阻后接GND. 快闪(约5Hz)=发送中, 慢闪(约1Hz)=停止.
6. 指令格式: 55 32 [功率低字节] [功率高字节] [校验和], 共5字节.
   功率为16位小端, 范围10~300W, 校验和=前4字节之和(8位截断).
   示例 55 32 0A 00 91 表示10W: 0x55+0x32+0x0A+0x00 = 0x91.

下载时, 选择时钟 24MHz (已在"config.h"中定义).

******************************************/

/*************	本地常量声明	**************/

#define	CMD_HEAD1	0x55	//指令第1字节(固定)
#define	CMD_HEAD2	0x32	//指令第2字节(固定)
#define	POWER_MIN	10		//最小功率(W)
#define	POWER_MAX	300		//最大功率(W)
#define	ADC_MAX		1023	//ADC 10bit满量程
#define	LED_SLOW_DIV	5	//慢闪分频: 每5个100ms翻转一次 → 约1Hz

/*************	本地变量声明	**************/

/*************	本地函数声明	**************/

void	SetPwmDuty(u16 adc);		//P3.3占空比随ADC线性调整(软件PWM)

/*************  外部函数和变量声明 *****************/

extern u16 xdata AdcFiltered;	//ADC滤波结果(10bit), 由STC8G_H_ADC_Isr.c中的ADC中断更新

/******************** IO口配置 ********************/
void GPIO_config(void)
{
	GPIO_InitTypeDef	GPIO_InitStructure;		//结构定义

	P3_MODE_IN_HIZ(GPIO_Pin_2);		//P3.2 = ADC2 输入(高阻)
	P3_MODE_OUT_PP(GPIO_Pin_3);		//P3.3 = PCA1 PWM输出(推挽)

	GPIO_InitStructure.Pin  = GPIO_Pin_4;		//P5.4 = LED输出(推挽)
	GPIO_InitStructure.Mode = GPIO_PullUp;
	GPIO_Inilize(GPIO_P5,&GPIO_InitStructure);

	GPIO_InitStructure.Pin  = GPIO_Pin_5;		//P5.5 = 开关输入(浮空)
	GPIO_InitStructure.Mode = GPIO_HighZ;
	GPIO_Inilize(GPIO_P5,&GPIO_InitStructure);
}

/******************** UART配置 ********************/
void UART_config(void)
{
	COMx_InitDefine		COMx_InitStructure;		//结构定义

	COMx_InitStructure.UART_Mode      = UART_8bit_BRTx;	//模式,   UART_ShiftRight,UART_8bit_BRTx,UART_9bit,UART_9bit_BRTx
	COMx_InitStructure.UART_BRT_Use   = BRT_Timer1;		//选择波特率发生器, BRT_Timer1,BRT_Timer2 (注意: 串口2固定使用BRT_Timer2)
	COMx_InitStructure.UART_BaudRate  = 38400ul;		//波特率,     110 ~ 115200
	COMx_InitStructure.UART_RxEnable  = DISABLE;		//接收允许,   ENABLE 或 DISABLE (本程序只发送)
	UART_Configuration(UART1, &COMx_InitStructure);		//初始化串口 UART1,UART2,UART3,UART4
	NVIC_UART1_Init(ENABLE,Priority_1);		//中断使能, ENABLE/DISABLE; 优先级(低到高) Priority_0,Priority_1,Priority_2,Priority_3

	UART1_SW(UART1_SW_P30_P31);		//UART1_SW_P30_P31,UART1_SW_P36_P37,UART1_SW_P16_P17,UART1_SW_P43_P44
}

/******************** Timer0配置 ********************/
// Timer0作为软件PWM定时器: 在中断里翻转P3.3, 输出约1kHz PWM, 分辨率8位
#define	PWM_PERIOD	256u		//PWM周期(8位分辨率: 0~256级)
#define	PWM_STEP	94u			//每1/256周期的时钟数 @24MHz 1T: 24000/256≈94, 实际频率≈997Hz

u16 xdata PwmDuty = 128;		//当前占空比 0~256 (256=100%), 128=50%

void Timer0_config(void)
{
	TMOD = (TMOD & 0xF0) | 0x01;	//T0方式1: 16位定时器(非自动重载), 中断里手动重装
	AUXR |= 0x80;					//T0x12=1: 1T模式
	TH0 = 0xFF;						//初始先输出低电平, 初值0xFFA2=94个时钟
	TL0 = 0xA2;
	Timer0_Interrupt(1);			//使能T0中断(ET0=1)
	TR0 = 1;						//启动T0
}

/******************** ADC 配置 ********************/
void	ADC_config(void)
{
	ADC_InitTypeDef		ADC_InitStructure;		//结构定义

	ADC_InitStructure.ADC_SMPduty   = 31;		//ADC 模拟信号采样时间控制, 0~31（注意： SMPDUTY 一定不能设置小于 10）
	ADC_InitStructure.ADC_CsSetup   = 0;		//ADC 通道选择时间控制 0(默认),1
	ADC_InitStructure.ADC_CsHold    = 1;		//ADC 通道选择保持时间控制 0,1(默认),2,3
	ADC_InitStructure.ADC_Speed     = ADC_SPEED_2X16T;		//设置 ADC 工作时钟频率	ADC_SPEED_2X1T~ADC_SPEED_2X16T
	ADC_InitStructure.ADC_AdjResult = ADC_RIGHT_JUSTIFIED;	//ADC结果调整,	ADC_LEFT_JUSTIFIED,ADC_RIGHT_JUSTIFIED
	ADC_Inilize(&ADC_InitStructure);		//初始化
	ADC_PowerControl(ENABLE);				//ADC电源开关, ENABLE或DISABLE
	NVIC_ADC_Init(ENABLE,Priority_0);		//中断使能, ENABLE/DISABLE; 优先级(低到高) Priority_0,Priority_1,Priority_2,Priority_3

	ADC_CONTR = (ADC_CONTR & 0xF0) | ADC_CH2;	//选择通道: P3.2 = ADC2
	ADC_CONTR |= ADC_START;					//启动首次转换, 之后在中断中连续触发
}

/******************** P3.3 PWM占空比调整 ********************/
// adc: 10bit采样值 0~1023 → 占空比 0%~100% 线性 (映射到0~256级)
void SetPwmDuty(u16 adc)
{
	PwmDuty = (u16)((u32)adc * PWM_PERIOD / ADC_MAX);	//0~256
}

/******************** Timer0中断: 软件PWM ********************/
// 每次中断在P3.3上交替输出高/低电平, 高低电平时间由PwmDuty决定
void Timer0_ISR(void) interrupt 1
{
	u16	reload;

	if(P33)								//当前高电平结束 → 转低
	{
		if(PwmDuty >= PWM_PERIOD)		//100%占空比: 保持高电平
		{
			P33 = 1;
			reload = 65536u - (u16)(PWM_PERIOD * PWM_STEP);
		}
		else
		{
			P33 = 0;
			reload = 65536u - (u16)((PWM_PERIOD - PwmDuty) * PWM_STEP);	//低电平时间
		}
	}
	else								//当前低电平结束 → 转高
	{
		if(PwmDuty == 0)				//0%占空比: 保持低电平
		{
			P33 = 0;
			reload = 65536u - (u16)(PWM_PERIOD * PWM_STEP);
		}
		else
		{
			P33 = 1;
			reload = 65536u - (u16)(PwmDuty * PWM_STEP);					//高电平时间
		}
	}
	TH0 = (u8)(reload >> 8);
	TL0 = (u8)reload;
}

/******************** 功率计算 ********************/
// adc: 10bit采样值 0~1023 → 功率 10~300W 线性
u16	PowerFromAdc(u16 adc)
{
	return (u16)(POWER_MIN + (u32)adc * (POWER_MAX - POWER_MIN) / ADC_MAX);
}

/******************** 发送功率指令 ********************/
// 指令格式: 55 32 [功率L] [功率H] [校验和], 校验和 = 前4字节之和(8位截断)
void	SendPowerCmd(u16 power)
{
	u8	sum;

	TX1_write2buff(CMD_HEAD1);
	TX1_write2buff(CMD_HEAD2);
	TX1_write2buff((u8)power);			//功率低字节
	TX1_write2buff((u8)(power >> 8));	//功率高字节
	sum = (u8)(CMD_HEAD1 + CMD_HEAD2 + (u8)power + (u8)(power >> 8));
	TX1_write2buff(sum);				//校验和
}

void SendStopCmd(void)
{
	TX1_write2buff(0x55);
	TX1_write2buff(0x33);
	TX1_write2buff(0x00);
	TX1_write2buff(0x00);
	TX1_write2buff(0x88);
}

/******************** task A **************************/
void main(void)
{
	u8	LedDiv = 0;		//LED慢闪分频计数

	EAXSFR();		//扩展SFR(XFR)访问使能
	GPIO_config();
	UART_config();
	Timer0_config();
	ADC_config();
	EA = 1;

	while (1)
	{
		SetPwmDuty(AdcFiltered);			//P3.3占空比随ADC线性调整
		// SetPwmDuty(512);			//P3.3占空比随ADC线性调整(约50%)

		// if(P55)								//开关=1: 使能发送
		// {
		// 	SendPowerCmd(PowerFromAdc(AdcFiltered));	//每100ms发送一条功率指令
		// 	P54 = !P54;						//LED快闪(约5Hz): 指示发送中
       	// 	delay_ms(100);

		// }
		// else								//开关=0: 停止发送
		// {
        //     SendStopCmd();                  // 发送停止命令
		// 	if(++LedDiv >= LED_SLOW_DIV)	//LED慢闪(约1Hz): 指示停止状态
		// 	{
		// 		LedDiv = 0;
		// 		P54 = !P54;
		// 	}
        //     delay_ms(200);
		// }
	}
}
