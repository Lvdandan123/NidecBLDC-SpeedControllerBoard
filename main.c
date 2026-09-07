#include	"config.h"
#include	"STC8G_H_GPIO.h"
#include	"STC8G_H_ADC.h"
#include	"STC8G_H_UART.h"
#include	"STC8G_H_NVIC.h"
#include	"STC8G_H_Delay.h"
#include	"STC8G_H_Switch.h"
#include	"STC8G_PCA.h"

/*************   功能说明   ***************

芯片: STC8G1K08A-36I-SOP8
1. 串口1: P3.0(RxD) P3.1(TxD), 波特率38400, 8, N, 1, 仅发送.
2. ADC: P3.2(ADC2)接电位器, 10bit采样, 在ADC中断中连续采样16次取平均滤波.
3. PWM: P3.3输出PCA1 8位PWM方波, 频率约997Hz(见Timer0_config说明), 占空比随ADC线性调整.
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

void	Pca1_SetDuty(u16 adc);		//P3.3占空比随ADC线性调整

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
void Timer0_config(void)		//Timer0作为PCA计数时钟源
{
	TMOD = (TMOD & 0xF0) | 0x01;	//T0模式1: 16位自动重装载, 定时器方式
	AUXR |= 0x80;					//T0x12=1: 1T模式
	TH0 = 0xFF;						//重载值0xFFA2 = 65442
	TL0 = 0xA2;						//每94个时钟溢出: 24MHz/94 = 255319.1Hz
	TR0 = 1;						//启动T0
	//PCA时钟 = T0溢出率255319.1Hz, 8位PWM周期256 → PWM频率 ≈ 997.3Hz (约1kHz)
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

/******************** PCA配置 ********************/
void	PCA_config(void)
{
	PCA_InitTypeDef		PCA_InitStructure;		//结构定义

	PCA_InitStructure.PCA_Clock    = PCA_Clock_Timer0_OF;	//时钟源: Timer0溢出脉冲
	PCA_InitStructure.PCA_RUN      = DISABLE;				//先不启动
	PCA_Init(PCA_Counter, &PCA_InitStructure);		//配置PCA公用计数器

	PCA_InitStructure.PCA_PWM_Wide = PCA_PWM_8bit;			//8位PWM, 周期256个PCA时钟
	PCA_InitStructure.PCA_Value    = 0;						//初始占空比0%
	PCA_Init(PCA1, &PCA_InitStructure);			//配置PCA1模块 (P3.3)

	NVIC_PCA_Init(PCA1, PCA_Mode_PWM, Priority_0);		//PCA1: 使能PWM输出

	CR = 1;								//启动PCA计数器
}

/******************** P3.3 PWM占空比调整 ********************/
// adc: 10bit采样值 0~1023 → 占空比 0%~100% 线性
// 8位PWM模式下, 占空比由9位比较值{EPC1H,CCAP1H}决定:
//   {0,CL[7:0]} 与 {EPC1H,CCAP1H} 比较, 值0x000→0%, 0x1FF(EPC1H=1,CCAP1H=FF)→100%
void Pca1_SetDuty(u16 adc)
{
	if(adc >= ADC_MAX)					//满量程 → 占空比100%
	{
		CCAP1H = 0xFF;					//先写数据, 溢出时装载到CCAP1L
		PCA_PWM1 |= 0x02;				//EPC1H(bit1)=1: 比较值0x1FF > CL最大值0xFF, 恒高
	}
	else								//0~99.6%: 8位占空比
	{
		CCAP1H = (u8)((u32)adc * 255 / ADC_MAX);	//0~255
		PCA_PWM1 &= ~0x02;				//EPC1H=0
	}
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
	PCA_config();
	EA = 1;

	while (1)
	{
		Pca1_SetDuty(AdcFiltered);			//P3.3占空比随ADC线性调整

		if(P55)								//开关=1: 使能发送
		{
			SendPowerCmd(PowerFromAdc(AdcFiltered));	//每100ms发送一条功率指令
			P54 = !P54;						//LED快闪(约5Hz): 指示发送中
       		delay_ms(100);

		}
		else								//开关=0: 停止发送
		{
            SendStopCmd();                  // 发送停止命令
			if(++LedDiv >= LED_SLOW_DIV)	//LED慢闪(约1Hz): 指示停止状态
			{
				LedDiv = 0;
				P54 = !P54;
			}
            delay_ms(200);
		}
	}
}
