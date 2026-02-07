#define GPIOB_CLK (*(volatile unsigned int *)(0x40021000 + 0x18))
#define GPIOB_CRL (*(volatile unsigned int *)(0x40010C00 + 0x00))
#define GPIOB_ODR (*(volatile unsigned int *)(0x40010C00 + 0x0C))

int main(void)
{
	//1，使能GPIOB的外设时钟
	GPIOB_CLK |= (1<<3);
	//2，GPIOB配置推挽输出模式
	GPIOB_CRL &= ~(0xf<<(4*0));//清楚低4位寄存器
	GPIOB_CRL |= (2<<(4*0));
	
	GPIOB_ODR &= ~(0x1<<(1*0));//清楚低1位寄存器
	//GPIOB_ODR |= (1<<0);
	
}
