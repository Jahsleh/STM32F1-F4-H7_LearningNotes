#define pointer (volatile unsigned int *)0x40028000//C语言宏定义可以简化工程尤其是寄存器编程
int main(void)
{
	*pointer=1;//寄存器编程是用指针完成的
}
