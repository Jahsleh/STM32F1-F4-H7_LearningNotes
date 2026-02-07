################################################################################
# Automatically-generated file. Do not edit!
# Toolchain: GNU Tools for STM32 (9-2020-q2-update)
################################################################################

# Add inputs and outputs from these tool invocations to the build variables 
C_SRCS += \
../Source/SupportFunctions/arm_copy_f32.c \
../Source/SupportFunctions/arm_copy_q15.c \
../Source/SupportFunctions/arm_copy_q31.c \
../Source/SupportFunctions/arm_copy_q7.c \
../Source/SupportFunctions/arm_fill_f32.c \
../Source/SupportFunctions/arm_fill_q15.c \
../Source/SupportFunctions/arm_fill_q31.c \
../Source/SupportFunctions/arm_fill_q7.c \
../Source/SupportFunctions/arm_float_to_q15.c \
../Source/SupportFunctions/arm_float_to_q31.c \
../Source/SupportFunctions/arm_float_to_q7.c \
../Source/SupportFunctions/arm_q15_to_float.c \
../Source/SupportFunctions/arm_q15_to_q31.c \
../Source/SupportFunctions/arm_q15_to_q7.c \
../Source/SupportFunctions/arm_q31_to_float.c \
../Source/SupportFunctions/arm_q31_to_q15.c \
../Source/SupportFunctions/arm_q31_to_q7.c \
../Source/SupportFunctions/arm_q7_to_float.c \
../Source/SupportFunctions/arm_q7_to_q15.c \
../Source/SupportFunctions/arm_q7_to_q31.c 

OBJS += \
./Source/SupportFunctions/arm_copy_f32.o \
./Source/SupportFunctions/arm_copy_q15.o \
./Source/SupportFunctions/arm_copy_q31.o \
./Source/SupportFunctions/arm_copy_q7.o \
./Source/SupportFunctions/arm_fill_f32.o \
./Source/SupportFunctions/arm_fill_q15.o \
./Source/SupportFunctions/arm_fill_q31.o \
./Source/SupportFunctions/arm_fill_q7.o \
./Source/SupportFunctions/arm_float_to_q15.o \
./Source/SupportFunctions/arm_float_to_q31.o \
./Source/SupportFunctions/arm_float_to_q7.o \
./Source/SupportFunctions/arm_q15_to_float.o \
./Source/SupportFunctions/arm_q15_to_q31.o \
./Source/SupportFunctions/arm_q15_to_q7.o \
./Source/SupportFunctions/arm_q31_to_float.o \
./Source/SupportFunctions/arm_q31_to_q15.o \
./Source/SupportFunctions/arm_q31_to_q7.o \
./Source/SupportFunctions/arm_q7_to_float.o \
./Source/SupportFunctions/arm_q7_to_q15.o \
./Source/SupportFunctions/arm_q7_to_q31.o 

C_DEPS += \
./Source/SupportFunctions/arm_copy_f32.d \
./Source/SupportFunctions/arm_copy_q15.d \
./Source/SupportFunctions/arm_copy_q31.d \
./Source/SupportFunctions/arm_copy_q7.d \
./Source/SupportFunctions/arm_fill_f32.d \
./Source/SupportFunctions/arm_fill_q15.d \
./Source/SupportFunctions/arm_fill_q31.d \
./Source/SupportFunctions/arm_fill_q7.d \
./Source/SupportFunctions/arm_float_to_q15.d \
./Source/SupportFunctions/arm_float_to_q31.d \
./Source/SupportFunctions/arm_float_to_q7.d \
./Source/SupportFunctions/arm_q15_to_float.d \
./Source/SupportFunctions/arm_q15_to_q31.d \
./Source/SupportFunctions/arm_q15_to_q7.d \
./Source/SupportFunctions/arm_q31_to_float.d \
./Source/SupportFunctions/arm_q31_to_q15.d \
./Source/SupportFunctions/arm_q31_to_q7.d \
./Source/SupportFunctions/arm_q7_to_float.d \
./Source/SupportFunctions/arm_q7_to_q15.d \
./Source/SupportFunctions/arm_q7_to_q31.d 


# Each subdirectory must supply rules for building sources it contributes
Source/SupportFunctions/%.o: ../Source/SupportFunctions/%.c Source/SupportFunctions/subdir.mk
	arm-none-eabi-gcc "$<" -mcpu=cortex-m4 -std=gnu11 -g3 -DDEBUG -DUSE_HAL_DRIVER -DSTM32F401xC -DARM_MATH_CM4 -D_TARGET_FPU_VFP -D__FPU_USED=1 -D__FPU_PRESENT=1 -c -I../Core/Inc -IC:/Users/25477/STM32Cube/Repository/STM32Cube_FW_F4_V1.26.2/Drivers/STM32F4xx_HAL_Driver/Inc -IC:/Users/25477/STM32Cube/Repository/STM32Cube_FW_F4_V1.26.2/Drivers/STM32F4xx_HAL_Driver/Inc/Legacy -IC:/Users/25477/STM32Cube/Repository/STM32Cube_FW_F4_V1.26.2/Drivers/CMSIS/Device/ST/STM32F4xx/Include -IC:/Users/25477/STM32Cube/Repository/STM32Cube_FW_F4_V1.26.2/Drivers/CMSIS/Include -I"D:/Cube/KALMAN/Include" -O0 -ffunction-sections -fdata-sections -Wall -fstack-usage -MMD -MP -MF"$(@:%.o=%.d)" -MT"$@" --specs=nano.specs -mfpu=fpv4-sp-d16 -mfloat-abi=hard -mthumb -o "$@"

