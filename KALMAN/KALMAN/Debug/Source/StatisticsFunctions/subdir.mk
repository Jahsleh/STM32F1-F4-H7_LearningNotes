################################################################################
# Automatically-generated file. Do not edit!
# Toolchain: GNU Tools for STM32 (9-2020-q2-update)
################################################################################

# Add inputs and outputs from these tool invocations to the build variables 
C_SRCS += \
../Source/StatisticsFunctions/arm_max_f32.c \
../Source/StatisticsFunctions/arm_max_q15.c \
../Source/StatisticsFunctions/arm_max_q31.c \
../Source/StatisticsFunctions/arm_max_q7.c \
../Source/StatisticsFunctions/arm_mean_f32.c \
../Source/StatisticsFunctions/arm_mean_q15.c \
../Source/StatisticsFunctions/arm_mean_q31.c \
../Source/StatisticsFunctions/arm_mean_q7.c \
../Source/StatisticsFunctions/arm_min_f32.c \
../Source/StatisticsFunctions/arm_min_q15.c \
../Source/StatisticsFunctions/arm_min_q31.c \
../Source/StatisticsFunctions/arm_min_q7.c \
../Source/StatisticsFunctions/arm_power_f32.c \
../Source/StatisticsFunctions/arm_power_q15.c \
../Source/StatisticsFunctions/arm_power_q31.c \
../Source/StatisticsFunctions/arm_power_q7.c \
../Source/StatisticsFunctions/arm_rms_f32.c \
../Source/StatisticsFunctions/arm_rms_q15.c \
../Source/StatisticsFunctions/arm_rms_q31.c \
../Source/StatisticsFunctions/arm_std_f32.c \
../Source/StatisticsFunctions/arm_std_q15.c \
../Source/StatisticsFunctions/arm_std_q31.c \
../Source/StatisticsFunctions/arm_var_f32.c \
../Source/StatisticsFunctions/arm_var_q15.c \
../Source/StatisticsFunctions/arm_var_q31.c 

OBJS += \
./Source/StatisticsFunctions/arm_max_f32.o \
./Source/StatisticsFunctions/arm_max_q15.o \
./Source/StatisticsFunctions/arm_max_q31.o \
./Source/StatisticsFunctions/arm_max_q7.o \
./Source/StatisticsFunctions/arm_mean_f32.o \
./Source/StatisticsFunctions/arm_mean_q15.o \
./Source/StatisticsFunctions/arm_mean_q31.o \
./Source/StatisticsFunctions/arm_mean_q7.o \
./Source/StatisticsFunctions/arm_min_f32.o \
./Source/StatisticsFunctions/arm_min_q15.o \
./Source/StatisticsFunctions/arm_min_q31.o \
./Source/StatisticsFunctions/arm_min_q7.o \
./Source/StatisticsFunctions/arm_power_f32.o \
./Source/StatisticsFunctions/arm_power_q15.o \
./Source/StatisticsFunctions/arm_power_q31.o \
./Source/StatisticsFunctions/arm_power_q7.o \
./Source/StatisticsFunctions/arm_rms_f32.o \
./Source/StatisticsFunctions/arm_rms_q15.o \
./Source/StatisticsFunctions/arm_rms_q31.o \
./Source/StatisticsFunctions/arm_std_f32.o \
./Source/StatisticsFunctions/arm_std_q15.o \
./Source/StatisticsFunctions/arm_std_q31.o \
./Source/StatisticsFunctions/arm_var_f32.o \
./Source/StatisticsFunctions/arm_var_q15.o \
./Source/StatisticsFunctions/arm_var_q31.o 

C_DEPS += \
./Source/StatisticsFunctions/arm_max_f32.d \
./Source/StatisticsFunctions/arm_max_q15.d \
./Source/StatisticsFunctions/arm_max_q31.d \
./Source/StatisticsFunctions/arm_max_q7.d \
./Source/StatisticsFunctions/arm_mean_f32.d \
./Source/StatisticsFunctions/arm_mean_q15.d \
./Source/StatisticsFunctions/arm_mean_q31.d \
./Source/StatisticsFunctions/arm_mean_q7.d \
./Source/StatisticsFunctions/arm_min_f32.d \
./Source/StatisticsFunctions/arm_min_q15.d \
./Source/StatisticsFunctions/arm_min_q31.d \
./Source/StatisticsFunctions/arm_min_q7.d \
./Source/StatisticsFunctions/arm_power_f32.d \
./Source/StatisticsFunctions/arm_power_q15.d \
./Source/StatisticsFunctions/arm_power_q31.d \
./Source/StatisticsFunctions/arm_power_q7.d \
./Source/StatisticsFunctions/arm_rms_f32.d \
./Source/StatisticsFunctions/arm_rms_q15.d \
./Source/StatisticsFunctions/arm_rms_q31.d \
./Source/StatisticsFunctions/arm_std_f32.d \
./Source/StatisticsFunctions/arm_std_q15.d \
./Source/StatisticsFunctions/arm_std_q31.d \
./Source/StatisticsFunctions/arm_var_f32.d \
./Source/StatisticsFunctions/arm_var_q15.d \
./Source/StatisticsFunctions/arm_var_q31.d 


# Each subdirectory must supply rules for building sources it contributes
Source/StatisticsFunctions/%.o: ../Source/StatisticsFunctions/%.c Source/StatisticsFunctions/subdir.mk
	arm-none-eabi-gcc "$<" -mcpu=cortex-m4 -std=gnu11 -g3 -DDEBUG -DUSE_HAL_DRIVER -DSTM32F401xC -DARM_MATH_CM4 -D_TARGET_FPU_VFP -D__FPU_USED=1 -D__FPU_PRESENT=1 -c -I../Core/Inc -IC:/Users/25477/STM32Cube/Repository/STM32Cube_FW_F4_V1.26.2/Drivers/STM32F4xx_HAL_Driver/Inc -IC:/Users/25477/STM32Cube/Repository/STM32Cube_FW_F4_V1.26.2/Drivers/STM32F4xx_HAL_Driver/Inc/Legacy -IC:/Users/25477/STM32Cube/Repository/STM32Cube_FW_F4_V1.26.2/Drivers/CMSIS/Device/ST/STM32F4xx/Include -IC:/Users/25477/STM32Cube/Repository/STM32Cube_FW_F4_V1.26.2/Drivers/CMSIS/Include -I"D:/Cube/KALMAN/Include" -O0 -ffunction-sections -fdata-sections -Wall -fstack-usage -MMD -MP -MF"$(@:%.o=%.d)" -MT"$@" --specs=nano.specs -mfpu=fpv4-sp-d16 -mfloat-abi=hard -mthumb -o "$@"

