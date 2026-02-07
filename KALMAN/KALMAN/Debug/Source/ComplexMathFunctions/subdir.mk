################################################################################
# Automatically-generated file. Do not edit!
# Toolchain: GNU Tools for STM32 (9-2020-q2-update)
################################################################################

# Add inputs and outputs from these tool invocations to the build variables 
C_SRCS += \
../Source/ComplexMathFunctions/arm_cmplx_conj_f32.c \
../Source/ComplexMathFunctions/arm_cmplx_conj_q15.c \
../Source/ComplexMathFunctions/arm_cmplx_conj_q31.c \
../Source/ComplexMathFunctions/arm_cmplx_dot_prod_f32.c \
../Source/ComplexMathFunctions/arm_cmplx_dot_prod_q15.c \
../Source/ComplexMathFunctions/arm_cmplx_dot_prod_q31.c \
../Source/ComplexMathFunctions/arm_cmplx_mag_f32.c \
../Source/ComplexMathFunctions/arm_cmplx_mag_q15.c \
../Source/ComplexMathFunctions/arm_cmplx_mag_q31.c \
../Source/ComplexMathFunctions/arm_cmplx_mag_squared_f32.c \
../Source/ComplexMathFunctions/arm_cmplx_mag_squared_q15.c \
../Source/ComplexMathFunctions/arm_cmplx_mag_squared_q31.c \
../Source/ComplexMathFunctions/arm_cmplx_mult_cmplx_f32.c \
../Source/ComplexMathFunctions/arm_cmplx_mult_cmplx_q15.c \
../Source/ComplexMathFunctions/arm_cmplx_mult_cmplx_q31.c \
../Source/ComplexMathFunctions/arm_cmplx_mult_real_f32.c \
../Source/ComplexMathFunctions/arm_cmplx_mult_real_q15.c \
../Source/ComplexMathFunctions/arm_cmplx_mult_real_q31.c 

OBJS += \
./Source/ComplexMathFunctions/arm_cmplx_conj_f32.o \
./Source/ComplexMathFunctions/arm_cmplx_conj_q15.o \
./Source/ComplexMathFunctions/arm_cmplx_conj_q31.o \
./Source/ComplexMathFunctions/arm_cmplx_dot_prod_f32.o \
./Source/ComplexMathFunctions/arm_cmplx_dot_prod_q15.o \
./Source/ComplexMathFunctions/arm_cmplx_dot_prod_q31.o \
./Source/ComplexMathFunctions/arm_cmplx_mag_f32.o \
./Source/ComplexMathFunctions/arm_cmplx_mag_q15.o \
./Source/ComplexMathFunctions/arm_cmplx_mag_q31.o \
./Source/ComplexMathFunctions/arm_cmplx_mag_squared_f32.o \
./Source/ComplexMathFunctions/arm_cmplx_mag_squared_q15.o \
./Source/ComplexMathFunctions/arm_cmplx_mag_squared_q31.o \
./Source/ComplexMathFunctions/arm_cmplx_mult_cmplx_f32.o \
./Source/ComplexMathFunctions/arm_cmplx_mult_cmplx_q15.o \
./Source/ComplexMathFunctions/arm_cmplx_mult_cmplx_q31.o \
./Source/ComplexMathFunctions/arm_cmplx_mult_real_f32.o \
./Source/ComplexMathFunctions/arm_cmplx_mult_real_q15.o \
./Source/ComplexMathFunctions/arm_cmplx_mult_real_q31.o 

C_DEPS += \
./Source/ComplexMathFunctions/arm_cmplx_conj_f32.d \
./Source/ComplexMathFunctions/arm_cmplx_conj_q15.d \
./Source/ComplexMathFunctions/arm_cmplx_conj_q31.d \
./Source/ComplexMathFunctions/arm_cmplx_dot_prod_f32.d \
./Source/ComplexMathFunctions/arm_cmplx_dot_prod_q15.d \
./Source/ComplexMathFunctions/arm_cmplx_dot_prod_q31.d \
./Source/ComplexMathFunctions/arm_cmplx_mag_f32.d \
./Source/ComplexMathFunctions/arm_cmplx_mag_q15.d \
./Source/ComplexMathFunctions/arm_cmplx_mag_q31.d \
./Source/ComplexMathFunctions/arm_cmplx_mag_squared_f32.d \
./Source/ComplexMathFunctions/arm_cmplx_mag_squared_q15.d \
./Source/ComplexMathFunctions/arm_cmplx_mag_squared_q31.d \
./Source/ComplexMathFunctions/arm_cmplx_mult_cmplx_f32.d \
./Source/ComplexMathFunctions/arm_cmplx_mult_cmplx_q15.d \
./Source/ComplexMathFunctions/arm_cmplx_mult_cmplx_q31.d \
./Source/ComplexMathFunctions/arm_cmplx_mult_real_f32.d \
./Source/ComplexMathFunctions/arm_cmplx_mult_real_q15.d \
./Source/ComplexMathFunctions/arm_cmplx_mult_real_q31.d 


# Each subdirectory must supply rules for building sources it contributes
Source/ComplexMathFunctions/%.o: ../Source/ComplexMathFunctions/%.c Source/ComplexMathFunctions/subdir.mk
	arm-none-eabi-gcc "$<" -mcpu=cortex-m4 -std=gnu11 -g3 -DDEBUG -DUSE_HAL_DRIVER -DSTM32F401xC -DARM_MATH_CM4 -D_TARGET_FPU_VFP -D__FPU_USED=1 -D__FPU_PRESENT=1 -c -I../Core/Inc -IC:/Users/25477/STM32Cube/Repository/STM32Cube_FW_F4_V1.26.2/Drivers/STM32F4xx_HAL_Driver/Inc -IC:/Users/25477/STM32Cube/Repository/STM32Cube_FW_F4_V1.26.2/Drivers/STM32F4xx_HAL_Driver/Inc/Legacy -IC:/Users/25477/STM32Cube/Repository/STM32Cube_FW_F4_V1.26.2/Drivers/CMSIS/Device/ST/STM32F4xx/Include -IC:/Users/25477/STM32Cube/Repository/STM32Cube_FW_F4_V1.26.2/Drivers/CMSIS/Include -I"D:/Cube/KALMAN/Include" -O0 -ffunction-sections -fdata-sections -Wall -fstack-usage -MMD -MP -MF"$(@:%.o=%.d)" -MT"$@" --specs=nano.specs -mfpu=fpv4-sp-d16 -mfloat-abi=hard -mthumb -o "$@"

