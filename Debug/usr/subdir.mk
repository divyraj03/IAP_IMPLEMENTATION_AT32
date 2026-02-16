################################################################################
# Automatically-generated file. Do not edit!
################################################################################

# Add inputs and outputs from these tool invocations to the build variables 
C_SRCS += \
../usr/at32f403a_407_clock.c \
../usr/at32f403a_407_int.c \
../usr/main.c 

OBJS += \
./usr/at32f403a_407_clock.o \
./usr/at32f403a_407_int.o \
./usr/main.o 

C_DEPS += \
./usr/at32f403a_407_clock.d \
./usr/at32f403a_407_int.d \
./usr/main.d 


# Each subdirectory must supply rules for building sources it contributes
usr/%.o: ../usr/%.c usr/subdir.mk
	@echo 'Building file: $<'
	@echo 'Invoking: GNU Arm Cross C Compiler'
	arm-none-eabi-gcc -mcpu=cortex-m4 -mthumb -mfloat-abi=hard -mfpu=fpv4-sp-d16 -O0 -ffunction-sections  -g -DAT32F403AVCT7 -DUSE_STDPERIPH_DRIVER -DAT_START_F403A_V1 -DTRACE -DOS_USE_TRACE_SEMIHOSTING_DEBUG -I""../include"" -I""../include/libraries/drivers/inc"" -I""../include/libraries/cmsis/cm4/core_support/"" -I""../include/libraries/cmsis/cm4/device_support/"" -std=c99 -MMD -MP -MF"$(@:%.o=%.d)" -MT"$@" -c -o "$@" "$<"
	@echo 'Finished building: $<'
	@echo ' '


