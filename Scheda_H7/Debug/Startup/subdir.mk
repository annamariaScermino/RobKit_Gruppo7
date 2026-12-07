################################################################################
# Automatically-generated file. Do not edit!
# Toolchain: GNU Tools for STM32 (14.3.rel1)
################################################################################

# Add inputs and outputs from these tool invocations to the build variables 
S_SRCS += \
../Startup/startup_stm32h725igtx.s 

OBJS += \
./Startup/startup_stm32h725igtx.o 

S_DEPS += \
./Startup/startup_stm32h725igtx.d 


# Each subdirectory must supply rules for building sources it contributes
Startup/%.o: ../Startup/%.s Startup/subdir.mk
	arm-none-eabi-gcc -mcpu=cortex-m7 -g3 -DDEBUG -c -I../Inc -IC:/Users/solon/STM32Cube/Repository/STM32Cube_FW_H7_V1.13.1/Drivers/STM32H7xx_HAL_Driver/Inc -IC:/Users/solon/STM32Cube/Repository/STM32Cube_FW_H7_V1.13.1/Drivers/STM32H7xx_HAL_Driver/Inc/Legacy -IC:/Users/solon/STM32Cube/Repository/STM32Cube_FW_H7_V1.13.1/Middlewares/Third_Party/FreeRTOS/Source/include -IC:/Users/solon/STM32Cube/Repository/STM32Cube_FW_H7_V1.13.1/Middlewares/Third_Party/FreeRTOS/Source/CMSIS_RTOS_V2 -IC:/Users/solon/STM32Cube/Repository/STM32Cube_FW_H7_V1.13.1/Middlewares/Third_Party/FreeRTOS/Source/portable/GCC/ARM_CM4F -IC:/Users/solon/STM32Cube/Repository/STM32Cube_FW_H7_V1.13.1/Drivers/CMSIS/RTOS2/Include -IC:/Users/solon/STM32Cube/Repository/STM32Cube_FW_H7_V1.13.1/Middlewares/ST/STM32_Audio/Addons/PDM/Inc -IC:/Users/solon/STM32Cube/Repository/STM32Cube_FW_H7_V1.13.1/Drivers/CMSIS/Device/ST/STM32H7xx/Include -IC:/Users/solon/STM32Cube/Repository/STM32Cube_FW_H7_V1.13.1/Drivers/CMSIS/Include -IC:/Users/volzo/STM32Cube/Repository/STM32Cube_FW_H7_V1.13.1/Drivers/STM32H7xx_HAL_Driver/Inc -IC:/Users/volzo/STM32Cube/Repository/STM32Cube_FW_H7_V1.13.1/Drivers/STM32H7xx_HAL_Driver/Inc/Legacy -IC:/Users/volzo/STM32Cube/Repository/STM32Cube_FW_H7_V1.13.1/Middlewares/Third_Party/FreeRTOS/Source/include -IC:/Users/volzo/STM32Cube/Repository/STM32Cube_FW_H7_V1.13.1/Middlewares/Third_Party/FreeRTOS/Source/CMSIS_RTOS_V2 -IC:/Users/volzo/STM32Cube/Repository/STM32Cube_FW_H7_V1.13.1/Middlewares/Third_Party/FreeRTOS/Source/portable/GCC/ARM_CM4F -IC:/Users/volzo/STM32Cube/Repository/STM32Cube_FW_H7_V1.13.1/Drivers/CMSIS/RTOS2/Include -IC:/Users/volzo/STM32Cube/Repository/STM32Cube_FW_H7_V1.13.1/Middlewares/ST/STM32_Audio/Addons/PDM/Inc -IC:/Users/volzo/STM32Cube/Repository/STM32Cube_FW_H7_V1.13.1/Drivers/CMSIS/Device/ST/STM32H7xx/Include -IC:/Users/volzo/STM32Cube/Repository/STM32Cube_FW_H7_V1.13.1/Drivers/CMSIS/Include -IC:/Users/volzo/STM32Cube/Repository//Packs/STMicroelectronics/X-CUBE-MEMS1/13.1.0/Drivers/BSP/Components/lis2mdl -IC:/Users/volzo/STM32Cube/Repository//Packs/STMicroelectronics/X-CUBE-MEMS1/13.1.0/Drivers/BSP/Components/Common -x assembler-with-cpp -MMD -MP -MF"$(@:%.o=%.d)" -MT"$@" --specs=nano.specs -mfpu=fpv5-d16 -mfloat-abi=hard -mthumb -o "$@" "$<"

clean: clean-Startup

clean-Startup:
	-$(RM) ./Startup/startup_stm32h725igtx.d ./Startup/startup_stm32h725igtx.o

.PHONY: clean-Startup

