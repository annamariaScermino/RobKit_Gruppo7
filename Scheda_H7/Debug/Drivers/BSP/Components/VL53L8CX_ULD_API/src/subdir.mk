################################################################################
# Automatically-generated file. Do not edit!
# Toolchain: GNU Tools for STM32 (14.3.rel1)
################################################################################

# Add inputs and outputs from these tool invocations to the build variables 
C_SRCS += \
../Drivers/BSP/Components/VL53L8CX_ULD_API/src/vl53l8cx_api.c \
../Drivers/BSP/Components/VL53L8CX_ULD_API/src/vl53l8cx_plugin_detection_thresholds.c \
../Drivers/BSP/Components/VL53L8CX_ULD_API/src/vl53l8cx_plugin_motion_indicator.c \
../Drivers/BSP/Components/VL53L8CX_ULD_API/src/vl53l8cx_plugin_xtalk.c 

OBJS += \
./Drivers/BSP/Components/VL53L8CX_ULD_API/src/vl53l8cx_api.o \
./Drivers/BSP/Components/VL53L8CX_ULD_API/src/vl53l8cx_plugin_detection_thresholds.o \
./Drivers/BSP/Components/VL53L8CX_ULD_API/src/vl53l8cx_plugin_motion_indicator.o \
./Drivers/BSP/Components/VL53L8CX_ULD_API/src/vl53l8cx_plugin_xtalk.o 

C_DEPS += \
./Drivers/BSP/Components/VL53L8CX_ULD_API/src/vl53l8cx_api.d \
./Drivers/BSP/Components/VL53L8CX_ULD_API/src/vl53l8cx_plugin_detection_thresholds.d \
./Drivers/BSP/Components/VL53L8CX_ULD_API/src/vl53l8cx_plugin_motion_indicator.d \
./Drivers/BSP/Components/VL53L8CX_ULD_API/src/vl53l8cx_plugin_xtalk.d 


# Each subdirectory must supply rules for building sources it contributes
Drivers/BSP/Components/VL53L8CX_ULD_API/src/%.o Drivers/BSP/Components/VL53L8CX_ULD_API/src/%.su Drivers/BSP/Components/VL53L8CX_ULD_API/src/%.cyclo: ../Drivers/BSP/Components/VL53L8CX_ULD_API/src/%.c Drivers/BSP/Components/VL53L8CX_ULD_API/src/subdir.mk
	arm-none-eabi-gcc "$<" -mcpu=cortex-m7 -std=gnu11 -g3 -DDEBUG -DUSE_PWR_DIRECT_SMPS_SUPPLY -DUSE_HAL_DRIVER -DSTM32H725xx -c -I../Inc -I../Drivers/BSP/Components/VL53L8CX_ULD_API/inc -IC:/Users/solon/STM32Cube/Repository/STM32Cube_FW_H7_V1.13.1/Drivers/STM32H7xx_HAL_Driver/Inc -IC:/Users/solon/STM32Cube/Repository/STM32Cube_FW_H7_V1.13.1/Drivers/STM32H7xx_HAL_Driver/Inc/Legacy -IC:/Users/solon/STM32Cube/Repository/STM32Cube_FW_H7_V1.13.1/Middlewares/Third_Party/FreeRTOS/Source/include -IC:/Users/solon/STM32Cube/Repository/STM32Cube_FW_H7_V1.13.1/Middlewares/Third_Party/FreeRTOS/Source/CMSIS_RTOS_V2 -IC:/Users/solon/STM32Cube/Repository/STM32Cube_FW_H7_V1.13.1/Middlewares/Third_Party/FreeRTOS/Source/portable/GCC/ARM_CM4F -IC:/Users/solon/STM32Cube/Repository/STM32Cube_FW_H7_V1.13.1/Drivers/CMSIS/RTOS2/Include -IC:/Users/solon/STM32Cube/Repository/STM32Cube_FW_H7_V1.13.1/Middlewares/ST/STM32_Audio/Addons/PDM/Inc -IC:/Users/solon/STM32Cube/Repository/STM32Cube_FW_H7_V1.13.1/Drivers/CMSIS/Device/ST/STM32H7xx/Include -IC:/Users/solon/STM32Cube/Repository/STM32Cube_FW_H7_V1.13.1/Drivers/CMSIS/Include -IC:/Users/volzo/STM32Cube/Repository/STM32Cube_FW_H7_V1.13.1/Drivers/STM32H7xx_HAL_Driver/Inc -IC:/Users/volzo/STM32Cube/Repository/STM32Cube_FW_H7_V1.13.1/Drivers/STM32H7xx_HAL_Driver/Inc/Legacy -IC:/Users/volzo/STM32Cube/Repository/STM32Cube_FW_H7_V1.13.1/Middlewares/Third_Party/FreeRTOS/Source/include -IC:/Users/volzo/STM32Cube/Repository/STM32Cube_FW_H7_V1.13.1/Middlewares/Third_Party/FreeRTOS/Source/CMSIS_RTOS_V2 -IC:/Users/volzo/STM32Cube/Repository/STM32Cube_FW_H7_V1.13.1/Middlewares/Third_Party/FreeRTOS/Source/portable/GCC/ARM_CM4F -IC:/Users/volzo/STM32Cube/Repository/STM32Cube_FW_H7_V1.13.1/Drivers/CMSIS/RTOS2/Include -IC:/Users/volzo/STM32Cube/Repository/STM32Cube_FW_H7_V1.13.1/Middlewares/ST/STM32_Audio/Addons/PDM/Inc -IC:/Users/volzo/STM32Cube/Repository/STM32Cube_FW_H7_V1.13.1/Drivers/CMSIS/Device/ST/STM32H7xx/Include -IC:/Users/volzo/STM32Cube/Repository/STM32Cube_FW_H7_V1.13.1/Drivers/CMSIS/Include -IC:/Users/volzo/STM32Cube/Repository//Packs/STMicroelectronics/X-CUBE-MEMS1/13.1.0/Drivers/BSP/Components/lis2mdl -IC:/Users/volzo/STM32Cube/Repository//Packs/STMicroelectronics/X-CUBE-MEMS1/13.1.0/Drivers/BSP/Components/Common -O0 -ffunction-sections -fdata-sections -Wall -fstack-usage -fcyclomatic-complexity -MMD -MP -MF"$(@:%.o=%.d)" -MT"$@" --specs=nano.specs -mfpu=fpv5-d16 -mfloat-abi=hard -mthumb -o "$@"

clean: clean-Drivers-2f-BSP-2f-Components-2f-VL53L8CX_ULD_API-2f-src

clean-Drivers-2f-BSP-2f-Components-2f-VL53L8CX_ULD_API-2f-src:
	-$(RM) ./Drivers/BSP/Components/VL53L8CX_ULD_API/src/vl53l8cx_api.cyclo ./Drivers/BSP/Components/VL53L8CX_ULD_API/src/vl53l8cx_api.d ./Drivers/BSP/Components/VL53L8CX_ULD_API/src/vl53l8cx_api.o ./Drivers/BSP/Components/VL53L8CX_ULD_API/src/vl53l8cx_api.su ./Drivers/BSP/Components/VL53L8CX_ULD_API/src/vl53l8cx_plugin_detection_thresholds.cyclo ./Drivers/BSP/Components/VL53L8CX_ULD_API/src/vl53l8cx_plugin_detection_thresholds.d ./Drivers/BSP/Components/VL53L8CX_ULD_API/src/vl53l8cx_plugin_detection_thresholds.o ./Drivers/BSP/Components/VL53L8CX_ULD_API/src/vl53l8cx_plugin_detection_thresholds.su ./Drivers/BSP/Components/VL53L8CX_ULD_API/src/vl53l8cx_plugin_motion_indicator.cyclo ./Drivers/BSP/Components/VL53L8CX_ULD_API/src/vl53l8cx_plugin_motion_indicator.d ./Drivers/BSP/Components/VL53L8CX_ULD_API/src/vl53l8cx_plugin_motion_indicator.o ./Drivers/BSP/Components/VL53L8CX_ULD_API/src/vl53l8cx_plugin_motion_indicator.su ./Drivers/BSP/Components/VL53L8CX_ULD_API/src/vl53l8cx_plugin_xtalk.cyclo ./Drivers/BSP/Components/VL53L8CX_ULD_API/src/vl53l8cx_plugin_xtalk.d ./Drivers/BSP/Components/VL53L8CX_ULD_API/src/vl53l8cx_plugin_xtalk.o ./Drivers/BSP/Components/VL53L8CX_ULD_API/src/vl53l8cx_plugin_xtalk.su

.PHONY: clean-Drivers-2f-BSP-2f-Components-2f-VL53L8CX_ULD_API-2f-src

