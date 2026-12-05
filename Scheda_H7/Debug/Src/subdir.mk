################################################################################
# Automatically-generated file. Do not edit!
# Toolchain: GNU Tools for STM32 (14.3.rel1)
################################################################################

# Add inputs and outputs from these tool invocations to the build variables 
C_SRCS += \
../Src/adc.c \
../Src/can_comm.c \
../Src/crc.c \
../Src/custom_bus.c \
../Src/custom_motion_sensors.c \
../Src/custom_motion_sensors_ex.c \
../Src/dma.c \
../Src/freertos.c \
../Src/fsm_logic.c \
../Src/gpio.c \
../Src/i2c.c \
../Src/main.c \
../Src/mcp2515.c \
../Src/octospi.c \
../Src/pdm2pcm.c \
../Src/robokit_mag.c \
../Src/robokit_tof.c \
../Src/sai.c \
../Src/spi.c \
../Src/stm32h7xx_hal_msp.c \
../Src/stm32h7xx_hal_timebase_tim.c \
../Src/stm32h7xx_it.c \
../Src/syscalls.c \
../Src/sysmem.c \
../Src/system_stm32h7xx.c \
../Src/tim.c \
../Src/usart.c \
../Src/vl53l8cx_platform.c 

OBJS += \
./Src/adc.o \
./Src/can_comm.o \
./Src/crc.o \
./Src/custom_bus.o \
./Src/custom_motion_sensors.o \
./Src/custom_motion_sensors_ex.o \
./Src/dma.o \
./Src/freertos.o \
./Src/fsm_logic.o \
./Src/gpio.o \
./Src/i2c.o \
./Src/main.o \
./Src/mcp2515.o \
./Src/octospi.o \
./Src/pdm2pcm.o \
./Src/robokit_mag.o \
./Src/robokit_tof.o \
./Src/sai.o \
./Src/spi.o \
./Src/stm32h7xx_hal_msp.o \
./Src/stm32h7xx_hal_timebase_tim.o \
./Src/stm32h7xx_it.o \
./Src/syscalls.o \
./Src/sysmem.o \
./Src/system_stm32h7xx.o \
./Src/tim.o \
./Src/usart.o \
./Src/vl53l8cx_platform.o 

C_DEPS += \
./Src/adc.d \
./Src/can_comm.d \
./Src/crc.d \
./Src/custom_bus.d \
./Src/custom_motion_sensors.d \
./Src/custom_motion_sensors_ex.d \
./Src/dma.d \
./Src/freertos.d \
./Src/fsm_logic.d \
./Src/gpio.d \
./Src/i2c.d \
./Src/main.d \
./Src/mcp2515.d \
./Src/octospi.d \
./Src/pdm2pcm.d \
./Src/robokit_mag.d \
./Src/robokit_tof.d \
./Src/sai.d \
./Src/spi.d \
./Src/stm32h7xx_hal_msp.d \
./Src/stm32h7xx_hal_timebase_tim.d \
./Src/stm32h7xx_it.d \
./Src/syscalls.d \
./Src/sysmem.d \
./Src/system_stm32h7xx.d \
./Src/tim.d \
./Src/usart.d \
./Src/vl53l8cx_platform.d 


# Each subdirectory must supply rules for building sources it contributes
Src/%.o Src/%.su Src/%.cyclo: ../Src/%.c Src/subdir.mk
	arm-none-eabi-gcc "$<" -mcpu=cortex-m7 -std=gnu11 -g3 -DDEBUG -DUSE_PWR_DIRECT_SMPS_SUPPLY -DUSE_HAL_DRIVER -DSTM32H725xx -c -I../Inc -I../Drivers/BSP/Components/VL53L8CX_ULD_API/inc -IC:/Users/solon/STM32Cube/Repository/STM32Cube_FW_H7_V1.13.1/Drivers/STM32H7xx_HAL_Driver/Inc -IC:/Users/solon/STM32Cube/Repository/STM32Cube_FW_H7_V1.13.1/Drivers/STM32H7xx_HAL_Driver/Inc/Legacy -IC:/Users/solon/STM32Cube/Repository/STM32Cube_FW_H7_V1.13.1/Middlewares/Third_Party/FreeRTOS/Source/include -IC:/Users/solon/STM32Cube/Repository/STM32Cube_FW_H7_V1.13.1/Middlewares/Third_Party/FreeRTOS/Source/CMSIS_RTOS_V2 -IC:/Users/solon/STM32Cube/Repository/STM32Cube_FW_H7_V1.13.1/Middlewares/Third_Party/FreeRTOS/Source/portable/GCC/ARM_CM4F -IC:/Users/solon/STM32Cube/Repository/STM32Cube_FW_H7_V1.13.1/Drivers/CMSIS/RTOS2/Include -IC:/Users/solon/STM32Cube/Repository/STM32Cube_FW_H7_V1.13.1/Middlewares/ST/STM32_Audio/Addons/PDM/Inc -IC:/Users/solon/STM32Cube/Repository/STM32Cube_FW_H7_V1.13.1/Drivers/CMSIS/Device/ST/STM32H7xx/Include -IC:/Users/solon/STM32Cube/Repository/STM32Cube_FW_H7_V1.13.1/Drivers/CMSIS/Include -IC:/Users/volzo/STM32Cube/Repository/STM32Cube_FW_H7_V1.13.1/Drivers/STM32H7xx_HAL_Driver/Inc -IC:/Users/volzo/STM32Cube/Repository/STM32Cube_FW_H7_V1.13.1/Drivers/STM32H7xx_HAL_Driver/Inc/Legacy -IC:/Users/volzo/STM32Cube/Repository/STM32Cube_FW_H7_V1.13.1/Middlewares/Third_Party/FreeRTOS/Source/include -IC:/Users/volzo/STM32Cube/Repository/STM32Cube_FW_H7_V1.13.1/Middlewares/Third_Party/FreeRTOS/Source/CMSIS_RTOS_V2 -IC:/Users/volzo/STM32Cube/Repository/STM32Cube_FW_H7_V1.13.1/Middlewares/Third_Party/FreeRTOS/Source/portable/GCC/ARM_CM4F -IC:/Users/volzo/STM32Cube/Repository/STM32Cube_FW_H7_V1.13.1/Drivers/CMSIS/RTOS2/Include -IC:/Users/volzo/STM32Cube/Repository/STM32Cube_FW_H7_V1.13.1/Middlewares/ST/STM32_Audio/Addons/PDM/Inc -IC:/Users/volzo/STM32Cube/Repository/STM32Cube_FW_H7_V1.13.1/Drivers/CMSIS/Device/ST/STM32H7xx/Include -IC:/Users/volzo/STM32Cube/Repository/STM32Cube_FW_H7_V1.13.1/Drivers/CMSIS/Include -IC:/Users/volzo/STM32Cube/Repository//Packs/STMicroelectronics/X-CUBE-MEMS1/13.1.0/Drivers/BSP/Components/lis2mdl -IC:/Users/volzo/STM32Cube/Repository//Packs/STMicroelectronics/X-CUBE-MEMS1/13.1.0/Drivers/BSP/Components/Common -O0 -ffunction-sections -fdata-sections -Wall -fstack-usage -fcyclomatic-complexity -MMD -MP -MF"$(@:%.o=%.d)" -MT"$@" --specs=nano.specs -mfpu=fpv5-d16 -mfloat-abi=hard -mthumb -o "$@"

clean: clean-Src

clean-Src:
	-$(RM) ./Src/adc.cyclo ./Src/adc.d ./Src/adc.o ./Src/adc.su ./Src/can_comm.cyclo ./Src/can_comm.d ./Src/can_comm.o ./Src/can_comm.su ./Src/crc.cyclo ./Src/crc.d ./Src/crc.o ./Src/crc.su ./Src/custom_bus.cyclo ./Src/custom_bus.d ./Src/custom_bus.o ./Src/custom_bus.su ./Src/custom_motion_sensors.cyclo ./Src/custom_motion_sensors.d ./Src/custom_motion_sensors.o ./Src/custom_motion_sensors.su ./Src/custom_motion_sensors_ex.cyclo ./Src/custom_motion_sensors_ex.d ./Src/custom_motion_sensors_ex.o ./Src/custom_motion_sensors_ex.su ./Src/dma.cyclo ./Src/dma.d ./Src/dma.o ./Src/dma.su ./Src/freertos.cyclo ./Src/freertos.d ./Src/freertos.o ./Src/freertos.su ./Src/fsm_logic.cyclo ./Src/fsm_logic.d ./Src/fsm_logic.o ./Src/fsm_logic.su ./Src/gpio.cyclo ./Src/gpio.d ./Src/gpio.o ./Src/gpio.su ./Src/i2c.cyclo ./Src/i2c.d ./Src/i2c.o ./Src/i2c.su ./Src/main.cyclo ./Src/main.d ./Src/main.o ./Src/main.su ./Src/mcp2515.cyclo ./Src/mcp2515.d ./Src/mcp2515.o ./Src/mcp2515.su ./Src/octospi.cyclo ./Src/octospi.d ./Src/octospi.o ./Src/octospi.su ./Src/pdm2pcm.cyclo ./Src/pdm2pcm.d ./Src/pdm2pcm.o ./Src/pdm2pcm.su ./Src/robokit_mag.cyclo ./Src/robokit_mag.d ./Src/robokit_mag.o ./Src/robokit_mag.su ./Src/robokit_tof.cyclo ./Src/robokit_tof.d ./Src/robokit_tof.o ./Src/robokit_tof.su ./Src/sai.cyclo ./Src/sai.d ./Src/sai.o ./Src/sai.su ./Src/spi.cyclo ./Src/spi.d ./Src/spi.o ./Src/spi.su ./Src/stm32h7xx_hal_msp.cyclo ./Src/stm32h7xx_hal_msp.d ./Src/stm32h7xx_hal_msp.o ./Src/stm32h7xx_hal_msp.su ./Src/stm32h7xx_hal_timebase_tim.cyclo ./Src/stm32h7xx_hal_timebase_tim.d ./Src/stm32h7xx_hal_timebase_tim.o ./Src/stm32h7xx_hal_timebase_tim.su ./Src/stm32h7xx_it.cyclo ./Src/stm32h7xx_it.d ./Src/stm32h7xx_it.o ./Src/stm32h7xx_it.su ./Src/syscalls.cyclo ./Src/syscalls.d ./Src/syscalls.o ./Src/syscalls.su ./Src/sysmem.cyclo ./Src/sysmem.d ./Src/sysmem.o ./Src/sysmem.su ./Src/system_stm32h7xx.cyclo ./Src/system_stm32h7xx.d ./Src/system_stm32h7xx.o ./Src/system_stm32h7xx.su ./Src/tim.cyclo ./Src/tim.d ./Src/tim.o ./Src/tim.su ./Src/usart.cyclo ./Src/usart.d ./Src/usart.o ./Src/usart.su ./Src/vl53l8cx_platform.cyclo ./Src/vl53l8cx_platform.d ./Src/vl53l8cx_platform.o ./Src/vl53l8cx_platform.su

.PHONY: clean-Src

