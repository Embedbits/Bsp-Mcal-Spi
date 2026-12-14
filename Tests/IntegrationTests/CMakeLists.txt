#===================== Integration tests configuration ========================#
# Integration tests of Spi module on target (STM32C0, compile and link only). Registered in module
# CMakeLists.txt by IntegrationTesting_AddPath() and created by
# IntegrationTesting_Generate() in "IntegrationTest" build
# (see EmBi_Platform/CMake/IntegrationTesting/README.md).
#
# No external wiring: the master receives the level of its data line (pull-up / pull-down of the GPIO).
#
# The test set is independent - target interface (entry point, initialization,
# fault handlers, system reset) is implemented by ItTarget_Spi.c and
# all libraries of the firmware are listed here.

# StartUp calls BspMain() - the entry point of the test firmware is provided by
# the test set (BspMain.h, ItTarget_Spi.c)
if(NOT TARGET BspMain_Lib)
    add_library(BspMain_Lib INTERFACE)
    target_include_directories(BspMain_Lib INTERFACE ${CMAKE_CURRENT_SOURCE_DIR})
endif()


IntegrationTesting_Add_Test(
    NAME            Spi
    TEST_SOURCE     ItTest_Spi.c
    SOURCES         ItTarget_Spi.c      # Target interface of the test set
    LINK_LIBS       StartUp_Lib         # Startup code (calls BspMain)
                    Nvic_Lib            # Fault handlers, system reset (ItTarget), SysTick handler
                    Spi_Lib             # Module under test
                    Rcc_Lib             # SPI clock state verification, SysTick interval
                    Dma_Lib             # DMA channels of the SPI
                    Gpio_Lib            # Pull of the data line, NSS pin level
    TIMEOUT         60
)
