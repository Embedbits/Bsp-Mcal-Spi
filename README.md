# SPI Peripheral Driver

This module provides an abstraction layer for configuring and managing **SPI peripherals** on STM32C0 MCUs in **master or slave mode**.  
It supports SCK frequency with automatic prescaler calculation, frame format setup, NSS management, hardware CRC and data transfers in DMA, interrupt or polling mode.  
Different families are maintained in separate branches; users can switch to the appropriate branch for their MCU family. The public interface (`Spi_Port.h`, `Spi_Types.h`) is common for all families - features not available on STM32C0 are refused by the functions.

---

## Features

- Master and slave mode
- SCK frequency in Hz, baudrate prescaler (/2 … /256) is calculated from the APB clock (PCLK)
- Clock polarity and phase (SPI modes 0 - 3)
- Data size 4 - 16 bits, MSB / LSB first
- Communication direction: full-duplex, simplex TX, simplex RX, half-duplex
- Motorola and TI frame format
- NSS management: software or hardware (master output / slave input), NSS pulse between frames
- Hardware CRC (8 / 16 bits, configurable polynomial)
- Data transfer modes: DMA (any DMA1 channel, DMAMUX request), ISR, POLL (`Spi_Task()`) - same request, same callbacks
- Error detection: overrun, CRC error, mode fault, TI frame error
- Standardized request state return values
- Versioning support for module management

Not supported on STM32C0 (refused): data size above 16 bits, active high NSS, NSS pulse with software NSS, master idle timing (`Spi_Set_MasterTiming()` accepts zero cycles only), CRC length other than 8 / 16 bits or smaller than the data size, CRC initialized with ones, CRC in master half-duplex reception, I2S mode, multi-master (master with NSS input).

---

## Supported Hardware

| Peripheral | Devices                          | Clock (`SPI_CLK_SRC_PCLK`) | Data size  | CRC length              | Max frames per transfer |
|------------|----------------------------------|----------------------------|------------|-------------------------|-------------------------|
| SPI1       | all                              | PCLK (APB)                 | 4 - 16-bit | 8 / 16-bit (>= data)    | 65535                   |
| SPI2       | C051 / C071 / C091 / C092        | PCLK (APB)                 | 4 - 16-bit | 8 / 16-bit (>= data)    | 65535                   |

The kernel clock multiplexer of SPI1 (I2S1SEL) is used by I2S only - SPI mode is clocked by the APB clock. Highest SCK frequency is PCLK / 2 (24 MHz at 48 MHz PCLK).

DMA: `TxDmaChannelId` / `RxDmaChannelId` select any channel of DMA1 (`SPI_DMA_CHANNEL_1` ... `SPI_DMA_CHANNEL_3` on STM32C011 / C031, ... `_5` on STM32C051 / C071, ... `_7` on STM32C091 / C092; transmit and receive channel must differ), the SPI request (`DMA_REQ_SPIx_TX` / `DMA_REQ_SPIx_RX`) is routed to the channel by DMAMUX1. The channel is disabled before every arming (STM32C0 channel stays enabled after a normal mode transfer).

Interrupt priority (`IrqPriority`): 0 - 3 (Cortex-M0+, 2 priority bits). The interrupt handlers end without DSB - the Cortex-M0+ has no erratum 838869 (the STM32G4 / STM32H5 workaround is not needed).

### Device errata (ES0568 / ES0569 / ES0618 / ES0624 / ES0625)

ES0568: STM32C031, ES0569: STM32C011, ES0618: STM32C071, ES0624: STM32C051, ES0625: STM32C091 / C092 - the same SPI section 2.10 in all sheets.

| Erratum | Handling |
|---------|----------|
| 2.10.1 - BSY bit may stay high when SPI is disabled | master transmitter is disabled only with the transmit FIFO empty (FTLVL = 0) and BSY = 0; master receive-only transfer (half-duplex reception) ignores BSY |
| 2.10.2 - BSY bit may stay high at the end of data transfer in slave mode | slave transfers with reception end with the last received frame (BSY is not checked); slave transmitter without reception is disabled while its last frame is transmitted (transmit FIFO empty), BSY is checked afterwards |

---

## Public API

### Module Management
- `spi_ModuleVersion_t Spi_Get_ModuleVersion( void );`
- `spi_RequestState_t  Spi_Init( const spi_Config_t * const spiConfig );`
- `spi_RequestState_t  Spi_Deinit( spi_PeriphId_t periphId );`
- `void                Spi_Task( void );`
- `spi_RequestState_t  Spi_Get_DefaultConfig( spi_Config_t * const spiConfig );`

### Peripheral Configuration
All setters require that no transfer is running.
- `Spi_Get_PeriphState` (SPE - set only while a transfer is running)
- `Spi_Set_Mode` / `Spi_Get_Mode`
- `Spi_Set_BusFreq` / `Spi_Get_BusFreq`
- `Spi_Set_ClockMode` / `Spi_Get_ClockMode`
- `Spi_Set_DataSize` / `Spi_Get_DataSize`
- `Spi_Set_BitOrder` / `Spi_Get_BitOrder`
- `Spi_Set_Direction` / `Spi_Get_Direction`
- `Spi_Set_FrameFormat` / `Spi_Get_FrameFormat`

### NSS Management
- `Spi_Set_NssConfig` / `Spi_Get_NssConfig`
- `Spi_Set_MasterTiming` / `Spi_Get_MasterTiming` (zero cycles only)

### CRC
- `Spi_Set_CrcConfig` / `Spi_Get_CrcConfig`
- `Spi_Get_CrcValue`

### Data Transfers
- `Spi_Set_DataConfig` / `Spi_Get_DataConfig`
- `Spi_Set_XferStart` / `Spi_Set_XferStop`
- `Spi_Get_XferState` / `Spi_Get_XferError`

### Interrupts
- `Spi_Set_IrqPriority` / `Spi_Get_IrqPriority`

---

## Transfer Modes

The transfer mode is selected in `spi_DataConfig_t` and handled by a dedicated sub-module:

| Mode    | Source         | Description                                                                 |
|---------|----------------|-----------------------------------------------------------------------------|
| Polling | `Spi_Poll.c`   | Data register serviced by `Spi_Task()`, completion reported by callback     |
| ISR     | `Spi_Isr.c`    | Data register serviced in SPI interrupt (TXE / RXNE)                        |
| DMA     | `Spi_Dma.c`    | Frames moved by DMA channels, end of transfer by DMA transfer complete      |

All modes share the same `spi_XferRequest_t` and the same callbacks:
- `XferCompleteCallback` - all frames of the request were transferred
- `ErrorCallback` - transfer terminated by an error (`spi_XferErrorId_t`)

Every frame occupies 1 / 2 bytes of the buffer (data size 4 - 8 / 9 - 16 bits, little endian, right aligned). The data register is accessed by 8-bit accesses for frames up to 8 bits (RXNE threshold FRXTH = 8 bits) and by 16-bit accesses otherwise - the FIFO does not pack data. Buffer use depends on the direction:

| Direction   | TxData                                         | RxData                                         |
|-------------|------------------------------------------------|------------------------------------------------|
| Full-duplex | optional (SPI_NULL_PTR - zero frames are sent) | optional (SPI_NULL_PTR - frames are discarded) |
| Simplex TX  | required                                       | ignored                                        |
| Simplex RX  | ignored                                        | required                                       |
| Half-duplex | set for transmission (RxData = SPI_NULL_PTR)   | set for reception (TxData = SPI_NULL_PTR)      |

STM32C0 SPI has 32-bit FIFOs, but no transfer counter and no end of transfer flag - the module counts the frames and finishes the transfer when all frames were moved, the CRC frame(s) were received and the transmission ended (transmit FIFO empty, BSY = 0). Frames left in the receive FIFO are read out at the end of every transfer, data left in the transmit FIFO of an aborted / failed transfer are removed by the peripheral reset (the configuration is restored). Hardware configuration of the directions:

| Direction   | Master                                               | Slave                              |
|-------------|------------------------------------------------------|------------------------------------|
| Full-duplex | 2 lines                                              | 2 lines                            |
| Simplex TX  | bidirectional output (MOSI)                          | 2 lines, received frames discarded |
| Simplex RX  | 2 lines, zero frames transmitted (leave MOSI unused) | receive only (RXONLY)              |
| Half-duplex | bidirectional MOSI, reception stopped in last frame  | bidirectional MISO                 |

---

## GPIO Configuration

Pins are given in `spi_Config_t` (`SckPin`, `MisoPin`, `MosiPin`, `NssPin`) and configured by `Spi_Init()` as push-pull alternate function with `PinSpeed`. SCK gets pull-down (CPOL = 0) or pull-up (CPOL = 1) so the line keeps its idle level while the peripheral is disabled between transfers (`Spi_Set_ClockMode()` updates the pull), NSS gets pull-up. The pins are selected from the pin tables `spi_SckPin_t` / `spi_MisoPin_t` / `spi_MosiPin_t` / `spi_NssPin_t` (e.g. `SPI_SCK_PIN_SPI1_PA5`, `SPI_MISO_PIN_SPI1_PA6`, `SPI_NSS_PIN_SPI1_PA4`) - only pins available on the selected device line are defined. The pin tables were generated from the STM32CubeMX database, the alternate function of the item is part of its value. A pin missing in the tables can be encoded by `SPI_PIN_ENCODE( periph, port, pin, alternate function )` (alternate function number from the device datasheet). The pin must belong to `PeriphId`, otherwise `Spi_Init()` returns error. Use the `SPI_*_PIN_UNUSED` item of the table (equal to `SPI_PIN_UNUSED`) for signals not configured by the module (e.g. MISO in simplex TX, NSS with software NSS).

---

## Usage

```c
static const spi_DataConfig_t spiData =
{
    .XferMode             = SPI_XFER_MODE_DMA,
    .TxDmaPeriphId        = SPI_DMA_PERIPH_1,
    .TxDmaChannelId       = SPI_DMA_CHANNEL_1,   /* DMA1 channel 1 - DMAMUX SPI1_TX */
    .TxDmaPriority        = SPI_DMA_PRIORITY_LOW,
    .RxDmaPeriphId        = SPI_DMA_PERIPH_1,
    .RxDmaChannelId       = SPI_DMA_CHANNEL_2,   /* DMA1 channel 2 - DMAMUX SPI1_RX */
    .RxDmaPriority        = SPI_DMA_PRIORITY_HIGH,
    .IrqPriority          = 2u,
    .XferCompleteCallback = App_SpiDone,
    .ErrorCallback        = App_SpiError,
};

spi_Config_t spiConfig;

(void)Spi_Get_DefaultConfig( &spiConfig );

spiConfig.PeriphId   = SPI_PERIPH_1;
spiConfig.BusFreq    = 8000000u;
spiConfig.DataConfig = &spiData;
spiConfig.SckPin     = SPI_SCK_PIN_SPI1_PA5;
spiConfig.MisoPin    = SPI_MISO_PIN_SPI1_PA6;
spiConfig.MosiPin    = SPI_MOSI_PIN_SPI1_PA7;

(void)Spi_Init( &spiConfig );

/* Full-duplex transfer of 4 bytes (slave select driven by application GPIO) */
static const spi_Data_t txData[ 4u ] = { 0x9Fu, 0x00u, 0x00u, 0x00u };
static spi_Data_t       rxData[ 4u ];

const spi_XferRequest_t request =
{
    .TxData   = txData,
    .RxData   = rxData,
    .XferSize = 4u,
};

(void)Spi_Set_XferStart( SPI_PERIPH_1, &request );
```

---

## Usage Notes

- The peripheral is enabled (SPE) only for the duration of one transfer. With hardware NSS the master drives NSS low for the whole transfer (with NSS pulse NSS is released for one SCK period between the frames - Motorola format, CPHA = 0). With software NSS the slave select has to be driven by the application.
- The real SCK frequency is the closest lower value reachable by the prescaler - read it back with `Spi_Get_BusFreq()`. After a change of the APB clock the frequency has to be configured again.
- CRC is reset by `Spi_Init()` - configure it afterwards with `Spi_Set_CrcConfig()`. The data size can not exceed the length of the enabled CRC. 16-bit CRC of frames up to 8 bits is transferred as two frames.
- The SPI CRC calculator supports odd polynomials only - even polynomials are refused.
- Master transfers are clocked frame by frame in ISR / POLL mode (next frame after the previous one was received) - the receiver can not overrun. End of transfer busy-waits for the CRC frame(s) and the frames left in the transmit FIFO in the context of the event (SPI / DMA interrupt, `Spi_Task()`).
- Master half-duplex reception clocks continuously: the peripheral is disabled one SCK period after the last but one frame was read (RM0490 "Disabling the SPI"). The SCK period is measured by the SysTick counter (read only) when it runs, otherwise estimated by a busy-wait loop. Additional frames clocked after the stop stay in the receive FIFO and are discarded at the end of the transfer.
- Slave transfers and master half-duplex reception are clocked independently of the module - overrun is reported if frames are not read in time.
- Slave half-duplex transmission ends when the last frame was moved to the shift register and BSY is cleared - the master has to clock the frames without gaps.
- CRC in ISR / POLL mode: the CRC frame follows the last data frame without gap - the last received data frame has to be read within one frame period.
- DMA mode: frames of 9 - 16 bits require buffers aligned to 2 bytes.

---

## Integration Tests

`Tests/IntegrationTests` (EmBi_Platform `CMake/IntegrationTesting`, 14 test cases) need no external wiring: the SPI1 master (SCK PA5, MISO PA6, MOSI PA7, NSS PA4 - present on every STM32C0 line) receives the level of its data line set by the pull-up / pull-down of the GPIO. They cover the clock and bus frequency, transfers in POLL / ISR / DMA mode with frames of 5 / 8 / 12 / 16 bits, the CRC-8 and CRC-16 check (zero frames pass, all ones frames fail) with the transmit CRC compared to a software CRC, the SCK frequency measured by the SysTick reference time, master half-duplex reception in every mode, hardware NSS and NSS pulse (pin level sampled during the transfer), a slave transfer stopped by the application and SPI2 (PB13 / PB14 / PB15, DMA1 channels 3 / 4, ignored on STM32C011 / C031). The tests are compiled and linked for STM32C011x6 / C071xB / C092xC only - no STM32C0 board is available, they were never run on hardware. STM32C011x4 (16 KB flash) is too small for the test firmware (about 22 KB).

---

## 🛠 CMake Integration

```cmake
target_link_libraries(User_Lib PRIVATE Spi_Lib)
```

1. Link `Spi_Lib` to your CMake library.
2. Include `Spi_Port.h` in your project.

---

## License

This project is licensed under the **Creative Commons Attribution–NonCommercial 4.0 International (CC BY-NC 4.0)**.

You are free to use, modify, and share this work for **non-commercial purposes**, provided appropriate credit is given.

See [LICENSE.md](LICENSE.md) for full terms or visit [creativecommons.org/licenses/by-nc/4.0](https://creativecommons.org/licenses/by-nc/4.0/).

---

## Authors

- **Mr.Nobody** — [embedbits.com](https://embedbits.com)

Contributions are welcome! Please open a pull request.

---

## 🌐 Useful Links

- [STM32CubeIDE](https://www.st.com/en/development-tools/stm32cubeide.html)
- [Azure DevOps](https://azure.microsoft.com/en-us/services/devops/)
- [Embedbits Github](https://github.com/Embedbits)
- [CC BY-NC 4.0 License](https://creativecommons.org/licenses/by-nc/4.0/)
