/* hal_stm32f072.c - registers only (CMSIS headers, no HAL). Clock: 8 MHz crystal x 6 = 48 MHz. */
#include "board.h"
#include "hal.h"

#define VREFINT_CAL (*(const uint16_t *)0x1FFFF7BAu)     /* factory reading of VREFINT at 3.3 V */

static volatile uint32_t s_ms;
static volatile uint8_t  s_rx[32], s_rx_w;
static uint8_t s_rx_r;

void SysTick_Handler(void) { s_ms++; }

void USART2_IRQHandler(void)
{
    if (USART2->ISR & USART_ISR_RXNE) {
        s_rx[s_rx_w % sizeof s_rx] = (uint8_t)USART2->RDR;
        s_rx_w++;
    }
    USART2->ICR = USART_ICR_ORECF | USART_ICR_FECF | USART_ICR_NCF;
}

static void pin_mode(GPIO_TypeDef *g, unsigned pin, unsigned mode, unsigned af)
{
    g->AFR[pin >> 3] = (g->AFR[pin >> 3] & ~(0xFu << (4 * (pin & 7)))) | af << (4 * (pin & 7));
    g->OSPEEDR |= 3u << (2 * pin);
    g->MODER = (g->MODER & ~(3u << (2 * pin))) | mode << (2 * pin);
}
enum { IN = 0, OUT = 1, AF = 2, ANALOG = 3 };

static void clock_init(void)
{
    RCC->CR |= RCC_CR_HSEON;
    for (uint32_t i = 0; i < 500000 && !(RCC->CR & RCC_CR_HSERDY); i++) {}
    FLASH->ACR = FLASH_ACR_PRFTBE | FLASH_ACR_LATENCY;
    if (RCC->CR & RCC_CR_HSERDY)
        RCC->CFGR = RCC_CFGR_PLLSRC_HSE_PREDIV | RCC_CFGR_PLLMUL6;
    else                                                  /* dead crystal: record anyway, CAN may not work */
        RCC->CFGR = RCC_CFGR_PLLSRC_HSI_DIV2 | RCC_CFGR_PLLMUL12;
    RCC->CR |= RCC_CR_PLLON;
    while (!(RCC->CR & RCC_CR_PLLRDY)) {}
    RCC->CFGR |= RCC_CFGR_SW_PLL;
    while ((RCC->CFGR & RCC_CFGR_SWS) != RCC_CFGR_SWS_PLL) {}
    SystemCoreClock = 48000000;
    SysTick_Config(48000);
}

static void spi_init(SPI_TypeDef *s, uint32_t br)
{
    s->CR2 = SPI_CR2_FRXTH | 7u << SPI_CR2_DS_Pos;        /* 8 bit */
    s->CR1 = SPI_CR1_MSTR | SPI_CR1_SSM | SPI_CR1_SSI | br << SPI_CR1_BR_Pos | SPI_CR1_SPE;   /* mode 0 */
}

static void can_init(void)
{
    CAN->MCR = CAN_MCR_INRQ;                              /* also leaves sleep mode */
    for (uint32_t i = 0; i < 100000 && !(CAN->MSR & CAN_MSR_INAK); i++) {}
    CAN->MCR |= CAN_MCR_ABOM | CAN_MCR_TXFP | CAN_MCR_NART;    /* old telemetry is not worth repeating */
    /* 48 MHz / 6 = 8 MHz: 16 quanta = 1 + 13 + 2, sample point 87.5 %, 500 kbit/s */
    CAN->BTR = 1u << CAN_BTR_SJW_Pos | 1u << CAN_BTR_TS2_Pos | 12u << CAN_BTR_TS1_Pos | 5u;
    CAN->MCR &= ~CAN_MCR_INRQ;                            /* finishes by itself once the bus is idle */
}

static void adc_init(void)
{
    ADC1->CFGR2 = 0;                                      /* own 14 MHz clock */
    ADC1->CR = ADC_CR_ADCAL;
    while (ADC1->CR & ADC_CR_ADCAL) {}
    ADC->CCR = ADC_CCR_VREFEN;
    ADC1->SMPR = 7;
    ADC1->ISR = ADC_ISR_ADRDY;
    do { ADC1->CR |= ADC_CR_ADEN; } while (!(ADC1->ISR & ADC_ISR_ADRDY));
}

void board_init(void)
{
    clock_init();
    RCC->AHBENR  |= RCC_AHBENR_GPIOAEN | RCC_AHBENR_GPIOBEN;
    RCC->APB2ENR |= RCC_APB2ENR_SPI1EN | RCC_APB2ENR_ADCEN;
    RCC->APB1ENR |= RCC_APB1ENR_SPI2EN | RCC_APB1ENR_USART2EN | RCC_APB1ENR_CANEN | RCC_APB1ENR_TIM2EN;

    IMU_CS_PORT->BSRR = PIN(IMU_CS_PIN); BARO_CS_PORT->BSRR = PIN(BARO_CS_PIN); FLASH_CS_PORT->BSRR = PIN(FLASH_CS_PIN);
    pin_mode(IMU_CS_PORT, IMU_CS_PIN, OUT, 0);
    pin_mode(BARO_CS_PORT, BARO_CS_PIN, OUT, 0);
    pin_mode(FLASH_CS_PORT, FLASH_CS_PIN, OUT, 0);
    pin_mode(LED_PORT, LED_REC_PIN, OUT, 0);
    pin_mode(LED_PORT, LED_ERR_PIN, OUT, 0);
    pin_mode(IMU_INT_PORT, IMU_INT_PIN, IN, 0);
    pin_mode(GPIOA, 0, ANALOG, 0);
    for (unsigned p = 5; p <= 7; p++) pin_mode(GPIOA, p, AF, 0);          /* SPI1 */
    for (unsigned p = 13; p <= 15; p++) pin_mode(GPIOB, p, AF, 0);        /* SPI2 */
    for (unsigned p = 1; p <= 3; p++) pin_mode(GPIOA, p, AF, 1);          /* USART2 DE, TX, RX */
    GPIOA->PUPDR |= 1u << (2 * 3);                        /* RX floats while the transceiver transmits */
    pin_mode(GPIOB, 8, AF, 4); pin_mode(GPIOB, 9, AF, 4);                 /* CAN */

    TIM2->PSC = 47; TIM2->EGR = TIM_EGR_UG; TIM2->CR1 = TIM_CR1_CEN;      /* free-running microseconds */
    spi_init(SPI1, 2);                                    /* 6 MHz: IMU allows 10, barometer 20 */
    spi_init(SPI2, 1);                                    /* 12 MHz */

    USART2->BRR = (48000000u + RS485_BAUD / 2) / RS485_BAUD;
    USART2->CR3 = USART_CR3_DEM;                          /* PA1 drives the RS-485 transceiver by itself */
    USART2->CR1 = 8u << USART_CR1_DEAT_Pos | 8u << USART_CR1_DEDT_Pos | USART_CR1_RXNEIE | USART_CR1_TE |
                  USART_CR1_RE | USART_CR1_UE;
    NVIC_EnableIRQ(USART2_IRQn);
    can_init();
    adc_init();

    IWDG->KR = 0xCCCC; IWDG->KR = 0x5555;                 /* watchdog, about 2 s */
    IWDG->PR = 4; IWDG->RLR = 1250;
}

int board_imu_ready(void) { return (IMU_INT_PORT->IDR & PIN(IMU_INT_PIN)) != 0; }

static uint8_t xfer(SPI_TypeDef *s, uint8_t b)
{
    while (!(s->SR & SPI_SR_TXE)) {}
    *(volatile uint8_t *)&s->DR = b;
    while (!(s->SR & SPI_SR_RXNE)) {}
    return *(volatile uint8_t *)&s->DR;
}

void hal_spi(spi_dev_t dev, const uint8_t *hdr, size_t nhdr, const uint8_t *tx, uint8_t *rx, size_t n)
{
    SPI_TypeDef *s = dev == DEV_FLASH ? SPI2 : SPI1;
    GPIO_TypeDef *port = dev == DEV_IMU ? IMU_CS_PORT : dev == DEV_BARO ? BARO_CS_PORT : FLASH_CS_PORT;
    uint32_t pin = PIN(dev == DEV_IMU ? IMU_CS_PIN : dev == DEV_BARO ? BARO_CS_PIN : FLASH_CS_PIN);
    port->BRR = pin;
    while (nhdr--) xfer(s, *hdr++);
    while (n--) {
        uint8_t r = xfer(s, tx ? *tx++ : 0);
        if (rx) *rx++ = r;
    }
    while (s->SR & SPI_SR_BSY) {}
    port->BSRR = pin;
}

uint32_t hal_ms(void) { return s_ms; }
uint32_t hal_us(void) { return TIM2->CNT; }
void hal_watchdog(void) { IWDG->KR = 0xAAAA; }
void hal_delay_ms(uint32_t ms) { uint32_t t = s_ms; while (s_ms - t <= ms) hal_watchdog(); }

static uint32_t adc_read(uint32_t ch)
{
    ADC1->CHSELR = 1u << ch;
    ADC1->CR |= ADC_CR_ADSTART;
    while (!(ADC1->ISR & ADC_ISR_EOC)) {}
    return ADC1->DR;
}

uint16_t hal_vbat_mv(void)
{
    uint32_t ref = adc_read(17), v = adc_read(0);
    if (!ref) return 0;
    uint32_t vdda = 3300u * VREFINT_CAL / ref;
    return (uint16_t)(v * vdda / 4095u * 122u / 22u);     /* 100 k / 22 k divider */
}

void hal_leds(int rec, int err)
{
    LED_PORT->BSRR = PIN(LED_REC_PIN + (rec ? 0 : 16)) | PIN(LED_ERR_PIN + (err ? 0 : 16));
}

void hal_can_send(uint16_t id, const uint8_t d[8])
{
    unsigned m = CAN->TSR & CAN_TSR_TME0 ? 0 : CAN->TSR & CAN_TSR_TME1 ? 1 : CAN->TSR & CAN_TSR_TME2 ? 2 : 3;
    if (m == 3) return;                                   /* nobody on the bus: never wait for it */
    CAN_TxMailBox_TypeDef *t = &CAN->sTxMailBox[m];
    t->TIR = (uint32_t)id << CAN_TI0R_STID_Pos;
    t->TDTR = 8;
    t->TDLR = (uint32_t)d[0] | (uint32_t)d[1] << 8 | (uint32_t)d[2] << 16 | (uint32_t)d[3] << 24;
    t->TDHR = (uint32_t)d[4] | (uint32_t)d[5] << 8 | (uint32_t)d[6] << 16 | (uint32_t)d[7] << 24;
    t->TIR |= CAN_TI0R_TXRQ;
}

void hal_serial_write(const uint8_t *b, size_t n)
{
    while (n--) {
        while (!(USART2->ISR & USART_ISR_TXE)) {}
        USART2->TDR = *b++;
    }
}

int hal_serial_getc(void)
{
    if (s_rx_r == s_rx_w) return -1;
    return s_rx[s_rx_r++ % sizeof s_rx];
}
