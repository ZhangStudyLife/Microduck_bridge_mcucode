#include "at32f402_405.h"

enum {
    WHO_AM_I = 0x0F, CTRL1 = 0x10, CTRL2 = 0x11, CTRL3 = 0x12,
    STATUS_REG = 0x1E, OUTX_L_G = 0x22
};

/* Inspect imu in Keil Watch. Axes are raw signed X, Y, Z values. */
volatile struct {
    uint32_t id;
    uint32_t samples;
    int16_t gyro[3];
    int16_t accel[3];
} imu;

static void spi_init_imu(void)
{
    gpio_init_type gpio;
    spi_init_type spi;

    crm_periph_clock_enable(CRM_GPIOA_PERIPH_CLOCK, TRUE);
    crm_periph_clock_enable(CRM_SPI1_PERIPH_CLOCK, TRUE);
    gpio_default_para_init(&gpio);
    GPIOA->scr = GPIO_PINS_4;
    gpio.gpio_pins = GPIO_PINS_4;
    gpio.gpio_mode = GPIO_MODE_OUTPUT;
    gpio_init(GPIOA, &gpio);

    /* PA5 SCK, PA6 MISO, PA7 MOSI */
    gpio_pin_mux_config(GPIOA, GPIO_PINS_SOURCE5, GPIO_MUX_5);
    gpio_pin_mux_config(GPIOA, GPIO_PINS_SOURCE6, GPIO_MUX_5);
    gpio_pin_mux_config(GPIOA, GPIO_PINS_SOURCE7, GPIO_MUX_5);
    gpio.gpio_pins = GPIO_PINS_5 | GPIO_PINS_6 | GPIO_PINS_7;
    gpio.gpio_mode = GPIO_MODE_MUX;
    gpio_init(GPIOA, &gpio);

    spi_default_para_init(&spi);
    spi.master_slave_mode = SPI_MODE_MASTER;
    spi.mclk_freq_division = SPI_MCLK_DIV_8;
    spi.clock_polarity = SPI_CLOCK_POLARITY_HIGH;
    spi.clock_phase = SPI_CLOCK_PHASE_2EDGE;
    spi.cs_mode_selection = SPI_CS_SOFTWARE_MODE;
    spi_init(SPI1, &spi);
    spi_enable(SPI1, TRUE);
}

static uint8_t transfer(uint8_t value)
{
    while (!(SPI1->sts & SPI_I2S_TDBE_FLAG)) {}
    SPI1->dt = value;
    while (!(SPI1->sts & SPI_I2S_RDBF_FLAG)) {}
    return (uint8_t)SPI1->dt;
}

static void write_reg(uint8_t reg, uint8_t value)
{
    GPIOA->clr = GPIO_PINS_4;
    transfer(reg);
    transfer(value);
    GPIOA->scr = GPIO_PINS_4;
}

static uint8_t read_reg(uint8_t reg)
{
    GPIOA->clr = GPIO_PINS_4;
    transfer(reg | 0x80);
    uint8_t value = transfer(0);
    GPIOA->scr = GPIO_PINS_4;
    return value;
}

static int16_t read_axis(void)
{
    uint16_t lo = transfer(0);
    return (int16_t)(lo | (transfer(0) << 8));
}

int main(void)
{
    spi_init_imu();
    do {
        imu.id = read_reg(WHO_AM_I);
    } while (imu.id != 0x70);

    write_reg(CTRL3, 0x01);  /* Software reset */
    while (read_reg(CTRL3) & 1) {}
    write_reg(CTRL3, 0x44);  /* Block data update, auto-increment */
    write_reg(CTRL1, 0x05);  /* Accelerometer, 60 Hz */
    write_reg(CTRL2, 0x05);  /* Gyroscope, 60 Hz */

    for (;;) {
        if ((read_reg(STATUS_REG) & 3) != 3)
            continue;

        GPIOA->clr = GPIO_PINS_4;
        transfer(OUTX_L_G | 0x80);
        for (int i = 0; i < 3; ++i)
            imu.gyro[i] = read_axis();
        for (int i = 0; i < 3; ++i)
            imu.accel[i] = read_axis();
        GPIOA->scr = GPIO_PINS_4;
        ++imu.samples;
    }
}
