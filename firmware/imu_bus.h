#pragma once
#include "imu_packet.h"
static void imu_i2c_setup(void) {
    RCC->AHB2ENR|=RCC_AHB2ENR_GPIOAEN;
    (void)RCC->AHB2ENR;
    RCC->APB1ENR1|=RCC_APB1ENR1_I2C2EN;
    (void)RCC->APB1ENR1;
    RCC->APB1RSTR1|=RCC_APB1RSTR1_I2C2RST;
    RCC->APB1RSTR1&=~RCC_APB1RSTR1_I2C2RST;
    CLEAR_BIT(RCC->CCIPR,RCC_CCIPR_I2C2SEL); /* PCLK1 at 16 MHz */
    GPIOA->OTYPER|=0x300u;
    MODIFY_REG(GPIOA->PUPDR,0xf0000u,0);
    MODIFY_REG(GPIOA->AFR[1],0xffu,0x44u);
    MODIFY_REG(GPIOA->OSPEEDR,0xf0000u,0x50000u);
    MODIFY_REG(GPIOA->MODER,0xf0000u,0xa0000u);
    /* RM0440 table 360, standard mode. Slightly extend high and low times. */
    I2C2->TIMINGR=0x30421115u;
    I2C2->CR1=I2C_CR1_PE;
}
static unsigned imu_wait(uint32_t flag,uint32_t start) {
    for(;;) {
        uint32_t r=I2C2->ISR;
        if(r&(I2C_ISR_ARLO|I2C_ISR_BERR|I2C_ISR_OVR)) return IMU_BUS;
        if(r&I2C_ISR_NACKF) return IMU_NO_ACK;
        if(r&flag) return IMU_OK;
        if((DWT->CYCCNT-start)>16000u*6u) return IMU_BUS;
    }
}
/* n>0 reads a register range with a repeated START. n=0 writes one byte. */
static unsigned imu_xfer(uint8_t addr,uint8_t reg,uint8_t *buf,unsigned n) {
    const uint32_t start=DWT->CYCCNT;
    uint32_t a=(uint32_t)addr<<1;
    if(I2C2->ISR&I2C_ISR_BUSY) return IMU_BUS;
    I2C2->ICR=I2C_ICR_STOPCF|I2C_ICR_NACKCF|I2C_ICR_ARLOCF|I2C_ICR_BERRCF|I2C_ICR_OVRCF;
    I2C2->CR2=a|I2C_CR2_START|((n?1u:2u)<<I2C_CR2_NBYTES_Pos)|(n?0:I2C_CR2_AUTOEND);
    unsigned e=imu_wait(I2C_ISR_TXIS,start);
    if(e) return e;
    I2C2->TXDR=reg;
    if(n) {
        e=imu_wait(I2C_ISR_TC,start);
        if(e) return e;
        I2C2->CR2=a|I2C_CR2_RD_WRN|I2C_CR2_START|(n<<I2C_CR2_NBYTES_Pos)|I2C_CR2_AUTOEND;
        for(unsigned i=0;i<n;++i) {
            e=imu_wait(I2C_ISR_RXNE,start);
            if(e) return e;
            buf[i]=(uint8_t)I2C2->RXDR;
        }
    } else {
        e=imu_wait(I2C_ISR_TXIS,start);
        if(e) return e;
        I2C2->TXDR=*buf;
    }
    e=imu_wait(I2C_ISR_STOPF,start);
    I2C2->ICR=I2C_ICR_STOPCF;
    return e;
}
static unsigned imu_init(ImuSample *s) {
    /* Do not configure a different part at either possible address. */
    unsigned last=IMU_NO_ACK;
    for(uint8_t a=0x68;a<=0x69;++a) {
        uint8_t who=0;
        imu_i2c_setup();
        imu_pause(2);
        unsigned e=imu_xfer(a,0x75,&who,1);
        if(e) {
            if(last!=IMU_ID) last=e;
            continue;
        }
        s->addr=a; s->who=who;
        if(who!=0x68){last=IMU_ID;continue;}
        /* Wake, enable all axes, DLPF 3, 1 kHz / (9+1), gyro range below,
         * +/-2g, data ready polled in INT_STATUS, no external INT wire. */
        static const uint8_t settings[][2]={
            {0x6b,1},{0x6c,0},{0x1a,3},{0x19,9},
#ifdef IMU_WIDE
            {0x1b,0x10}, /* FS_SEL=2: 1000 dps, 32.8 counts per dps */
#else
            {0x1b,0},    /* previous 250 dps image */
#endif
            {0x1c,0},{0x37,0},{0x38,1}
        };
        for(unsigned i=0;i<sizeof settings/sizeof settings[0];++i) {
            uint8_t val=settings[i][1],reg=settings[i][0];
            if(imu_xfer(a,reg,&val,0)) return IMU_CONFIG;
            if(i==0) imu_pause(100);
            if(imu_xfer(a,reg,&val,1) || val!=settings[i][1]) return IMU_CONFIG;
        }
        return IMU_OK;
    }
    return last;
}

