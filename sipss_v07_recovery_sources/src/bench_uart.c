#include "bench_uart.h"
#include "bench_log.h"
#include "stm32f4xx_hal.h"
/* SpeedyBee F405 V4 T2 (PA2/AF7), USART2 TX only. No RX, no output control. */
#define BAUD 115200u
#define FRAME_LEN 128u /* SIPSS1, + 60 bytes hex + LF */
static uint8_t frame[FRAME_LEN];
static uint32_t enabled, dropped, sent, sequence;
static unsigned pos, length;
static void put32(uint8_t *p, uint32_t x) {
    for (unsigned i=0;i<4;i++) p[i]=(uint8_t)(x>>(8*i));
}
uint32_t bench_uart_enabled(void){return enabled;}
uint32_t bench_uart_dropped(void){return dropped;}
uint32_t bench_uart_sent(void){return sent;}
int bench_uart_set(uint32_t on){
    if(on>1)return 0;
    if(on==enabled)return 1;
    GPIO_InitTypeDef g={0};
    if(on){
        uint32_t div=(HAL_RCC_GetPCLK1Freq()+BAUD/2u)/BAUD;
        if(div<16u||div>65535u)return 0;
        __HAL_RCC_GPIOA_CLK_ENABLE();
        __HAL_RCC_USART2_CLK_ENABLE();
        __HAL_RCC_USART2_FORCE_RESET(); __HAL_RCC_USART2_RELEASE_RESET();
        USART2->CR1=0; USART2->CR2=0; USART2->CR3=0;
        USART2->BRR=div;
        g.Pin=GPIO_PIN_2; g.Mode=GPIO_MODE_AF_PP; g.Pull=GPIO_NOPULL;
        g.Speed=GPIO_SPEED_FREQ_LOW; g.Alternate=GPIO_AF7_USART2;
        HAL_GPIO_Init(GPIOA,&g);
        USART2->CR1=USART_CR1_UE|USART_CR1_TE;
        pos=length=0; enabled=1;
    }else{
        if(length) ++dropped;
        enabled=0; pos=length=0;
        USART2->CR1=0;
        HAL_GPIO_DeInit(GPIOA,GPIO_PIN_2);
        __HAL_RCC_USART2_CLK_DISABLE();
    }
    return 1;
}
void bench_uart_sample(const uint8_t raw[48],uint32_t committed_index){
    if(!enabled)return;
    uint32_t seq=sequence++;
    if(length){++dropped;return;}
    uint8_t body[60];
    put32(body,seq);put32(body+4,committed_index);
    for(unsigned i=0;i<48;i++)body[8+i]=raw[i];
    put32(body+56,bench_crc32(body,56));
    const char prefix[]="SIPSS1,";
    const char hex[]="0123456789abcdef";
    for(unsigned i=0;i<7;i++)frame[i]=(uint8_t)prefix[i];
    for(unsigned i=0;i<60;i++){
        frame[7+2*i]=(uint8_t)hex[body[i]>>4];
        frame[8+2*i]=(uint8_t)hex[body[i]&15];
    }
    frame[127]='\n';pos=0;length=sizeof frame;
}
void bench_uart_poll(void){
    if(!enabled||!length)return;
    if(pos<length&&(USART2->SR&USART_SR_TXE)) USART2->DR=frame[pos++];
    if(pos==length&&(USART2->SR&USART_SR_TC)){pos=length=0;++sent;}
}
