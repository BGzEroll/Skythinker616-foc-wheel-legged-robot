#include "can.h"
#include "bxcan.h"
#include "flash.h"

static unsigned address;

bool can_init(void)
{
    address = device_address((const void *)UID_BASE);
    return can_configure(address) && can_start();
}

void can_release(void)
{
    can_reset();
    RCC->APB1ENR &= ~RCC_APB1ENR_CAN1EN;
    GPIOA->CRH = (GPIOA->CRH & ~(GPIO_CRH_CNF12 | GPIO_CRH_MODE12)) | GPIO_CRH_CNF12_0;
}

void can_poll(bool *stay)
{
    if (!(CAN1->RF0R & CAN_RF0R_FMP0)) return;
    CAN_FIFOMailBox_TypeDef *rx = &CAN1->sFIFOMailBox[0];
    unsigned cmd = rx->RIR >> 27;
    unsigned len = rx->RDTR & 15;
    union { uint32_t w[2]; uint16_t h[4]; } msg = {{rx->RDLR, rx->RDHR}};
    CAN1->RF0R = CAN_RF0R_RFOM0;

    unsigned status = BAD_FRAME;
    switch (cmd) {
    case DISCOVER:
        /* 保留字节维持 1，使引导 v3 镜像与已装机版本一致。 */
        reply(address, INFO, (BOOT_VERSION << 16) | (1u << 24), 0, 8);
        return;
    case GET_UID:
        reply_uid(address, msg.h[0] & 255);
        return;
    case ENTER_BOOT:
        *stay = true;
        status = OK;
        break;
    case BEGIN_UPDATE:
        if (*stay && len == 6)
            status = begin_update(msg.h[0], (msg.w[0] >> 16) | (msg.w[1] << 16));
        break;
    case WRITE_DATA:
        if (len == 8) status = receive_data(msg.h[0], msg.h + 1);
        break;
    case FINISH_UPDATE:
        status = finish_update();
        break;
    case RUN_APP:
        status = app_valid() ? OK : BAD_IMAGE;
        break;
    default:
        return;
    }
    reply(address, ACK, cmd | (status << 8) | ((uint32_t)bytes_received() << 16), 0, 4);
    if (cmd == RUN_APP && status == OK) {
        can_wait(&CAN1->TSR, CAN_TSR_TME0, CAN_TSR_TME0);
        NVIC_SystemReset();
    }
}
