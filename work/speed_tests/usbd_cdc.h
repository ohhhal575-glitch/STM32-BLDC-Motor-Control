#ifndef TEST_USBD_CDC_H
#define TEST_USBD_CDC_H
#include <stdint.h>
#define USBD_OK 0U
#define USBD_BUSY 1U
#define USBD_FAIL 2U
#define USBD_STATE_CONFIGURED 3U
#define CDC_DATA_FS_MAX_PACKET_SIZE 64U
#define CDC_SEND_ENCAPSULATED_COMMAND 0U
#define CDC_GET_ENCAPSULATED_RESPONSE 1U
#define CDC_SET_COMM_FEATURE 2U
#define CDC_GET_COMM_FEATURE 3U
#define CDC_CLEAR_COMM_FEATURE 4U
#define CDC_SET_LINE_CODING 5U
#define CDC_GET_LINE_CODING 6U
#define CDC_SET_CONTROL_LINE_STATE 7U
#define CDC_SEND_BREAK 8U
typedef struct { uint32_t TxState; uint8_t *TxBuffer; uint16_t TxLength; } USBD_CDC_HandleTypeDef;
typedef struct { void *pClassData; uint8_t dev_state; } USBD_HandleTypeDef;
typedef struct {
  int8_t (*Init)(void);
  int8_t (*DeInit)(void);
  int8_t (*Control)(uint8_t, uint8_t *, uint16_t);
  int8_t (*Receive)(uint8_t *, uint32_t *);
} USBD_CDC_ItfTypeDef;
uint8_t USBD_CDC_SetTxBuffer(USBD_HandleTypeDef *, uint8_t *, uint16_t);
uint8_t USBD_CDC_SetRxBuffer(USBD_HandleTypeDef *, uint8_t *);
uint8_t USBD_CDC_TransmitPacket(USBD_HandleTypeDef *);
uint8_t USBD_CDC_ReceivePacket(USBD_HandleTypeDef *);
#endif
