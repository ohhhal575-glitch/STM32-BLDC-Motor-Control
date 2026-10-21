/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : usbd_cdc_if.c
  * @version        : v2.0_Cube
  * @brief          : Usb device for Virtual Com Port.
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */

/* Includes ------------------------------------------------------------------*/
#include "usbd_cdc_if.h"

/* USER CODE BEGIN INCLUDE */
#include "motor_protocol.h"
#include "motor_pid.h"
#include "motor_control.h"
#include "dual_motor.h"
#include <string.h>

/* USER CODE END INCLUDE */

/* Private typedef -----------------------------------------------------------*/
/* Private define ------------------------------------------------------------*/
/* Private macro -------------------------------------------------------------*/

/* USER CODE BEGIN PV */
/* Private variables ---------------------------------------------------------*/

/* USER CODE END PV */

/** @addtogroup STM32_USB_OTG_DEVICE_LIBRARY
  * @brief Usb device library.
  * @{
  */

/** @addtogroup USBD_CDC_IF
  * @{
  */

/** @defgroup USBD_CDC_IF_Private_TypesDefinitions USBD_CDC_IF_Private_TypesDefinitions
  * @brief Private types.
  * @{
  */

/* USER CODE BEGIN PRIVATE_TYPES */

/* USER CODE END PRIVATE_TYPES */

/**
  * @}
  */

/** @defgroup USBD_CDC_IF_Private_Defines USBD_CDC_IF_Private_Defines
  * @brief Private defines.
  * @{
  */

/* USER CODE BEGIN PRIVATE_DEFINES */
#define CDC_COMMAND_BUFFER_SIZE  32U
#define CDC_ECHO_QUEUE_SIZE      2048U
#define CDC_SPEED_MESSAGE_SIZE   MOTOR_STATUS_CAPACITY
#define CDC_RX_QUEUE_SIZE 1024U
/* USER CODE END PRIVATE_DEFINES */

/**
  * @}
  */

/** @defgroup USBD_CDC_IF_Private_Macros USBD_CDC_IF_Private_Macros
  * @brief Private macros.
  * @{
  */

/* USER CODE BEGIN PRIVATE_MACRO */

/* USER CODE END PRIVATE_MACRO */

/**
  * @}
  */

/** @defgroup USBD_CDC_IF_Private_Variables USBD_CDC_IF_Private_Variables
  * @brief Private variables.
  * @{
  */
/* Create buffer for reception and transmission           */
/* It's up to user to redefine and/or remove those define */
/** Received data over USB are stored in this buffer      */
uint8_t UserRxBufferFS[APP_RX_DATA_SIZE];

/** Data to send over USB CDC are stored in this buffer   */
uint8_t UserTxBufferFS[APP_TX_DATA_SIZE];

/* USER CODE BEGIN PRIVATE_VARIABLES */
static uint8_t cdcRxQueue[CDC_RX_QUEUE_SIZE];
static volatile uint16_t cdcRxHead, cdcRxTail, cdcRxCount;
static volatile uint8_t cdcRxOverflow;
static volatile uint32_t cdcSession;
static uint8_t cdcCommandBuffer[CDC_COMMAND_BUFFER_SIZE];
static uint16_t cdcCommandLength = 0U;
static uint8_t cdcDiscardUntilEol = 0U;
static uint8_t cdcEchoQueue[CDC_ECHO_QUEUE_SIZE];
static volatile uint16_t cdcEchoHead = 0U;
static volatile uint16_t cdcEchoTail = 0U;
static volatile uint16_t cdcEchoCount = 0U;
static uint8_t cdcSpeedMessage[CDC_SPEED_MESSAGE_SIZE];
static volatile uint16_t cdcSpeedLength = 0U;
static volatile uint32_t cdcEchoDroppedPackets = 0U;

/* USER CODE END PRIVATE_VARIABLES */

/**
  * @}
  */

/** @defgroup USBD_CDC_IF_Exported_Variables USBD_CDC_IF_Exported_Variables
  * @brief Public variables.
  * @{
  */

extern USBD_HandleTypeDef hUsbDeviceFS;

/* USER CODE BEGIN EXPORTED_VARIABLES */

/* USER CODE END EXPORTED_VARIABLES */

/**
  * @}
  */

/** @defgroup USBD_CDC_IF_Private_FunctionPrototypes USBD_CDC_IF_Private_FunctionPrototypes
  * @brief Private functions declaration.
  * @{
  */

static int8_t CDC_Init_FS(void);
static int8_t CDC_DeInit_FS(void);
static int8_t CDC_Control_FS(uint8_t cmd, uint8_t* pbuf, uint16_t length);
static int8_t CDC_Receive_FS(uint8_t* pbuf, uint32_t *Len);

/* USER CODE BEGIN PRIVATE_FUNCTIONS_DECLARATION */
static void CDC_ProcessCommand(const uint8_t *command, uint16_t length);
static void CDC_ConsumeReceivedData(const uint8_t *data, uint32_t length);
static void CDC_TryEcho(const uint8_t *data, uint32_t length);

/* USER CODE END PRIVATE_FUNCTIONS_DECLARATION */

/**
  * @}
  */

USBD_CDC_ItfTypeDef USBD_Interface_fops_FS =
{
  CDC_Init_FS,
  CDC_DeInit_FS,
  CDC_Control_FS,
  CDC_Receive_FS
};

/* Private functions ---------------------------------------------------------*/
/**
  * @brief  Initializes the CDC media low layer over the FS USB IP
  * @retval USBD_OK if all operations are OK else USBD_FAIL
  */
static int8_t CDC_Init_FS(void)
{
  /* USER CODE BEGIN 3 */
  cdcCommandLength = 0U;
  cdcDiscardUntilEol = 0U;
  cdcRxHead = cdcRxTail = cdcRxCount = 0U;
  cdcRxOverflow = 0U;
  cdcSession++;
  cdcEchoHead = 0U;
  cdcEchoTail = 0U;
  cdcEchoCount = 0U;
  cdcSpeedLength = 0U;
  /* Set Application Buffers */
  USBD_CDC_SetTxBuffer(&hUsbDeviceFS, UserTxBufferFS, 0);
  USBD_CDC_SetRxBuffer(&hUsbDeviceFS, UserRxBufferFS);
  return (USBD_OK);
  /* USER CODE END 3 */
}

/**
  * @brief  DeInitializes the CDC media low layer
  * @retval USBD_OK if all operations are OK else USBD_FAIL
  */
static int8_t CDC_DeInit_FS(void)
{
  /* USER CODE BEGIN 4 */
  cdcCommandLength = 0U;
  cdcDiscardUntilEol = 0U;
  cdcRxHead = cdcRxTail = cdcRxCount = 0U;
  cdcRxOverflow = 0U;
  cdcSession++;
  cdcEchoHead = 0U;
  cdcEchoTail = 0U;
  cdcEchoCount = 0U;
  cdcSpeedLength = 0U;
  return (USBD_OK);
  /* USER CODE END 4 */
}

/**
  * @brief  Manage the CDC class requests
  * @param  cmd: Command code
  * @param  pbuf: Buffer containing command data (request parameters)
  * @param  length: Number of data to be sent (in bytes)
  * @retval Result of the operation: USBD_OK if all operations are OK else USBD_FAIL
  */
static int8_t CDC_Control_FS(uint8_t cmd, uint8_t* pbuf, uint16_t length)
{
  /* USER CODE BEGIN 5 */
  switch(cmd)
  {
    case CDC_SEND_ENCAPSULATED_COMMAND:

    break;

    case CDC_GET_ENCAPSULATED_RESPONSE:

    break;

    case CDC_SET_COMM_FEATURE:

    break;

    case CDC_GET_COMM_FEATURE:

    break;

    case CDC_CLEAR_COMM_FEATURE:

    break;

  /*******************************************************************************/
  /* Line Coding Structure                                                       */
  /*-----------------------------------------------------------------------------*/
  /* Offset | Field       | Size | Value  | Description                          */
  /* 0      | dwDTERate   |   4  | Number |Data terminal rate, in bits per second*/
  /* 4      | bCharFormat |   1  | Number | Stop bits                            */
  /*                                        0 - 1 Stop bit                       */
  /*                                        1 - 1.5 Stop bits                    */
  /*                                        2 - 2 Stop bits                      */
  /* 5      | bParityType |  1   | Number | Parity                               */
  /*                                        0 - None                             */
  /*                                        1 - Odd                              */
  /*                                        2 - Even                             */
  /*                                        3 - Mark                             */
  /*                                        4 - Space                            */
  /* 6      | bDataBits  |   1   | Number Data bits (5, 6, 7, 8 or 16).          */
  /*******************************************************************************/
    case CDC_SET_LINE_CODING:

    break;

    case CDC_GET_LINE_CODING:

    break;

    case CDC_SET_CONTROL_LINE_STATE:

    break;

    case CDC_SEND_BREAK:

    break;

  default:
    break;
  }

  return (USBD_OK);
  /* USER CODE END 5 */
}

/**
  * @brief  Data received over USB OUT endpoint are sent over CDC interface
  *         through this function.
  *
  *         @note
  *         This function will issue a NAK packet on any OUT packet received on
  *         USB endpoint until exiting this function. If you exit this function
  *         before transfer is complete on CDC interface (ie. using DMA controller)
  *         it will result in receiving more data while previous ones are still
  *         not sent.
  *
  * @param  Buf: Buffer of data to be received
  * @param  Len: Number of data received (in bytes)
  * @retval Result of the operation: USBD_OK if all operations are OK else USBD_FAIL
  */
static int8_t CDC_Receive_FS(uint8_t* Buf, uint32_t *Len)
{
  /* USER CODE BEGIN 6 */
  if ((*Len > 0U) && (*Len <= APP_RX_DATA_SIZE))
  {
    uint32_t i;
    /* IRQ only copies bounded bytes; no motor commands, format or USB TX. */
    if (*Len <= CDC_RX_QUEUE_SIZE - cdcRxCount) {
      for (i=0U; i<*Len; ++i) {
        cdcRxQueue[cdcRxHead] = Buf[i];
        cdcRxHead = (uint16_t)((cdcRxHead+1U) % CDC_RX_QUEUE_SIZE);
      }
      cdcRxCount = (uint16_t)(cdcRxCount + *Len);
    } else { cdcRxOverflow = 1U; }
  }

  /* Re-arm the OUT endpoint so the next packet can be received. */
  USBD_CDC_SetRxBuffer(&hUsbDeviceFS, &Buf[0]);
  USBD_CDC_ReceivePacket(&hUsbDeviceFS);

  return (USBD_OK);

  /* USER CODE END 6 */
}

/**
  * @brief  CDC_Transmit_FS
  *         Data to send over USB IN endpoint are sent over CDC interface
  *         through this function.
  *         @note
  *
  *
  * @param  Buf: Buffer of data to be sent
  * @param  Len: Number of data to be sent (in bytes)
  * @retval USBD_OK if all operations are OK else USBD_FAIL or USBD_BUSY
  */
uint8_t CDC_Transmit_FS(uint8_t* Buf, uint16_t Len)
{
  uint8_t result = USBD_OK;
  /* USER CODE BEGIN 7 */
  USBD_CDC_HandleTypeDef *hcdc;
  uint32_t primask;

  if ((Buf == NULL) || (Len == 0U) || (Len > APP_TX_DATA_SIZE))
  {
    return USBD_FAIL;
  }
  primask = __get_PRIMASK();
  __disable_irq();
  hcdc = (USBD_CDC_HandleTypeDef *)hUsbDeviceFS.pClassData;
  if ((hcdc == NULL) || (hUsbDeviceFS.dev_state != USBD_STATE_CONFIGURED))
  {
    __set_PRIMASK(primask);
    return USBD_FAIL;
  }
  if (hcdc->TxState != 0U)
  {
    __set_PRIMASK(primask);
    return USBD_BUSY;
  }
  /* Own the buffer until DataIn clears TxState (including a possible ZLP).
   * The caller may reuse its buffer as soon as this function returns. */
  if (Buf != UserTxBufferFS)
  {
    memcpy(UserTxBufferFS, Buf, Len);
  }
  USBD_CDC_SetTxBuffer(&hUsbDeviceFS, UserTxBufferFS, Len);
  result = USBD_CDC_TransmitPacket(&hUsbDeviceFS);
  __set_PRIMASK(primask);
  /* USER CODE END 7 */
  return result;
}

/* USER CODE BEGIN PRIVATE_FUNCTIONS_IMPLEMENTATION */
static void CDC_ProcessCommand(const uint8_t *command, uint16_t length)
{
  static char reply[MOTOR_STATUS_CAPACITY]; /* 主循环独占，避免增加栈峰值。 */
  uint16_t n = Motor_ExecuteCommand(command, length, reply, sizeof(reply));
  uint32_t primask = __get_PRIMASK();
  __disable_irq();
  if (n) { CDC_TryEcho((const uint8_t *)reply,n); }
  __set_PRIMASK(primask);
}
static void CDC_ConsumeReceivedData(const uint8_t *data, uint32_t length)
{
  uint32_t i;
  for (i=0U; i<length; ++i) {
    uint8_t value=data[i];
    if (value == '\r' || value == '\n') {
      if (cdcDiscardUntilEol) {
        static const uint8_t error[]="ERR LINE_TOO_LONG\r\n";
        CDC_TryEcho(error,sizeof(error)-1U);
      } else if (cdcCommandLength) {
        CDC_ProcessCommand(cdcCommandBuffer,cdcCommandLength);
      }
      cdcCommandLength=0U; cdcDiscardUntilEol=0U;
    } else if (!cdcDiscardUntilEol) {
      if (cdcCommandLength < sizeof(cdcCommandBuffer)) {
        cdcCommandBuffer[cdcCommandLength++]=value;
      } else { cdcCommandLength=0U; cdcDiscardUntilEol=1U; }
    }
  }
  /* Preserve legacy hello without a terminator, including split USB packets. */
  if (!cdcDiscardUntilEol && cdcCommandLength == 5U &&
      memcmp(cdcCommandBuffer,"hello",5U)==0) {
    CDC_ProcessCommand(cdcCommandBuffer,5U);
    cdcCommandLength=0U;
  }
}
uint8_t CDC_IsConnected_FS(void)
{
  return (uint8_t)((hUsbDeviceFS.pClassData != NULL) &&
      (hUsbDeviceFS.dev_state == USBD_STATE_CONFIGURED));
}
void CDC_ServiceRx_FS(void)
{
  uint32_t budget=128U;
  static uint32_t seenSession;
  while (budget--) {
    uint32_t primask=__get_PRIMASK();
    uint8_t byte;
    __disable_irq();
    if (seenSession != cdcSession) {
      cdcCommandLength=0U; cdcDiscardUntilEol=0U;
      seenSession=cdcSession;
    }
    if (!CDC_IsConnected_FS()) {
      cdcRxHead=cdcRxTail=cdcRxCount=0U;
      cdcCommandLength=0U; cdcDiscardUntilEol=0U;
      __set_PRIMASK(primask); return;
    }
    if (cdcRxOverflow) {
      static const uint8_t error[]="ERR RX_OVERFLOW RESEND_AFTER_EOL\r\n";
      cdcRxHead=cdcRxTail=cdcRxCount=0U;
      cdcCommandLength=0U; cdcDiscardUntilEol=1U;
      cdcRxOverflow=0U;
      CDC_TryEcho(error,sizeof(error)-1U);
      __set_PRIMASK(primask);
      Motor_RaiseFault(MOTOR_FAULT_COMM_OVERFLOW);
      return;
    }
    /* Reserve the largest possible reply before executing any command.
     * Responses use the existing protected queue; no success without room. */
    if (!cdcRxCount || (CDC_ECHO_QUEUE_SIZE-cdcEchoCount < MOTOR_STATUS_CAPACITY+2U)) {
      uint8_t pidBlocked=(uint8_t)(cdcRxCount &&
          (Motor_GetData()->driveEnabled || DualMotor_OwnsOutputs() ||
           MotorPid_Automatic() || DualMotor_PidAutomatic()));
      __set_PRIMASK(primask);
      /* 闭环时不能因应答背压让排队的STOP无限等待：立即故障撤销EN。 */
      if (pidBlocked) { Motor_RaiseFault(MOTOR_FAULT_COMM_OVERFLOW); }
      return;
    }
    byte=cdcRxQueue[cdcRxTail];
    cdcRxTail=(uint16_t)((cdcRxTail+1U) % CDC_RX_QUEUE_SIZE);
    cdcRxCount--;
    __set_PRIMASK(primask);
    CDC_ConsumeReceivedData(&byte,1U);
  }
}

static void CDC_TryEcho(const uint8_t *data, uint32_t length)
{
  uint32_t index;
  uint32_t primask = __get_PRIMASK();
  __disable_irq();

  /* Foreground queue producer; USB init/deinit masks via critical caller. */
  if ((length == 0U) || (length > (CDC_ECHO_QUEUE_SIZE - cdcEchoCount)))
  {
    cdcEchoDroppedPackets++;
    __set_PRIMASK(primask);
    return;
  }
  for (index = 0U; index < length; index++)
  {
    cdcEchoQueue[cdcEchoHead] = data[index];
    cdcEchoHead = (uint16_t)((cdcEchoHead + 1U) % CDC_ECHO_QUEUE_SIZE);
  }
  cdcEchoCount = (uint16_t)(cdcEchoCount + length);
  __set_PRIMASK(primask);
}

uint8_t CDC_QueueSpeed_FS(const uint8_t *data, uint16_t length)
{
  uint32_t primask;

  if ((data == NULL) || (length == 0U) || (length > CDC_SPEED_MESSAGE_SIZE))
  {
    return USBD_FAIL;
  }
  primask = __get_PRIMASK();
  __disable_irq();
  /* A stalled host needs only the latest measurement, not a backlog. */
  memcpy(cdcSpeedMessage, data, length);
  cdcSpeedLength = length;
  __set_PRIMASK(primask);
  return USBD_OK;
}

void CDC_ServiceTx_FS(void)
{
  uint8_t packet[CDC_DATA_FS_MAX_PACKET_SIZE];
  uint16_t length;
  uint16_t index;
  uint16_t nextTail;
  uint32_t primask;

  primask = __get_PRIMASK();
  __disable_irq();
  if ((hUsbDeviceFS.pClassData == NULL) ||
      (hUsbDeviceFS.dev_state != USBD_STATE_CONFIGURED))
  {
    cdcEchoHead = 0U;
    cdcEchoTail = 0U;
    cdcEchoCount = 0U;
    cdcSpeedLength = 0U;
    __set_PRIMASK(primask);
    return;
  }
  if (((USBD_CDC_HandleTypeDef *)hUsbDeviceFS.pClassData)->TxState != 0U)
  {
    __set_PRIMASK(primask);
    return;
  }
  if (cdcEchoCount != 0U)
  {
    length = cdcEchoCount;
    if (length > sizeof(packet))
    {
      length = (uint16_t)sizeof(packet);
    }
    nextTail = cdcEchoTail;
    for (index = 0U; index < length; index++)
    {
      packet[index] = cdcEchoQueue[nextTail];
      nextTail = (uint16_t)((nextTail + 1U) % CDC_ECHO_QUEUE_SIZE);
    }
    if (CDC_Transmit_FS(packet, length) == USBD_OK)
    {
      cdcEchoTail = nextTail;
      cdcEchoCount = (uint16_t)(cdcEchoCount - length);
    }
  }
  else if (cdcSpeedLength != 0U)
  {
    if (CDC_Transmit_FS(cdcSpeedMessage, cdcSpeedLength) == USBD_OK)
    {
      cdcSpeedLength = 0U;
    }
  }
  __set_PRIMASK(primask);
}

/* USER CODE END PRIVATE_FUNCTIONS_IMPLEMENTATION */

/**
  * @}
  */

/**
  * @}
  */
