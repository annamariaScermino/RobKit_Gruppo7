/**
 * @file    mcp2515.c
 * @brief   Driver minimo del controller CAN MCP2515 (vedi mcp2515.h).
 *
 * Ogni operazione è una sequenza SPI con CS basso: istruzione, indirizzo,
 * dati. Istruzioni e registri dal datasheet Microchip MCP2515.
 */
#include "mcp2515.h"
#include "main.h"
#include "spi.h"

/* Istruzioni SPI */
#define INS_RESET       0xC0u
#define INS_READ        0x03u
#define INS_WRITE       0x02u
#define INS_BIT_MODIFY  0x05u
#define INS_LOAD_TXB    0x40u   /* + 2 * n: carica TXBn a partire da SIDH */
#define INS_RTS         0x80u   /* | (1 << n): avvia la trasmissione di TXBn */
#define INS_READ_RXB    0x90u   /* + 4 * n: legge RXBn da SIDH, azzera RXnIF */

/* Registri */
#define REG_CANSTAT   0x0Eu
#define REG_CANCTRL   0x0Fu
#define REG_TEC       0x1Cu
#define REG_REC       0x1Du
#define REG_CNF3      0x28u
#define REG_CNF2      0x29u
#define REG_CNF1      0x2Au
#define REG_CANINTE   0x2Bu
#define REG_CANINTF   0x2Cu
#define REG_EFLG      0x2Du
#define REG_TXB0CTRL  0x30u     /* TXBn CTRL = 0x30 + 0x10 * n */
#define REG_RXB0CTRL  0x60u
#define REG_RXB1CTRL  0x70u

#define MODE_MASK      0xE0u
#define MODE_NORMAL    0x00u
#define MODE_LOOPBACK  0x40u
#define MODE_CONFIG    0x80u

#define TXREQ          0x08u
#define RX0IF          0x01u
#define RX1IF          0x02u

#define SPI_TIMEOUT_MS 2u

/*
 * Tempi di bit a 500 kbit/s: 1 bit = 2 us = 8 quanti da 250 ns.
 * Quanto = 2 * (BRP + 1) / Fosc  ->  con 8 MHz BRP = 0, con 16 MHz BRP = 1.
 * 8 quanti = sync 1 + propagazione 2 + fase1 3 + fase2 2 -> campionamento al 75%.
 */
#if (MCP2515_OSC_HZ == 16000000u)
#define CNF1_500K  0x01u
#elif (MCP2515_OSC_HZ == 8000000u)
#define CNF1_500K  0x00u
#else
#error "MCP2515_OSC_HZ: previsti solo 8 o 16 MHz"
#endif
#define CNF2_500K  0x91u   /* BTLMODE = 1, fase1 = 3, propagazione = 2 */
#define CNF3_500K  0x01u   /* fase2 = 2 */

static void cs_low(void)  { HAL_GPIO_WritePin(CAN_CS_GPIO_Port, CAN_CS_Pin, GPIO_PIN_RESET); }
static void cs_high(void) { HAL_GPIO_WritePin(CAN_CS_GPIO_Port, CAN_CS_Pin, GPIO_PIN_SET); }

/* Una transazione SPI completa: invia tx, riceve in rx (può essere NULL). */
static int xfer(const uint8_t *tx, uint8_t *rx, uint16_t n)
{
  uint8_t dummy[16];
  HAL_StatusTypeDef st;

  cs_low();
  st = HAL_SPI_TransmitReceive(&hspi5, (uint8_t *)tx, (rx != NULL) ? rx : dummy, n, SPI_TIMEOUT_MS);
  cs_high();
  return (st == HAL_OK) ? MCP2515_OK : MCP2515_ERR;
}

static int write_reg(uint8_t reg, uint8_t val)
{
  uint8_t tx[3] = {INS_WRITE, reg, val};
  return xfer(tx, NULL, 3u);
}

static int read_reg(uint8_t reg, uint8_t *val)
{
  uint8_t tx[3] = {INS_READ, reg, 0u};
  uint8_t rx[3];
  if (xfer(tx, rx, 3u) != MCP2515_OK)
  {
    return MCP2515_ERR;
  }
  *val = rx[2];
  return MCP2515_OK;
}

static int bit_modify(uint8_t reg, uint8_t mask, uint8_t val)
{
  uint8_t tx[4] = {INS_BIT_MODIFY, reg, mask, val};
  return xfer(tx, NULL, 4u);
}

/* Chiede un modo e controlla che il chip ci sia entrato davvero. */
static int set_mode(uint8_t mode)
{
  uint8_t stat = 0u;
  uint32_t t0 = HAL_GetTick();

  if (bit_modify(REG_CANCTRL, MODE_MASK, mode) != MCP2515_OK)
  {
    return MCP2515_ERR;
  }
  do
  {
    if (read_reg(REG_CANSTAT, &stat) != MCP2515_OK)
    {
      return MCP2515_ERR;
    }
    if ((stat & MODE_MASK) == mode)
    {
      return MCP2515_OK;
    }
  } while ((HAL_GetTick() - t0) < 10u);
  return MCP2515_ERR;
}

int mcp2515_init(uint8_t loopback)
{
  uint8_t tx = INS_RESET;

  if (xfer(&tx, NULL, 1u) != MCP2515_OK)
  {
    return MCP2515_ERR;
  }
  HAL_Delay(2);   /* dopo il reset il chip riparte in modo configurazione */

  if ((set_mode(MODE_CONFIG) != MCP2515_OK) ||
      (write_reg(REG_CNF1, CNF1_500K) != MCP2515_OK) ||
      (write_reg(REG_CNF2, CNF2_500K) != MCP2515_OK) ||
      (write_reg(REG_CNF3, CNF3_500K) != MCP2515_OK) ||
      (write_reg(REG_RXB0CTRL, 0x64u) != MCP2515_OK) ||  /* accetta tutto, se RXB0 è pieno passa a RXB1 */
      (write_reg(REG_RXB1CTRL, 0x60u) != MCP2515_OK) ||  /* accetta tutto */
      (write_reg(REG_CANINTE, RX0IF | RX1IF) != MCP2515_OK) ||  /* INT basso quando arriva un frame */
      (write_reg(REG_CANINTF, 0x00u) != MCP2515_OK))
  {
    return MCP2515_ERR;
  }
  return set_mode((loopback != 0u) ? MODE_LOOPBACK : MODE_NORMAL);
}

int mcp2515_send(uint8_t txb, uint16_t id, const uint8_t data[8])
{
  uint8_t ctrl;
  uint8_t tx[14];
  uint8_t i;

  if (txb > 2u)
  {
    return MCP2515_ERR;
  }
  if ((read_reg((uint8_t)(REG_TXB0CTRL + 0x10u * txb), &ctrl) != MCP2515_OK) || ((ctrl & TXREQ) != 0u))
  {
    return MCP2515_ERR;   /* buffer ancora occupato */
  }
  tx[0] = (uint8_t)(INS_LOAD_TXB + 2u * txb);
  tx[1] = (uint8_t)(id >> 3);          /* SIDH: bit 10..3 dell'ID */
  tx[2] = (uint8_t)((id & 0x07u) << 5); /* SIDL: bit 2..0 dell'ID, ID standard */
  tx[3] = 0u;                          /* EID8 */
  tx[4] = 0u;                          /* EID0 */
  tx[5] = 8u;                          /* DLC */
  for (i = 0u; i < 8u; i++)
  {
    tx[6u + i] = data[i];
  }
  if (xfer(tx, NULL, 14u) != MCP2515_OK)
  {
    return MCP2515_ERR;
  }
  tx[0] = (uint8_t)(INS_RTS | (1u << txb));
  return xfer(tx, NULL, 1u);
}

int mcp2515_tx_status(uint8_t txb, uint8_t *ctrl)
{
  if ((txb > 2u) || (ctrl == NULL))
  {
    return MCP2515_ERR;
  }
  return read_reg((uint8_t)(REG_TXB0CTRL + 0x10u * txb), ctrl);
}

int mcp2515_tx_abort(uint8_t txb)
{
  if (txb > 2u)
  {
    return MCP2515_ERR;
  }
  return bit_modify((uint8_t)(REG_TXB0CTRL + 0x10u * txb), TXREQ, 0u);
}

int mcp2515_receive(uint16_t *id, uint8_t *dlc, uint8_t data[8])
{
  uint8_t intf;
  uint8_t tx[14] = {0};
  uint8_t rx[14];
  uint8_t i;

  if (read_reg(REG_CANINTF, &intf) != MCP2515_OK)
  {
    return MCP2515_ERR;
  }
  if ((intf & RX0IF) != 0u)
  {
    tx[0] = INS_READ_RXB;
  }
  else if ((intf & RX1IF) != 0u)
  {
    tx[0] = (uint8_t)(INS_READ_RXB + 4u);
  }
  else
  {
    return 0;
  }
  /* rx[1..5] = SIDH SIDL EID8 EID0 DLC, rx[6..13] = dati; al rilascio del CS il flag si azzera */
  if (xfer(tx, rx, 14u) != MCP2515_OK)
  {
    return MCP2515_ERR;
  }
  *id = (uint16_t)(((uint16_t)rx[1] << 3) | (rx[2] >> 5));
  if (((rx[2] & 0x08u) != 0u) || ((rx[5] & 0x40u) != 0u))
  {
    *dlc = 0xFFu;   /* frame esteso (IDE) o remote (RTR) */
  }
  else
  {
    *dlc = (uint8_t)(rx[5] & 0x0Fu);
  }
  for (i = 0u; i < 8u; i++)
  {
    data[i] = rx[6u + i];
  }
  return 1;
}

int mcp2515_errors(uint8_t *tec, uint8_t *rec, uint8_t *eflg)
{
  if ((read_reg(REG_TEC, tec) != MCP2515_OK) ||
      (read_reg(REG_REC, rec) != MCP2515_OK) ||
      (read_reg(REG_EFLG, eflg) != MCP2515_OK))
  {
    return MCP2515_ERR;
  }
  if ((*eflg & (MCP2515_EFLG_RX0OVR | MCP2515_EFLG_RX1OVR)) != 0u)
  {
    return bit_modify(REG_EFLG, MCP2515_EFLG_RX0OVR | MCP2515_EFLG_RX1OVR, 0u);
  }
  return MCP2515_OK;
}

uint8_t mcp2515_int_active(void)
{
  return (HAL_GPIO_ReadPin(CAN_INT_GPIO_Port, CAN_INT_Pin) == GPIO_PIN_RESET) ? 1u : 0u;
}
