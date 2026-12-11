/* Fake S32K144 registers for host simulation */
#ifndef FAKE_S32K144_H
#define FAKE_S32K144_H
#include <stdint.h>
typedef struct { volatile uint32_t PCR[32]; volatile uint32_t GPCLR,GPCHR,GICLR,GICHR; uint32_t r0[4];
  volatile uint32_t ISFR; uint32_t r1[7]; volatile uint32_t DFER,DFCR,DFWR; } PORT_Type;
typedef struct { volatile uint32_t PDOR,PSOR,PCOR,PTOR,PDIR,PDDR,PIDR; } GPIO_Type;
typedef struct { volatile uint32_t PCCn[128]; } PCC_Type;
extern PORT_Type fake_ports[5]; extern GPIO_Type fake_gpio[5]; extern PCC_Type fake_pcc;
#define PORTA (&fake_ports[0])
#define PORTB (&fake_ports[1])
#define PORTC (&fake_ports[2])
#define PORTD (&fake_ports[3])
#define PORTE (&fake_ports[4])
#define PTA (&fake_gpio[0])
#define PTB (&fake_gpio[1])
#define PTC (&fake_gpio[2])
#define PTD (&fake_gpio[3])
#define PTE (&fake_gpio[4])
#define PCC (&fake_pcc)
typedef enum {PORTA_IRQn=59,PORTB_IRQn,PORTC_IRQn,PORTD_IRQn,PORTE_IRQn} IRQn_Type;
#define PCC_PORTA_INDEX 73
#define PCC_PORTB_INDEX 74
#define PCC_PORTC_INDEX 75
#define PCC_PORTD_INDEX 76
#define PCC_PORTE_INDEX 77
#define PCC_PCCn_CGC_MASK 0x40000000u
#define PORT_PCR_MUX_MASK 0x700u
#define PORT_PCR_MUX_SHIFT 8u
#define PORT_PCR_MUX(x) (((uint32_t)(x)<<8)&0x700u)
#define PORT_PCR_PE_MASK 0x2u
#define PORT_PCR_PS_MASK 0x1u
#define PORT_PCR_PFE_MASK 0x10u
#define PORT_PCR_IRQC_MASK 0xF0000u
#define PORT_PCR_IRQC(x) (((uint32_t)(x)<<16)&0xF0000u)
#define PORT_DFCR_CS(x) ((uint32_t)(x)&1u)
#define PORT_DFWR_FILT(x) ((uint32_t)(x)&0x1Fu)
typedef struct { uint32_t VERID, PARAM; volatile uint32_t MCR, MSR, MIER, SETTEN, CLRTEN; uint8_t r[4];
  struct { volatile uint32_t TVAL, CVAL, TCTRL; uint8_t r[4]; } TMR[4]; } LPIT_Type;
extern LPIT_Type fake_lpit;
#define LPIT0 (&fake_lpit)
#define PCC_LPIT_INDEX 55
#define PCC_PCCn_PCS(x) (((uint32_t)(x)<<24)&0x07000000u)
#define LPIT_MCR_M_CEN_MASK 0x1u
#define LPIT_TMR_TCTRL_T_EN_MASK 0x1u
#endif
