#include "ecu_board.h"
#include "sdk_project_config.h"
#include "clock_config.h"
#include "pin_mux.h"
#include "pins_driver.h"
#include "ftm_pwm_driver.h"
#include "wdog_driver.h"

#include <stdlib.h>
static ftm_state_t ftm;
static int applied[2];
static bool fault;
static const wdog_user_config_t wd={
    .clkSource=WDOG_LPO_CLOCK,.opMode={false,false,false},.updateEnable=true,
    .intEnable=false,.winEnable=false,.windowValue=0,.timeoutValue=12800,
    .prescalerEnable=false
};
bool board_watchdog_start(void) {return WDOG_DRV_Init(0,&wd)==STATUS_SUCCESS;}
void board_watchdog_kick(void) {WDOG_DRV_Trigger(0);}
static bool pwm(unsigned channel,int percent) {
    uint16_t duty=(uint16_t)((uint32_t)abs(percent)*0x8000U/100U);
    return FTM_DRV_UpdatePwmChannel(0,channel,FTM_PWM_UPDATE_IN_DUTY_CYCLE,duty,0,true)==STATUS_SUCCESS;
}
static unsigned mux(PORT_Type *port,int n) {return (port->PCR[n] & PORT_PCR_MUX_MASK)>>PORT_PCR_MUX_SHIFT;}
bool board_init(void) {
    if (CLOCK_SYS_Init(g_clockManConfigsArr,CLOCK_MANAGER_CONFIG_CNT,
        g_clockManCallbacksArr,CLOCK_MANAGER_CALLBACK_CNT)!=STATUS_SUCCESS ||
        CLOCK_SYS_UpdateConfiguration(0,CLOCK_MANAGER_POLICY_AGREEMENT)!=STATUS_SUCCESS ||
        PINS_DRV_Init(NUM_OF_CONFIGURED_PINS0,g_pin_mux_InitConfigArr0)!=STATUS_SUCCESS) return false;
    if (!(PCC->PCCn[PCC_PORTD_INDEX]&PCC_PCCn_CGC_MASK) || !(PCC->PCCn[PCC_PORTB_INDEX]&PCC_PCCn_CGC_MASK))
        return false;
    PINS_DRV_ClearPins(PTD,15);
    if ((PTD->PDDR&15)!=15 || mux(PORTB,0)!=5 || mux(PORTB,1)!=5 || mux(PORTD,15)!=2 || mux(PORTD,16)!=2)
        return false;
    for (int i=0;i<4;i++) if(mux(PORTD,i)!=1) return false;
    static ftm_user_config_t cfg;
    cfg.ftmMode=FTM_MODE_EDGE_ALIGNED_PWM;
    cfg.ftmClockSource=FTM_CLOCK_SOURCE_SYSTEMCLK;
    cfg.ftmPrescaler=FTM_CLOCK_DIVID_BY_4;
    cfg.syncMethod.softwareSync=true; cfg.syncMethod.maxLoadingPoint=true;
    cfg.syncMethod.minLoadingPoint=false;cfg.syncMethod.syncPoint=FTM_WAIT_LOADING_POINTS;
    if (FTM_DRV_Init(0,&cfg,&ftm)!=STATUS_SUCCESS) return false;
    static ftm_independent_ch_param_t channels[2];
    for (int i=0;i<2;i++) {
        channels[i].hwChannelId=i;channels[i].polarity=FTM_POLARITY_HIGH;
        channels[i].safeState=FTM_LOW_STATE;channels[i].uDutyCyclePercent=0;
    }
    static ftm_pwm_param_t params;
    params.nNumIndependentPwmChannels=2;params.mode=FTM_MODE_EDGE_ALIGNED_PWM;
    params.uFrequencyHZ=10000;params.pwmIndependentChannelConfig=channels;
    return FTM_DRV_InitPwm(0,&params)==STATUS_SUCCESS && pwm(0,0) && pwm(1,0);
}
bool board_motor(int left,int right) {
    int target[]={left,right};
    for (int i=0;i<2;i++) {
        if (abs(target[i])>100 || applied[i]*target[i]<0) fault=true;
        if (fault) break;
        if (target[i]==applied[i]) continue;
        unsigned shift=2U*i;
        if (!target[i] || !applied[i]) {
            PINS_DRV_ClearPins(PTD,3U<<shift);
            if (target[i]) PINS_DRV_SetPins(PTD,(target[i]>0 ? 1U:2U)<<shift);
        }
        if (!pwm(i,target[i])) {fault=true;break;}
        applied[i]=target[i];
    }
    if (fault) {
        PINS_DRV_ClearPins(PTD,15);(void)pwm(0,0);(void)pwm(1,0);
        applied[0]=applied[1]=0;
    }
    return !fault;
}
