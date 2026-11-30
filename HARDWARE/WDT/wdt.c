#include "wdt.h"
#include "rtc.h"
#include "uart.h"
#include "nrf_flash.h"
#include "sys.h"
#define USE_WDT
nrfx_wdt_channel_id m_channel_id;


static void wdt_event_handler(void)
{
	
}

void wdt_init(void)
{
	#ifdef USE_WDT
    uint32_t err_code = NRF_SUCCESS;
    
    nrfx_wdt_config_t config = NRFX_WDT_DEAFULT_CONFIG;
	 
    err_code = nrfx_wdt_init(&config, wdt_event_handler);
    APP_ERROR_CHECK(err_code);
	
    err_code = nrfx_wdt_channel_alloc(&m_channel_id);
    APP_ERROR_CHECK(err_code);
	//
    nrfx_wdt_enable();  
	feed_wdt_user();	
 	//printf("init wdt ok!\r\n");	
	#endif
}


void feed_wdt_user(void)
{
	wdtSecondCnt = 0;
	#ifdef USE_WDT
	nrfx_wdt_channel_feed(m_channel_id);
	#endif
}

