#include "wdt.h"

#define USE_WDT
nrfx_wdt_channel_id m_channel_id;


//static void wdt_event_handler(void)
//{

//}

//void wdt_init(void)
//{
//	#ifdef USE_WDT
//	if (!nrf_wdt_started())
//	{
//		uint32_t err_code = NRF_SUCCESS;
//		
//		nrfx_wdt_config_t config = NRFX_WDT_DEAFULT_CONFIG;
//		 
//		err_code = nrfx_wdt_init(&config, NULL);
//		APP_ERROR_CHECK(err_code);
//		
//		err_code = nrfx_wdt_channel_alloc(&m_channel_id);
//		APP_ERROR_CHECK(err_code);
//		//
//		nrfx_wdt_enable();  
//		feed_wdt_user();	
//	}


//	#endif
//}


//void feed_wdt_user(void)
//{

//	#ifdef USE_WDT
//	nrfx_wdt_channel_feed(m_channel_id);
//	#endif
//}


//void NMI_Handler(void)
//{
//	write_error_log(UnixBeijingTime, 0, 0, 0, 3, 0);
//}
//void HardFault_Handler(void)
//{
//	write_error_log(UnixBeijingTime, 0, 0, 0, 4, 0);
//}

//void MemoryManagement_Handler(void)
//{
//	write_error_log(UnixBeijingTime, 0, 0, 0, 5, 0);
//}

//void BusFault_Handler(void)
//{
//	write_error_log(UnixBeijingTime, 0, 0, 0, 6, 0);
//}

//void UsageFault_Handler(void)
//{
//	write_error_log(UnixBeijingTime, 0, 0, 0, 7, 0);
//}

//void DebugMon_Handler(void)
//{
//	write_error_log(UnixBeijingTime, 0, 0, 0, 8, 0);
//}

