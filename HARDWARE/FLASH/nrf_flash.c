#include "nrf_flash.h"


NRF_FSTORAGE_DEF(nrf_fstorage_t fstorage_tag_cfg) =
{
    /* Set a handler for fstorage events. */
    .evt_handler = fstorage_evt_handler,

    /* These below are the boundaries of the flash space assigned to this instance of fstorage.
     * You must set these manually, even at runtime, before nrf_fstorage_init() is called.
     * The function nrf5_flash_end_addr_get() can be used to retrieve the last address on the
     * last page of flash available to write data. */
    .start_addr = FLASH_START_ADDR,
    .end_addr   = FLASH_END_ADDR - 1,
};


void fstorage_evt_handler(nrf_fstorage_evt_t * p_evt)
{
    if (p_evt->result != NRF_SUCCESS)
    {
        //NRF_LOG_INFO("--> Event received: ERROR while executing an fstorage operation.");
        return;
    }

    switch (p_evt->id)
    {
        case NRF_FSTORAGE_EVT_WRITE_RESULT:
        {
			
        } break;

        case NRF_FSTORAGE_EVT_ERASE_RESULT:
        {
		
        } break;

        default:
            break;
    }
}


void wait_for_flash_ready(nrf_fstorage_t const * p_fstorage)
{
    /* While fstorage is busy, sleep and wait for an event. */
    while (nrf_fstorage_is_busy(p_fstorage))
    {
    }
}



static uint32_t nrf5_flash_end_addr_get()
{
    uint32_t const bootloader_addr = NRF_UICR->NRFFW[0];
    uint32_t const page_sz         = NRF_FICR->CODEPAGESIZE;
    uint32_t const code_sz         = NRF_FICR->CODESIZE;

    return (bootloader_addr != 0xFFFFFFFF ?
            bootloader_addr : (code_sz * page_sz));
}


void user_fstorage_init(void)
{
    ret_code_t rc;
    nrf_fstorage_api_t * p_fs_api;
    p_fs_api = &nrf_fstorage_sd;
    rc = nrf_fstorage_init(&fstorage_tag_cfg, p_fs_api, NULL);
    APP_ERROR_CHECK(rc);
}

void user_erase_page_flash(u32 pageStartAddr, u32 pageNumber)
{
	ret_code_t rc;
	rc =nrf_fstorage_erase(&fstorage_tag_cfg, pageStartAddr, pageNumber, NULL);
	APP_ERROR_CHECK(rc);
	wait_for_flash_ready(&fstorage_tag_cfg);
}


void user_write_flash(u32 writeAddr, u32 * writeBuff, u16 writeByteLength)
{
	ret_code_t rc;
	//initially need to erase
	rc =nrf_fstorage_erase(&fstorage_tag_cfg, writeAddr, 1, NULL);
	
	rc = nrf_fstorage_write(&fstorage_tag_cfg, writeAddr, (u8 *)writeBuff, writeByteLength, NULL);
	APP_ERROR_CHECK(rc);
	wait_for_flash_ready(&fstorage_tag_cfg);
}

void user_read_flash(u32 readAddr, u8 * readBuff, u16 readByteLength)
{
	u8 * pdata;
	pdata=(u8 *)readAddr;
	memcpy(readBuff, pdata,readByteLength);
}


