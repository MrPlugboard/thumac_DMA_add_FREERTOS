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


static void fstorage_evt_handler(nrf_fstorage_evt_t *p_evt)
{
    if (p_evt->p_param != NULL) {
        *(volatile ret_code_t *)p_evt->p_param = p_evt->result;
    }
}

static void wait_for_flash_ready(void)
{
    while (nrf_fstorage_is_busy(&fstorage_tag_cfg)) {}
}

void user_fstorage_init(void)
{
    ret_code_t rc;
    nrf_fstorage_api_t * p_fs_api;
    p_fs_api = &nrf_fstorage_sd;
    rc = nrf_fstorage_init(&fstorage_tag_cfg, p_fs_api, NULL);
    APP_ERROR_CHECK(rc);
}

ret_code_t user_erase_page_flash(u32 pageStartAddr, u32 pageNumber)
{
    volatile ret_code_t result = NRF_ERROR_INTERNAL;
    ret_code_t rc = nrf_fstorage_erase(&fstorage_tag_cfg, pageStartAddr, pageNumber, (void *)&result);
    if (rc != NRF_SUCCESS) return rc;
    wait_for_flash_ready();
    return result;
}

ret_code_t user_write_flash(u32 writeAddr, const void *writeBuff, u16 writeByteLength)
{
    /* LittleFS erases whole pages separately before programming. */
    volatile ret_code_t result = NRF_ERROR_INTERNAL;
    ret_code_t rc = nrf_fstorage_write(&fstorage_tag_cfg, writeAddr, writeBuff, writeByteLength, (void *)&result);
    if (rc != NRF_SUCCESS) return rc;
    wait_for_flash_ready();
    return result;
}

void user_read_flash(u32 readAddr, u8 * readBuff, u16 readByteLength)
{
	u8 * pdata;
	pdata=(u8 *)readAddr;
	memcpy(readBuff, pdata,readByteLength);
}


