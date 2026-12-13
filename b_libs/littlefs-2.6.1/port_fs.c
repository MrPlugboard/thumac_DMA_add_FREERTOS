#include "port_fs.h"


void littlefs_init(void)
{
	mm_init(tiny_pool,POOL_HEAP_SIZE);
}

/**
 * lfs��ײ�flash�����ݽӿ�
 * @param  c
 * @param  block  ����
 * @param  off    ����ƫ�Ƶ�ַ
 * @param  buffer ���ڴ洢��ȡ��������
 * @param  size   Ҫ��ȡ���ֽ���
 * @return
 */
static int lfs_deskio_read(const struct lfs_config *c, lfs_block_t block, lfs_off_t off, void *buffer, lfs_size_t size)
{
	user_read_flash(c->block_size * block + off + FLASH_START_ADDR,(uint8_t *)buffer,size);
	return LFS_ERR_OK;
}

/**
 * lfs��ײ�flashд���ݽӿ�
 * @param  c
 * @param  block  ����
 * @param  off    ����ƫ�Ƶ�ַ
 * @param  buffer ��д�������
 * @param  size   ��д�����ݵĴ�С
 * @return
 */
static int lfs_deskio_prog(const struct lfs_config *c, lfs_block_t block, lfs_off_t off, const void *buffer, lfs_size_t size)
{
    return user_write_flash(c->block_size * block + off + FLASH_START_ADDR, buffer, size)
        == NRF_SUCCESS ? LFS_ERR_OK : LFS_ERR_IO;
}

/**
 * lfs��ײ�flash�����ӿ�
 * @param  c
 * @param  block ����
 * @return
 */
static int lfs_deskio_erase(const struct lfs_config *c, lfs_block_t block)
{
    return user_erase_page_flash(c->block_size * block + FLASH_START_ADDR, 1)
        == NRF_SUCCESS ? LFS_ERR_OK : LFS_ERR_IO;
}

static int lfs_deskio_sync(const struct lfs_config *c)
{
	return LFS_ERR_OK;
}



const struct lfs_config cfg_Flash =
{
	// block device operations
	.read  = lfs_deskio_read,
	.prog  = lfs_deskio_prog,
	.erase = lfs_deskio_erase,
	.sync  = lfs_deskio_sync,

	// block device configuration
	.read_size = 128,
	.prog_size = 128,
	.block_size = FLASH_PAGE_SIZE,
	.block_count = FLASH_SECTOR_SIZE/FLASH_PAGE_SIZE,
	.cache_size = 256,
	.lookahead_size = 256,
	.block_cycles = 500,
};

	
lfs_t lfs_Flash; 
lfs_file_t file_Flash;

uwb_config_t  uwb_config;

void lfs_init(void)
{
	uint8_t err;
	
	littlefs_init();
	
	err = lfs_mount(&lfs_Flash, &cfg_Flash);
	
	if( err )
	{
		lfs_format(&lfs_Flash, &cfg_Flash);
		lfs_mount(&lfs_Flash, &cfg_Flash);
	}
	
	lfs_file_open(&lfs_Flash, &file_Flash, "uwb_config.txt", LFS_O_RDWR | LFS_O_CREAT);
	lfs_file_read(&lfs_Flash, &file_Flash, &uwb_config, sizeof(uwb_config));
	
	if(uwb_config.SN[12] != '\0'){
		memcpy(uwb_config.SN,"539069000001",13);
        memcpy(uwb_config.HW,"BI303-Q3 V1.2",14);
        uwb_config.rangeCoef = 16412;
	}
//	uwb_config.pdoa1++;
//	uwb_config.pdoa2++;
//	uwb_config.pdoa3++;
	
	lfs_file_rewind(&lfs_Flash, &file_Flash);  // seek the file to begin
	lfs_file_write(&lfs_Flash, &file_Flash, &uwb_config, sizeof(uwb_config));
	lfs_file_close(&lfs_Flash, &file_Flash);
	
//	printf("uwb_config.pdoa1: %d\n", uwb_config.pdoa1);
//	printf("uwb_config.pdoa1: %d\n", uwb_config.pdoa2);
//	printf("uwb_config.pdoa1: %d\n", uwb_config.pdoa3);
	
}


//��uwbȫ������
void read_uwb_config(void)
{
	lfs_file_open(&lfs_Flash, &file_Flash, "uwb_config.txt", LFS_O_RDWR | LFS_O_CREAT);
	lfs_file_read(&lfs_Flash, &file_Flash, &uwb_config, sizeof(uwb_config));
	lfs_file_close(&lfs_Flash, &file_Flash);
}

//дuwbȫ������
void wirte_uwb_config(void)
{
	lfs_file_open(&lfs_Flash, &file_Flash, "uwb_config.txt", LFS_O_RDWR | LFS_O_CREAT);
	lfs_file_rewind(&lfs_Flash, &file_Flash);
	lfs_file_write(&lfs_Flash, &file_Flash, &uwb_config, sizeof(uwb_config));
	lfs_file_close(&lfs_Flash, &file_Flash);
}
